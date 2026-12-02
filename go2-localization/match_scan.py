"""Offline 2-D global scan matching. Produces hypotheses, never controls ROS."""
import argparse
import json
import math
from pathlib import Path
import time

import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.ndimage import distance_transform_edt, map_coordinates, maximum_filter
from scipy.optimize import minimize
from scipy.signal import fftconvolve
import yaml


def quaternion_matrix(q):
    x, y, z, w = (q[k] for k in ('x', 'y', 'z', 'w'))
    n = x*x + y*y + z*z + w*w
    if n < 1e-12:
        raise ValueError('Invalid rotation quaternion')
    s = 2 / n
    return np.array([[1-s*(y*y+z*z), s*(x*y-z*w), s*(x*z+y*w)],
                     [s*(x*y+z*w), 1-s*(x*x+z*z), s*(y*z-x*w)],
                     [s*(x*z-y*w), s*(y*z+x*w), 1-s*(x*x+y*y)]])


def scan_points(scan, max_points=240, max_range=15.0):
    r = np.array([np.nan if x is None else x for x in scan['ranges']])
    a = scan['angle_min'] + np.arange(len(r))*scan['angle_increment']
    valid = np.isfinite(r) & (r > max(0.25, scan['range_min']))
    valid &= r < min(max_range, scan['range_max'] * 0.995)
    inds = np.flatnonzero(valid)
    if len(inds) > max_points:
        inds = inds[np.linspace(0, len(inds)-1, max_points).astype(int)]
    points = np.column_stack((r[inds]*np.cos(a[inds]), r[inds]*np.sin(a[inds]), np.zeros(len(inds))))
    tr = scan['base_from_scan']['transform']
    origin = np.array([tr['translation'][k] for k in ('x','y','z')])
    points = points @ quaternion_matrix(tr['rotation']).T + origin
    return points[:, :2], origin[:2]


def rotate(points, theta):
    c, s = np.cos(theta), np.sin(theta)
    return points @ np.array([[c, s], [-s, c]])


def aligned_scans(data):
    """Align to middle scan using interpolated odometry on normalized ROS time."""
    scans = data['scans']
    def stamp(header):
        return header['stamp']['sec'] + header['stamp']['nanosec']*1e-9
    odom = sorted(data['odom'], key=lambda o: stamp(o['header']))
    ts = np.array([stamp(o['header']) for o in odom])
    pos = np.array([[o['pose']['pose']['position'][k] for k in ('x','y')] for o in odom])
    yaws = []
    for o in odom:
        q = o['pose']['pose']['orientation']
        yaws.append(np.arctan2(2*(q['w']*q['z']+q['x']*q['y']),1-2*(q['y']**2+q['z']**2)))
    yaws = np.unwrap(yaws)
    if len(ts) < 2:
        raise ValueError('Need odometry to align aggregate scans')
    def pose(t):
        return np.array([np.interp(t,ts,pos[:,0]),np.interp(t,ts,pos[:,1]),np.interp(t,ts,yaws)])
    reference = pose(stamp(scans[len(scans)//2]['header']))
    output = []
    for scan in scans:
        p, origin = scan_points(scan, max_points=720)
        current = pose(stamp(scan['header']))
        offset = rotate((current[:2]-reference[:2])[None],-reference[2])[0]
        output.append((rotate(p,current[2]-reference[2])+offset,
                       rotate(origin[None],current[2]-reference[2])[0]+offset))
    return output


class Grid:
    def __init__(self, yaml_path, pgm_path):
        self.meta = yaml.safe_load(Path(yaml_path).read_text())
        self.res = float(self.meta['resolution'])
        self.origin = np.array(self.meta['origin'][:2], dtype=float)
        self.angle = float(self.meta['origin'][2])
        self.pixels = np.array(Image.open(pgm_path).convert('L'))
        p = np.flipud(self.pixels).astype(float)/255.0
        occ_prob = p if self.meta.get('negate', 0) else 1-p
        self.occupied = occ_prob > self.meta['occupied_thresh']
        self.free = occ_prob < self.meta['free_thresh']
        self.distance = distance_transform_edt(~self.occupied)*self.res
        self.clearance = distance_transform_edt(self.free)*self.res
        self.field = np.exp(-0.5*(self.distance/0.15)**2)
        self.field[~(self.occupied | self.free)] = 0.0

    def sample(self, array, xy, order=1, default=0):
        return map_coordinates(array.astype(float, copy=False),
                               [xy[:,1]/self.res-0.5, xy[:,0]/self.res-0.5],
                               order=order, mode='constant', cval=default)

    def world(self, xy):
        return rotate(np.atleast_2d(xy), self.angle)[0] + self.origin


def global_search(grid, points, step=2):
    # Pool to 10 cm (for the existing 5 cm map), retain a modest distance field.
    stride = max(1, round(0.10/grid.res))
    res = grid.res*stride
    field = maximum_filter(grid.field, size=stride)[::stride, ::stride].astype(np.float32)
    mask = grid.clearance[::stride, ::stride] > 0.25
    half = int(np.ceil(np.linalg.norm(points, axis=1).max()/res)) + 2
    candidates = []
    for degrees in range(-180, 180, step):
        theta = np.deg2rad(degrees)
        offsets = np.rint(rotate(points, theta)/res).astype(int)
        kernel = np.zeros((2*half+1, 2*half+1), dtype=np.float32)
        np.add.at(kernel, (offsets[:,1]+half, offsets[:,0]+half), 1/len(points))
        scores = fftconvolve(field, kernel[::-1, ::-1], mode='same')
        scores[~mask] = -1
        # Retain spatially separated peaks for every yaw.
        for _ in range(5):
            y, x = np.unravel_index(np.argmax(scores), scores.shape)
            score = float(scores[y,x])
            if score < 0:
                break
            candidates.append((score, x*res+grid.res/2, y*res+grid.res/2, theta))
            radius = max(1, round(0.8/res))
            scores[max(0,y-radius):y+radius+1, max(0,x-radius):x+radius+1] = -1
        if degrees % 60 == 0:
            print('Search yaw', degrees, 'best so far', round(max(c[0] for c in candidates), 3), flush=True)
    candidates.sort(reverse=True)
    selected = []
    for c in candidates:
        if any(np.hypot(c[1]-s[1], c[2]-s[2]) < 0.9
               and abs(np.arctan2(np.sin(c[3]-s[3]),np.cos(c[3]-s[3]))) < np.deg2rad(12)
               for s in selected):
            continue
        selected.append(c)
        if len(selected) >= 60:
            break
    return selected


def metrics(grid, points, sensor_origin, pose):
    ends = rotate(points, pose[2])+pose[:2]
    d = grid.sample(grid.distance, ends, default=10)
    endpoint_score = float(grid.sample(grid.field, ends).mean())
    # Probe known occupied cells along the beam, excluding 25 cm near the hit.
    rays = []
    ray_ids = []
    for i, p in enumerate(points):
        length = np.linalg.norm(p-sensor_origin)
        fractions = np.arange(0.3, length-0.25, 0.15)/length
        rays.extend(sensor_origin+(p-sensor_origin)*fractions[:,None])
        ray_ids.extend([i]*len(fractions))
    rays = rotate(np.asarray(rays), pose[2])+pose[:2]
    occupied = grid.sample(grid.occupied.astype(float), rays, order=0) > 0.5
    known_free = grid.sample(grid.free.astype(float), rays, order=0) > 0.5
    blocked = len(set(np.asarray(ray_ids)[occupied]))/len(points)
    free_fraction = float(known_free.mean())
    return {'endpoint_score': endpoint_score,
            'endpoint_inlier_20cm': float((d <= 0.20).mean()),
            'endpoint_mean_distance_m': float(np.minimum(d, 3.0).mean()),
            'blocked_ray_fraction': blocked, 'known_free_ray_fraction': free_fraction,
            'rank_score': endpoint_score*(1-blocked)**2*free_fraction}


def refine(grid, points, hypotheses):
    refined = []
    for i, (coarse, x, y, yaw) in enumerate(hypotheses):
        initial = np.array([x,y,yaw])
        def objective(pose):
            xy = rotate(points, pose[2])+pose[:2]
            score = grid.sample(grid.field, xy).mean()
            clear = grid.sample(grid.clearance, np.array([pose[:2]]))[0]
            return -score + max(0, 0.25-clear)*3
        opt = minimize(objective, initial, method='Powell',
                       bounds=[(x-.35,x+.35),(y-.35,y+.35),(yaw-.07,yaw+.07)],
                       options={'maxiter': 55, 'xtol': 0.002, 'ftol': 0.0001})
        p = opt.x
        if any(np.linalg.norm(p[:2]-q[:2]) < .5 and abs(np.arctan2(np.sin(p[2]-q[2]),np.cos(p[2]-q[2]))) < .15 for q in refined):
            continue
        refined.append(p)
    return refined


def render(grid, points, candidates, dest, highlighted_index=0):
    image = Image.fromarray(grid.pixels).convert('RGB')
    draw = ImageDraw.Draw(image)
    h = grid.pixels.shape[0]
    def pixel(xy):
        return (float(xy[0]/grid.res), float(h-1-xy[1]/grid.res))
    font = ImageFont.load_default(size=18)
    offsets = {0: (15, 15), 1: (-20, 20), 2: (0, -40), 3: (15, -25),
               4: (-30, -35), 5: (-55, -35), 6: (10, 15), 7: (10, -30)}
    for i, c in reversed(list(enumerate(candidates))):
        p = np.array(c['grid_pose'])
        color = (215,55,45) if i == highlighted_index else (20,95,175)
        xy = pixel(p[:2])
        draw.ellipse((xy[0]-5,xy[1]-5,xy[0]+5,xy[1]+5),fill=color)
        end = pixel(p[:2]+1.0*np.array([np.cos(p[2]),np.sin(p[2])]))
        draw.line([xy,end],fill=color,width=3)
        tip = np.array(end)
        back = np.array(xy) - tip
        back = back / np.linalg.norm(back)
        side = np.array([-back[1], back[0]])
        draw.polygon([tuple(tip), tuple(tip+8*back+4*side),
                      tuple(tip+8*back-4*side)], fill=color)
        dx, dy = offsets.get(i, (10, 10))
        label_xy = (xy[0]+dx, xy[1]+dy)
        draw.line([xy, (label_xy[0]+8, label_xy[1]+8)], fill=color, width=1)
        draw.rectangle([label_xy, (label_xy[0]+23, label_xy[1]+24)], fill='white')
        draw.text(label_xy,str(i+1),fill=color,font=font)
        if i == highlighted_index:
            draw.ellipse((xy[0]-10,xy[1]-10,xy[0]+10,xy[1]+10),outline=color,width=2)
    if candidates:
        p = np.array(candidates[highlighted_index]['grid_pose'])
        for xy in rotate(points,p[2])+p[:2]:
            x,y = pixel(xy)
            draw.ellipse((x-1,y-1,x+1,y+1),fill=(215,55,45))
    # This is an engineering diagnostic, not an accepted localization result.
    panel = Image.new('RGB',(image.width,image.height+82),'white')
    panel.paste(image,(0,82))
    label = ImageDraw.Draw(panel)
    label.text((14,10),'UNVERIFIED LOCATION HYPOTHESES - DO NOT USE FOR MOTION',fill=(160,30,25))
    label.text((14,28),'Red: candidate %d (UNCONFIRMED). Blue: other candidates. Arrows: robot heading.'%(highlighted_index+1),fill=(25,25,25))
    label.text((14,46),'Source: selected Go2 scan capture / static map. Grid scale: %.4f m per pixel.'%grid.res,fill=(25,25,25))
    label.text((14,64),'Image right = map +X; image up = map +Y (map origin yaw = %.2f rad).'%grid.angle,fill=(25,25,25))
    panel.save(dest)


def resolve_map_paths(folder, name, yaml_path=None, image_path=None):
    """Use the image named by YAML, not an assumed matching .pgm basename."""
    metadata = Path(yaml_path) if yaml_path else Path(folder)/(name+'.yaml')
    if not metadata.is_file() and yaml_path is None and name == 'map_clean_metric':
        metadata = Path(__file__).resolve().parents[1]/'maps/inspection/map_clean_metric.yaml'
    if not metadata.is_file():
        raise FileNotFoundError('Map YAML missing: '+str(metadata)+'; pass --map-yaml')
    content = yaml.safe_load(metadata.read_text(encoding='utf-8'))
    image = Path(image_path) if image_path else Path(content['image'])
    if image_path is None and not image.is_absolute():
        image = metadata.parent/image
    if not image.is_file():
        raise FileNotFoundError('Map image missing: '+str(image)+'; restore the YAML image or pass --map-image')
    return metadata, image


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('capture')
    parser.add_argument('--map', default='map_clean_metric')
    parser.add_argument('--aggregate', action='store_true')
    parser.add_argument('--snapshot', default='snapshot.json')
    parser.add_argument('--map-yaml')
    parser.add_argument('--map-image')
    args = parser.parse_args()
    folder = Path(args.capture)
    data = json.loads((folder/args.snapshot).read_text(encoding='utf-8'))
    if not data['scans']:
        raise RuntimeError('No valid scan+TF pairs captured; no matching attempted.')
    aligned = aligned_scans(data)
    points, sensor_origin = aligned[len(aligned)//2]
    if args.aggregate:
        merged = np.concatenate([p for p,_ in aligned])
        angles = np.arctan2(merged[:,1],merged[:,0])
        bins = np.floor((angles+np.pi)/np.deg2rad(0.5)).astype(int)
        ranges = np.linalg.norm(merged,axis=1)
        selected = [inds[np.argmin(ranges[inds])] for b in np.unique(bins)
                    for inds in [np.flatnonzero(bins==b)]]
        points = merged[selected]
        if len(points)>300:
            points=points[np.linspace(0,len(points)-1,300).astype(int)]
        sensor_origin = np.zeros(2)
    if len(points) < 40:
        raise RuntimeError('Insufficient finite scan hits.')
    grid = Grid(*resolve_map_paths(folder, args.map, args.map_yaml, args.map_image))
    print('Map', grid.pixels.shape, 'points', len(points), flush=True)
    hypotheses = global_search(grid, points)
    poses = refine(grid, points, hypotheses)
    candidates = []
    for pose in poses:
        m = metrics(grid, points, sensor_origin, pose)
        world = grid.world(pose[:2])
        yaw = (pose[2]+grid.angle+math.pi)%(2*math.pi)-math.pi
        candidates.append({'x': float(world[0]), 'y': float(world[1]),
                           'yaw_deg': float(np.rad2deg(yaw)),
                           'grid_pose': pose.tolist(), **m})
    candidates.sort(key=lambda c:c['rank_score'], reverse=True)
    candidates = candidates[:8]
    for c in candidates[:5]:
        heldout = []
        for ps, origin in aligned[::3]:
            if len(ps)>8:
                heldout.append(metrics(grid, ps, origin, np.array(c['grid_pose'])))
        c['repeat_scan_validation'] = heldout
    output = {'status': 'unverified_hypotheses_only', 'map': args.map,
              'method': '10cm/2deg global endpoint likelihood correlation; local refinement; free-ray reranking',
              'score_is_probability': False, 'max_hit_range_m': 15,
              'scan_points':len(points), 'scan_count':len(data['scans']),
              'aggregate': args.aggregate,
              'pose_reference': 'base_link at middle captured scan, odometry-aligned',
              'candidates': candidates}
    name=args.map+('_aggregate' if args.aggregate else '')+'_candidates'
    if args.snapshot != 'snapshot.json':
        name = Path(args.snapshot).stem+'_'+name
    (folder/(name+'.json')).write_text(json.dumps(output,indent=2),encoding='utf-8')
    render(grid, points, candidates, folder/(name+'.png'))
    print(json.dumps([{k:v for k,v in c.items() if k!='repeat_scan_validation'} for c in candidates],indent=2),flush=True)


if __name__ == '__main__':
    main()
