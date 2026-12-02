import contextlib
import io
from pathlib import Path
import tempfile
import unittest

import numpy as np
from PIL import Image
import yaml

from match_scan import Grid, aligned_scans, global_search, metrics, refine, rotate, scan_points, resolve_map_paths


class ScanMatchTest(unittest.TestCase):
    def test_map_image_uses_yaml_filename(self):
        with tempfile.TemporaryDirectory() as temp:
            folder = Path(temp)
            image = folder/'map_clean.pgm'
            image.write_bytes(b'P5\n1 1\n255\n\xff')
            meta = folder/'map_clean_metric.yaml'
            meta.write_text('image: map_clean.pgm\n', encoding='utf-8')
            self.assertEqual(resolve_map_paths(folder, 'map_clean_metric'), (meta, image))

    def test_explicit_missing_map_does_not_silently_use_bundled_map(self):
        with tempfile.TemporaryDirectory() as temp:
            with self.assertRaisesRegex(FileNotFoundError, 'Map YAML missing'):
                resolve_map_paths(temp, 'map_clean_metric', Path(temp)/'missing.yaml')

    def test_aggregate_aligns_to_middle_scan(self):
        scans=[]
        odom=[]
        for sec in (1,2,3):
            x=0.1*sec
            header={'stamp':{'sec':sec,'nanosec':0},'frame_id':'base_link'}
            identity={'translation':{'x':0.,'y':0.,'z':0.},'rotation':{'x':0.,'y':0.,'z':0.,'w':1.}}
            scans.append({'header':header,'ranges':[2-x],'angle_min':0.,'angle_increment':.1,
                          'range_min':.1,'range_max':10.,'base_from_scan':{'transform':identity}})
            odom.append({'header':header,'pose':{'pose':{'position':{'x':x,'y':0.},
                       'orientation':identity['rotation']}}})
        aligned=aligned_scans({'scans':scans,'odom':odom})
        for points,_ in aligned:
            np.testing.assert_allclose(points,[[1.8,0.]],atol=1e-8)

    def test_scan_transform_and_invalid_ranges(self):
        scan = {'ranges': [1.0, None, float('inf'), 3.0], 'angle_min': 0.0,
                'angle_increment': np.pi/2, 'range_min': 0.1, 'range_max': 10.0,
                'base_from_scan': {'transform': {'translation': {'x': .2, 'y': .1, 'z': .3},
                  'rotation': {'x': 0., 'y': 0., 'z': 0., 'w': 1.}}}}
        points, origin = scan_points(scan)
        np.testing.assert_allclose(points, [[1.2,.1],[.2,-2.9]], atol=1e-8)
        np.testing.assert_allclose(origin, [.2,.1])

    def test_recovers_asymmetric_synthetic_room(self):
        with tempfile.TemporaryDirectory(prefix='match-test-', dir=Path(__file__).parent) as temp:
            folder = Path(temp)
            occ = np.zeros((120,160), dtype=bool)
            occ[10,10:150] = True
            occ[105,10:150] = True
            occ[10:106,10] = True
            occ[10:106,149] = True
            occ[70:106,90] = True
            occ[45,110:150] = True
            occ[30:36,45:51] = True
            Image.fromarray(np.flipud(np.where(occ,0,254)).astype('uint8')).save(folder/'test.pgm')
            (folder/'test.yaml').write_text(yaml.safe_dump({'image':'test.pgm','resolution':.1,
                 'origin':[-2,3,.25],'negate':0,'occupied_thresh':.65,'free_thresh':.25}))
            grid = Grid(folder/'test.yaml',folder/'test.pgm')
            actual = np.array([6.15,5.25,np.deg2rad(20)])
            points = []
            for angle in np.linspace(-np.pi,np.pi,180,endpoint=False):
                for distance in np.arange(.2,20,.025):
                    pos = actual[:2] + distance*np.array([np.cos(angle+actual[2]),np.sin(angle+actual[2])])
                    x,y = (pos/.1).astype(int)
                    if x<0 or x>=160 or y<0 or y>=120:
                        break
                    if occ[y,x]:
                        points.append(distance*np.array([np.cos(angle),np.sin(angle)]))
                        break
            points=np.array(points)
            with contextlib.redirect_stdout(io.StringIO()):
                hypotheses=global_search(grid,points,step=10)
            poses=refine(grid,points,hypotheses[:12])
            scored=[(metrics(grid,points,np.zeros(2),p)['rank_score'],p) for p in poses]
            pose=max(scored,key=lambda item:item[0])[1]
            self.assertLess(np.linalg.norm(pose[:2]-actual[:2]),.15)
            self.assertLess(abs(pose[2]-actual[2]),np.deg2rad(2))
            np.testing.assert_allclose(grid.world(actual[:2]), rotate(actual[None,:2],.25)[0]+[-2,3])


if __name__ == '__main__':
    unittest.main()
