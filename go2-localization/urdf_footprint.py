"""Offline URDF FK and full visual+collision envelope. No robot control imports.

Primitive AABBs use analytic support extents; mesh vertices include COLLADA scene
transforms. A convex hull retains exact support for the imported mesh. All-joint
envelope is a conservative chain-length bound, not a sampled gait acceptance.
"""
from pathlib import Path
import math
import xml.etree.ElementTree as ET
import collada
import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation


def vector(text,default='0 0 0'):
    v=np.array([float(x) for x in (text or default).split()])
    if len(v)!=3 or not np.isfinite(v).all():raise ValueError('Invalid xyz/rpy')
    return v


def origin(element):
    t=np.eye(4)
    if element is not None:
        t[:3,3]=vector(element.get('xyz'))
        t[:3,:3]=Rotation.from_euler('xyz',vector(element.get('rpy'))).as_matrix()
    return t


def apply(t,points):return points@t[:3,:3].T+t[:3,3]


class Model:
    def __init__(self,urdf,package):
        self.urdf=Path(urdf);self.package=Path(package)
        self.xml=ET.parse(urdf).getroot()
        self.links={l.get('name'):l for l in self.xml.findall('link')}
        self.joints=[];self.parent={};self.geometries=[];cache={}
        for j in self.xml.findall('joint'):
            kind=j.get('type')
            if kind not in ('fixed','revolute'):raise ValueError('Unsupported joint '+kind)
            x={'name':j.get('name'),'type':kind,'parent':j.find('parent').get('link'),
               'child':j.find('child').get('link'),'origin':origin(j.find('origin'))}
            if kind=='revolute':
                axis=vector(j.find('axis').get('xyz'));axis/=np.linalg.norm(axis)
                x.update(axis=axis,lower=float(j.find('limit').get('lower')),upper=float(j.find('limit').get('upper')))
            self.joints.append(x);self.parent[x['child']]=x
        roots=set(self.links)-set(self.parent)
        if len(roots)!=1:raise ValueError('URDF must be a connected single-root tree')
        self.root=roots.pop()
        self.movable={j['name']:j for j in self.joints if j['type']=='revolute'}
        for name,link in self.links.items():
            for kind in ('visual','collision'):
                for elem in link.findall(kind):
                    g=list(elem.find('geometry'))[0]
                    item={'link':name,'kind':kind,'shape':g.tag,'origin':origin(elem.find('origin'))}
                    if g.tag=='mesh':
                        uri=g.get('filename');prefix='package://go2_description/'
                        if not uri.startswith(prefix):raise ValueError('Unreviewed mesh URI '+uri)
                        path=(self.package/uri[len(prefix):]).resolve()
                        if not path.is_relative_to(self.package.resolve()):raise ValueError('Mesh escaped package')
                        if path.suffix!='.dae':raise ValueError('Only reviewed COLLADA format supported')
                        if path not in cache:
                            mesh=collada.Collada(str(path))
                            if mesh.assetInfo.upaxis!='Z_UP':raise ValueError('Unexpected mesh up axis')
                            vertices=np.concatenate([p.vertex for o in mesh.scene.objects('geometry') for p in o.primitives()])
                            vertices=np.unique(vertices.astype(float)*float(mesh.assetInfo.unitmeter),axis=0)
                            vertices=vertices[ConvexHull(vertices).vertices]
                            cache[path]=vertices
                        item['points']=cache[path]*vector(g.get('scale'),'1 1 1')
                        item['mesh']=str(path)
                    elif g.tag=='box':item['half']=vector(g.get('size'))/2
                    elif g.tag=='sphere':item['radius']=float(g.get('radius'))
                    elif g.tag=='cylinder':item.update(radius=float(g.get('radius')),half_length=float(g.get('length'))/2)
                    else:raise ValueError('Unsupported shape '+g.tag)
                    self.geometries.append(item)

    def transforms(self,q):
        if set(q)!=set(self.movable):raise ValueError('All 12 named joint positions required')
        for name,j in self.movable.items():
            if not math.isfinite(q[name]) or not j['lower']-.01<=q[name]<=j['upper']+.01:
                raise ValueError('Joint value outside URDF limits: '+name)
        transforms={self.root:np.eye(4)};pending=list(self.joints)
        while pending:
            progressed=False
            for j in list(pending):
                if j['parent'] not in transforms:continue
                motion=np.eye(4)
                if j['type']=='revolute':motion[:3,:3]=Rotation.from_rotvec(j['axis']*q[j['name']]).as_matrix()
                transforms[j['child']]=transforms[j['parent']]@j['origin']@motion
                pending.remove(j);progressed=True
            if not progressed:raise ValueError('Disconnected/cyclic URDF')
        return transforms

    @staticmethod
    def bounds(g,t):
        t=t@g['origin'];r=t[:3,:3];center=t[:3,3]
        if g['shape']=='mesh':
            p=apply(t,g['points']);return p.min(axis=0),p.max(axis=0)
        if g['shape']=='box':extent=np.abs(r)@g['half']
        elif g['shape']=='sphere':extent=np.full(3,g['radius'])
        else:
            axis=r[:,2]
            extent=g['radius']*np.sqrt(np.maximum(0,1-axis**2))+g['half_length']*np.abs(axis)
        return center-extent,center+extent

    def envelope(self,q):
        frames=self.transforms(q);boxes=[]
        for g in self.geometries:
            lo,hi=self.bounds(g,frames[g['link']])
            boxes.append({'link':g['link'],'kind':g['kind'],'shape':g['shape'],
                          'min_xyz':lo.tolist(),'max_xyz':hi.tolist()})
        def union(which):
            b=[x for x in boxes if which=='combined' or x['kind']==which]
            lo=np.min([x['min_xyz'] for x in b],axis=0);hi=np.max([x['max_xyz'] for x in b],axis=0)
            return {'min_xyz':lo.tolist(),'max_xyz':hi.tolist(),'size_xyz':(hi-lo).tolist(),
                    'rectangle_xy':[[hi[0],hi[1]],[hi[0],lo[1]],[lo[0],lo[1]],[lo[0],hi[1]]]}
        return {**{k:union(k) for k in ('visual','collision','combined')},'parts':boxes}

    def all_joint_rotation_bound(self):
        """Triangle-inequality bound allowing all angles (superset of URDF limits)."""
        boxes=[];details=[]
        for g in self.geometries:
            chain=[];link=g['link']
            while link!=self.root:
                j=self.parent[link];chain.insert(0,j);link=j['parent']
            first=next((i for i,j in enumerate(chain) if j['type']=='revolute'),None)
            t=np.eye(4)
            for j in chain if first is None else chain[:first+1]:t=t@j['origin']
            if first is None:lo,hi=self.bounds(g,t)
            else:
                lo0,hi0=self.bounds(g,np.eye(4))
                geometry_radius=float(np.linalg.norm(np.maximum(np.abs(lo0),np.abs(hi0))))
                radius=geometry_radius+sum(float(np.linalg.norm(j['origin'][:3,3])) for j in chain[first+1:])
                center=t[:3,3];lo=center-radius;hi=center+radius
                details.append({'link':g['link'],'kind':g['kind'],'radius':radius,'center':center.tolist()})
            boxes.append((lo,hi))
        lo=np.min([x[0] for x in boxes],axis=0);hi=np.max([x[1] for x in boxes],axis=0)
        return {'min_xyz':lo.tolist(),'max_xyz':hi.tolist(),'size_xyz':(hi-lo).tolist(),
                'status':'conservative_model_bound_not_a_practical_navigation_footprint','parts':details}
