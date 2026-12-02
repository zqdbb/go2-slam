"""Reproducible model audit; writes candidates, never active robot configuration."""
import argparse,hashlib,json,subprocess
from pathlib import Path
import numpy as np
from urdf_footprint import Model

root=Path(__file__).parent
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--feedback',type=Path)
parser.add_argument('--model-repo',type=Path,default=root.parent/'third-party/unitree_ros')
parser.add_argument('--project-urdf',type=Path,default=root.parent/'go2-nav2-amcl-main/src/go2_description/urdf/go2_description.urdf')
parser.add_argument('--out',type=Path,default=root/'output/model-audit')
args=parser.parse_args()
repo=args.model_repo.resolve();package=repo/'robots/go2_description'
if not (package/'urdf/go2_description.urdf').is_file():
    parser.error('Official model missing. Run python scripts/fetch_go2_model.py, or pass --model-repo.')
if not args.project_urdf.is_file():
    parser.error('Project URDF missing: '+str(args.project_urdf))
official=Model(package/'urdf/go2_description.urdf',package)
oldpath=args.project_urdf
old=Model(oldpath,package)
out=args.out;out.mkdir(parents=True,exist_ok=True)
report={'source':'https://github.com/unitreerobotics/unitree_ros','commit':subprocess.check_output(['git','-C',str(repo),'rev-parse','HEAD'],text=True).strip(),
    'official_root':official.root,'project_root':old.root,'root_alignment':'Compare leg origins before mapping official base onto project base_link; never replace sensor transforms.',
    'official_urdf_sha256':hashlib.sha256(official.urdf.read_bytes()).hexdigest(),
    'project_snapshot_urdf_sha256':hashlib.sha256(oldpath.read_bytes()).hexdigest(),
    'kinematics_difference':[],'fixed_joint_difference':[],
    'physical_hardware_accepted':False,'active_config_written':False}
for name,j in official.movable.items():
    o=old.movable[name]
    different=not np.allclose(j['origin'],o['origin'],atol=1e-9) or not np.allclose(j['axis'],o['axis'])
    different |= (j['lower'],j['upper'])!=(o['lower'],o['upper'])
    canonical_parent=lambda name,root_name:'BODY_ROOT' if name==root_name else name
    different |= canonical_parent(j['parent'],official.root)!=canonical_parent(o['parent'],old.root) or j['child']!=o['child']
    if different:report['kinematics_difference'].append(name)
oldfixed={j['name']:j for j in old.joints if j['type']=='fixed'}
newfixed={j['name']:j for j in official.joints if j['type']=='fixed'}
for name in oldfixed.keys()|newfixed.keys():
    if name not in oldfixed or name not in newfixed or not np.allclose(oldfixed[name]['origin'],newfixed[name]['origin'],atol=1e-8):
        report['fixed_joint_difference'].append(name)
def signature(g,root_name):
    return {'link':'BODY_ROOT' if g['link']==root_name else g['link'],'shape':g['shape'],
            **{k:np.asarray(g[k]).round(9).tolist() for k in ('origin','radius','half_length','half') if k in g}}
newcollision=[signature(g,official.root) for g in official.geometries if g['kind']=='collision']
oldcollision=[signature(g,old.root) for g in old.geometries if g['kind']=='collision']
report['collision_geometry_identical_after_root_rename']=newcollision==oldcollision
report['all_joint_rotation_bound']=official.all_joint_rotation_bound()
nominal={name:0.0 if 'hip' in name else (.8 if 'thigh' in name else -1.6) for name in official.movable}
report['nominal_example']={'status':'synthetic_not_live','q':nominal,'envelope':official.envelope(nominal)}
if args.feedback:
    data=json.loads(args.feedback.read_text())
    report['feedback_file']=str(args.feedback);report['live_pose_envelopes']=[]
    for sample in data['joint_states']:
        positions=dict(zip(sample['name'],sample['position']))
        if not set(official.movable).issubset(positions):continue
        q={name:float(positions[name]) for name in official.movable}
        report['live_pose_envelopes'].append({'header':sample['header'],'q':q,'envelope':official.envelope(q)})
    report['live_state_status']='named_joint_feedback_used' if report['live_pose_envelopes'] else 'no_usable_named_joint_feedback'
    report['feedback_counts']=data['counts']
# Verify conservative chain bound against reproducible randomized postures.
rng=np.random.default_rng(20261026);bound=report['all_joint_rotation_bound'];trials=100
for _ in range(trials):
    q={name:float(rng.uniform(j['lower'],j['upper'])) for name,j in official.movable.items()}
    e=official.envelope(q)['combined']
    assert np.all(np.array(e['min_xyz'])>=np.array(bound['min_xyz'])-1e-8)
    assert np.all(np.array(e['max_xyz'])<=np.array(bound['max_xyz'])+1e-8)
report['randomized_bound_checks_passed']=trials
report['limitations']=['Visual mesh and collision geometry are model approximations, not an EDU payload measurement.',
    'Current stationary pose does not cover gait swing, load sway or physical stopping distance.',
    'All-angle chain bound is conservative, ignores joint-limit restrictions, and may be too large for usable navigation.',
    'No robot publisher, initial pose, navigation goal or footprint configuration is created by this offline program.']
(out/'model-envelope.json').write_text(json.dumps(report,indent=2),encoding='utf8')
print(json.dumps({k:v for k,v in report.items() if k not in ('nominal_example','all_joint_rotation_bound','live_pose_envelopes')},indent=2))
print('NOMINAL',report['nominal_example']['envelope']['combined'])
print('ALL_ANGLE_BOUND',bound['min_xyz'],bound['max_xyz'])
for e in report.get('live_pose_envelopes',[])[:1]:print('LIVE',e['envelope']['combined'])
