"""One measured envelope drives both costmaps and the independent stop zone.

This generator never enables the motion bridge. No dimensions are guessed.
The circumscribed stop circle covers the body during in-place yaw rotation.
"""
import argparse
import json
import math
from pathlib import Path
import yaml


def configurations(geometry):
    if geometry.get('status') != 'measured_envelope_verified':
        raise ValueError('Full-body/gait envelope and stop clearance are NOT verified')
    if geometry.get('raw_sensor_latency_verified') is not True:
        raise ValueError('Normalized scan timestamps alone do not prove raw sensor freshness')
    values={}
    for key in ('front_m','rear_m','left_m','right_m','gait_margin_m','stop_clearance_m'):
        value=geometry.get(key)
        if type(value) not in (int,float) or not math.isfinite(value) or not 0<value<2:
            raise ValueError('Invalid measured geometry field: '+key)
        values[key]=float(value)
    if not geometry.get('measurement_note'):
        raise ValueError('Measurement evidence is required')
    g=values['gait_margin_m']
    f,r,l,d=[values[k]+g for k in ('front_m','rear_m','left_m','right_m')]
    footprint=[[f,l],[f,-d],[-r,-d],[-r,l]]
    radius=math.hypot(max(f,r),max(l,d))+values['stop_clearance_m']
    # 0.15 m/s * conservative 0.85 s pipeline allowance, excluding physical braking.
    braking=geometry.get('measured_braking_distance_m')
    if type(braking) not in (int,float) or not math.isfinite(braking) or not 0<=braking<2:
        raise ValueError('Measured braking distance is required')
    if values['stop_clearance_m'] <= .1275+braking:
        raise ValueError('Stop clearance must exceed pipeline travel plus measured braking distance')
    params={'use_sim_time':False,'base_frame_id':'base_link','odom_frame_id':'odom',
        'cmd_vel_in_topic':'/cmd_vel_health_checked','cmd_vel_out_topic':'/cmd_vel_safe',
        'transform_tolerance':.10,'source_timeout':.35,'base_shift_correction':True,
        'stop_pub_timeout':2.0,'polygons':['FullBodyStop'],
        'FullBodyStop':{'type':'circle','radius':radius,'action_type':'stop',
                        'max_points':0,'visualize':True,'polygon_pub_topic':'full_body_stop','enabled':True},
        'observation_sources':['scan'],'scan':{'type':'scan','topic':'/scan','enabled':True}}
    guard={'go2_scan_health_guard':{'ros__parameters':{'output_enabled':False,
        'require_localization':True,'input_topic':'/cmd_vel','output_topic':'/cmd_vel_health_checked'}}}
    bridge={'twist_bridge_node_cpp':{'ros__parameters':{'motion_enabled':False,'safety_commissioned':False}}}
    return {'footprint_for_both_costmaps':json.dumps(footprint),
            'collision_monitor':{'collision_monitor':{'ros__parameters':params}},
            'scan_guard':guard,'bridge':bridge,
            'warning':'Geometry accepted only; localization, raw sensor freshness and braking tests still required. No automatic motion authorization.'}


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('geometry',type=Path)
    args=parser.parse_args()
    # Print for review; does not overwrite active configuration or launch nodes.
    print(yaml.safe_dump(configurations(json.loads(args.geometry.read_text())),sort_keys=False))
