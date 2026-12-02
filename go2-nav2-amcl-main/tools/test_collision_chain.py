#!/usr/bin/env python3
"""Destructive process-fault tests ONLY in localhost-only domain 186, fake topics.

Run in a --network none container. Synthetic geometry is NOT a robot measurement.
No requests are published on /api/sport/request, even in the isolated domain.
"""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import uuid

if os.environ.get('ROS_DOMAIN_ID') != '186' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
    raise SystemExit('REFUSE: use localhost-only ROS_DOMAIN_ID=186')

import rclpy
from geometry_msgs.msg import Twist, TransformStamped
from sensor_msgs.msg import LaserScan
from unitree_api.msg import Request
from lifecycle_msgs.srv import ChangeState
from lifecycle_msgs.msg import Transition
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import StaticTransformBroadcaster
import yaml

BRIDGE=os.environ.get('GO2_TEST_BRIDGE', '/stage/install/go2_twist_bridge/lib/go2_twist_bridge/twist_bridge')
PREFIX='/go2_guard_test_'+uuid.uuid4().hex[:10]
FILES=Path(__file__).resolve().parent
processes={}
logs={}
results=[]
tmp=tempfile.TemporaryDirectory(prefix='go2_collision_test_')

def launch(name,args):
    log=open(Path(tmp.name)/(name+'.log'),'w+')
    logs[name]=log
    p=subprocess.Popen(args,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    processes[name]=p
    return p

def kill(name):
    p=processes.pop(name)
    os.killpg(p.pid,signal.SIGKILL)
    p.wait(timeout=5)

rclpy.init()
n=rclpy.create_node('collision_chain_test')
base=PREFIX[1:]+'_base'
odom=PREFIX[1:]+'_odom'
pub=n.create_publisher(Twist,PREFIX+'/raw',1)
safe_pub=n.create_publisher(Twist,PREFIX+'/safe',1)  # Used only after killing CM.
scan_pub=n.create_publisher(LaserScan,PREFIX+'/scan',qos_profile_sensor_data)
events=[]
n.create_subscription(Request,PREFIX+'/api',lambda m:events.append((time.monotonic(),m.header.identity.api_id,m.parameter)),100)
disabled_events=[]
n.create_subscription(Request,PREFIX+'/disabled_api',lambda m:disabled_events.append(m),100)
tf=StaticTransformBroadcaster(n)
t=TransformStamped()
t.header.stamp=n.get_clock().now().to_msg()
t.header.frame_id=odom
t.child_frame_id=base
t.transform.rotation.w=1.0
tf.sendTransform(t)

def twist(x=.1,y=0.,yaw=0.):
    msg=Twist();msg.linear.x=float(x);msg.linear.y=float(y);msg.angular.z=float(yaw)
    return msg

def pump(duration=1.0, command=None, scan='healthy', direct=False):
    start=time.monotonic(); next_send=0.
    while time.monotonic()-start<duration:
        now=time.monotonic()
        if now>=next_send:
            next_send=now+.05
            if command is not None: (safe_pub if direct else pub).publish(command)
            if scan is not None:
                msg=LaserScan()
                msg.header.stamp=n.get_clock().now().to_msg()
                msg.header.frame_id=base
                msg.angle_min=-math.pi;msg.angle_increment=2*math.pi/720
                msg.angle_max=msg.angle_min+719*msg.angle_increment
                msg.range_min=.05;msg.range_max=8.
                msg.ranges=[2.]*720
                if scan=='empty':msg.ranges=[math.inf]*720
                elif scan=='front':msg.ranges[360]=.40
                elif scan=='rear':msg.ranges[0]=.40
                elif scan=='left':msg.ranges[540]=.30
                elif scan=='right':msg.ranges[180]=.30
                elif scan=='old':msg.header.stamp.sec-=2
                elif scan=='bad_tf':msg.header.frame_id=base+'_missing'
                scan_pub.publish(msg)
        rclpy.spin_once(n,timeout_sec=.01)
    return start

def check(name,condition,**details):
    result={'case':name,'passed':bool(condition),**details}
    results.append(result);print(json.dumps(result),flush=True)
    if not condition:raise AssertionError(name)

def moving(name,command=None):
    start=pump(1.1,command or twist())
    seen=[e for e in events if e[0]>start+.6]
    check(name,any(e[1]==1008 for e in seen),request_count=len(seen))

def stopped(name,scan='healthy',command=None,direct=False):
    start=pump(1.0,command,scan,direct)
    after=[e for e in events if e[0]>start]
    first_stop=next((e[0]-start for e in after if e[1]==1003),None)
    late_moves=[e for e in after if e[0]>start+.65 and e[1]==1008]
    check(name,first_stop is not None and first_stop<.65 and not late_moves,
          first_stop_seconds=first_stop,late_move_requests=len(late_moves))

def lifecycle(node,transition):
    client=n.create_client(ChangeState,'/'+node+'/change_state')
    if not client.wait_for_service(timeout_sec=8):raise RuntimeError('No lifecycle '+node)
    req=ChangeState.Request();req.transition.id=transition
    future=client.call_async(req)
    rclpy.spin_until_future_complete(n,future,timeout_sec=8)
    assert future.done() and future.result().success
    n.destroy_client(client)

def start_guard():
    launch('guard',['python3',str(FILES/'scan_health_guard.py'),'--ros-args',
        '-p','output_enabled:=true','-p','require_localization:=false',
        '-p','input_topic:='+PREFIX+'/raw','-p','output_topic:='+PREFIX+'/health',
        '-p','scan_topic:='+PREFIX+'/scan','-p','base_frame:='+base,'-p','odom_frame:='+odom])

try:
    # Bridge is enabled ONLY on fake topics in the isolated test domain.
    common=['--ros-args','-p','isolated_test_mode:=true']
    launch('bridge',[BRIDGE,*common,'-r','__node:=test_bridge','-p','motion_enabled:=true',
        '-p','use_sim_time:=true',  # Frozen ROS time must not disable the wall watchdog.
        '-p','test_input_topic:='+PREFIX+'/safe','-p','test_output_topic:='+PREFIX+'/api'])
    launch('disabled',[BRIDGE,*common,'-r','__node:=disabled_bridge',
        '-p','test_input_topic:='+PREFIX+'/raw','-p','test_output_topic:='+PREFIX+'/disabled_api'])
    launch('default_disabled',[BRIDGE,'--ros-args','-r','__node:=default_disabled_bridge'])
    # TEST FIXTURE, not the Go2 footprint: a rectangle extending to all four sides.
    config={'collision_monitor':{'ros__parameters':{
        'use_sim_time':False,'base_frame_id':base,'odom_frame_id':odom,
        'cmd_vel_in_topic':PREFIX+'/health','cmd_vel_out_topic':PREFIX+'/safe',
        'transform_tolerance':.10,'source_timeout':.35,'base_shift_correction':True,
        'stop_pub_timeout':2.0,'polygons':['StopZone'],
        'StopZone':{'type':'polygon','points':[.65,.45,.65,-.45,-.65,-.45,-.65,.45],
                    'action_type':'stop','max_points':0,'visualize':False,'enabled':True},
        'observation_sources':['scan'],'scan':{'type':'scan','topic':PREFIX+'/scan','enabled':True}}}}
    params=Path(tmp.name)/'collision.yaml';params.write_text(yaml.safe_dump(config))
    launch('collision',['/opt/ros/humble/lib/nav2_collision_monitor/collision_monitor',
        '--ros-args','--params-file',str(params)])
    start_guard()
    lifecycle('collision_monitor',Transition.TRANSITION_CONFIGURE)
    lifecycle('collision_monitor',Transition.TRANSITION_ACTIVATE)
    pump(2.0,twist(0.))
    check('no_requests_on_boot_or_idle',not events)
    check('default_disabled_has_no_publisher',
          not n.get_publishers_info_by_topic(PREFIX+'/disabled_api') and not disabled_events)
    check('no_real_actuator_publisher',not n.get_publishers_info_by_topic('/api/sport/request'))
    moving('healthy_chain_moves_fake_interface')
    for obstacle in ['front','rear','left','right']:
        stopped('one_point_'+obstacle+'_stops',obstacle,twist())
        moving('recovery_after_'+obstacle)
    moving('healthy_yaw_fake_interface',twist(0.,0.,.2))
    stopped('near_obstacle_stops_yaw','left',twist(0.,0.,.2))
    moving('recover_yaw')
    stopped('empty_scan_stops','empty',twist());moving('recover_empty')
    stopped('missing_scan_stops',None,twist());moving('recover_missing')
    stopped('old_header_stops','old',twist());moving('recover_old')
    stopped('bad_tf_stops','bad_tf',twist());moving('recover_tf')
    stopped('nav_input_timeout_stops',command=None);moving('recover_cmd')
    kill('guard')
    stopped('guard_process_death_stops',command=twist())
    start_guard();pump(2.,twist());moving('recover_guard_restart')
    kill('collision')
    stopped('collision_process_death_stops',command=twist())
    start=pump(1.,twist(),direct=False)
    check('raw_nav_cannot_bypass_dead_collision_monitor',
          not any(e[0]>start and e[1]==1008 for e in events))
    # With CM absent, exercise bridge validation directly on fake safe topic.
    pump(1.,twist(.8,.8,.8),direct=True)
    last=json.loads(next(e[2] for e in reversed(events) if e[1]==1008))
    check('bridge_vector_and_yaw_caps',math.hypot(last['x'],last['y'])<=.150001 and
          abs(last['y'])<=.100001 and abs(last['z'])<=.300001,output=last)
    stopped('bridge_nan_immediate_stop',command=twist(math.nan),direct=True)
    pump(.8,twist(),direct=True)
    bad=twist();bad.linear.z=.1
    stopped('bridge_unsupported_dof_stops',command=bad,direct=True)
    pump(.8,twist(),direct=True)
    stopped('bridge_monotonic_timeout',command=None)
    check('disabled_bridge_remains_inert',not disabled_events)
    check('only_move_and_stop_api_ids',all(e[1] in (1003,1008) for e in events))
    check('no_balance_stand_requests',not any(e[1]==1002 for e in events))
    print('COLLISION_CHAIN_RESULT='+json.dumps({'passed':True,'cases':results,'geometry':'synthetic_only',
        'domain':186,'prefix':PREFIX}),flush=True)
finally:
    for name in list(processes):kill(name)
    for name,log in logs.items():
        log.seek(0);print('PROCESS_LOG '+name+'\n'+log.read()[-6000:],flush=True);log.close()
    n.destroy_node();rclpy.shutdown()
    tmp.cleanup()
