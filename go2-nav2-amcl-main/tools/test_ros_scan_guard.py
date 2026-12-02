"""ROS integration tests. MUST run in an isolated ROS domain, never domain 0.

All synthetic scans/commands use unique test topics and frames. No hardware API.
"""
import json
import math
import os
import time
import uuid
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist, TransformStamped
from sensor_msgs.msg import LaserScan
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from scan_health_guard import ScanHealthGuard

if os.environ.get('ROS_DOMAIN_ID') != '186' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
    raise RuntimeError('Tests require ROS_DOMAIN_ID=186 and ROS_LOCALHOST_ONLY=1')

rclpy.init()
prefix = '/go2_guard_test_' + uuid.uuid4().hex[:12]
frame = prefix[1:]+'_base'
odom = prefix[1:]+'_odom'
params = {'output_enabled': True, 'require_localization': False, 'input_topic': prefix+'/raw',
          'output_topic': prefix+'/out', 'scan_topic': prefix+'/scan',
          'base_frame': frame, 'odom_frame': odom}
guard = ScanHealthGuard(parameter_overrides=[Parameter(k,value=v) for k,v in params.items()])
monitor_params = dict(params, output_enabled=False, output_topic=prefix+'/monitor_out')
monitor = ScanHealthGuard(namespace=prefix+'/monitor',
    parameter_overrides=[Parameter(k,value=v) for k,v in monitor_params.items()])
tester = Node('guard_integration_tester')
executor = SingleThreadedExecutor()
for n in (guard, monitor, tester): executor.add_node(n)
scan_pub = tester.create_publisher(LaserScan, prefix+'/scan', qos_profile_sensor_data)
cmd_pub = tester.create_publisher(Twist, prefix+'/raw', 1)
outputs = []
tester.create_subscription(Twist, prefix+'/out',
    lambda m: outputs.append((time.monotonic(), (m.linear.x,m.linear.y,m.angular.z))), 10)
broadcaster = StaticTransformBroadcaster(tester)
t = TransformStamped()
t.header.stamp = tester.get_clock().now().to_msg()
t.header.frame_id, t.child_frame_id = odom, frame
t.transform.rotation.w = 1.0
broadcaster.sendTransform(t)
results = []

def phase(name, mode='healthy', duration=1.5, should_move=False):
    start = time.monotonic()
    next_send = start
    while time.monotonic()-start < duration:
        now = time.monotonic()
        if now >= next_send:
            next_send = now+0.05
            if mode != 'no_scan':
                s = LaserScan()
                ns = tester.get_clock().now().nanoseconds
                if mode == 'stale_stamp': ns -= 2000000000
                s.header.stamp.sec, s.header.stamp.nanosec = divmod(ns,1000000000)
                s.header.frame_id = 'wrong_frame' if mode == 'wrong_frame' else frame
                s.angle_min = -math.pi
                s.angle_increment = 2*math.pi/720
                s.angle_max = s.angle_min+719*s.angle_increment
                s.range_min, s.range_max = 0.0, 10.0
                s.ranges = [float('inf') if mode == 'empty_scan' else 2.0]*720
                scan_pub.publish(s)
            if mode != 'no_command':
                cmd = Twist()
                cmd.linear.x = float('nan') if mode == 'nan_command' else 0.3
                cmd_pub.publish(cmd)
        executor.spin_once(timeout_sec=0.005)
    tail = [v for ts,v in outputs if ts>start+duration-0.5]
    assert len(tail) >= 3, (name, 'missing output')
    if should_move:
        assert all(abs(v[0]-.15)<1e-6 and v[1:]==(0.0,0.0) for v in tail), (name,tail)
    else:
        assert all(v==(0.0,0.0,0.0) for v in tail), (name,tail)
    results.append({'name':name,'passed':True,'checked_outputs':len(tail)})

try:
    phase('healthy_scan_caps_velocity_on_isolated_topic', duration=3.0, should_move=True)
    phase('empty_scan_blocks_immediately', 'empty_scan')
    phase('healthy_scan_recovers', should_move=True)
    phase('scan_timeout_blocks', 'no_scan')
    phase('header_age_blocks', 'stale_stamp')
    phase('wrong_frame_blocks', 'wrong_frame')
    phase('command_timeout_blocks', 'no_command')
    phase('nonfinite_command_blocks', 'nan_command')
    assert monitor.output is None
    assert not tester.get_publishers_info_by_topic(prefix+'/monitor_out')
    results.append({'name':'monitor_mode_has_no_twist_publisher','passed':True})
    print('ROS_GUARD_TEST_JSON='+json.dumps(results), flush=True)
finally:
    executor.shutdown()
    for n in (guard,monitor,tester): n.destroy_node()
    rclpy.shutdown()
