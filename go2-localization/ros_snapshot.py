"""Runs in existing sensing container: subscriptions and TF lookups only."""
import json
import base64
import math
import os
import time

import rclpy
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
from tf2_ros import Buffer, TransformListener
from rosidl_runtime_py.convert import message_to_ordereddict


rclpy.init()
node = rclpy.create_node('go2_readonly_localization_capture')
buffer = Buffer(cache_time=Duration(seconds=20.0))
listener = TransformListener(buffer, node)
result = {'started_unix': time.time(), 'scans': [], 'scan_messages': 0,
          'odom': [], 'amcl_poses': [], 'velocity_messages': {}, 'battery': None, 'tf_errors': [], 'clouds': []}
last_scan = [0.0]
last_odom = [0.0]
subscriptions = []


def scan_callback(msg):
    result['scan_messages'] += 1
    now = time.monotonic()
    if now - last_scan[0] < 1.0:
        return
    try:
        transform = buffer.lookup_transform('base_link', msg.header.frame_id,
                                            Time.from_msg(msg.header.stamp))
    except Exception as exc:
        if len(result['tf_errors']) < 5:
            result['tf_errors'].append(str(exc))
        return
    mapped = {}
    for target in ('map', 'odom'):
        try:
            mapped[target] = message_to_ordereddict(buffer.lookup_transform(
                target, msg.header.frame_id, Time.from_msg(msg.header.stamp)))
        except Exception as exc:
            mapped[target] = {'error': str(exc)}
    result['scans'].append({
        'header': message_to_ordereddict(msg.header),
        'received_unix': time.time(),
        'angle_min': msg.angle_min, 'angle_max': msg.angle_max,
        'angle_increment': msg.angle_increment, 'time_increment': msg.time_increment,
        'range_min': msg.range_min, 'range_max': msg.range_max,
        'ranges': [float(r) if math.isfinite(r) else None for r in msg.ranges],
        'base_from_scan': message_to_ordereddict(transform),
        'frame_transforms': mapped,
    })
    last_scan[0] = now


def odom_callback(msg):
    if time.monotonic() - last_odom[0] > 1:
        result['odom'].append(message_to_ordereddict(msg))
        last_odom[0] = time.monotonic()


def velocity_callback(topic):
    def callback(msg):
        record = result['velocity_messages'].setdefault(topic, {'count': 0, 'nonzero': 0})
        record['count'] += 1
        if any(abs(v) > 1e-8 for v in (msg.linear.x, msg.linear.y, msg.linear.z,
                                       msg.angular.x, msg.angular.y, msg.angular.z)):
            record['nonzero'] += 1
    return callback


subscriptions.append(node.create_subscription(LaserScan, '/scan', scan_callback, qos_profile_sensor_data))
subscriptions.append(node.create_subscription(Odometry, '/odom', odom_callback, qos_profile_sensor_data))
subscriptions.append(node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose',
    lambda msg: result['amcl_poses'].append(message_to_ordereddict(msg)),
    QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
               durability=DurabilityPolicy.TRANSIENT_LOCAL)))
last_cloud = {}
def cloud_callback(topic):
    def callback(msg):
        if time.monotonic() - last_cloud.get(topic, 0) < 3.0:
            return
        transforms = {}
        for target in ('base_link', 'odom'):
            try:
                transforms[target] = message_to_ordereddict(buffer.lookup_transform(
                    target, msg.header.frame_id, Time.from_msg(msg.header.stamp)))
            except Exception as exc:
                transforms[target] = {'error': str(exc)}
        result['clouds'].append({'topic': topic, 'header': message_to_ordereddict(msg.header),
            'received_unix': time.time(),
            'height': msg.height, 'width': msg.width, 'point_step': msg.point_step,
            'row_step': msg.row_step, 'is_bigendian': msg.is_bigendian,
            'fields': [message_to_ordereddict(f) for f in msg.fields],
            'data_base64': base64.b64encode(bytes(msg.data)).decode('ascii'),
            'transforms': transforms})
        last_cloud[topic] = time.monotonic()
    return callback
for topic in (() if os.environ.get('COLLECT_CLOUDS')=='0' else ('/utlidar/cloud_deskewed', '/utlidar/cloud_base')):
    subscriptions.append(node.create_subscription(PointCloud2, topic, cloud_callback(topic), qos_profile_sensor_data))
for topic in ('/cmd_vel', '/cmd_vel_nav'):
    result['velocity_messages'][topic] = {'count': 0, 'nonzero': 0}
    subscriptions.append(node.create_subscription(Twist, topic, velocity_callback(topic), qos_profile_sensor_data))
try:
    from unitree_go.msg import LowState
    def low_callback(msg):
        result['battery'] = {'soc': int(msg.bms_state.soc), 'received_unix': time.time()}
    subscriptions.append(node.create_subscription(LowState, '/lowstate', low_callback, qos_profile_sensor_data))
except Exception as exc:
    result['battery_error'] = str(exc)

deadline = time.monotonic() + 16.0
while time.monotonic() < deadline:
    rclpy.spin_once(node, timeout_sec=0.1)
# Resolve saved timestamps after later TF messages have arrived. Do not block a
# subscription callback waiting for TF on the same single-threaded executor.
# Stop sampling during the drain, but retain callbacks for TF and safety data.
node.destroy_subscription(subscriptions[0])
drain_deadline = time.monotonic() + 0.5
while time.monotonic() < drain_deadline:
    rclpy.spin_once(node, timeout_sec=0.05)
for scan in result['scans']:
    scan['frame_transforms_at_receipt'] = scan['frame_transforms']
    scan['frame_transforms'] = {}
    stamp = scan['header']['stamp']
    scan_time = Time(seconds=stamp['sec'], nanoseconds=stamp['nanosec'])
    for target in ('map', 'odom'):
        try:
            scan['frame_transforms'][target] = message_to_ordereddict(
                buffer.lookup_transform(target, scan['header']['frame_id'], scan_time))
        except Exception as exc:
            scan['frame_transforms'][target] = {'error': str(exc)}
result['tf_lookup_policy'] = 'exact scan timestamp, retried after 0.5s TF drain; never latest fallback'
result['ended_unix'] = time.time()
result['nodes'] = node.get_node_names()
result['topics'] = node.get_topic_names_and_types()
result['velocity_endpoints'] = {}
for topic in ('/cmd_vel', '/cmd_vel_nav'):
    result['velocity_endpoints'][topic] = {
        'publishers': [x.node_name for x in node.get_publishers_info_by_topic(topic)],
        'subscribers': [x.node_name for x in node.get_subscriptions_info_by_topic(topic)],
    }
result['latest_tf'] = {}
for target, source in (('map', 'base_link'), ('odom', 'base_link')):
    try:
        result['latest_tf'][target + '<-' + source] = message_to_ordereddict(
            buffer.lookup_transform(target, source, Time()))
    except Exception as exc:
        result['latest_tf'][target + '<-' + source] = {'error': str(exc)}
print('SNAPSHOT_JSON=' + json.dumps(result, allow_nan=False), flush=True)
node.destroy_node()
rclpy.shutdown()
