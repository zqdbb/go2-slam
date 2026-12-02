#!/usr/bin/env python3
"""Scan-health speed gate. Default monitor mode publishes NO Twist messages.

Not a substitute for obstacle collision checking or a safety-rated controller.
Do not enable output or connect a hardware bridge before commissioning.
"""
from collections import deque
import json
import math
import time
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.duration import Duration
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from scan_guard_core import Policy, evaluate, scan_points


class ScanHealthGuard(Node):
    def __init__(self, **node_options):
        super().__init__('go2_scan_health_guard', **node_options)
        def parameter(name, value):
            return self.declare_parameter(name, value,
                ParameterDescriptor(read_only=True)).value
        self.output_enabled = parameter('output_enabled', False)
        self.require_localization = parameter('require_localization', True)
        self.base_frame = parameter('base_frame', 'base_link')
        self.odom_frame = parameter('odom_frame', 'odom')
        self.map_frame = parameter('map_frame', 'map')
        input_topic = parameter('input_topic', '/cmd_vel')
        output_topic = parameter('output_topic', '/cmd_vel_health_checked')
        scan_topic = parameter('scan_topic', '/scan')
        if self.resolve_topic_name(input_topic) == self.resolve_topic_name(output_topic):
            raise ValueError('Guard input and output must be different topics')
        self.policy = Policy(**{name: parameter(name, getattr(Policy(), name))
                               for name in Policy.__dataclass_fields__})
        self.buffer = Buffer(cache_time=Duration(seconds=5))
        self.listener = TransformListener(self.buffer, self)
        self.pending = deque(maxlen=20)
        self.scan = None
        self.command = None
        self.command_time = None
        self.last_stamp = None
        self.scan_error = None
        self.output = self.create_publisher(Twist, output_topic, 1) if self.output_enabled else None
        self.status = self.create_publisher(String, '~/status', 10)
        self.create_subscription(LaserScan, scan_topic, self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Twist, input_topic, self.on_command, 1)
        self.create_timer(0.05, self.tick)
        self.get_logger().info('MONITOR ONLY: no Twist publisher' if not self.output_enabled else
                               'Twist output enabled: external commissioning is required')

    def on_command(self, msg):
        values = (msg.linear.x, msg.linear.y, msg.angular.z)
        unsupported = (msg.linear.z, msg.angular.x, msg.angular.y)
        self.command = values if all(math.isfinite(v) and abs(v)<1e-8 for v in unsupported) else None
        self.command_time = time.monotonic()

    def on_scan(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        age = self.get_clock().now().nanoseconds*1e-9 - stamp
        points = scan_points(msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max)
        # Reject a bad newest frame immediately; do not fall back to an older healthy frame.
        if (msg.header.frame_id != self.base_frame or len(points)<self.policy.min_points or
            not -self.policy.future_tolerance <= age <= self.policy.header_timeout or
            (self.last_stamp is not None and stamp <= self.last_stamp)):
            self.scan = None
            self.pending.clear()
            self.scan_error = 'invalid_empty_stale_or_out_of_order_scan'
            return
        self.last_stamp = stamp
        self.scan_error = None
        self.pending.append((msg.header, points, time.monotonic(), stamp))

    def tick(self):
        now = time.monotonic()
        kept = deque(maxlen=20)
        for record in self.pending:
            header, points, received, stamp = record
            if now-received > self.policy.scan_timeout:
                continue
            when = Time.from_msg(header.stamp)
            if self.buffer.can_transform(self.odom_frame, self.base_frame, when):
                if self.scan is None or stamp > self.scan[3]:
                    self.scan = record
            else:
                kept.append(record)
        self.pending = kept
        points, received, age, tf_ok = [], None, None, False
        localization_ok = not self.require_localization
        if self.scan is not None and self.scan_error is None:
            header, points, received, stamp = self.scan
            age = self.get_clock().now().nanoseconds*1e-9-stamp
            when = Time.from_msg(header.stamp)
            tf_ok = self.buffer.can_transform(self.odom_frame, self.base_frame, when)
            if self.require_localization:
                localization_ok = self.buffer.can_transform(self.map_frame, self.base_frame, when)
        result = evaluate(self.policy, now, self.command, self.command_time,
                          points, received, age, tf_ok, localization_ok, self.output_enabled)
        if self.output is not None:
            msg = Twist()
            msg.linear.x, msg.linear.y, msg.angular.z = result['output']
            self.output.publish(msg)
        result['output_enabled'] = self.output_enabled
        result['scan_error'] = self.scan_error
        result['localization_check'] = 'TF availability only, not localization accuracy'
        status = String()
        status.data = json.dumps(result)
        self.status.publish(status)


def main():
    rclpy.init()
    node = ScanHealthGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
