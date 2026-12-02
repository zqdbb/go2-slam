"""ROS-independent, fail-closed scan-health gate; not a collision detector.

Thresholds are conservative commissioning defaults, not hardware acceptance.
Empty or sparse observations never establish that a direction is free.
"""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Policy:
    min_points: int = 12
    min_direction_bins: int = 3
    scan_timeout: float = 0.35
    header_timeout: float = 0.5
    future_tolerance: float = 0.05
    command_timeout: float = 0.25
    max_linear: float = 0.15
    max_angular: float = 0.30

    def __post_init__(self):
        if self.min_points < 1 or not 1 <= self.min_direction_bins <= 6:
            raise ValueError('Invalid scan coverage policy')
        values = (self.scan_timeout, self.header_timeout, self.future_tolerance,
                  self.command_timeout, self.max_linear, self.max_angular)
        if any(not math.isfinite(v) or v <= 0 for v in values):
            raise ValueError('Invalid timeout or speed policy')


def scan_points(ranges, angle_min, angle_increment, range_min, range_max):
    if not all(math.isfinite(v) for v in (angle_min, angle_increment, range_min, range_max)):
        return []
    if angle_increment <= 0 or range_max <= max(0.0, range_min):
        return []
    points = []
    for i, value in enumerate(ranges):
        if value is None or not math.isfinite(value) or not max(0.0, range_min) < value < range_max:
            continue
        angle = angle_min + i * angle_increment
        points.append((value * math.cos(angle), value * math.sin(angle)))
    return points


def evaluate(policy, now, command, command_time, points, scan_time,
             scan_stamp_age, tf_ok, localization_ok=True, permitted=False):
    reasons = []
    if not permitted:
        reasons.append('output_disabled')
    if not math.isfinite(now):
        reasons.append('invalid_clock')
    valid_command = command is not None and len(command) == 3 and all(math.isfinite(v) for v in command)
    if not valid_command:
        reasons.append('invalid_or_missing_command')
    if command_time is None or not math.isfinite(command_time) or not 0 <= now-command_time <= policy.command_timeout:
        reasons.append('command_timeout')
    if scan_time is None or not math.isfinite(scan_time) or not 0 <= now-scan_time <= policy.scan_timeout:
        reasons.append('scan_timeout')
    if scan_stamp_age is None or not math.isfinite(scan_stamp_age) or not -policy.future_tolerance <= scan_stamp_age <= policy.header_timeout:
        reasons.append('scan_stamp_invalid')
    if not tf_ok:
        reasons.append('scan_tf_unavailable')
    if not localization_ok:
        reasons.append('localization_not_ready')
    points = [(x, y) for x, y in points if math.isfinite(x) and math.isfinite(y)]
    if len(points) < policy.min_points:
        reasons.append('insufficient_scan_points')
    direction_bins = 0
    if valid_command:
        vx, vy, wz = command
        if math.hypot(vx, vy) > 1e-8:
            direction = math.atan2(vy, vx)
            bins = set()
            for x, y in points:
                angle = math.atan2(math.sin(math.atan2(y,x)-direction), math.cos(math.atan2(y,x)-direction))
                if -math.pi/3 <= angle <= math.pi/3:
                    bins.add(min(5, int((angle+math.pi/3)/(math.pi/9))))
            direction_bins = len(bins)
            if direction_bins < policy.min_direction_bins:
                reasons.append('insufficient_direction_coverage')
        if abs(wz) > 1e-8:
            # Rotation sweeps the whole body, so front-only observations do not suffice.
            sectors = {min(7, int((math.atan2(y,x)+math.pi)/(math.pi/4))) for x,y in points}
            if len(sectors) < 8:
                reasons.append('insufficient_rotation_coverage')
    if reasons:
        output = (0.0, 0.0, 0.0)
    else:
        vx, vy, wz = command
        norm = math.hypot(vx, vy)
        scale = min(1.0, policy.max_linear/norm) if norm else 1.0
        output = (vx*scale, vy*scale, max(-policy.max_angular, min(policy.max_angular, wz)))
    return {'output': output, 'reasons': reasons, 'valid_points': len(points),
            'direction_bins': direction_bins, 'blocked': bool(reasons)}
