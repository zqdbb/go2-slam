"""Read-only replay of Humble AMCL likelihood_field beam subsampling.

This evaluates available evidence, not localization accuracy or live AMCL state.
"""
import argparse
import json
import math
from pathlib import Path
import statistics

SOURCE = ('https://raw.githubusercontent.com/ros-navigation/navigation2/'
          'humble/nav2_amcl/src/sensors/laser/likelihood_field_model.cpp')


def used_indices(scan, max_beams, laser_min=0.0, laser_max=10.0):
    if max_beams < 2:
        raise ValueError('AMCL max_beams must be at least 2')
    ranges = scan['ranges']
    step = max(1, (len(ranges) - 1) // (max_beams - 1))
    lower = max(scan['range_min'], laser_min)
    upper = min(scan['range_max'], laser_max)
    return [i for i in range(0, len(ranges), step)
            if ranges[i] is not None and math.isfinite(ranges[i])
            and lower < ranges[i] < upper]


def summary(values):
    if not values:
        return {'frames': 0}
    return {'frames': len(values), 'min': min(values), 'max': max(values),
            'mean': statistics.mean(values), 'zero_frames': values.count(0),
            'per_frame': values}


def analyze(data):
    scans = data['scans']
    result = {'source': SOURCE, 'model': 'likelihood_field',
              'status': 'offline_replay_not_live_sensor_acceptance',
              'beam_usage': {}, 'tf_available_at_receipt': {},
              'tf_available_after_drain': {}}
    for beams in (60, 720):
        result['beam_usage'][str(beams)] = summary(
            [len(used_indices(s, beams)) for s in scans])
    for target in ('odom', 'map'):
        result['tf_available_at_receipt'][target] = sum(
            'transform' in s.get('frame_transforms_at_receipt',
                                s.get('frame_transforms', {})).get(target, {})
            for s in scans)
        result['tf_available_after_drain'][target] = sum(
            'transform' in s.get('frame_transforms', {}).get(target, {}) for s in scans)
    result['velocity_messages'] = data.get('velocity_messages', {})
    result['amcl_pose_count'] = len(data.get('amcl_poses', []))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('snapshot', type=Path)
    args = parser.parse_args()
    print(json.dumps(analyze(json.loads(args.snapshot.read_text(encoding='utf-8'))), indent=2))


if __name__ == '__main__':
    main()
