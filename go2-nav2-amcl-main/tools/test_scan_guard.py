import math
import unittest
from scan_guard_core import Policy, evaluate, scan_points


class GuardTest(unittest.TestCase):
    def setUp(self):
        self.p = Policy()
        self.kw = dict(policy=self.p, now=10.0, command=(0.1,0,0), command_time=9.99,
            points=[(2*math.cos(i*math.pi/18), 2*math.sin(i*math.pi/18)) for i in range(36)],
            scan_time=9.99, scan_stamp_age=0.01, tf_ok=True,
            localization_ok=True, permitted=True)

    def check_block(self, reason, **updates):
        self.kw.update(updates)
        r = evaluate(**self.kw)
        self.assertEqual(r['output'], (0,0,0))
        self.assertIn(reason, r['reasons'])

    def test_healthy_command(self):
        self.assertEqual(evaluate(**self.kw)['output'], (.1,0,0))

    def test_disabled_is_silent_decision(self):
        self.check_block('output_disabled', permitted=False)

    def test_empty_scans(self):
        self.check_block('insufficient_scan_points', points=[])

    def test_sparse_scans(self):
        self.check_block('insufficient_scan_points', points=self.kw['points'][:3])

    def test_direction_coverage(self):
        self.check_block('insufficient_direction_coverage', points=[(-2,0)]*20)

    def test_reverse_coverage(self):
        self.check_block('insufficient_direction_coverage', command=(-.1,0,0), points=[(2,0)]*20)

    def test_rotation_requires_all_sectors(self):
        self.check_block('insufficient_rotation_coverage', command=(0,0,.1), points=self.kw['points'][:12])

    def test_stale_receipt(self):
        self.check_block('scan_timeout', scan_time=9)

    def test_stale_header(self):
        self.check_block('scan_stamp_invalid', scan_stamp_age=1)

    def test_future_header(self):
        self.check_block('scan_stamp_invalid', scan_stamp_age=-1)

    def test_command_timeout(self):
        self.check_block('command_timeout', command_time=9)

    def test_nonfinite_command(self):
        self.check_block('invalid_or_missing_command', command=(float('nan'),0,0))

    def test_tf_failure(self):
        self.check_block('scan_tf_unavailable', tf_ok=False)

    def test_localization_missing(self):
        self.check_block('localization_not_ready', localization_ok=False)

    def test_vector_speed_and_rotation_clamp(self):
        self.kw['command'] = (1,1,1)
        out = evaluate(**self.kw)['output']
        self.assertAlmostEqual(math.hypot(*out[:2]), self.p.max_linear)
        self.assertEqual(out[2], self.p.max_angular)

    def test_scan_invalid_ranges_not_free_space(self):
        self.assertEqual(scan_points([None,float('inf'),float('nan'),0,10],-1,.1,0,10), [])

    def test_invalid_policy(self):
        with self.assertRaises(ValueError): Policy(scan_timeout=-1)
        with self.assertRaises(ValueError): Policy(min_points=0)


if __name__ == '__main__':
    unittest.main()
