import unittest
from analyze_scan_usage import used_indices, analyze


class ScanUsageTest(unittest.TestCase):
    def scan(self):
        return {'ranges': [None] * 722, 'range_min': 0.0, 'range_max': 10.0}

    def test_sparse_hit_can_be_skipped(self):
        s = self.scan()
        s['ranges'][1] = 3.0
        s['ranges'][12] = 4.0
        self.assertEqual(used_indices(s, 60), [12])
        self.assertEqual(used_indices(s, 720), [1, 12])

    def test_invalid_and_max_range_rejected(self):
        s = self.scan()
        s['ranges'][:7] = [None, float('nan'), float('inf'), 0, -1, 10, 9.9]
        self.assertEqual(used_indices(s, 720), [6])
        with self.assertRaises(ValueError):
            used_indices(s, 1)

    def test_receipt_failure_distinguished_from_delayed_success(self):
        s = self.scan()
        s['frame_transforms_at_receipt'] = {'odom': {'error': 'future'}}
        s['frame_transforms'] = {'odom': {'transform': {}}}
        result = analyze({'scans': [s]})
        self.assertEqual(result['tf_available_at_receipt']['odom'], 0)
        self.assertEqual(result['tf_available_after_drain']['odom'], 1)


if __name__ == '__main__':
    unittest.main()
