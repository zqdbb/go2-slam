import copy
import unittest
from safety_geometry import configurations


class GeometryTest(unittest.TestCase):
    def setUp(self):
        # Synthetic values exercise the generator; NEVER hardware measurements.
        self.fixture={'status':'measured_envelope_verified','raw_sensor_latency_verified':True,
            'measurement_note':'UNIT TEST SYNTHETIC ONLY','front_m':.4,'rear_m':.4,
            'left_m':.25,'right_m':.25,'gait_margin_m':.05,'stop_clearance_m':.30,
            'measured_braking_distance_m':.05}

    def test_missing_measurement_rejected(self):
        with self.assertRaises(ValueError):configurations({'status':'unverified'})

    def test_sensor_latency_required(self):
        self.fixture['raw_sensor_latency_verified']=False
        with self.assertRaises(ValueError):configurations(self.fixture)

    def test_inadequate_stop_margin_rejected(self):
        self.fixture['stop_clearance_m']=.15
        with self.assertRaises(ValueError):configurations(self.fixture)

    def test_invalid_geometry_rejected(self):
        for bad in [None,float('nan'),float('inf'),-1,0,'0.4',True]:
            f=copy.deepcopy(self.fixture);f['front_m']=bad
            with self.assertRaises(ValueError):configurations(f)

    def test_output_stays_disabled_and_correctly_routed(self):
        c=configurations(self.fixture)
        p=c['collision_monitor']['collision_monitor']['ros__parameters']
        self.assertEqual(p['cmd_vel_in_topic'],'/cmd_vel_health_checked')
        self.assertEqual(p['cmd_vel_out_topic'],'/cmd_vel_safe')
        self.assertEqual(p['FullBodyStop']['max_points'],0)
        self.assertGreater(p['FullBodyStop']['radius'],.8)
        self.assertFalse(c['scan_guard']['go2_scan_health_guard']['ros__parameters']['output_enabled'])
        self.assertFalse(c['bridge']['twist_bridge_node_cpp']['ros__parameters']['motion_enabled'])


if __name__=='__main__':unittest.main(verbosity=2)
