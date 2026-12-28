import unittest
from slip_stall import SlipStallDetector, OK, TRIP, UNKNOWN


class TestSlip(unittest.TestCase):
    def test_normal_ok(self):
        d = SlipStallDetector(window_s=1.0)
        for i in range(11):
            r = d.update(i * 0.1, 0.2, (0.02 * i, 0))
        self.assertEqual(r, OK)
        self.assertFalse(d.tripped)

    def test_stall_trips_sticky(self):
        d = SlipStallDetector(window_s=1.0)
        for i in range(11):
            r = d.update(i * 0.1, 0.2, (0, 0))
        self.assertEqual(r, TRIP)
        self.assertTrue(d.tripped)
        self.assertEqual(d.update(2.0, 0.2, (9, 0)), TRIP)  # sticky

    def test_turn_no_false_trip(self):
        d = SlipStallDetector(window_s=1.0)
        for i in range(11):
            r = d.update(i * 0.1, 0.0, (0, 0))
        self.assertEqual(r, OK)
        self.assertFalse(d.tripped)

    def test_no_pose_unknown(self):
        d = SlipStallDetector(window_s=1.0)
        self.assertEqual(d.update(0, 0.2, None), UNKNOWN)
        self.assertFalse(d.tripped)

    def test_partial_slip_threshold(self):
        d = SlipStallDetector(window_s=1.0)  # 0.05 observed vs 0.2 expected -> trip
        for i in range(11):
            r = d.update(i * 0.1, 0.2, (0.005 * i, 0))
        self.assertEqual(r, TRIP)
        d2 = SlipStallDetector(window_s=1.0)  # 0.15 vs 0.2 -> ok
        for i in range(11):
            r = d2.update(i * 0.1, 0.2, (0.015 * i, 0))
        self.assertEqual(r, OK)


if __name__ == "__main__":
    unittest.main()
