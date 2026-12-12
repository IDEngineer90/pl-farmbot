# test_obstacle_stop.py - unit tests for obstacle_stop.should_emergency_stop,
# the shared "something is too close" tripwire used by both
# autonomous_loop() (AUTO mode) and visualization_tick() (every mode,
# including manual/bridge-driven movement) in PL3.7.py.

import unittest

from obstacle_stop import should_emergency_stop


class ShouldEmergencyStopTests(unittest.TestCase):
    def test_both_clear_does_not_stop(self):
        self.assertFalse(should_emergency_stop(1.0, 1.0, stop_distance=0.25))

    def test_center_distance_inside_stop_distance_stops(self):
        self.assertTrue(should_emergency_stop(0.1, 1.0, stop_distance=0.25))

    def test_closest_roi_inside_stop_distance_stops(self):
        self.assertTrue(should_emergency_stop(1.0, 0.1, stop_distance=0.25))

    def test_exactly_at_stop_distance_does_not_stop(self):
        # min(...) < stop_distance, not <=  - exactly at the boundary is
        # still "clear" by this tripwire's own definition.
        self.assertFalse(should_emergency_stop(0.25, 1.0, stop_distance=0.25))

    def test_just_inside_stop_distance_stops(self):
        self.assertTrue(should_emergency_stop(0.2499, 1.0, stop_distance=0.25))

    def test_takes_the_closer_of_the_two_readings(self):
        self.assertTrue(should_emergency_stop(5.0, 0.05, stop_distance=0.25))
        self.assertFalse(should_emergency_stop(5.0, 5.0, stop_distance=0.25))


if __name__ == "__main__":
    unittest.main()
