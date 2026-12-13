# test_obstacle_stop.py - unit tests for obstacle_stop.should_emergency_stop,
# the shared "something is too close" tripwire used by both
# autonomous_loop() (AUTO mode) and visualization_tick() (every mode,
# including manual/bridge-driven movement) in PL3.7.py.

import unittest

from obstacle_stop import ObstacleDebouncer, is_frame_stale, should_emergency_stop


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


class ObstacleDebouncerTests(unittest.TestCase):
    def test_single_hit_does_not_stop(self):
        d = ObstacleDebouncer(required_consecutive_hits=3)
        self.assertFalse(d.update(True))
        self.assertFalse(d.update(True))

    def test_required_consecutive_hits_triggers_stop(self):
        d = ObstacleDebouncer(required_consecutive_hits=3)
        d.update(True)
        d.update(True)
        self.assertTrue(d.update(True))

    def test_a_clear_reading_resets_the_streak(self):
        d = ObstacleDebouncer(required_consecutive_hits=3)
        d.update(True)
        d.update(True)
        d.update(False)  # a single noisy-frame glitch clearing must not carry over
        self.assertFalse(d.update(True))
        self.assertFalse(d.update(True))
        self.assertTrue(d.update(True))

    def test_stays_true_while_still_too_close(self):
        d = ObstacleDebouncer(required_consecutive_hits=2)
        d.update(True)
        self.assertTrue(d.update(True))
        self.assertTrue(d.update(True))

    def test_required_hits_of_one_stops_immediately(self):
        d = ObstacleDebouncer(required_consecutive_hits=1)
        self.assertTrue(d.update(True))


class IsFrameStaleTests(unittest.TestCase):
    def test_missing_frame_timestamp_is_stale(self):
        self.assertTrue(is_frame_stale(None, now=100.0, max_age_s=1.0))

    def test_fresh_frame_is_not_stale(self):
        self.assertFalse(is_frame_stale(99.5, now=100.0, max_age_s=1.0))

    def test_frame_older_than_max_age_is_stale(self):
        self.assertTrue(is_frame_stale(98.0, now=100.0, max_age_s=1.0))

    def test_exactly_at_max_age_is_not_stale(self):
        self.assertFalse(is_frame_stale(99.0, now=100.0, max_age_s=1.0))


if __name__ == "__main__":
    unittest.main()
