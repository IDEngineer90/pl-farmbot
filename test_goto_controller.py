"""test_goto_controller.py - fake deps + fake clock, no hardware (unittest)."""

import math
import unittest
from goto_controller import GotoController, astar_route, RUNNING, ARRIVED, STOPPED, FAILED


class FakeClock:
    def __init__(self):
        self.t = 1000.0

    def mono(self):
        return self.t

    def unix(self):
        return 1_797_811_200.0 + (self.t - 1000.0)

    def advance(self, dt):
        self.t += dt


class FakeDeps:
    def __init__(self, n=20, res=0.25):
        self.clock = FakeClock()
        self.res = res
        self.cells = [[0] * n for _ in range(n)]
        self.pose = {"x_m": 0.5, "y_m": 0.5, "yaw_deg": 0.0}
        self.loc_verified = True
        self.loc_age = 1.0
        self.loc_enabled = True
        self.map_verified = True
        self.map_age = 2.0
        self.map_id = "m1"
        self.loc_map_id = "m1"
        self.obstacle = False
        self.blocked = False
        self.drives = []
        self.stops = 0
        self.dt = 0.1

    def mono(self):
        return self.clock.mono()

    def unix(self):
        return self.clock.unix()

    def localization(self):
        if not self.loc_enabled:
            return None
        return {
            "verified": self.loc_verified,
            "timestamp": self.unix() - self.loc_age,
            "map_id": self.loc_map_id,
            "position_error_m": 0.02,
            **self.pose,
        }

    def local_map(self):
        return {
            "verified": self.map_verified,
            "timestamp": self.unix() - self.map_age,
            "map_id": self.map_id,
            "resolution_m": self.res,
            "origin_m": [0, 0],
            "cells": self.cells,
        }

    def obstacle_tripped(self):
        return self.obstacle

    def motion_blocked(self):
        return self.blocked

    def drive(self, v, w):
        self.drives.append((v, w))
        self.pose["yaw_deg"] += math.degrees(w) * self.dt
        self.pose["x_m"] += v * math.cos(math.radians(self.pose["yaw_deg"])) * self.dt
        self.pose["y_m"] += v * math.sin(math.radians(self.pose["yaw_deg"])) * self.dt
        self.clock.advance(self.dt)

    def stop(self):
        self.stops += 1

    def plan_route(self, s, g, mp):
        return astar_route(mp, s, g, 0.2)


def fresh(goal=(3.5, 0.5, 0.0)):
    d = FakeDeps()
    c = GotoController(d)
    c.start(
        {"x_m": goal[0], "y_m": goal[1], "yaw_deg": goal[2]}, tolerance_m=0.1, max_speed_mps=0.3
    )
    return d, c


def run_to_terminal(c, d, max_ticks=3000):
    for _ in range(max_ticks):
        st = c.tick()
        if st != RUNNING:
            return st
        if not d.drives or d.drives[-1] == (0.0, 0.0):
            d.clock.advance(d.dt)
    return c.state


class TestGoto(unittest.TestCase):
    def test_arrival(self):
        d, c = fresh()
        self.assertEqual(run_to_terminal(c, d), ARRIVED)
        self.assertLessEqual(math.hypot(d.pose["x_m"] - 3.5, d.pose["y_m"] - 0.5), 0.1)

    def test_loc_loss_permanent(self):
        d, c = fresh()
        for _ in range(5):
            c.tick()
        d.loc_enabled = False
        self.assertEqual(c.tick(), STOPPED)
        self.assertEqual(c.reason, "localization_lost")
        d.loc_enabled = True
        self.assertEqual(c.tick(), STOPPED)  # never auto-resumes
        c.start({"x_m": 3.5, "y_m": 0.5, "yaw_deg": 0})
        self.assertEqual(c.state, RUNNING)

    def test_obstacle_permanent(self):
        d, c = fresh()
        for _ in range(5):
            c.tick()
        d.obstacle = True
        self.assertEqual(c.tick(), STOPPED)
        self.assertEqual(c.reason, "obstacle")
        d.obstacle = False
        self.assertEqual(c.tick(), STOPPED)

    def test_stale_map(self):
        d, c = fresh()
        for _ in range(3):
            c.tick()
        d.map_age = 99.0
        self.assertEqual(c.tick(), STOPPED)
        self.assertEqual(c.reason, "map_stale")

    def test_supersede(self):
        d, c = fresh()
        c.tick()
        s = d.stops
        c.start({"x_m": 0.5, "y_m": 3.5, "yaw_deg": 90})
        self.assertEqual(c.state, RUNNING)
        self.assertEqual(d.stops, s + 1)
        self.assertEqual(c.goal["y_m"], 3.5)

    def test_no_route_refused(self):
        d, c = fresh()
        d.cells[2][14] = 1
        r = c.start({"x_m": 3.5, "y_m": 0.5, "yaw_deg": 0})
        self.assertEqual(r["state"], FAILED)
        self.assertFalse(d.drives)

    def test_unverified_refused(self):
        d = FakeDeps()
        d.loc_verified = False
        c = GotoController(d)
        r = c.start({"x_m": 3.5, "y_m": 0.5, "yaw_deg": 0})
        self.assertEqual(r["state"], STOPPED)
        self.assertFalse(d.drives)

    def test_timeout(self):
        d, c = fresh()
        c._deadline = c._d.mono() - 1
        self.assertEqual(c.tick(), STOPPED)
        self.assertEqual(c.reason, "timeout")

    def test_interlock(self):
        d, c = fresh()
        d.blocked = True
        self.assertEqual(c.tick(), STOPPED)
        self.assertEqual(c.reason, "interlock")

    def test_replan_and_arrive(self):
        d, c = fresh()
        for _ in range(3):
            c.tick()
        d.cells[2][8] = 1
        self.assertEqual(run_to_terminal(c, d), ARRIVED)
        self.assertTrue(any(w[1] > 0.9 for w in c._route))

    def test_astar_unknown_inflation(self):
        mp = {"resolution_m": 0.25, "origin_m": [0, 0], "cells": [[0] * 10 for _ in range(10)]}
        mp["cells"][5][5] = -1
        self.assertIsNotNone(astar_route(mp, (0.5, 0.5), (2.3, 2.3), 0.0))
        mp["cells"][5][5] = 1
        self.assertIsNone(astar_route(mp, (0.5, 0.5), (1.3, 1.3), 0.3))

    def test_map_id_mismatch(self):
        d, c = fresh()
        d.loc_map_id = "other"
        self.assertEqual(c.tick(), STOPPED)
        self.assertEqual(c.reason, "map_stale")


if __name__ == "__main__":
    unittest.main()
