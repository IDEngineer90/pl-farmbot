"""goto_controller.py - pure closed-loop goto decision logic (phase 4).

No hardware/serial/camera imports (same pattern as drive_pulse.py /
timed_drive.py / obstacle_stop.py) so it is unit-testable standalone.
Production wiring injects real localization/map readers and the bridge
drive/stop calls; tests inject fakes and a fake clock.

Safety model, identical in spirit to TimedDrive:
  * one goto at a time; a new start() supersedes the old
  * any safety trip ends motion PERMANENTLY - tick() never drives again
    even if the condition clears; only a new start() resumes
  * missing/stale/unverified localization or map is a trip, not a guess
  * arrival is verified against tolerance before success is reported
  * no route / unreachable goal is FAILED, never a blind drive

deps interface (all injected, none imported here):
  mono() -> float monotonic seconds        unix() -> float unix seconds
  localization() -> dict|None              local_map() -> dict|None
  obstacle_tripped() -> bool               motion_blocked() -> bool
  drive(v_mps, w_radps) -> None            stop() -> None
  plan_route(start_xy, goal_xy, map_doc) -> list[(x,y)] | None
"""

import math
import heapq

IDLE, RUNNING, ARRIVED, STOPPED, FAILED = "idle", "running", "arrived", "stopped", "failed"
_TERMINAL = (ARRIVED, STOPPED, FAILED)


def _norm(a):
    return math.remainder(a, 2 * math.pi)


def astar_route(map_doc, start_xy, goal_xy, footprint_radius_m):
    """Conservative 8-connected A* on the verified occupancy grid. Unknown(-1)
    and occupied(1) cells are blocked; the circular footprint is inflated into
    the grid. Returns world-frame waypoints (goal last) or None. Pure."""
    try:
        res = float(map_doc["resolution_m"])
        ox, oy = map_doc["origin_m"]
        cells = map_doc["cells"]
        ny = len(cells)
        nx = len(cells[0]) if ny else 0
        if res <= 0 or nx == 0 or ny == 0:
            return None
    except (KeyError, TypeError, ValueError, IndexError):
        return None

    def to_cell(p):
        return int(math.floor((p[0] - ox) / res)), int(math.floor((p[1] - oy) / res))

    def to_world(c):
        return (ox + (c[0] + 0.5) * res, oy + (c[1] + 0.5) * res)

    infl = int(math.ceil(footprint_radius_m / res))

    def blocked(cx, cy):
        for dy in range(-infl, infl + 1):
            for dx in range(-infl, infl + 1):
                if dx * dx + dy * dy > infl * infl + 1e-9:
                    continue
                x, y = cx + dx, cy + dy
                if x < 0 or y < 0 or x >= nx or y >= ny:
                    return True
                if cells[y][x] != 0:
                    return True
        return False

    s, g = to_cell(start_xy), to_cell(goal_xy)
    if blocked(*s) or blocked(*g):
        return None
    openh = [(0.0, s)]
    came, gscore = {}, {s: 0.0}
    nbrs = [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)]
    while openh:
        _, cur = heapq.heappop(openh)
        if cur == g:
            path = [cur]
            while cur in came:
                cur = came[cur]
                path.append(cur)
            path.reverse()
            return [to_world(c) for c in path]
        for dx, dy in nbrs:
            nxt = (cur[0] + dx, cur[1] + dy)
            if blocked(*nxt) or (
                dx and dy and (blocked(cur[0] + dx, cur[1]) or blocked(cur[0], cur[1] + dy))
            ):
                continue
            step = math.hypot(dx, dy)
            ng = gscore[cur] + step
            if ng < gscore.get(nxt, 1e18):
                gscore[nxt] = ng
                came[nxt] = cur
                h = math.hypot(nxt[0] - g[0], nxt[1] - g[1])
                heapq.heappush(openh, (ng + h, nxt))
    return None


class GotoController:
    def __init__(
        self,
        deps,
        *,
        max_duration_s=60.0,
        loc_max_age_s=2.0,
        map_max_age_s=5.0,
        waypoint_tol_m=0.15,
        yaw_tol_deg=15.0,
        turn_threshold_rad=0.35,
        turn_rate_radps=0.6,
        approach_gain=0.8,
        footprint_radius_m=0.2
    ):
        self._d = deps
        self.max_duration_s = max_duration_s
        self.loc_max_age_s = loc_max_age_s
        self.map_max_age_s = map_max_age_s
        self.waypoint_tol_m = waypoint_tol_m
        self.yaw_tol_deg = yaw_tol_deg
        self.turn_threshold = turn_threshold_rad
        self.turn_rate = turn_rate_radps
        self.approach_gain = approach_gain
        self.footprint_radius_m = footprint_radius_m
        self.state = IDLE
        self.reason = None
        self.goal = None
        self._route = []
        self._wp = 0
        self._deadline = 0.0
        self._tolerance = 0.1
        self._max_speed = 0.2
        self.last_cmd = None

    # ---- contract checks (fail closed) ----
    def _loc_ok(self, loc, now_u):
        return (
            isinstance(loc, dict)
            and loc.get("verified") is True
            and isinstance(loc.get("timestamp"), (int, float))
            and 0 <= now_u - loc["timestamp"] <= self.loc_max_age_s
            and all(
                type(loc.get(k)) in (int, float) and math.isfinite(loc[k])
                for k in ("x_m", "y_m", "yaw_deg")
            )
        )

    def _map_ok(self, mp, now_u, loc):
        return (
            isinstance(mp, dict)
            and mp.get("verified") is True
            and isinstance(mp.get("timestamp"), (int, float))
            and 0 <= now_u - mp["timestamp"] <= self.map_max_age_s
            and bool(mp.get("map_id"))
            and mp.get("map_id") == loc.get("map_id")
        )

    def _trip(self, reason):
        self._d.stop()
        self.state = STOPPED
        self.reason = reason
        self.last_cmd = None
        return self.state

    # ---- public API ----
    def start(self, goal, tolerance_m=0.1, max_speed_mps=0.2, max_duration_s=None):
        if self.state == RUNNING:  # supersede: stop the old one for real
            self._d.stop()
        self.state, self.goal, self.last_cmd = IDLE, None, None
        self._wp, self._route = 0, []
        duration = self.max_duration_s if max_duration_s is None else max_duration_s
        if (
            not isinstance(goal, dict)
            or not all(
                type(x) in (int, float) and math.isfinite(x)
                for x in (
                    goal.get("x_m"),
                    goal.get("y_m"),
                    goal.get("yaw_deg", 0),
                    tolerance_m,
                    max_speed_mps,
                    duration,
                )
            )
            or not 0.02 <= tolerance_m <= 0.5
            or not 0.01 <= max_speed_mps <= 0.5
            or not 0 < duration <= self.max_duration_s
        ):
            self.state, self.reason = FAILED, "invalid_goal"
            return self.status()
        self.reason = None
        now_u = self._d.unix()
        loc, mp = self._d.localization(), self._d.local_map()
        if not self._loc_ok(loc, now_u):
            self.state, self.reason = STOPPED, "localization_lost"
            return self.status()
        if not self._map_ok(mp, now_u, loc):
            self.state, self.reason = STOPPED, "map_stale"
            return self.status()
        route = self._d.plan_route((loc["x_m"], loc["y_m"]), (goal["x_m"], goal["y_m"]), mp)
        if not route:
            self.state, self.reason = FAILED, "no_route"
            return self.status()
        self._map_id = mp["map_id"]
        self.goal = dict(goal)
        self._route = self._with_exact_goal(route, goal)
        self._wp = 0
        self._tolerance = tolerance_m
        self._max_speed = max_speed_mps
        self._deadline = self._d.mono() + (max_duration_s or self.max_duration_s)
        self.state = RUNNING
        return self.status()

    def cancel(self):
        if self.state == RUNNING:
            self._trip("cancelled")
        return self.status()

    def tick(self):
        try:
            return self._tick()
        except Exception:
            self._trip("controller_error")
            raise

    def _tick(self):
        if self.state != RUNNING:
            return self.state
        now_m, now_u = self._d.mono(), self._d.unix()
        if now_m >= self._deadline:
            return self._trip("timeout")
        if self._d.motion_blocked():
            return self._trip("interlock")
        if self._d.obstacle_tripped():
            return self._trip("obstacle")
        loc = self._d.localization()
        if not self._loc_ok(loc, now_u):
            return self._trip("localization_lost")
        mp = self._d.local_map()
        if not self._map_ok(mp, now_u, loc) or mp["map_id"] != self._map_id:
            return self._trip("map_stale")

        gx, gy = self.goal["x_m"], self.goal["y_m"]
        dist_goal = math.hypot(gx - loc["x_m"], gy - loc["y_m"])
        if dist_goal <= self._tolerance:
            yaw_err = _norm(
                math.radians(self.goal.get("yaw_deg", loc["yaw_deg"]))
                - math.radians(loc["yaw_deg"])
            )
            if abs(yaw_err) > math.radians(self.yaw_tol_deg):
                self._drive(0.0, math.copysign(self.turn_rate, yaw_err))
                return RUNNING
            self._d.stop()
            self.state, self.reason = ARRIVED, "within_tolerance"
            self.last_cmd = None
            return ARRIVED

        # follow route; replan AHEAD if any remaining waypoint is no longer free
        self._advance(loc)
        valid = getattr(self._d, "route_valid", None)
        blocked = (
            (not valid(loc, self._route[self._wp :], mp)) if valid else self._route_blocked(mp)
        )
        if blocked:
            route = self._d.plan_route((loc["x_m"], loc["y_m"]), (gx, gy), mp)
            if not route:
                self._d.stop()
                self.state, self.reason = FAILED, "no_route"
                return FAILED
            self._route, self._wp = self._with_exact_goal(route, self.goal), 0
            self._advance(loc)
            if valid and not valid(loc, self._route[self._wp :], mp):
                return self._trip("route_invalid")
        wp = self._route[self._wp]
        self._drive(*self._control(loc, wp))
        return RUNNING

    def status(self):
        return {
            "state": self.state,
            "reason": self.reason,
            "goal": self.goal,
            "waypoint_index": self._wp,
            "route_len": len(self._route),
            "last_cmd": self.last_cmd,
        }

    # ---- internals ----
    def _drive(self, v, w):
        self.last_cmd = (v, w)
        self._d.drive(v, w)

    def _advance(self, loc):
        while self._wp < len(self._route) - 1:
            wx, wy = self._route[self._wp]
            if math.hypot(wx - loc["x_m"], wy - loc["y_m"]) <= self.waypoint_tol_m:
                self._wp += 1
            else:
                break

    def _with_exact_goal(self, route, goal):
        r = list(route)
        gx, gy = goal["x_m"], goal["y_m"]
        if not r or math.hypot(r[-1][0] - gx, r[-1][1] - gy) > 1e-9:
            r.append((gx, gy))
        return r

    def _route_blocked(self, mp):
        return any(self._wp_blocked(w, mp) for w in self._route[self._wp :])

    def _wp_blocked(self, wp, mp):
        try:
            res = float(mp["resolution_m"])
            ox, oy = mp["origin_m"]
            cells = mp["cells"]
            ny, nx = len(cells), len(cells[0])
            cx = int(math.floor((wp[0] - ox) / res))
            cy = int(math.floor((wp[1] - oy) / res))
            infl = int(math.ceil(self.footprint_radius_m / res))
            for dy in range(-infl, infl + 1):
                for dx in range(-infl, infl + 1):
                    if dx * dx + dy * dy > infl * infl + 1e-9:
                        continue
                    x, y = cx + dx, cy + dy
                    if x < 0 or y < 0 or x >= nx or y >= ny or cells[y][x] != 0:
                        return True
            return False
        except (KeyError, TypeError, ValueError, IndexError):
            return True

    def _control(self, loc, wp):
        dx, dy = wp[0] - loc["x_m"], wp[1] - loc["y_m"]
        dist = math.hypot(dx, dy)
        err = _norm(math.atan2(dy, dx) - math.radians(loc["yaw_deg"]))
        if abs(err) > self.turn_threshold:
            return 0.0, math.copysign(self.turn_rate, err)
        v = min(self._max_speed, self.approach_gain * dist)
        w = max(-self.turn_rate, min(self.turn_rate, 1.5 * err))
        return v, w
