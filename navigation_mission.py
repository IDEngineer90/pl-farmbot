"""Deterministic, bounded viewpoint selection and motion evidence. No actuator access."""

import math
import time
import re

from autonomy_envelope import require, inside_route
from exploration import distance, estimate, xyz, coverage
from mapping.frontiers import distances, rank
import robot_navigation as nav


def tracking(data, pose, now):
    require(
        pose.get("source") == data.get("source") == "rtabmap"
        and pose.get("mode") in ("localize", "new")
        and pose.get("tracking_ok") is True
        and all(
            re.fullmatch("[a-f0-9]{32}", pose.get(k) or "")
            for k in ("native_session", "camera_session")
        )
        and type(pose.get("sequence")) is int
        and pose["sequence"] > 0
        and nav.number(pose.get("fix_timestamp"))
        and pose["fix_timestamp"] <= pose["timestamp"]
        and 0 <= now - pose["fix_timestamp"] <= 2
        and len(pose.get("odom_xy_m", [])) == 2
        and all(map(nav.number, pose["odom_xy_m"]))
        and nav.number(pose.get("distance_travelled_m"))
        and pose["distance_travelled_m"] >= 0,
        "fresh native RTAB-Map tracking, fix and odometry required",
    )
    for key in ("camera_session", "native_session", "sequence", "timestamp", "fix_timestamp"):
        require(data.get(key) == pose[key], "mismatched native observation")


def start_pose(pose):
    return {k: pose[k] for k in ("x_m", "y_m", "yaw_deg")}


def policy(args, pose, env, energy_digest):
    return dict(
        mode=args.get("mode", "auto"),
        max_viewpoints=args.get("max_viewpoints", 3),
        range_m=args.get("range_m", 1.5),
        origin=start_pose(pose),
        camera_session=pose["camera_session"],
        mapping_mode=pose["mode"],
        energy_digest=energy_digest,
        max_distance_m=env["max_distance_m"],
        max_duration_s=env["max_duration_s"],
        reserve_percent=max(20, env["min_soc_percent"]),
        geofence_m=env["geofence_m"],
        finish="hold at last verified viewpoint",
    )


def patrol(mask, data, start, history, limit, yaw):
    """Prefer unvisited places with a short approach, little turning and good separation."""
    res = data["resolution_m"]
    spacing = max(0.5, 2 * res)
    ranked = []
    for cell, n in distances(mask.tolist(), start).items():
        if n * res > limit or n * res < spacing:
            continue
        x, y = nav.world(data, cell)
        novelty = min(math.hypot(x - u, y - v) for u, v in history)
        if novelty < spacing:
            continue
        dx, dy = x - history[-1][0], y - history[-1][1]
        heading = math.degrees(math.atan2(dy, dx))
        turn = abs(math.remainder(heading - yaw, 360))
        score = min(novelty, limit) / (1 + turn / 90 + 0.25 * n * res)
        ranked.append((score, cell, heading))
    return [dict(cell=c, yaw_deg=angle) for _, c, angle in sorted(ranked, reverse=True)[:20]]


def route(data, safe, a, b):
    cells = nav.astar(safe, nav.cell(data, a), nav.cell(data, b))
    # A centered return to the starting cell would introduce a needless
    # reversal on almost every odometry update. The first two free cells
    # are cardinal neighbours, so the direct segment stays in their union.
    points = [a] + [nav.world(data, c) for c in cells[1:-1]] + [b]
    return points, sum(math.dist(x, y) for x, y in zip(points, points[1:]))


def select(policy, data, pose, cfg, safe, history, travel, env):
    """Recompute from the current bounded map. Never turn a frontier into a drive cell."""
    current = xyz(pose)
    home = xyz(policy["origin"])
    start = nav.cell(data, current)
    distance(data, safe, current, home)
    limit = policy["range_m"]
    for kind in ("frontier", "patrol"):
        if policy["mode"] not in ("auto", kind):
            continue
        if kind == "frontier":
            packet = dict(
                safe=safe.tolist(),
                cells=data["cells"],
                resolution_m=data["resolution_m"],
                origin_m=data["origin_m"],
                start=start,
                home=nav.cell(data, home),
                radius=cfg["footprint_radius_m"]
                + cfg["max_pose_error_m"]
                + env["stopping_margin_m"],
                range_m=limit,
                history=history,
            )
            choices = rank(packet)
        else:
            choices = patrol(safe, data, start, history, limit, pose["yaw_deg"])
        for point in choices:
            xy = nav.world(data, point["cell"])
            if any(math.dist(xy, p) < max(0.5, 2 * data["resolution_m"]) for p in history):
                continue
            path, outbound = route(data, safe, current, xy)
            back = distance(data, safe, xy, home)
            if (
                not inside_route(safe, data, path, limit)
                or travel + outbound + back > policy["max_distance_m"]
            ):
                continue
            return dict(
                goal=dict(x_m=xy[0], y_m=xy[1], yaw_deg=point["yaw_deg"]),
                kind=kind,
                path_m=outbound,
                return_m=back,
                waypoints_m=path,
            )
    return None


def budget(ops, project, policy, travel, length):
    require(
        ops.digest(ops.read(project / "exploration_energy.json", {})) == policy["energy_digest"],
        "energy calibration changed",
    )
    require(
        travel + length <= policy["max_distance_m"] + 1e-8,
        "distance including return exceeds budget",
    )
    energy = estimate(ops, project, length, policy["reserve_percent"])
    require(energy.get("above_reserve") is True, "measured energy or battery reserve insufficient")
    return energy


class Mission:
    """One locally reviewed run. The source plan is immutable and consumed once."""

    def __init__(self, plan):
        self.policy = plan["mission"]
        self.target = plan["first_view"]
        self.history = [xyz(self.policy["origin"])]
        self.visits = []
        self.last = None
        self.sent = None
        self.issued_at = 0.0
        self.stopped = None
        self.leg_start = None
        self.leg_travel = 0.0
        self.reason = None

    def status(self):
        return dict(
            target=self.target,
            visits=self.visits,
            reason=self.reason,
            max_viewpoints=self.policy["max_viewpoints"],
            mode=self.policy["mode"],
            mapping_mode=self.policy["mapping_mode"],
            # A frontier can be an occlusion. It never grants a map edit.
            review_unmapped_area=(
                self.policy["mapping_mode"] == "localize"
                and any(v["kind"] == "frontier" for v in self.visits)
            ),
        )

    def observe(self, job, ops, project):
        p, d = job.pose, job.data
        tracking(d, p, time.time())
        require(
            p["camera_session"] == self.policy["camera_session"]
            and p["mode"] == self.policy["mapping_mode"],
            "camera or mapping mode changed",
        )
        if self.last is not None:
            prev = self.last
            require(
                p["sequence"] >= prev["sequence"]
                and (
                    (p["sequence"] == prev["sequence"] and p == prev)
                    or (
                        p["sequence"] > prev["sequence"]
                        and p["timestamp"] > prev["timestamp"]
                        and p["distance_travelled_m"] >= prev["distance_travelled_m"]
                    )
                ),
                "reordered or inconsistent tracking",
            )
        else:
            origin = self.policy["origin"]
            require(
                math.dist(xyz(p), xyz(origin)) <= 0.10
                and abs(math.remainder(p["yaw_deg"] - origin["yaw_deg"], 360)) <= 10,
                "robot moved since preview",
            )
            self.start_distance = p["distance_travelled_m"]
        if self.last and p["sequence"] > self.last["sequence"]:
            require(
                p["grid_timestamp"] >= self.last["grid_timestamp"]
                and p["fix_timestamp"] >= self.last["fix_timestamp"],
                "map or fix time went backwards",
            )
        self.last = p
        # Include travel in native frames received between controller ticks.
        job.travel = max(job.travel, p["distance_travelled_m"] - self.start_distance)
        if not self.leg_start:
            self.leg_start = p
        target = xyz(self.target["goal"])
        _, remaining = route(d, job.safe, xyz(p), target)
        require(
            remaining + job.travel - self.leg_travel <= self.policy["range_m"] + 1e-7,
            "viewpoint route exceeds leg limit",
        )
        back = distance(d, job.safe, target, xyz(self.policy["origin"]))
        budget(ops, project, self.policy, job.travel, remaining + back)

    def fresh_command(self, pose):
        # Never refresh a motor watchdog twice from one observation.
        if self.sent == pose["sequence"] or pose["timestamp"] <= self.issued_at:
            return False
        self.sent = pose["sequence"]
        return True

    def arrived(self, job, ops, project):
        """Verify the stopped pose, continuous visual odometry and a new grid."""
        p = job.pose
        if self.stopped is None:
            self.stopped = p
            return False
        first = self.stopped
        if (
            p["sequence"] == first["sequence"]
            or p["grid_timestamp"] <= job.arrival
            or p["timestamp"] - first["timestamp"] < 0.1
        ):
            require(time.time() - job.arrival <= 1.5, "no post-stop grid update")
            return False
        require(
            math.dist(first["odom_xy_m"], p["odom_xy_m"]) <= 0.02
            and abs(math.remainder(p["yaw_deg"] - first["yaw_deg"], 360)) <= 3,
            "robot did not settle",
        )
        measured = math.dist(self.leg_start["odom_xy_m"], p["odom_xy_m"])
        mapped = math.dist(xyz(self.leg_start), xyz(p))
        require(
            measured > 0.1 and abs(measured - mapped) <= 2 * job.cfg["max_pose_error_m"] + 0.02,
            "odometry does not confirm map displacement",
        )
        self.history.append(xyz(p))
        self.visits.append(
            dict(
                goal=self.target["goal"],
                kind=self.target["kind"],
                pose=start_pose(p),
                sequence=p["sequence"],
                timestamp=p["timestamp"],
                displacement_m=measured,
                travel_m=job.travel - self.leg_travel,
                coverage=coverage(nav.checked_map(job.data), job.data["resolution_m"]),
            )
        )
        self.leg_start = self.stopped = None
        self.leg_travel = job.travel
        self.target = None
        if len(self.visits) >= self.policy["max_viewpoints"]:
            self.reason = "viewpoint limit reached"
        else:
            self.target = select(
                self.policy, job.data, p, job.cfg, job.safe, self.history, job.travel, job.env
            )
            if self.target is None:
                self.reason = "no further reachable viewpoint within budget"
            else:
                budget(
                    ops,
                    project,
                    self.policy,
                    job.travel,
                    self.target["path_m"] + self.target["return_m"],
                )
        return True
