"""Pure mission navigation policy. No motors, models, network or filesystem."""
import math
import hybrid_navigation as gps


class MissionChanged(RuntimeError):
    pass


def bound(progress, owner, mission_id):
    if (progress.get("navigation_owner") != owner
            or progress.get("mission_id") != mission_id
            or progress.get("mission_status") not in ("running", "completed")):
        raise MissionChanged("mission paused, cancelled, replaced or ownership changed")
    return progress


def map_goal(value):
    if (not isinstance(value, dict) or set(value) != {"map_id", "x_m", "y_m", "yaw_deg"}
            or not isinstance(value["map_id"], str) or not value["map_id"].strip()
            or not all(gps.number(value[k]) for k in ("x_m", "y_m", "yaw_deg"))
            or abs(value["yaw_deg"]) > 360):
        raise ValueError("map_goal must identify a surveyed map and finite x_m/y_m/yaw_deg")
    return dict(value)


def select(task, state, *, map_only=False):
    """Select a goal in its own frame; never convert or guess coordinates."""
    if task.get("type") != "goto":
        raise ValueError("non-navigation task needs the mission agent")
    pos = [task.get("lat"), task.get("lon")]
    local = task.get("map_goal")
    if local is not None:
        local = map_goal(local)
    has_gps = "lat" in task or "lon" in task
    if has_gps and not gps.coordinate(pos):
        raise ValueError("invalid WGS84 goal")
    radius = task.get("radius_m")
    if radius is not None and (not gps.number(radius) or radius <= 0):
        raise ValueError("mission arrival radius must be positive")
    if not map_only and state.get("navigation_source") == "rtk_gps" and has_gps:
        return {"source": "rtk_gps", "goal": {"lat": pos[0], "lon": pos[1]}, "radius_m": radius}
    if state.get("rtabmap_ready") is True and local is not None:
        return {"source": "rtabmap", "goal": local, "radius_m": radius}
    raise ValueError("no ready localization with an explicitly specified destination")


def recovery_goal(request, state):
    """Validate an AI-proposed intermediate destination, not a motor command."""
    if set(request) == {"lat", "lon"} and gps.coordinate([request["lat"], request["lon"]]):
        if state.get("navigation_source") != "rtk_gps":
            raise ValueError("recovery requires fresh RTK")
        return {"source": "rtk_gps", "goal": dict(request), "radius_m": None}
    goal = map_goal(request)
    if state.get("rtabmap_ready") is not True:
        raise ValueError("recovery requires verified RTAB-Map")
    return {"source": "rtabmap", "goal": goal, "radius_m": None}


def short_detour(goal, current, limit_m=1.0):
    if goal["source"] == "rtk_gps":
        target = [goal["goal"]["lat"], goal["goal"]["lon"]]
        if not gps.coordinate(current):
            raise ValueError("invalid GPS recovery start")
        delta = gps.distance(current, target)
    else:
        target = [goal["goal"]["x_m"], goal["goal"]["y_m"]]
        if not isinstance(current, (tuple, list)) or len(current) != 2 or not all(map(gps.number, current)):
            raise ValueError("invalid map recovery start")
        delta = math.dist(current, target)
    if not 0 < delta <= limit_m:
        raise ValueError("recovery detour must be within the 1 m planning radius")
    return delta


def terminal_success(source, receipt):
    return receipt.get("state") == ("arrived" if source == "rtk_gps" else "done") and receipt.get("dry_run") is not True


class ProgressWatch:
    """Detect lack of meaningful distance-to-goal improvement, not motor stall."""
    def __init__(self, seconds=20., improvement_m=.20):
        self.seconds, self.improvement_m = seconds, improvement_m
        self.best, self.last_progress = None, None

    def blocked(self, now, remaining_m):
        if self.best is None or remaining_m <= self.best - self.improvement_m:
            self.best, self.last_progress = remaining_m, now
        return now - self.last_progress >= self.seconds
