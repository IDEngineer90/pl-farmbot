"""Tool contracts for supervised surveys."""

import math
import re

SESSION = {"type": "string", "pattern": "^[0-9a-f]{32}$"}
NUM = {"type": "number"}
LABEL = {"type": "string", "minLength": 1, "maxLength": 100}
GPS = {
    "type": "object",
    "properties": {
        "latitude": dict(NUM, minimum=-90, maximum=90),
        "longitude": dict(NUM, minimum=-180, maximum=180),
        "accuracy_m": dict(NUM, minimum=0.000001),
    },
    "required": ["latitude", "longitude", "accuracy_m"],
    "additionalProperties": False,
}
TOOLS = {}


def add(name, description, properties=None, required=(), session=True):
    params = dict(properties or {})
    if session:
        params["exploration_id"] = SESSION
        required = ("exploration_id", *required)
    name = "robot_" + name
    TOOLS[name] = dict(
        name=name,
        description=description,
        parameters=dict(
            type="object", properties=params, required=list(required), additionalProperties=False
        ),
    )


add(
    "start_exploration",
    "Start a supervised survey, save home and limits. Continuous planning selects a new goal after each approved leg. No automatic dispatch.",
    {
        "continuous": {"type": "boolean", "default": True},
        "range_m": dict(NUM, minimum=0.25, maximum=10),
        "max_duration_minutes": dict(NUM, minimum=1, maximum=240),
        "max_distance_m": dict(NUM, minimum=1, maximum=500),
        "minimum_battery_percent": dict(NUM, minimum=20, maximum=95),
        "target_coverage_percent": dict(NUM, minimum=1, maximum=100),
    },
    session=False,
)
add("get_exploration_status", "Read survey status, bounds, pending leg and last result.")
add("pause_exploration", "Pause the survey, revoke its pending leg and interrupt its active drive.")
add(
    "resume_exploration",
    "Recheck the map and resume planning only. Each drive needs fresh approval.",
)
add("cancel_exploration", "End the survey and interrupt any associated drive.")
add("find_frontiers", "Rank known free observation points near unmapped space.")
add(
    "select_exploration_target",
    "Select an unvisited observation goal with a return route. Returns a Phase 4 preview tree only.",
)
add("get_map_coverage", "Report known area in the current grid window, including occupied cells.")
add("scan_surroundings", "Sample fresh map and depth clearance, without moving the parked arm.")
add(
    "record_discovery",
    "Store a unique observation with an optional object position, GPS and quantity. Robot pose is stored separately.",
    {
        "object": LABEL,
        "location": LABEL,
        "quantity": {"type": "integer", "minimum": 0},
        "position_m": {"type": "array", "items": NUM, "minItems": 3, "maxItems": 3},
        "gps": GPS,
        "confidence": dict(NUM, minimum=0, maximum=1),
    },
    ("object",),
)
add("return_home", "Prepare a route to the surveyed start pose for independent Phase 4 review.")
add(
    "estimate_return_energy",
    "Estimate energy to return using locally measured consumption and current battery data.",
)
add(
    "get_exploration_report",
    "Summarize visits, distance, coverage and discoveries. Supply object and near_gps together to rank survey observations by GPS distance.",
    {"offset": {"type": "integer", "minimum": 0}, "object": LABEL, "near_gps": GPS},
)


def validate(v, s):
    kind = s["type"]
    if kind == "boolean":
        if type(v) is not bool:
            raise ValueError("Invalid boolean")
        return
    if kind == "object":
        if type(v) != dict or set(v) - set(s["properties"]) or set(s["required"]) - set(v):
            raise ValueError("Invalid fields")
        for k, x in v.items():
            validate(x, s["properties"][k])
    elif kind == "string":
        if (
            not isinstance(v, str)
            or not s.get("minLength", 1) <= len(v.strip()) <= s.get("maxLength", 100)
            or not re.fullmatch(s.get("pattern", ".+"), v)
        ):
            raise ValueError("Invalid string")
    elif kind == "array":
        if not isinstance(v, list) or not s["minItems"] <= len(v) <= s["maxItems"]:
            raise ValueError("Invalid array")
        for x in v:
            validate(x, s["items"])
    elif kind in ("integer", "number"):
        if (
            type(v) not in (float, int)
            or (kind == "integer" and type(v) != int)
            or not math.isfinite(v)
            or not s.get("minimum", -math.inf) <= v <= s.get("maximum", math.inf)
        ):
            raise ValueError("Invalid number")
    else:
        raise ValueError("Invalid schema")
