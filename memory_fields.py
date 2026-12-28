"""Wire schema shared by the MSI server and lightweight memory clients."""

import math
import re

NUMBER = {"type": "number"}
LABEL = {"type": "string", "minLength": 1, "maxLength": 100}
NOTE = dict(LABEL, maxLength=2000)
ID = dict(LABEL, pattern="^[0-9a-f]{32}$")
KIND = dict(LABEL, enum=["object", "landmark", "location"])
LIMIT = {"type": "integer", "minimum": 1, "maximum": 20}
IMAGE = dict(
    LABEL, maxLength=1024, description="Existing JPEG/PNG in an authorized capture directory"
)
XYZ = {"type": "array", "items": NUMBER, "minItems": 3, "maxItems": 3}
XY = dict(XYZ, minItems=2, maxItems=2)
GPS = dict(
    latitude=dict(NUMBER, minimum=-90, maximum=90),
    longitude=dict(NUMBER, minimum=-180, maximum=180),
    accuracy_m=dict(NUMBER, minimum=0.000001),
)


def fields(props, required=None):
    return dict(
        type="object",
        properties=props,
        required=list(props if required is None else required),
        additionalProperties=False,
    )


SPATIAL = dict(
    important={"type": "boolean"},
    map_id=LABEL,
    position_m=XYZ,
    gps=fields(GPS),
    quantity=dict(type="integer", minimum=0),
    confidence=dict(NUMBER, minimum=0, maximum=1),
)
POSE = dict(x_m=NUMBER, y_m=NUMBER, yaw_deg=NUMBER)
ORIGIN = dict(
    observer_pose=fields(POSE),
    native_session=ID,
    camera_session=ID,
    sequence=dict(type="integer", minimum=1),
    pose_timestamp=NUMBER,
    position_error_m=dict(NUMBER, minimum=0),
    discovery_id=ID,
    exploration_id=ID,
)
TASK = dict(
    outcome=dict(LABEL, enum=["success", "failure", "partial"]),
    problem=NOTE,
    solution=NOTE,
    evidence=NOTE,
)
DETAILS = fields({**SPATIAL, **ORIGIN, **TASK}, ())


def validate(value, schema):
    kind = schema["type"]
    if kind == "object":
        if (
            type(value) != dict
            or set(value) - set(schema["properties"])
            or set(schema["required"]) - set(value)
        ):
            raise ValueError("unexpected or missing fields")
        for key, item in value.items():
            validate(item, schema["properties"][key])
    elif kind == "array":
        if type(value) != list or not schema["minItems"] <= len(value) <= schema["maxItems"]:
            raise ValueError("invalid coordinates")
        for item in value:
            validate(item, schema["items"])
    elif kind == "string":
        if (
            not isinstance(value, str)
            or not value.strip()
            or len(value) > schema["maxLength"]
            or ("enum" in schema and value not in schema["enum"])
            or ("pattern" in schema and not re.fullmatch(schema["pattern"], value))
        ):
            raise ValueError("invalid text or choice")
    elif kind == "boolean":
        if type(value) is not bool:
            raise ValueError("boolean required")
    elif (
        type(value) not in (float, int)
        or (kind == "integer" and type(value) != int)
        or not math.isfinite(value)
        or not schema.get("minimum", -math.inf) <= value <= schema.get("maximum", math.inf)
    ):
        raise ValueError("invalid number or range")


def details(record):
    data = record.get("details", {})
    validate(data, DETAILS)
    if ("position_m" in data or set(data) & set(ORIGIN)) and not data.get("map_id"):
        raise ValueError("map_id required with map-frame coordinates")
    if set(data) & set(TASK):
        if record["kind"] not in ("experience", "failure") or data.get("outcome") is None:
            raise ValueError("task outcome required")
        if (data["outcome"] == "failure") != (record["kind"] == "failure"):
            raise ValueError("inconsistent outcome")
    return data
