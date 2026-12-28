"""Supervised AR4 wrist surveys. Only arm_scan_execute can dispatch a move."""

import hashlib
import json
import os
import shutil
import threading
import time
import urllib.request

import robot_memory_client as memory
from robot_training import recorder
from autonomy_envelope import arm_parked
from memory_fields import ID, LABEL, NOTE, fields, validate
from . import advanced_tools as adv, operator_store as ops, tools as core

COLUMNS = ["left", "center", "right"]
TEMPLATES = {
    "quick_scan": COLUMNS,
    "wide_scan": ["far_left", *COLUMNS, "far_right"],
    "panorama_scan": [f"high_{p}" for p in COLUMNS] + COLUMNS[::-1] + [f"low_{p}" for p in COLUMNS],
    "floor_scan": [f"floor_far_{p}" for p in COLUMNS] + [f"floor_near_{p}" for p in COLUMNS[::-1]],
    "shelf_scan": [
        f"shelf_{row}_{col}"
        for row in ("top", "middle", "bottom")
        for col in (COLUMNS[::-1] if row == "middle" else COLUMNS)
    ],
    "object_scan": [f"object_{p}" for p in COLUMNS],
    "inspection_scan": ["overview", "detail", "side"],
    "self_inspection": ["left_track", "tool", "right_track"],
}
REMINDER = (
    "Teach and physically verify the navigation park and each stationary view. "
    "Review the full swept path, cables, gripper and carriage including the return. "
    "Firmware positions may be step counts. Never infer clearance from a taught endpoint."
)
TOOLS = {}
FLAG = {"type": "boolean"}
NAME = dict(LABEL, pattern=r"[A-Za-z0-9][A-Za-z0-9_-]{0,63}")
RUN = {"scan_id": ID}
POINT = {**RUN, "position": NAME}
LOCK = threading.Lock()
ACTIVE = None


def tool(description, props, *, optional=(), control=False, serial=False):
    def decorate(fn):
        params = fields(
            {**props, **({"control_token": LABEL} if control else {})},
            [k for k in props if k not in optional],
        )
        TOOLS[fn.__name__] = dict(name=fn.__name__, description=description, parameters=params)

        def checked(args):
            validate(args, params)
            return fn(args)

        checked.__name__ = fn.__name__
        wrapped = adv.handler(checked)
        if serial:
            wrapped = core._arm_serial_transaction(wrapped)
        return core._control_action(wrapped) if control else wrapped

    return decorate


def hold():
    return ops.ROOT / "arm_scan_hold.json"


def saved(group, name):
    return ops.ROOT / "arm_scans" / group / (ops.name(name) + ".json")


def run_path(key):
    return ops.plan_path(key, "arm_scans/runs")


def run_data(key):
    record = ops.read(run_path(key))
    if not record:
        raise ValueError("unknown scan")
    return record


def views(pattern):
    names = TEMPLATES.get(pattern) or ops.read(saved("patterns", pattern))
    if not names:
        raise ValueError("unknown scan pattern")
    return names


def setup():
    env = ops.read(adv.PROJECT / "autonomy_envelope.json", {})
    config = ops.read(adv.PROJECT / "arm_scan_config.json", {})
    validate(
        config,
        fields(
            dict(
                verified=FLAG,
                camera_serial=LABEL,
                settle_ms=dict(type="integer", minimum=500, maximum=10000),
                speed=dict(type="integer", minimum=1, maximum=5),
            )
        ),
    )
    park = {k: env.get(k) for k in ("park_joints", "park_ext_axes")}
    adv.traj.vector(park["park_joints"], 6)
    adv.traj.vector(park["park_ext_axes"], 3)
    return dict(config=config, park=park)


def mapping_off():
    from mapping.frame_feed import runtime_dir

    if (runtime_dir() / "capture.enabled").exists():
        raise ValueError("stop mapping before moving the wrist")


def base(serial, expected):
    mapping_off()
    status = core._bridge_call_require_ack({"cmd": "get_status"})
    if (
        status.get("scan_hold", "unsupported") != expected
        or status.get("camera_serial") != serial
        or status.get("mode") != "MANUAL"
        or status.get("last_cmd") != "S"
        or status.get("maintenance_mode") is not False
        or status.get("drive_pending") is not False
    ):
        raise ValueError(
            "updated PL bridge, matching camera/hold, stopped MANUAL base and idle drives required"
        )


def confirm(args):
    if args["operator_confirmed"] is not True or args["base_and_aux_isolated"] is not True:
        raise ValueError("operator confirmation and physical base/auxiliary isolation required")


CONFIRM = dict(operator_confirmed=FLAG, base_and_aux_isolated=FLAG)


@tool(
    "Record the current stationary firmware pose after operator verification. Never jogs.",
    dict(position=NAME, replace=FLAG, **CONFIRM),
    optional=("replace",),
    control=True,
    serial=True,
)
def arm_scan_teach_position(args):
    confirm(args)
    cfg = setup()
    base(cfg["config"]["camera_serial"], None)
    path = saved("points", args["position"])
    if path.exists() and not args.get("replace"):
        raise ValueError("position exists, explicit replace required")
    sample = core._checked_snapshot()
    if sample["ext_axes"] != cfg["park"]["park_ext_axes"]:
        raise ValueError("carriage must match navigation park")
    time.sleep(cfg["config"]["settle_ms"] / 1000)
    if sample != core._checked_snapshot():
        raise ValueError("pose changed while teaching")
    base(cfg["config"]["camera_serial"], None)
    point = dict(
        snapshot=sample, taught_at=time.time(), camera_serial=cfg["config"]["camera_serial"]
    )
    ops.write(path, point)
    return dict(position=args["position"], **point, reminder=REMINDER)


@tool(
    "Create a named route through taught views. Return to park is appended during preview.",
    dict(pattern=NAME, positions=dict(type="array", items=NAME, minItems=1, maxItems=19)),
    control=True,
)
def arm_scan_create_pattern(args):
    name, points = args["pattern"], args["positions"]
    path = saved("patterns", name)
    if name in TEMPLATES or path.exists():
        raise ValueError("choose a new pattern name")
    if len(set(points)) != len(points) or not all(saved("points", p).is_file() for p in points):
        raise ValueError("distinct taught positions required")
    ops.write(path, points)
    return dict(pattern=name, positions=points)


def source(pattern, start):
    settings = setup()
    park = settings["park"]
    if start["ext_axes"] != park["park_ext_axes"]:
        raise ValueError("carriage is not at navigation park")
    if pattern and not arm_parked(start, park):
        raise ValueError("scan must start at navigation park")
    names = views(pattern) if pattern else []
    points = [ops.read(saved("points", name)) for name in names]
    for point in points:
        snap = point["snapshot"]
        if point["camera_serial"] != settings["config"]["camera_serial"] or any(
            snap[k] != start[k] for k in ("ext_axes", "config_sha256")
        ):
            raise ValueError("camera, arm configuration or carriage changed, re-teach")
    return dict(**settings, pattern=pattern, positions=names, points_digest=ops.digest(points)), [
        *[p["snapshot"]["joints"] for p in points],
        park["park_joints"],
    ]


def preview(pattern):
    if pattern:
        missing = [p for p in views(pattern) if not saved("points", p).is_file()]
        if missing:
            return dict(missing_positions=missing, execution_allowed=False, reminder=REMINDER)
    start = core._checked_snapshot()
    meta, targets = source(pattern, start)
    return adv._new_sequence(
        dict(waypoints=targets, speed=meta["config"]["speed"]),
        source=meta,
        expected_start=start,
        kind="arm_scan",
    )


@tool(
    "Preview a taught route and its return to navigation park. No motion.",
    dict(pattern=NAME),
    control=True,
    serial=True,
)
def arm_scan_preview(args):
    return preview(args["pattern"])


@tool(
    "Preview a stationary-base survey. Defaults to quick_scan. Never executes.",
    dict(pattern=NAME),
    optional=("pattern",),
    control=True,
    serial=True,
)
def arm_scan_surroundings(args):
    return preview(args.get("pattern", "quick_scan"))


@tool(
    "Preview a separately reviewed return-only path from the current pose. Never executes.",
    {},
    control=True,
    serial=True,
)
def arm_return_to_navigation_pose(args):
    return preview(None)


def asset(key, position, suffix):
    run_path(key)
    return ops.ROOT / "arm_scans" / "frames" / key / (ops.name(position) + suffix)


def depth(path):
    import cv2

    arr = cv2.imread(str(path), cv2.IMREAD_UNCHANGED)
    if arr is None or arr.dtype.name != "uint16" or arr.ndim != 2:
        raise ValueError("invalid raw depth image")
    return arr


def calibration_id():
    # Historic 3-D results must use the same verified TCP and camera extrinsics.
    try:
        _, cal, serial, offset = core._spatial_config()
        return ops.digest([serial, *[v.tolist() for v in (*cal, offset)]])
    except (ValueError, TypeError, KeyError, AttributeError, OSError):
        return None


def capture(key, name, serial):
    import cv2

    before = core._checked_snapshot()
    started = time.time()
    image = core._bridge_call_require_ack(dict(cmd="capture_image", scan_id=key))
    if core._checked_snapshot() != before:
        raise ValueError("arm changed during capture")
    if (
        image["camera_serial"] != serial
        or not started - 0.01 <= image["captured_at"] <= time.time()
        or not 0 < image["depth_scale_m"] < 1
    ):
        raise ValueError("wrong camera, stale capture or invalid depth scale")
    rgb = asset(key, name, ".jpg")
    raw = asset(key, name, ".png")
    rgb.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    for dest, field in ((rgb, "color_image_path"), (raw, "raw_path")):
        src = core._resolve_allowed_image_path(image[field])
        with open(src, "rb") as f, dest.open("xb") as out:
            shutil.copyfileobj(f, out)
    color = cv2.imread(str(rgb))
    data = depth(raw)
    if (
        color is None
        or color.shape[:2] != data.shape
        or not data.any()
        or data.shape != (image["height"], image["width"])
    ):
        raise ValueError("invalid color/depth pair")
    meta = {
        k: image[k]
        for k in ("frame_id", "captured_at", "camera_serial", "intrinsics", "depth_scale_m")
    }
    meta["intrinsics"].update(width=image["width"], height=image["height"])
    return dict(
        **meta,
        snapshot=before,
        rgb=str(rgb),
        depth=str(raw),
        calibration_id=calibration_id(),
        sha256={p.suffix: hashlib.sha256(p.read_bytes()).hexdigest() for p in (rgb, raw)},
    )


class Survey:
    def __init__(self, key):
        self.key = key
        self.cancel = threading.Event()
        self.record = None

    def save(self, **fields):
        self.record.update(fields, updated_at=time.time())
        ops.write(run_path(self.key), self.record)

    def begin(self, plan):
        import cv2  # refuse missing dependencies before any movement

        if run_path(self.key).exists():
            raise ValueError("previous attempt recorded, re-preview")
        self.plan = plan
        self.meta = plan["source"]
        cfg = self.meta["config"]
        if cfg["verified"] is not True:
            raise ValueError("unverified scan configuration")
        previous = ops.read(hold(), {}).get("scan_id")
        if hold().exists() and (not previous or self.meta["pattern"]):
            raise ValueError("unreleased scan hold, review recovery first")
        base(cfg["camera_serial"], previous)
        self.check()
        ops.write(hold(), dict(scan_id=self.key))
        self.record = dict(
            scan_id=self.key,
            state="running",
            started_at=time.time(),
            frames={},
            source=self.meta,
            plan_sha256=plan["plan_sha256"],
        )
        self.save()
        self.guard(plan["start"]["joints"])

    def check(self):
        if (
            self.cancel.is_set()
            or os.getenv("ROVER_ARM_SCAN_LIVE") != "1"
            or core._arm_stop_generation != self.plan["start"]["stop_generation"]
        ):
            raise ValueError("scan stopped or live mode disabled")
        meta, targets = source(self.meta["pattern"], self.plan["start"])
        if meta != self.meta or targets != self.plan["waypoints"]:
            raise ValueError("scan inputs changed since preview")

    def guard(self, joints):
        self.check()
        base(self.meta["config"]["camera_serial"], self.key)
        sample = core._checked_snapshot()
        if any(
            sample[k] != self.plan["start"][k]
            for k in ("config_sha256", "ext_axes", "calibration", "stop_generation")
        ) or any(abs(a - b) > 0.1 for a, b in zip(sample["joints"], joints)):
            raise ValueError("unexpected arm state")
        return sample

    def before_step(self, index):
        self.save(waypoint=index + 1)
        self.guard(self.plan["waypoints"][index - 1] if index else self.plan["start"]["joints"])

    def after_step(self, index):
        target = self.plan["waypoints"][index]
        first = self.guard(target)
        self.cancel.wait(self.meta["config"]["settle_ms"] / 1000)
        if self.guard(target) != first:
            raise ValueError("arm did not settle")
        if index == len(self.meta["positions"]):
            if not arm_parked(first, self.meta["park"]):
                raise ValueError("return to park unconfirmed")
            return
        name = self.meta["positions"][index]
        frame = capture(self.key, name, self.meta["config"]["camera_serial"])
        if frame["snapshot"] != first or self.guard(target) != first:
            raise ValueError("position changed at capture")
        recorder.emit("frame", scan_id=self.key, position=name, **frame)
        self.record["frames"][name] = frame
        self.save()


@tool(
    "Run one independently approved plan under continuous human supervision. Base stays locked after exit.",
    dict(plan_id=ID, **CONFIRM),
    control=True,
    serial=True,
)
def arm_scan_execute(args):
    global ACTIVE
    confirm(args)
    if os.getenv("ROVER_ARM_SCAN_LIVE") != "1":
        raise ValueError("physical scanning disabled")
    scan = Survey(args["plan_id"])
    with LOCK:
        ACTIVE = scan
    try:
        result = adv._execute_checked(args, scan)
        with LOCK:
            if scan.cancel.is_set():
                raise ValueError("stop requested")
            scan.save(state="park_reported" if result["success"] else "interrupted", result=result)
            ACTIVE = None
        return dict(**result, scan_id=scan.key, base_hold=True)
    except Exception as exc:
        if scan.record is not None:
            scan.save(state="interrupted", error=str(exc))
        raise
    finally:
        with LOCK:
            ACTIVE = None


@tool("Request immediate arm stop in this controller. No return or automatic retry.", {})
def arm_scan_stop(args):
    with LOCK:
        if not ACTIVE:
            return {"sent": False, "reason": "no active scan in this process"}
        ACTIVE.cancel.set()
        core._request_arm_stop()
        return {"sent": True, "scan_id": ACTIVE.key, "physical_stop_verified": False}


@tool(
    "List available patterns, taught points, active hold and optional persisted scan record.",
    RUN,
    optional=("scan_id",),
)
def arm_scan_status(args):
    def names(folder):
        return sorted(p.stem for p in (ops.ROOT / "arm_scans" / folder).glob("*.json"))

    record = run_data(args["scan_id"]) if args.get("scan_id") else None
    active = ACTIVE
    return dict(
        active_in_process=active.key if active else None,
        hold=ops.read(hold()),
        live_switch=os.getenv("ROVER_ARM_SCAN_LIVE") == "1",
        templates=TEMPLATES,
        taught=names("points"),
        custom=names("patterns"),
        record=record,
        reminder=REMINDER,
    )


@tool(
    "Release the matching drive hold only after physical park inspection and fresh clear depth. Never drives.",
    {**RUN, "park_verified": FLAG, **CONFIRM},
    control=True,
    serial=True,
)
def arm_scan_release(args):
    confirm(args)
    key = args["scan_id"]
    if args["park_verified"] is not True or ops.read(hold(), {}).get("scan_id") != key:
        raise ValueError("matching hold and physical park verification required")
    cfg = setup()
    record = run_data(key)
    if any(cfg[k] != record["source"][k] for k in cfg):
        raise ValueError("scan configuration changed")
    base(cfg["config"]["camera_serial"], key)
    snap = core._checked_snapshot()
    if not arm_parked(snap, cfg["park"]):
        raise ValueError("arm is not parked")
    # Only accept depth captured after we verified a parked arm.
    parked_at = time.time()
    time.sleep(cfg["config"]["settle_ms"] / 1000)
    clearance = core._bridge_call_require_ack({"cmd": "check_clearance"})
    if (
        not parked_at <= clearance.get("frame_timestamp", 0) <= time.time()
        or clearance.get("fresh") is not True
        or clearance.get("state") != "clear"
        or core._checked_snapshot() != snap
    ):
        raise ValueError("fresh clear navigation view and stationary park required")
    base(cfg["config"]["camera_serial"], key)
    hold().unlink()
    return dict(
        released=True, next_action="Verify localization before navigation. No movement resumed."
    )


@tool("Show saved and missing views. This is waypoint coverage only.", RUN)
def robot_scan_coverage(args):
    data = run_data(args["scan_id"])
    points = data["source"]["positions"]
    saved_views = [p for p in points if p in data["frames"]]
    return dict(
        captured=saved_views,
        missing=[p for p in points if p not in saved_views],
        total=len(points),
        state=data["state"],
    )


def finished(key):
    record = run_data(key)
    if record["state"] != "park_reported" or not record["frames"]:
        raise ValueError("completed survey with reported return to park required")
    for name, frame in record["frames"].items():
        for suffix in (".jpg", ".png"):
            path = asset(key, name, suffix)
            if (
                path.is_symlink()
                or hashlib.sha256(path.read_bytes()).hexdigest() != frame["sha256"][suffix]
            ):
                raise ValueError("scan file integrity mismatch")
    return record


@tool(
    "Compare aligned raw depth from two surveys at the same physically verified base placement.",
    dict(**RUN, previous_id=ID, same_base_confirmed=FLAG),
)
def robot_scan_changes(args):
    if not args["same_base_confirmed"] or args["previous_id"] == args["scan_id"]:
        raise ValueError("two distinct scans and same base placement required")
    a, b = [finished(args[k]) for k in ("previous_id", "scan_id")]
    if a["source"] != b["source"]:
        raise ValueError("scan patterns, camera or teaching differ")
    changes = {}
    for name, frame in a["frames"].items():
        other = b["frames"][name]
        if any(
            frame[k] != other[k] for k in ("camera_serial", "intrinsics", "depth_scale_m")
        ) or any(
            frame["snapshot"][k] != other["snapshot"][k]
            for k in ("joints", "ext_axes", "config_sha256")
        ):
            raise ValueError("viewpoint or camera changed")
        left, right = [depth(asset(r["scan_id"], name, ".png")) for r in (a, b)]
        if left.shape != right.shape:
            raise ValueError("depth size mismatch")
        valid = (left > 0) & (right > 0)
        diff = abs(left[valid].astype(float) - right[valid]) * frame["depth_scale_m"]
        changes[name] = dict(
            valid_fraction=float(valid.mean()),
            fraction_over_5cm=float((diff > 0.05).mean()) if diff.size else None,
        )
    return dict(
        views=changes, note="Depth differences are candidates only. Missing depth is unknown."
    )


def object_pixels(path, label):
    endpoint = os.getenv("ROVER_OBJECT_PIXELS_URL")
    if not endpoint:
        raise ValueError("configure ROVER_OBJECT_PIXELS_URL")
    body = json.dumps(dict(image_base64=memory.image_payload(path), object=label)).encode()
    req = urllib.request.Request(endpoint, data=body, headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=60) as response:
        pixels = json.loads(response.read(1024 * 1024))["pixels"]
    validate(
        pixels,
        dict(
            type="array",
            minItems=0,
            maxItems=512,
            items=dict(type="array", minItems=2, maxItems=2, items=dict(type="integer", minimum=0)),
        ),
    )
    return pixels


def local_point(frame, samples):
    if not frame["calibration_id"] or calibration_id() != frame["calibration_id"]:
        raise ValueError("missing or changed calibration")
    import pyrealsense2 as rs
    from arm_spatial_planning import transform

    _, cal, serial, offset = core._spatial_config()
    if frame["camera_serial"] != serial:
        raise ValueError("hand-eye camera mismatch")
    intr = rs.intrinsics()
    for k, v in frame["intrinsics"].items():
        setattr(intr, k, getattr(rs.distortion, v.split(".")[-1]) if k == "model" else v)
    points = [rs.rs2_deproject_pixel_to_point(intr, [x, y], d * 1000) for x, y, d in samples]
    return transform(frame["snapshot"]["pose"], *cal, offset, points)["center_base_mm"]


@tool(
    "Search saved RGB-D views using the configured pixel detector. Candidates only. No motion.",
    dict(**RUN, object=LABEL),
)
def robot_scan_for_object(args):
    import statistics

    key = args["scan_id"]
    candidates = []
    for name, frame in finished(key)["frames"].items():
        pixels = object_pixels(asset(key, name, ".jpg"), args["object"])
        if not pixels:
            continue
        raw = depth(asset(key, name, ".png"))
        samples = []
        for x, y in set(map(tuple, pixels)):
            if y >= raw.shape[0] or x >= raw.shape[1]:
                raise ValueError("detector pixel out of bounds")
            if raw[y, x]:
                samples.append((x, y, float(raw[y, x]) * frame["depth_scale_m"]))
        result = dict(
            position=name,
            valid_samples=len(samples),
            captured_at=frame["captured_at"],
            median_depth_m=statistics.median(p[2] for p in samples) if samples else None,
        )
        if len(samples) >= 10:
            try:
                result["ar4_base_mm"] = local_point(frame, samples)
            except (
                ImportError,
                OSError,
                ValueError,
                KeyError,
                AttributeError,
                RuntimeError,
                TypeError,
            ):
                result["localization"] = "unavailable"
        candidates.append(result)
    return dict(
        candidates=candidates, verified=False, frame="historical arm base, not map coordinates"
    )


@tool(
    "Queue a selected survey image and operator description in the MSI memory outbox. No motion.",
    dict(**POINT, name=LABEL, identity=LABEL, location=LABEL, note=NOTE),
    optional=("identity", "location", "note"),
)
def robot_scan_to_memory(args):
    key, pos = args["scan_id"], args["position"]
    frame = finished(key)["frames"].get(pos)
    if not frame:
        raise ValueError("view not captured")
    event = ops.digest(args)[:32]
    rec = memory.observation(
        "object",
        args["name"],
        identity=args.get("identity", event),
        note=args.get("note", ""),
        location=args.get("location", ""),
        source=f"arm_scan/{key}/{pos}"[:100],
        observed_at=frame["captured_at"],
        image=memory.image_payload(asset(key, pos, ".jpg")),
        event_id=event,
    )
    return memory.Outbox(ops.ROOT).enqueue(rec)
