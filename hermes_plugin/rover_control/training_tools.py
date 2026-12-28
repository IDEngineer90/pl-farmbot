"""Hermes recording surface. No model loading, command replay or review privileges."""

import json
import logging
import os
import time

from memory_fields import ID, LABEL, NOTE, NUMBER, LIMIT, fields, validate
from robot_training import recorder, store
from . import operator_store as ops, advanced_tools as adv

TOOLS = {}
VECTOR = dict(type="array", items=NUMBER, minItems=1, maxItems=16)
BASE = {"episode_id": ID}
STEP = {"step_id": ID}


def define(name, description, props, optional=()):
    TOOLS["training_" + name] = dict(
        name="training_" + name,
        description=description,
        parameters=fields(props, [k for k in props if k not in optional]),
    )


define(
    "start_episode",
    "Start a passive recording on this controller. Use one cohort per scene or related set of attempts.",
    dict(
        task=NOTE,
        cohort=LABEL,
        source=dict(LABEL, enum=["robot", "simulation", "demonstration"]),
        hardware=LABEL,
    ),
)
define(
    "finish_episode",
    "Close the recording with a reported result. This never stops the robot.",
    dict(
        **BASE,
        outcome=dict(LABEL, enum=["success", "failure", "partial", "cancelled"]),
        evidence=NOTE
    ),
)
define(
    "record_action",
    "Describe an action or prediction without executing it.",
    dict(**BASE, tool=LABEL, description=NOTE, observation_id=LABEL, model=LABEL),
    ("observation_id", "model"),
)
define(
    "record_demonstration",
    "Record one timestamped state and demonstrated target vector. Use a consistent axis order, units and rate for a hardware profile.",
    dict(**BASE, timestamp=NUMBER, state=VECTOR, action=VECTOR, layout=LABEL),
)
for name, desc, args in [
    ("record_feedback", "Suggest a correction for a recorded step.", dict(correction=NOTE)),
    ("mark_success", "Attach reported success evidence.", dict(evidence=NOTE)),
    (
        "mark_failure",
        "Attach reported failure evidence and cause.",
        dict(evidence=NOTE, cause=LABEL),
    ),
    ("label_observation", "Propose an image class or step label.", dict(label=LABEL)),
]:
    define(name, desc + " Local review required.", {**STEP, **args})
define("dataset_status", "Read training counts, open episode and recorder health.", {})
define("find_missing_examples", "Count gaps in evidence, sensor data and review coverage.", {})
define(
    "review_candidates",
    "List untrusted examples for local review, with no authority to approve.",
    dict(**BASE, limit=LIMIT),
    ("episode_id", "limit"),
)
define(
    "export_dataset",
    "Build a local snapshot from approved examples only. Requires offline export enabled.",
    dict(source=dict(LABEL, enum=["robot", "simulation", "demonstration"])),
)
define(
    "compare_models",
    "Compare stored offline scores on the same dataset. No inference or live changes.",
    dict(dataset_id=ID),
)


def install():
    if os.getenv("ROBOT_TRAINING") != "1":
        return None
    try:
        if recorder.ACTIVE is None:
            recorder.ACTIVE = recorder.Recorder(store.home(), ops.ROOT, adv.PROJECT)
        return recorder.ACTIVE
    except Exception:
        logging.getLogger(__name__).warning("Training recording unavailable")
        return None


def dispatch(rec, name, args):
    validate(args, TOOLS[name]["parameters"])
    if rec is None:
        raise ValueError("recording unavailable; set ROBOT_TRAINING=1 locally and restart")
    name = name.removeprefix("training_")
    if name == "start_episode":
        return rec.start(**args)
    if name == "finish_episode":
        return rec.finish(**args)
    if name in ("record_action", "record_demonstration"):
        data = {
            k: recorder.clean(v) if isinstance(v, str) else v
            for k, v in args.items()
            if k != "episode_id"
        }
        ts = time.time()
        if name == "record_demonstration":
            ts = data["timestamp"]
            if abs(ts - time.time()) > 1:
                raise ValueError("use current Pi capture time")
            kind = "demo"
        else:
            kind = "prediction" if "model" in data else "action"
        step = rec.submit(kind, data, args["episode_id"], ts)
        if not step:
            raise ValueError("wrong episode or recorder full")
        return dict(step_id=step, queued=True)
    if name == "dataset_status":
        return dict(**store.status(rec.root), pending=rec.pending.qsize(), writer_losses=rec.lost)
    if name == "find_missing_examples":
        return store.status(rec.root)["missing"]
    if name == "review_candidates":
        return {
            "examples": store.candidates(rec.root, args.get("episode_id"), args.get("limit", 10))
        }
    if name == "compare_models":
        from robot_training.models import compare

        return compare(rec.root, args["dataset_id"])
    if name == "export_dataset":
        if os.getenv("ROBOT_TRAINING_EXPORT") != "1":
            raise ValueError("export offline with the local CLI")
        from robot_training.dataset import export

        return export(rec.root, args["source"])
    rec.pending.join()
    kind = name.replace("label_observation", "label")
    store.feedback(
        rec.root,
        args["step_id"],
        kind,
        dict(kind=kind, **{k: recorder.clean(v) for k, v in args.items() if k != "step_id"}),
    )
    return {"reviewed": False, "step_id": args["step_id"]}


def handler(rec, name):
    @adv.handler
    def record(args):
        return dispatch(rec, name, args)

    return record
