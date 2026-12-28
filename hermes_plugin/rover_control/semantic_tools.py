"""Advisory shared memory tools; no camera owner, actuator or pose producer."""
import robot_memory_client as memory
from . import operator_store as ops
from . import tools as core


def _image(path):
    return memory.image_payload(core._resolve_allowed_image_path(path)) if path is not None else None


def queue_report(kind, name, location="", note="", image_path=None, observed_at=None, identity=None):
    """Called AFTER the existing local record is saved, with no network I/O."""
    if not memory.enabled():
        return {"status": "disabled"}
    try:
        record = memory.observation(kind, name, location, note, _image(image_path),
                                    observed_at, identity)
        return memory.Outbox(ops.ROOT).enqueue(record)
    except Exception as exc:
        return {"status": "not_queued", "error": str(exc)[:200]}


def robot_memory_store(args, **kw):
    try:
        if not memory.enabled():
            raise ValueError("configure ROBOT_MEMORY_URL first")
        record = memory.observation(args.get("kind"), args.get("name"),
            args.get("location", ""), args.get("note", ""), _image(args.get("image_path")),
            identity=args.get("identity"))
        return core._ok({**memory.Outbox(ops.ROOT).enqueue(record),
            "note": "Queued locally for MSI; sync required. No current identity or pose verification."})
    except Exception as exc:
        return core._error(str(exc))


def robot_memory_search(args, **kw):
    try:
        return core._ok(memory.Client.from_env().search(query=args.get("query", ""),
            kind=args.get("kind"), location=args.get("location", ""),
            limit=args.get("limit", 5), include_history=args.get("include_history", False)))
    except Exception as exc:
        return core._error("semantic memory unavailable: " + type(exc).__name__)


def find_candidates(query):
    try:
        return memory.Client.from_env().search(query=query, kind="object")
    except Exception as exc:
        return {"error": "semantic memory unavailable: " + type(exc).__name__, "candidates": []}


def robot_memory_recognize_place(args, **kw):
    try:
        image = _image(args.get("image_path"))
        if image is None:
            raise ValueError("image_path from an existing authorized capture required")
        return core._ok(memory.Client.from_env().search(image_b64=image, kind="place",
            limit=args.get("limit", 5), include_history=args.get("include_history", False)))
    except Exception as exc:
        return core._error("place recognition unavailable: " + type(exc).__name__)


def robot_memory_sync(args, **kw):
    try:
        return core._ok(memory.Outbox(ops.ROOT).sync(memory.Client.from_env(), args.get("limit", 5)))
    except Exception as exc:
        return core._error("memory sync unavailable: " + type(exc).__name__)


def robot_memory_stats(args, **kw):
    try:
        result = {"enabled": memory.enabled(), **memory.Outbox(ops.ROOT).stats()}
        if memory.enabled():
            try:
                result["server"] = memory.Client.from_env().stats()
            except Exception as exc:
                result["server_error"] = type(exc).__name__
        return core._ok(result)
    except Exception as exc:
        return core._error(str(exc))


def memory_context():
    from . import advanced_tools as adv
    return ops.ROOT,adv.PROJECT,core._resolve_allowed_image_path
