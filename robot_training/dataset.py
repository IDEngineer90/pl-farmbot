"""Human review, group-separated exports and portable immutable training snapshots."""

from collections import Counter
from contextlib import ExitStack
import hashlib
import json
from pathlib import Path
import re
import shutil
import time

from . import store
from .recorder import clean


def sha(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def file_hashes(path):
    return {p.relative_to(path).as_posix(): sha(p) for p in sorted(path.rglob("*")) if p.is_file()}


def verify(root, version):
    path = root / "datasets" / store.identifier(version)
    with store.db(root) as con:
        entry = con.execute("SELECT digest FROM dataset_versions WHERE id=?", (version,)).fetchone()
    if not entry or store.digest(store.encode(file_hashes(path)).encode()) != entry[0]:
        raise ValueError("unknown or altered dataset")
    return path


def checked_target(value):
    if (
        not isinstance(value, dict)
        or set(value) != {"tool", "arguments"}
        or not re.fullmatch(r"[a-z][a-z0-9_]{1,79}", value["tool"])
    ):
        raise ValueError("supply tool and arguments")
    args = value["arguments"]
    if not isinstance(args, dict) or len(store.encode(args)) > 1200:
        raise ValueError("invalid arguments")
    for name, arg in args.items():
        if re.search("token|secret|password|key|confirm|ticket|authoriz", name, re.I):
            raise ValueError("credentials and approvals are not training targets")
        if isinstance(arg, dict) or (
            isinstance(arg, list) and not all(type(n) in (int, float) for n in arg)
        ):
            raise ValueError("only simple arguments supported")
        if isinstance(arg, str) and (arg != clean(arg) or "[redacted]" in arg):
            raise ValueError("unsafe text")
    return value


def review(root, step, decision, evidence, target=None):
    if decision not in ("accept", "reject") or not evidence.strip():
        raise ValueError("review requires evidence")
    with store.db(root, True) as con:
        row = con.execute(
            """SELECT s.kind,s.data,e.* FROM training_steps s JOIN training_episodes e
                ON e.id=s.episode WHERE s.id=?""",
            (step,),
        ).fetchone()
        if not row or not row["finished"]:
            raise ValueError("review only closed episodes")
        if decision == "accept":
            if row["outcome"] == "interrupted" or row["dropped"]:
                raise ValueError("incomplete episode")
            data = json.loads(row["data"])
            if row["kind"] in ("tool", "prediction", "action"):
                if target is None:
                    if (
                        row["kind"] != "tool"
                        or data.get("failed")
                        or row["outcome"] != "success"
                        or data.get("arguments_filtered")
                        or not data.get("reply_available")
                    ):
                        raise ValueError("explicit corrected target required")
                    target = {k: data[k] for k in ("tool", "arguments")}
                checked_target(target)
            elif row["kind"] == "frame":
                if not isinstance(target, str) or not target.strip() or target != clean(target):
                    raise ValueError("supply reviewed image label")
            elif target is not None:
                raise ValueError("target only for labels and tool responses")
        else:
            target = None
        con.execute(
            "INSERT OR REPLACE INTO reviews VALUES(?,?,?,?,?)",
            (step, time.time(), decision, clean(evidence), store.encode(target)),
        )


def split(cohort):
    # Related runs must use one stable cohort, even on subsequent days.
    return (
        "test"
        if int(store.digest(cohort.strip().casefold().encode())[:8], 16) % 5 == 0
        else "train"
    )


def media_path(row, field):
    suffix = ".jpg" if field == "rgb" else ".png"
    checksum = row["sha256"][suffix]
    if not re.fullmatch("[a-f0-9]{64}", checksum) or row[field] != "media/" + checksum + suffix:
        raise ValueError("invalid media reference")
    return row[field], checksum


def copy_media(root, dest, data):
    for field in ("rgb", "depth"):
        rel, expected = media_path(data, field)
        out = dest / rel
        if not out.exists():
            out.parent.mkdir(exist_ok=True)
            if (root / rel).resolve().parent != root.resolve() / "media":
                raise ValueError("media outside archive")
            shutil.copyfile(root / rel, out)
        if sha(out) != expected:
            raise ValueError("damaged media")


def snapshot(root, dest):
    """Use a closed SQLite backup, never copy live WAL files across machines."""
    import sqlite3

    dest = Path(dest)
    dest.mkdir(mode=0o700, parents=True, exist_ok=False)
    try:
        with store.db(root) as con:
            if con.execute("SELECT 1 FROM training_episodes WHERE finished IS NULL").fetchone():
                raise ValueError("finish recording first")
            target = sqlite3.connect(dest / "episodes.sqlite3")
            try:
                con.backup(target)
            finally:
                target.close()
            for row in con.execute("SELECT data FROM training_steps WHERE kind='frame'"):
                copy_media(root, dest, json.loads(row[0]))
        # Recordings travel to the MSI. Model directories and release history stay local.
        with store.db(dest, True) as new:
            for table in ("releases", "evaluation_results", "model_versions", "dataset_versions"):
                new.execute("DELETE FROM " + table)
        (dest / "snapshot.json").write_text(store.encode(file_hashes(dest)), encoding="utf8")
        return str(dest)
    except BaseException:
        shutil.rmtree(dest)
        raise


def export(root, source):
    if source not in ("robot", "simulation", "demonstration"):
        raise ValueError("choose a single source")
    version = store.uid()
    path = root / "datasets" / version
    path.mkdir(mode=0o700, parents=True)
    counts = Counter()
    seen = {}
    try:
        with store.db(root) as con, ExitStack() as files:
            handles = {}
            if con.execute("SELECT 1 FROM training_episodes WHERE finished IS NULL").fetchone():
                raise ValueError("close active episode first")
            for row in con.execute(
                """SELECT s.*,e.task,e.cohort,e.outcome,e.hardware,h.metadata,
                    r.target,r.evidence FROM training_steps s JOIN training_episodes e ON e.id=s.episode
                    JOIN hardware_configurations h ON e.hardware=h.id
                    JOIN reviews r ON r.step=s.id WHERE r.decision='accept'
                    AND e.finished IS NOT NULL AND e.outcome!='interrupted' AND e.dropped=0
                    AND e.source=? ORDER BY s.episode,s.ts,s.rowid""",
                (source,),
            ):
                data = json.loads(row["data"])
                target = json.loads(row["target"])
                group = split(row["cohort"])
                item = {
                    k: row[k]
                    for k in (
                        "episode",
                        "id",
                        "ts",
                        "task",
                        "cohort",
                        "hardware",
                        "outcome",
                        "kind",
                        "evidence",
                    )
                }
                item.update(source=source, configuration=json.loads(row["metadata"]))
                # Evidence stays outside messages and is never used as a prediction input.
                if row["kind"] in ("tool", "prediction", "action"):
                    item["observed"] = data
                identity = None
                if row["kind"] in ("tool", "prediction", "action"):
                    # Only use information available before the action.
                    history = [
                        {"tool": r[0], "failed": bool(r[1]), "reply_available": bool(r[2])}
                        for r in con.execute(
                            """SELECT json_extract(data,'$.tool'),json_extract(data,'$.failed'),
                            json_extract(data,'$.reply_available') FROM training_steps
                        WHERE episode=? AND kind='tool' AND ts<? AND json_extract(data,'$.ended')<=?
                        ORDER BY ts DESC LIMIT 5""",
                            (row["episode"], row["ts"], row["ts"]),
                        )
                    ]
                    prompt = store.encode(dict(task=row["task"], previous_tools=history[::-1]))
                    item["messages"] = [
                        dict(role="user", content=prompt),
                        dict(role="assistant", content=store.encode(checked_target(target))),
                    ]
                    identity = prompt.casefold()
                    category = "language"
                elif row["kind"] == "frame":
                    copy_media(root, path, data)
                    item.update(frame=data, label=target)
                    identity = data["sha256"][".jpg"]
                    category = "vision"
                else:
                    category = "robotics"
                    item["sample"] = data
                if identity and seen.setdefault(identity, group) != group:
                    raise ValueError(
                        "duplicate prompt or image crosses splits; regroup related episodes"
                    )
                name = category + "-" + group
                if name not in handles:
                    handles[name] = files.enter_context(
                        (path / (name + ".jsonl")).open("x", encoding="utf8")
                    )
                handles[name].write(store.encode(item) + "\n")
                counts[name] += 1
        if not counts:
            raise ValueError("no eligible reviewed data")
        meta = dict(dataset_id=version, source=source, counts=dict(counts), schema=1)
        (path / "manifest.json").write_text(
            store.encode({**meta, "files": file_hashes(path)}), encoding="utf8"
        )
        checksum = store.digest(store.encode(file_hashes(path)).encode())
        with store.db(root, True) as con:
            con.execute(
                "INSERT INTO dataset_versions VALUES(?,?,?,?)",
                (version, time.time(), checksum, store.encode(counts)),
            )
        return meta
    except BaseException:
        shutil.rmtree(path)
        raise


def lerobot(root, version, group, fps):
    """Convert only continuous fixed-rate numeric demonstrations. Never upload."""
    import numpy as np
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    if group not in ("train", "test") or not 1 <= fps <= 100:
        raise ValueError("invalid group or fps")
    path = verify(root, version)
    demos = {}
    profile = None
    with (path / ("robotics-" + group + ".jsonl")).open(encoding="utf8") as f:
        for line in f:
            row = json.loads(line)
            if row["kind"] != "demo":
                continue
            s = row["sample"]
            layout = (row["hardware"], s["layout"], len(s["state"]), len(s["action"]))
            if profile and profile != layout:
                raise ValueError("mixed demonstration profiles")
            profile = layout
            demos.setdefault(row["episode"], []).append(row)
    if not demos:
        raise ValueError("missing demonstration")
    with store.db(root) as con:
        for eid, rows in demos.items():
            n = con.execute(
                "SELECT count(*) FROM training_steps WHERE episode=? AND kind='demo'", (eid,)
            ).fetchone()[0]
            if (
                n != len(rows)
                or n < 2
                or any(abs((b["ts"] - a["ts"]) * fps - 1) > 0.2 for a, b in zip(rows, rows[1:]))
            ):
                raise ValueError("partial, irregular or short demonstration")
    dest = root / "lerobot" / (version + "-" + group)
    dest.parent.mkdir(exist_ok=True)
    ds = LeRobotDataset.create(
        repo_id="local/farmbot",
        root=dest,
        fps=fps,
        use_videos=False,
        features={
            name: dict(
                dtype="float32", shape=(length,), names=[f"{name}_{i}" for i in range(length)]
            )
            for name, length in zip(("observation.state", "action"), profile[2:])
        },
    )
    try:
        for rows in demos.values():
            for row in rows:
                sample = row["sample"]
                ds.add_frame(
                    {
                        "task": row["task"],
                        "observation.state": np.array(sample["state"], dtype="float32"),
                        "action": np.array(sample["action"], dtype="float32"),
                    }
                )
            ds.save_episode()
    finally:
        ds.finalize()
    return dict(episodes=len(demos), layout=profile, path=str(dest))


def ingest(root, source):
    """Append closed episodes from a trusted Pi snapshot. Never import review or release authority."""
    import sqlite3

    expected = json.loads((source / "snapshot.json").read_text(encoding="utf8"))
    if sha(source / "episodes.sqlite3") != expected.get("episodes.sqlite3"):
        raise ValueError("damaged snapshot")
    external = sqlite3.connect(
        (source / "episodes.sqlite3").as_uri() + "?mode=ro&immutable=1", uri=True
    )
    external.row_factory = sqlite3.Row
    added = 0
    try:
        external.execute("PRAGMA trusted_schema=OFF")
        with store.db(root, True) as con:
            for row in external.execute("SELECT * FROM training_episodes"):
                episode = store.identifier(row["id"])
                if not row["finished"]:
                    raise ValueError("open snapshot")
                found = con.execute(
                    "SELECT * FROM training_episodes WHERE id=?", (episode,)
                ).fetchone()
                if found:
                    if dict(found) != dict(row):
                        raise ValueError("episode ID conflict")
                    # Repeated snapshots may contain later feedback for an earlier attempt.
                    for note in external.execute(
                        """SELECT f.step,f.ts,f.kind,f.data FROM human_feedback f
                        JOIN training_steps s ON f.step=s.id WHERE s.episode=?""",
                        (episode,),
                    ):
                        if not con.execute(
                            """SELECT 1 FROM human_feedback
                            WHERE step=? AND ts=? AND kind=? AND data=?""",
                            tuple(note),
                        ).fetchone():
                            con.execute(
                                "INSERT INTO human_feedback(step,ts,kind,data) VALUES(?,?,?,?)",
                                tuple(note),
                            )
                            con.execute("DELETE FROM reviews WHERE step=?", (note["step"],))
                    continue
                hw = external.execute(
                    "SELECT * FROM hardware_configurations WHERE id=?", (row["hardware"],)
                ).fetchone()
                if store.digest(hw["metadata"].encode()) != row["hardware"]:
                    raise ValueError("incorrect hardware fingerprint")
                con.execute("INSERT OR IGNORE INTO hardware_configurations VALUES(?,?)", tuple(hw))
                con.execute("INSERT INTO training_episodes VALUES(?,?,?,?,?,?,?,?,?,?)", tuple(row))
                for step in external.execute(
                    "SELECT * FROM training_steps WHERE episode=? ORDER BY rowid", (episode,)
                ):
                    if step["kind"] == "frame":
                        copy_media(root=source, dest=root, data=json.loads(step["data"]))
                    con.execute("INSERT INTO training_steps VALUES(?,?,?,?,?)", tuple(step))
                    for note in external.execute(
                        "SELECT step,ts,kind,data FROM human_feedback WHERE step=?", (step["id"],)
                    ):
                        con.execute(
                            "INSERT INTO human_feedback(step,ts,kind,data) VALUES(?,?,?,?)",
                            tuple(note),
                        )
                added += 1
        return {"episodes_added": added}
    finally:
        external.close()
