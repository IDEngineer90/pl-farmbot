"""Closed RTAB-Map databases. Only the live supervisor may replace a map."""

from contextlib import closing, contextmanager
from pathlib import Path
import fcntl
import os
import re
import secrets
import sqlite3
import subprocess
import tempfile

import numpy as np


@contextmanager
def exclusive(root):
    root.mkdir(parents=True, exist_ok=True)
    with (root / "native.lock").open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise ValueError("mapping busy, wait for database closure") from exc
        yield


def database(folder, name):
    if not isinstance(name, str) or not re.fullmatch("[A-Za-z0-9][A-Za-z0-9_-]{0,63}", name):
        raise ValueError("invalid map name")
    if folder.is_symlink():
        raise ValueError("refusing linked map folder")
    return folder / (name + ".db")


def closed(path, *, fresh=False):
    if path.is_symlink() or (path.exists() if fresh else not path.is_file()):
        raise ValueError("expected unused destination" if fresh else "expected existing map")
    for suffix in ("-wal", "-shm", "-journal"):
        sidecar = Path(str(path) + suffix)
        if sidecar.is_symlink() or sidecar.exists():
            raise ValueError("close database and resolve SQLite sidecars before use")
    if not fresh:
        st = path.stat()
        return st.st_dev, st.st_ino, st.st_size, st.st_mtime_ns, st.st_ctime_ns


@contextmanager
def reader(path):
    closed(path)
    with closing(sqlite3.connect(path.resolve().as_uri() + "?mode=ro&immutable=1", uri=True)) as db:
        db.execute("PRAGMA trusted_schema=OFF")
        tables = {r[0] for r in db.execute("SELECT name FROM sqlite_master WHERE type='table'")}
        if (
            not {"Node", "Data", "Admin"} <= tables
            or not db.execute("SELECT 1 FROM Node LIMIT 1").fetchone()
        ):
            raise ValueError("expected populated RTAB-Map database")
        yield db


def install(stage, target, original=None):
    closed(stage)
    with stage.open("rb") as f:
        os.fsync(f.fileno())
    if original is None:
        closed(target, fresh=True)
        os.link(stage, target)  # atomic create, never overwrite an archive
    else:
        if original != closed(target):
            raise ValueError("original database changed during mapping")
        os.replace(stage, target)
    fd = os.open(target.parent, os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def copy_db(source, target):
    version = closed(source)
    closed(target, fresh=True)
    with tempfile.TemporaryDirectory(dir=target.parent) as tmp:
        stage = Path(tmp) / "copy.db"
        stage.touch(mode=0o600)
        with reader(source) as src, closing(sqlite3.connect(stage)) as dst:
            src.backup(dst)
            dst.execute("PRAGMA journal_mode=DELETE")
            if dst.execute("PRAGMA quick_check").fetchone() != ("ok",):
                raise ValueError("database failed SQLite check")
        if version != closed(source):
            raise ValueError("database changed during backup")
        install(stage, target)


def overview(path):
    with reader(path) as db:
        rows = db.execute("""SELECT map_id, count(*), min(id), max(id), min(stamp), max(stamp)
            FROM Node WHERE id>0 GROUP BY map_id ORDER BY min(id)""")
        sessions = [
            dict(session_id=i, nodes=n, first_node=a, last_node=b, first_stamp=t, last_stamp=u)
            for i, n, a, b, t, u in rows
        ]
        if not sessions or any(
            type(s["session_id"]) is not int or s["session_id"] < 0 for s in sessions
        ):
            raise ValueError("invalid session IDs")
        # RTAB-Map Link types 1..4 are global, local space, local time and user closures.
        edges = db.execute("""SELECT a.map_id,b.map_id,l.type,l.transform FROM Link l
            JOIN Node a ON a.id=l.from_id JOIN Node b ON b.id=l.to_id
            WHERE a.map_id<>b.map_id AND l.type BETWEEN 1 AND 4""")
        links = set()
        for a, b, kind, transform in edges:
            if not isinstance(transform, bytes) or len(transform) != 48:
                raise ValueError("malformed session transform")
            matrix = np.frombuffer(transform, dtype="<f4").reshape(3, 4)
            rotation = matrix[:, :3]
            if (
                not np.isfinite(matrix).all()
                or not np.allclose(rotation.T @ rotation, np.eye(3), atol=0.001)
                or np.linalg.det(rotation) < 0
            ):
                raise ValueError("invalid session transform")
            links.add((min(a, b), max(a, b), kind))
        links = sorted(links)
    seen = {sessions[0]["session_id"]}
    while True:
        more = {i for a, b, _ in links if a in seen or b in seen for i in (a, b)} - seen
        if not more:
            break
        seen.update(more)
    return dict(
        name=path.stem,
        sessions=sessions,
        session_links=links,
        connected=seen == {s["session_id"] for s in sessions},
    )


def connected(path):
    result = overview(path)
    if not result["connected"]:
        raise ValueError("disconnected sessions, check visual overlap")
    return result["sessions"]


def validate_append(original, result, expected):
    before = connected(original)
    report = overview(result)
    if not report["connected"]:
        raise ValueError("disconnected sessions, check visual overlap")
    after = report["sessions"]
    if len(after) != len(before) + expected or after[: len(before)] != before:
        raise ValueError("missing new sessions or changed original session metadata")
    with reader(original) as old, reader(result) as new:
        # Preserve the existing node identities, raw odometry and timestamps.
        query = "SELECT id,map_id,stamp,pose FROM Node WHERE id>0 ORDER BY id"
        updated = new.execute(query)
        if any(row != next(updated, None) for row in old.execute(query)):
            raise ValueError("original nodes changed")
        ids = {s["session_id"] for s in before}
        if not any(
            kind == 1 and ((a in ids) != (b in ids)) for a, b, kind in report["session_links"]
        ):
            raise ValueError("no global loop closure to original map")
        if new.execute("PRAGMA quick_check").fetchone() != ("ok",):
            raise ValueError("invalid result database")
    return after[len(before) :]


@contextmanager
def creation(target):
    """Only publish a first map after tracking and a clean worker close."""
    closed(target, fresh=True)
    with tempfile.TemporaryDirectory(dir=target.parent) as temp:
        work = Path(temp) / "candidate.db"
        receipt = dict(committed=False)
        yield work, receipt
        connected(work)
        with reader(work) as db:
            if db.execute("PRAGMA quick_check").fetchone() != ("ok",):
                raise ValueError("invalid first map")
        closed(target, fresh=True)
        install(work, target)
        receipt["committed"] = True


@contextmanager
def extension(source):
    version = closed(source)
    connected(source)
    archive = database(source.parent, source.stem[:38] + "_backup_" + secrets.token_hex(8))
    copy_db(source, archive)
    with tempfile.TemporaryDirectory(dir=source.parent) as temp:
        work = Path(temp) / "candidate.db"
        copy_db(archive, work)
        receipt = dict(archive=archive.stem, committed=False)
        yield work, receipt
        receipt["added"] = validate_append(archive, work, 1)
        install(work, source, version)
        receipt["committed"] = True


def merge(base, incoming, target):
    closed(target, fresh=True)
    if base.samefile(incoming):
        raise ValueError("provide two different databases")
    connected(base)
    expected = len(connected(incoming))
    with tempfile.TemporaryDirectory(dir=target.parent) as temp:
        work = Path(temp)
        copy_db(base, work / "base.db")
        copy_db(incoming, work / "incoming.db")
        # Fixed filenames also avoid ambiguity in RTAB-Map's semicolon list.
        subprocess.run(
            [
                "rtabmap-reprocess",
                "-a",
                "--Mem/IncrementalMemory",
                "true",
                "--Mem/InitWMWithAllNodes",
                "true",
                "--Mem/ReduceGraph",
                "false",
                "--Optimizer/Strategy",
                "0",
                "--Rtabmap/StartNewMapOnLoopClosure",
                "false",
                "base.db;incoming.db",
                "merged.db",
            ],
            cwd=work,
            check=True,
            timeout=3600,
            stdout=subprocess.DEVNULL,
        )
        out = work / "merged.db"
        added = validate_append(work / "base.db", out, expected)
        copy_db(out, target)
    return dict(name=target.stem, added=added, verified=False)


def read_grid(path):
    with path.open("rb") as f:
        magic, w, h, r, x, y = f.readline(256).split()
        w, h = int(w), int(h)
        r, x, y = map(float, (r, x, y))
        if (
            magic != b"PLGRID1"
            or min(w, h) < 1
            or w * h > 16000000
            or not np.isfinite([r, x, y]).all()
            or r <= 0
        ):
            raise ValueError("invalid comparison grid")
        cells = np.fromfile(f, dtype=np.int8, count=w * h + 1)
        if cells.size != w * h or not np.isin(cells, [-1, 0, 100]).all():
            raise ValueError("invalid occupancy cells")
        return cells.reshape(h, w), r, x, y


def compare(previous, current):
    a, res, ax, ay = read_grid(previous)
    b, r, bx, by = read_grid(current)
    if r != res:
        raise ValueError("inconsistent cell sizes")
    # Sample the previous grid at the centers of the current cells.
    dx, dy = (int(np.floor((v - u) / r + 0.5)) for v, u in [(bx, ax), (by, ay)])
    old = np.full_like(b, -1)
    x0, x1 = max(0, -dx), min(b.shape[1], a.shape[1] - dx)
    y0, y1 = max(0, -dy), min(b.shape[0], a.shape[0] - dy)
    if x1 > x0 and y1 > y0:
        old[y0:y1, x0:x1] = a[y0 + dy : y1 + dy, x0 + dx : x1 + dx]
    result = dict(resolution_m=r, overlap_cells=int(((b >= 0) & (old >= 0)).sum()), verified=False)
    for name, mask in [
        ("newly_observed", (old < 0) & (b >= 0)),
        ("became_occupied", (old == 0) & (b == 100)),
        ("became_free", (old == 100) & (b == 0)),
    ]:
        n = int(mask.sum())
        samples = []
        for j in np.flatnonzero(mask.any(axis=1))[:10]:
            for i in np.flatnonzero(mask[j])[: 10 - len(samples)]:
                samples.append([float(bx + (i + 0.5) * r), float(by + (j + 0.5) * r)])
        result[name] = dict(cells=n, area_m2=round(n * r * r, 6), sample_xy_m=samples)
    return result


def changes(source, worker, session_id=None):
    sessions = connected(source)
    if session_id is None:
        session_id = sessions[-1]["session_id"]
    if type(session_id) is not int or session_id not in [s["session_id"] for s in sessions[1:]]:
        raise ValueError("select a session with earlier observations")
    with tempfile.TemporaryDirectory(dir=source.parent) as temp:
        work = Path(temp)
        copy_db(source, work / "map.db")
        subprocess.run(
            [worker.resolve(), "--changes", "map.db", str(session_id)],
            cwd=work,
            check=True,
            timeout=1800,
            stdout=subprocess.DEVNULL,
        )
        report = compare(work / "previous.grid", work / "current.grid")
    return dict(report, name=source.stem, session_id=session_id)
