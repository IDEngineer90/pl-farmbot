"""Local archive, distinct from operational memory and robot authorization."""

from contextlib import contextmanager
import hashlib
import json
import os
from pathlib import Path
import re
import sqlite3
import time
import uuid

SCHEMA = """
CREATE TABLE IF NOT EXISTS hardware_configurations(id TEXT PRIMARY KEY, metadata TEXT NOT NULL);
CREATE TABLE IF NOT EXISTS training_episodes(
 id TEXT PRIMARY KEY, task TEXT, cohort TEXT, source TEXT, hardware TEXT REFERENCES hardware_configurations,
 started REAL, finished REAL, outcome TEXT, evidence TEXT, dropped INTEGER DEFAULT 0);
CREATE UNIQUE INDEX IF NOT EXISTS one_active ON training_episodes((1)) WHERE finished IS NULL;
CREATE TABLE IF NOT EXISTS training_steps(
 id TEXT PRIMARY KEY, episode TEXT REFERENCES training_episodes, ts REAL, kind TEXT, data TEXT);
CREATE INDEX IF NOT EXISTS sequence ON training_steps(episode, ts);
CREATE TABLE IF NOT EXISTS human_feedback(
 id INTEGER PRIMARY KEY, step TEXT REFERENCES training_steps, ts REAL, kind TEXT, data TEXT);
CREATE TABLE IF NOT EXISTS reviews(
 step TEXT PRIMARY KEY REFERENCES training_steps, ts REAL, decision TEXT, evidence TEXT, target TEXT);
CREATE TABLE IF NOT EXISTS dataset_versions(id TEXT PRIMARY KEY, created REAL, digest TEXT, counts TEXT);
CREATE TABLE IF NOT EXISTS model_versions(id TEXT PRIMARY KEY, dataset TEXT REFERENCES dataset_versions,
 kind TEXT, digest TEXT, created REAL);
CREATE TABLE IF NOT EXISTS evaluation_results(
 model TEXT REFERENCES model_versions, dataset TEXT REFERENCES dataset_versions,
 ts REAL, metrics TEXT, PRIMARY KEY(model,dataset));
CREATE TABLE IF NOT EXISTS releases(id INTEGER PRIMARY KEY, ts REAL, model TEXT REFERENCES model_versions,
 previous TEXT, evidence TEXT);
CREATE VIEW IF NOT EXISTS sensor_samples AS SELECT * FROM training_steps WHERE kind IN ('sensor','frame','demo','drive');
CREATE VIEW IF NOT EXISTS action_results AS SELECT * FROM training_steps WHERE kind IN ('tool','drive','task');
CREATE VIEW IF NOT EXISTS training_labels AS SELECT * FROM human_feedback WHERE kind='label';
CREATE VIEW IF NOT EXISTS model_predictions AS SELECT * FROM training_steps WHERE kind='prediction';
"""


def uid():
    return uuid.uuid4().hex


def encode(x):
    return json.dumps(x, allow_nan=False, sort_keys=True, separators=(",", ":"))


def digest(data):
    return hashlib.sha256(data).hexdigest()


def identifier(value):
    if not isinstance(value, str) or not re.fullmatch("[a-f0-9]{32}", value):
        raise ValueError("invalid ID")
    return value


def home():
    return Path(os.environ.get("ROBOT_TRAINING_DIR") or Path.home() / "RobotTraining").resolve()


def init(root):
    root.mkdir(mode=0o700, parents=True, exist_ok=True)
    with db(root) as conn:
        conn.commit()  # WAL must be configured outside BEGIN.
        conn.execute("PRAGMA journal_mode=WAL")
        conn.executescript(SCHEMA)


@contextmanager
def db(root, write=False):
    con = sqlite3.connect(root / "episodes.sqlite3", timeout=3)
    con.row_factory = sqlite3.Row
    try:
        con.execute("PRAGMA foreign_keys=ON")
        with con:
            con.execute("BEGIN IMMEDIATE" if write else "BEGIN")
            yield con
    finally:
        con.close()


def add_event(conn, episode, ts, kind, data, key=None):
    key = key or uid()
    cur = conn.execute(
        """INSERT INTO training_steps
        SELECT ?,id,?,?,? FROM training_episodes WHERE id=? AND finished IS NULL""",
        (key, ts, kind, encode(data), episode),
    )
    if cur.rowcount != 1:
        raise ValueError("episode is not active")
    return key


def close(root, episode, outcome, evidence, dropped=0):
    with db(root, True) as con:
        cur = con.execute(
            """UPDATE training_episodes SET finished=?,outcome=?,evidence=?,dropped=?
                           WHERE id=? AND finished IS NULL""",
            (time.time(), outcome, evidence, dropped, episode),
        )
        if cur.rowcount != 1:
            raise ValueError("unknown or closed episode")


def feedback(root, step, kind, details):
    with db(root, True) as con:
        if not con.execute("SELECT 1 FROM training_steps WHERE id=?", (step,)).fetchone():
            raise ValueError("unknown step")
        con.execute(
            "INSERT INTO human_feedback(step,ts,kind,data) VALUES(?,?,?,?)",
            (step, time.time(), kind, encode(details)),
        )
        # A new claim or correction needs fresh review.
        con.execute("DELETE FROM reviews WHERE step=?", (step,))


def status(root):
    with db(root) as con:

        def counts(table, col):
            return dict(
                con.execute(f"SELECT coalesce({col},'open'),count(*) FROM {table} GROUP BY 1")
            )

        return dict(
            outcomes=counts("training_episodes", "outcome"),
            sources=counts("training_episodes", "source"),
            events=counts("training_steps", "kind"),
            reviews=counts("reviews", "decision"),
            open_episode=next(
                (
                    r[0]
                    for r in con.execute("SELECT id FROM training_episodes WHERE finished IS NULL")
                ),
                None,
            ),
            dropped=con.execute(
                "SELECT coalesce(sum(dropped),0) FROM training_episodes"
            ).fetchone()[0],
            missing=missing(con),
        )


def missing(con):
    return {
        k: con.execute("SELECT count(*) FROM training_episodes e WHERE " + where).fetchone()[0]
        for k, where in {
            "no_rgbd": "NOT EXISTS(SELECT 1 FROM training_steps WHERE episode=e.id AND kind='frame')",
            "no_sensor": "NOT EXISTS(SELECT 1 FROM sensor_samples WHERE episode=e.id)",
            "no_review": "NOT EXISTS(SELECT 1 FROM reviews JOIN training_steps ON step=id WHERE episode=e.id AND decision='accept')",
            "no_failure_evidence": "outcome='failure' AND coalesce(evidence,'')=''",
            "interrupted_or_loss": "outcome='interrupted' OR dropped>0",
        }.items()
    }


def nearby(con, episode, ts):
    """Link prior observations without reading devices or assuming simultaneous samples."""
    refs = {}
    for row in con.execute(
        """SELECT id,ts,kind,data FROM training_steps
            WHERE episode=? AND ts BETWEEN ? AND ? AND kind IN ('sensor','frame')
            ORDER BY ts DESC LIMIT 120""",
        (episode, ts - 15, ts),
    ):
        age = ts - row["ts"]
        if row["kind"] == "frame":
            name = "last_scan"
        else:
            name = "pose" if "pose" in json.loads(row["data"]) else "power"
            if name == "pose" and age > 0.5:
                continue
        refs.setdefault(name, dict(step=row["id"], age_s=round(age, 4)))
    return refs


def candidates(root, episode=None, limit=20, sensors=False):
    with db(root) as con:
        rows = con.execute(
            """SELECT s.id,s.episode,s.ts,s.kind,s.data,e.task,e.outcome,e.evidence,e.source,r.decision
            FROM training_steps s JOIN training_episodes e ON s.episode=e.id
            LEFT JOIN reviews r ON s.id=r.step
            WHERE (? IS NULL OR s.episode=?) AND (? OR s.kind!='sensor')
            ORDER BY r.step IS NULL DESC, s.ts DESC, s.rowid DESC LIMIT ?""",
            (episode, episode, sensors, limit),
        )
        return [
            {
                **dict(row),
                "data": json.loads(row["data"]),
                "feedback": [
                    json.loads(x[0])
                    for x in con.execute(
                        "SELECT data FROM human_feedback WHERE step=? ORDER BY id DESC LIMIT 5",
                        (row["id"],),
                    )
                ],
            }
            for row in rows
        ]
