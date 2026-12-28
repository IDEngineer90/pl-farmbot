"""Offline CLI. Training and release verbs never exposed through the robot plugin."""

import argparse
import json
from pathlib import Path
from . import store, dataset, models


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root", type=Path, default=store.home())
    commands = p.add_subparsers(dest="command", required=True)
    for name, args in {
        "status": "",
        "recover": "episode evidence",
        "snapshot": "destination",
        "import": "directory",
        "review": "step decision evidence",
        "export": "source",
        "verify": "version",
        "lerobot": "version group fps",
        "train": "version base",
        "evaluate": "model base",
        "compare": "version",
        "select": "model evidence",
        "rollback": "evidence",
        "selected": "",
        "list": "",
    }.items():
        sub = commands.add_parser(name)
        for arg in args.split():
            sub.add_argument(arg)
        if name == "list":
            sub.add_argument("--episode")
            sub.add_argument("--sensors", action="store_true")
            sub.add_argument("--limit", type=int, default=50)
        if name == "review":
            opt = sub.add_mutually_exclusive_group()
            opt.add_argument("--target-file", type=Path, help="Reviewed tool response JSON")
            opt.add_argument("--label", help="Reviewed class for RGB-D image")
        if name == "train":
            sub.add_argument("--epochs", type=int, default=1)
    a = p.parse_args()
    root = a.root.resolve()
    cmd = a.command
    if cmd == "import":
        store.init(root)
        return dataset.ingest(root, Path(a.directory).resolve())
    if not (root / "episodes.sqlite3").is_file():
        raise ValueError("no recording database at this root")
    if cmd == "status":
        return store.status(root)
    if cmd == "list":
        return store.candidates(root, a.episode, a.limit, a.sensors)
    if cmd == "snapshot":
        return dataset.snapshot(root, a.destination)
    if cmd == "recover":
        return store.close(root, a.episode, "interrupted", a.evidence)
    if cmd == "review":
        target = (
            json.loads(a.target_file.read_text(encoding="utf-8-sig")) if a.target_file else a.label
        )
        return dataset.review(root, a.step, a.decision, a.evidence, target)
    if cmd == "export":
        return dataset.export(root, a.source)
    if cmd == "verify":
        return str(dataset.verify(root, a.version))
    if cmd == "lerobot":
        return dataset.lerobot(root, a.version, a.group, int(a.fps))
    if cmd == "train":
        return models.train(root, a.version, a.base, a.epochs)
    if cmd == "evaluate":
        return models.evaluate(root, a.model, a.base)
    if cmd == "compare":
        return models.compare(root, a.version)
    if cmd == "select":
        return models.release(root, a.model, a.evidence)
    if cmd == "rollback":
        return models.release(root, None, a.evidence, True)
    if cmd == "selected":
        with store.db(root) as con:
            return models.selected(con)


if __name__ == "__main__":
    try:
        result = main()
        print(json.dumps(result if result is not None else {"ok": True}, indent=2))
    except (ValueError, OSError) as exc:
        raise SystemExit(str(exc))
