"""All fixtures are local and synthetic. No network, hardware or pretrained weights."""

from pathlib import Path
import json
import os
import tempfile
import time
import unittest
from unittest.mock import patch

from robot_training import recorder, store, dataset, models


class Archive(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name) / "pi"
        self.rec = recorder.Recorder(self.root, self.root, self.root)

    def tearDown(self):
        self.rec.pending.put(None)
        self.rec.worker.join(5)
        self.tmp.cleanup()

    def start(self, task="look", cohort="0"):
        return self.rec.start(task, cohort, "simulation", "d435-park-v1")["episode_id"]

    def tool(self, task="look", cohort="0", reply='{"msg":"ack"}', args=None):
        eid = self.start(task, cohort)
        self.assertEqual(self.rec.wrap("robot_localize", lambda a: reply)(args or {}), reply)
        self.rec.finish(eid, "success", "reported")
        return store.candidates(self.root, eid)[0]

    def make_set(self):
        for task, c in [("locate me", "0"), ("where am I", "11")]:
            dataset.review(self.root, self.tool(task, c)["id"], "accept", "checked")
        return dataset.export(self.root, "simulation")["dataset_id"]

    def test_hermes(self):
        from test_task_tools import register, tools

        found = {}

        class Ctx:
            def register_tool(self, **spec):
                found[spec["name"]] = spec["handler"]

        with patch.dict(os.environ, ROBOT_TRAINING="0"):
            register(Ctx())
            self.assertIn("error", json.loads(found["training_dataset_status"]({})))
        with patch.dict(os.environ, ROBOT_TRAINING="1"), patch.object(recorder, "ACTIVE", self.rec):
            register(Ctx())
            self.assertIs(found["platform_stop"].__wrapped__, tools.platform_stop)
            self.assertEqual(len([k for k in found if k.startswith("training_")]), 13)
            self.assertIn("error", json.loads(found["training_start_episode"]({})))
            args = dict(task="Check readiness", source="simulation", cohort="room1", hardware="v1")
            key = json.loads(found["training_start_episode"](args))["episode_id"]
            found["robot_localize"]({})
            json.loads(
                found["training_finish_episode"](
                    dict(episode_id=key, outcome="failure", evidence="missing pose")
                )
            )
            self.assertTrue(store.candidates(self.root, key)[0]["data"]["failed"])

    def test_credentials_ack_and_opt_in(self):
        self.rec.wrap("foo", lambda a: "{}")({})
        self.assertFalse(store.status(self.root)["events"])
        x = self.tool(args={"control_token": "secret", "operator_confirmed": True, "speed": 1})
        self.assertNotIn("secret", str(x))
        self.assertFalse(x["data"]["verified"])
        self.assertTrue(x["data"]["arguments_filtered"])
        with self.assertRaises(ValueError):
            dataset.review(self.root, x["id"], "accept", "yes")

    def test_correction_and_revoke(self):
        row = self.tool(reply='{"error":"secret text"}')
        self.assertTrue(row["data"]["failed"])
        self.assertNotIn("secret text", str(row))
        with self.assertRaises(ValueError):
            dataset.export(self.root, "simulation")
        with self.assertRaises(ValueError):
            dataset.review(self.root, row["id"], "accept", "failure")
        dataset.review(
            self.root,
            row["id"],
            "accept",
            "operator correction",
            {"tool": "robot_get_state", "arguments": {}},
        )
        version = dataset.export(self.root, "simulation")["dataset_id"]
        example = next(models.read_examples(dataset.verify(self.root, version), "train"))
        self.assertEqual(json.loads(example[1])["tool"], "robot_get_state")
        store.feedback(self.root, row["id"], "label", {"label": "other"})
        with self.assertRaises(ValueError):
            dataset.export(self.root, "simulation")
        with self.assertRaises(ValueError):
            dataset.export(self.root, "robot")

    def test_lost_reply(self):
        eid = self.start()

        def broken(a):
            raise TimeoutError("private")

        with self.assertRaises(TimeoutError):
            self.rec.wrap("arm_get_pose", broken)({})
        self.rec.finish(eid, "failure", "no response")
        self.assertEqual(store.candidates(self.root, eid)[0]["data"]["exception"], "TimeoutError")

    def test_archive_full(self):
        self.rec.limit = 1
        eid = self.start()
        for i in range(2):
            self.rec.submit("action", {"i": i})
        self.assertEqual(self.rec.finish(eid, "success", "ok")["dropped"], 1)
        with self.assertRaises(ValueError):
            dataset.review(
                self.root,
                store.candidates(self.root)[0]["id"],
                "accept",
                "ok",
                {"tool": "test", "arguments": {}},
            )
        with self.assertRaises(ValueError):
            self.start()

    def test_sensor_freshness_and_drive(self):
        eid = self.start()
        stamp = time.time()
        (self.root / "localization.json").write_text(
            json.dumps({"timestamp": stamp - 10, "x_m": 1})
        )
        (self.root / "battery_state.json").write_text(
            json.dumps({"last_reading_ts": stamp, "power_w": 99})
        )
        self.rec._sample()
        with patch.object(recorder, "ACTIVE", self.rec):
            recorder.emit("drive", code="F", pose={"timestamp": stamp, "x_m": 42, "token": "abc"})
        self.rec.finish(eid, "success", "reported")
        rows = store.candidates(self.root)
        self.assertEqual(rows[0]["data"]["pose"], {"timestamp": stamp, "x_m": 42})
        self.assertEqual(store.status(self.root)["events"]["sensor"], 1)

    def test_snapshot_idempotent_no_review_transfer(self):
        row = self.tool()
        store.feedback(self.root, row["id"], "label", {"label": "test"})
        dataset.review(self.root, row["id"], "accept", "ok")
        path = Path(self.tmp.name) / "copy"
        dataset.snapshot(self.root, path)
        msi = path.parent / "msi"
        store.init(msi)
        self.assertEqual(dataset.ingest(msi, path)["episodes_added"], 1)
        self.assertEqual(dataset.ingest(msi, path)["episodes_added"], 0)
        self.assertFalse(store.status(msi)["reviews"])
        self.assertTrue(store.candidates(msi)[0]["feedback"])
        (path / "episodes.sqlite3").write_bytes(b"bad")
        with self.assertRaises(ValueError):
            dataset.ingest(msi, path)

    def test_interrupted(self):
        eid = self.start()
        with self.assertRaises(ValueError):
            self.start()
        with self.assertRaises(ValueError):
            dataset.snapshot(self.root, self.root / "copy")
        with self.assertRaises(ValueError):
            self.rec.finish("invalid", "success", "ok")
        store.close(self.root, eid, "interrupted", "manual recovery")
        self.assertEqual(store.status(self.root)["missing"]["interrupted_or_loss"], 1)

    def test_duplicate(self):
        for c in ("0", "11"):
            dataset.review(self.root, self.tool("same", c)["id"], "accept", "ok")
        with self.assertRaisesRegex(ValueError, "duplicate"):
            dataset.export(self.root, "simulation")

    def test_image(self):
        from PIL import Image

        eid = self.start()
        rgb = self.root / "rgb.jpg"
        raw = self.root / "range.png"
        Image.new("RGB", (4, 4)).save(rgb)
        Image.new("I;16", (4, 4), 1000).save(raw)
        frame = dict(
            rgb=str(rgb), depth=str(raw), sha256={p.suffix: dataset.sha(p) for p in [rgb, raw]}
        )
        key = self.rec.submit("frame", frame)
        self.rec.finish(eid, "success", "frame")
        dataset.review(self.root, key, "accept", "measured", "tray")
        v = dataset.export(self.root, "simulation")["dataset_id"]
        path = dataset.verify(self.root, v)
        self.assertEqual(len(list((path / "media").glob("*"))), 2)
        (path / "vision-train.jsonl").write_bytes(b"bad")
        with self.assertRaises(ValueError):
            dataset.verify(self.root, v)

    def test_score(self):
        cases = [("one", '{"tool":"robot_get_state","arguments":{}}')] * 3
        answers = iter(["bad", cases[0][1], '{"tool":"robot_get_state","arguments":{"x":1}}'])
        m = models.score(cases, lambda _: next(answers))
        self.assertEqual([m["valid"], m["tool_correct"], m["exact"]], [2, 2, 1])

    def test_selection(self):
        v = self.make_set()
        key = store.uid()
        p = self.root / "models" / key
        p.mkdir(parents=True)
        (p / "training.json").write_text(store.encode({"dataset": v}))
        with store.db(self.root, True) as con:
            con.execute(
                "INSERT INTO model_versions VALUES(?,?,?,?,?)",
                (
                    key,
                    v,
                    "lora",
                    store.digest(store.encode(dataset.file_hashes(p)).encode()),
                    time.time(),
                ),
            )
        with self.assertRaisesRegex(ValueError, "evaluation"):
            models.release(self.root, key, "review")
        scores = dict(
            base=dict(valid=1, tool_correct=1, exact=0),
            candidate=dict(valid=1, tool_correct=1, exact=1),
        )
        with store.db(self.root, True) as con:
            con.execute(
                "INSERT INTO evaluation_results VALUES(?,?,?,?)",
                (key, v, time.time(), store.encode(scores)),
            )
        self.assertEqual(models.release(self.root, key, "bench")["model"], key)
        self.assertIsNone(models.release(self.root, None, "undo", True)["model"])
        (p / "training.json").write_bytes(b"tampered")
        with self.assertRaises(ValueError):
            models.artifact(self.root, key)

    @unittest.skipUnless(os.getenv("TEST_TRAIN_LORA"), "optional offline ML environment")
    def test_tiny_lora(self):
        import torch
        from transformers import PreTrainedTokenizerFast, LlamaConfig, LlamaForCausalLM
        from tokenizers import Tokenizer, models as token_models, pre_tokenizers, decoders

        torch.set_num_threads(1)
        torch.manual_seed(2)
        base = self.root / "tiny"
        alphabet = pre_tokenizers.ByteLevel.alphabet()
        obj = Tokenizer(
            token_models.BPE(vocab={x: i for i, x in enumerate(sorted(alphabet))}, merges=[])
        )
        obj.pre_tokenizer = pre_tokenizers.ByteLevel(add_prefix_space=False)
        obj.decoder = decoders.ByteLevel()
        tok = PreTrainedTokenizerFast(tokenizer_object=obj, eos_token="<eos>", bos_token="<bos>")
        tok.save_pretrained(base)
        LlamaForCausalLM(
            LlamaConfig(
                vocab_size=len(tok),
                hidden_size=16,
                intermediate_size=24,
                num_hidden_layers=1,
                num_attention_heads=2,
                num_key_value_heads=2,
                max_position_embeddings=512,
                bos_token_id=tok.bos_token_id,
                eos_token_id=tok.eos_token_id,
            )
        ).save_pretrained(base)
        key = self.make_set()
        report = models.train(self.root, key, base)
        self.assertEqual(report["steps"], 1)
        result = models.evaluate(self.root, report["model"], base)
        self.assertEqual(result["candidate"]["n"], 1)
        self.assertEqual(models.compare(self.root, key)[report["model"]], result)

    @unittest.skipUnless(os.getenv("TEST_TRAIN_LEROBOT"), "optional LeRobot environment")
    def test_lerobot(self):
        eid = self.start()
        ts = time.time()
        steps = [
            self.rec.submit(
                "demo", dict(state=[1.0, i], action=[i + 1], layout="x y -> y"), eid, ts + i * 0.1
            )
            for i in range(4)
        ]
        self.rec.finish(eid, "success", "demo")
        for key in steps:
            dataset.review(self.root, key, "accept", "review")
        v = dataset.export(self.root, "simulation")["dataset_id"]
        out = dataset.lerobot(self.root, v, "train", 10)
        self.assertEqual(out["episodes"], 1)
        self.assertTrue(list(Path(out["path"]).rglob("*.parquet")))

    def test_existing_navigation_path(self):
        from test_navigation_mission import Continuous

        sim = Continuous()
        self.addCleanup(sim.doCleanups)
        sim.setUp()
        with patch.object(recorder, "ACTIVE", self.rec):
            eid = self.start()
            run = sim.start()
            self.assertEqual(sim.f.wait(run)["state"], "done")
            self.rec.finish(eid, "success", "synthetic")
        with store.db(self.root) as con:
            records = [
                json.loads(row[0])
                for row in con.execute(
                    "SELECT data FROM training_steps WHERE kind='drive' ORDER BY rowid"
                )
            ]
        self.assertEqual([r["code"] for r in records], sim.f.trace)
        self.assertIn("odom_xy_m", records[0]["pose"])
        self.assertNotIn(sim.f.token, str(records))

    def test_existing_survey_path(self):
        from test_arm_scan import SurveyTests

        sim = SurveyTests()
        self.addCleanup(sim.doCleanups)
        sim.setUp()
        with patch.object(recorder, "ACTIVE", self.rec):
            eid = self.start()
            sim.teach()
            self.assertNotIn("error", sim.execute(sim.plan()))
            self.rec.finish(eid, "success", "synthetic")
        views = store.candidates(self.root, eid)
        self.assertEqual(len(views), 3)
        self.assertEqual(views[0]["data"]["depth_scale_m"], 0.001)
        self.assertIn("joints", views[0]["data"]["snapshot"])

    def test_more_feedback_invalidates_imported_review(self):
        row = self.tool()
        msi = self.root.parent / "msi"
        store.init(msi)
        for n in range(2):
            dest = self.root.parent / str(n)
            dataset.snapshot(self.root, dest)
            dataset.ingest(msi, dest)
            if n == 0:
                dataset.review(msi, row["id"], "accept", "ok")
                store.feedback(self.root, row["id"], "mark_failure", {"evidence": "check again"})
        self.assertEqual(store.status(msi)["reviews"], {})

    def test_failure_context_and_unchanged_handlers(self):
        eid = self.start()

        def error(a):
            with self.assertRaisesRegex(ValueError, "still running"):
                self.rec.finish(eid, "success", "early")
            return '{"msg":"error","data":"rejected"}'

        self.assertIs(self.rec.wrap("robot_cancel_task", error), error)
        before = self.rec.submit("sensor", dict(pose={"timestamp": time.time()}))
        self.rec.wrap("robot_get_state", error)({})
        self.rec.finish(eid, "failure", "closed")
        step = store.candidates(self.root)[0]["data"]
        self.assertEqual(step["before"]["pose"]["step"], before)
        self.assertTrue(step["failed"])

    def test_metric_and_pick_place(self):
        eid = self.start()
        for name, response in [
            (
                "robot_verify_movement",
                dict(
                    state="completed_pulses",
                    estimated_m=0.25,
                    measured_wall_delta_m=0.04,
                    verification="motion_mismatch",
                ),
            ),
            (
                "arm_task_step",
                dict(
                    state="awaiting_approval",
                    completed=[{"index": 1, "action": "close", "ticket": "private"}],
                ),
            ),
        ]:
            self.rec.wrap(name, lambda args: json.dumps(response))({})
        self.rec.finish(eid, "partial", "inspect")
        arm, drive = [r["data"] for r in store.candidates(self.root)]
        self.assertTrue(drive["failed"])
        self.assertEqual(drive["result"]["measured_wall_delta_m"], 0.04)
        self.assertEqual(arm["result"]["last_stage"], dict(index=1, action="close"))
        self.assertFalse(arm["verified"])
