"""test_task_tree.py - fake skill executor, no hardware (unittest)."""

import unittest
from task_tree import (
    TaskTreeExecutor,
    SUCCESS,
    FAILURE,
    RUNNING,
    DONE,
    NEEDS_HELP,
    CANCELLED,
    STOPPED,
    REFUSED,
)


class TreeDeps:
    def __init__(self, results=None, commissioned=True, conditions=None):
        self.results = results or {}
        self.calls = []
        self.commissioned = commissioned
        self.conditions = conditions or {}
        self.interrupts = 0

    def skill_status(self, s):
        physical = s in ("goto_pose", "pick_object", "plant_seedling", "navigate_to_location")
        return {
            "registered": True,
            "physical": physical,
            "commissioned": self.commissioned or not physical,
        }

    def execute_skill(self, s, p, dry_run):
        self.calls.append((s, p, dry_run))
        seq = self.results.get(s)
        return seq.pop(0) if seq else SUCCESS

    def eval_condition(self, name):
        return self.conditions.get(name, True)

    def interrupt_leaf(self):
        self.interrupts += 1


def leaf(s, **p):
    return {"node": "skill", "skill": s, "parameters": p}


def run(ex, n=50):
    ex.start()
    for _ in range(n):
        if ex.tick() != RUNNING:
            break
    return ex.state


class TestTaskTree(unittest.TestCase):
    def test_sequence_success(self):
        d = TreeDeps()
        ex = TaskTreeExecutor(
            d,
            {
                "node": "sequence",
                "children": [leaf("inspect_robot"), leaf("locate_object", object="tray")],
            },
        )
        self.assertEqual(run(ex), DONE)
        self.assertEqual([c[0] for c in d.calls], ["inspect_robot", "locate_object"])

    def test_sequence_failure_stops(self):
        d = TreeDeps(results={"locate_object": [FAILURE]})
        ex = TaskTreeExecutor(
            d, {"node": "sequence", "children": [leaf("locate_object"), leaf("pick_object")]}
        )
        self.assertEqual(run(ex), NEEDS_HELP)
        self.assertEqual([c[0] for c in d.calls], ["locate_object"])

    def test_fallback_recovers(self):
        d = TreeDeps(results={"locate_object": [FAILURE]})
        ex = TaskTreeExecutor(
            d, {"node": "fallback", "children": [leaf("locate_object"), leaf("inspect_robot")]}
        )
        self.assertEqual(run(ex), DONE)

    def test_retry_succeeds(self):
        d = TreeDeps(results={"pick_object": [FAILURE, FAILURE, SUCCESS]})
        ex = TaskTreeExecutor(d, {"node": "retry", "max_attempts": 3, "child": leaf("pick_object")})
        self.assertEqual(run(ex), DONE)
        self.assertEqual(len(d.calls), 3)

    def test_retry_exhaustion_bounded(self):
        d = TreeDeps(results={"pick_object": [FAILURE] * 10})
        ex = TaskTreeExecutor(d, {"node": "retry", "max_attempts": 2, "child": leaf("pick_object")})
        self.assertEqual(run(ex), NEEDS_HELP)
        self.assertEqual(len(d.calls), 2)
        self.assertEqual(ex.tick(), NEEDS_HELP)

    def test_validation_refusals(self):
        for t in [
            {"node": "shell", "children": []},
            {"node": "skill", "skill": "run_anything"},
            {"node": "retry", "max_attempts": 5, "child": leaf("inspect_robot")},
            {"node": "skill", "skill": "inspect_robot", "parameters": {"shell": "x"}},
            {"node": "sequence", "children": []},
        ]:
            ex = TaskTreeExecutor(TreeDeps(), t)
            self.assertEqual(ex.state, REFUSED)
            self.assertEqual(ex.reason, "invalid_tree")

    def test_live_refuses_uncommissioned(self):
        d = TreeDeps(commissioned=False)
        ex = TaskTreeExecutor(
            d,
            {"node": "sequence", "children": [leaf("inspect_robot"), leaf("goto_pose")]},
            dry_run=False,
        )
        self.assertEqual(ex.state, REFUSED)
        self.assertEqual(ex.blocked, ["goto_pose"])
        self.assertFalse(d.calls)

    def test_live_commissioned_executes(self):
        d = TreeDeps(commissioned=True)
        ex = TaskTreeExecutor(d, leaf("goto_pose"), dry_run=False)
        self.assertEqual(run(ex), DONE)
        self.assertFalse(d.calls[0][2])

    def test_cooperative_cancel(self):
        d = TreeDeps(results={"locate_object": [RUNNING]})
        ex = TaskTreeExecutor(d, leaf("locate_object"))
        ex.start()
        self.assertEqual(ex.tick(), RUNNING)
        ex.cancel()
        self.assertEqual(d.interrupts, 1)
        self.assertEqual(ex.tick(), CANCELLED)
        self.assertEqual(len(d.calls), 1)

    def test_stop_interrupts(self):
        d = TreeDeps(results={"locate_object": [RUNNING]})
        ex = TaskTreeExecutor(d, leaf("locate_object"))
        ex.start()
        ex.tick()
        ex.stop()
        self.assertEqual(ex.tick(), STOPPED)

    def test_memoization(self):
        d = TreeDeps(results={"locate_object": [RUNNING, RUNNING, SUCCESS]})
        ex = TaskTreeExecutor(
            d, {"node": "sequence", "children": [leaf("inspect_robot"), leaf("locate_object")]}
        )
        self.assertEqual(run(ex), DONE)
        self.assertEqual([c[0] for c in d.calls].count("inspect_robot"), 1)

    def test_max_nodes(self):
        big = {"node": "sequence", "children": [leaf("inspect_robot") for _ in range(50)]}
        self.assertEqual(TaskTreeExecutor(TreeDeps(), big, max_nodes=40).state, REFUSED)

    def test_bad_return_fails_closed(self):
        d = TreeDeps(results={"inspect_robot": ["weird"]})
        self.assertEqual(run(TaskTreeExecutor(d, leaf("inspect_robot"))), NEEDS_HELP)

    def test_condition_gating(self):
        d = TreeDeps(conditions={"battery_ok": False})
        ex = TaskTreeExecutor(
            d,
            {
                "node": "sequence",
                "children": [{"node": "condition", "check": "battery_ok"}, leaf("goto_pose")],
            },
        )
        self.assertEqual(run(ex), NEEDS_HELP)
        self.assertFalse(d.calls)


if __name__ == "__main__":
    unittest.main()
