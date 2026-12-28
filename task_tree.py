"""task_tree.py - deterministic behavior-tree task executor (phase 4).

No hardware/serial/camera imports (same pattern as drive_pulse.py /
timed_drive.py) so it is unit-testable standalone. The LLM proposes a tree
(robot_plan_task); THIS module runs it. Leaves dispatch only through the
injected execute_skill, which in production routes into the existing
preview->approve->execute gates - never arbitrary tools or shell.

Rules:
  * fixed node vocabulary: sequence / fallback / retry / condition / skill
  * leaves are registered skills only, named parameters only
  * retry is bounded (max_attempts <= 3); exhaustion parks the run in
    needs_help with evidence - it never loops
  * dry_run defaults True (simulation, no hardware)
  * live: ANY uncommissioned physical leaf refuses the WHOLE run
  * cancel is cooperative before the next node; stop interrupts the
    in-flight leaf via the existing stop path; both are permanent
  * completed leaves are memoized within an attempt. Guards are rechecked.
"""

import copy

SUCCESS, FAILURE, RUNNING = "success", "failure", "running"
READY, REFUSED = "ready", "refused"
DONE, NEEDS_HELP, CANCELLED, STOPPED = "done", "needs_help", "cancelled", "stopped"

_NODES = {"sequence", "fallback", "retry", "condition", "skill"}
_SKILLS = {
    "inspect_robot",
    "locate_object",
    "navigate_to_location",
    "goto_pose",
    "autonomous_navigation",
    "pick_object",
    "plant_seedling",
}
_CONDITIONS = {"battery_ok", "localization_fresh", "map_fresh", "arm_ready", "obstacle_clear"}
_PARAMS = {
    "object",
    "name",
    "verify",
    "stationary_confirmed",
    "approach_mm",
    "goal",
    "tolerance_m",
    "max_speed_mps",
    "note",
}
_MAX_ATTEMPTS = 3


class _Interrupt(Exception):
    pass


def validate_tree(tree, skill_status, max_nodes=40):
    """Pure structural + whitelist validation. Returns (ok, errors, node_count)."""
    errors = []
    count = 0

    def walk(n, path):
        nonlocal count
        if not isinstance(n, dict):
            errors.append(f"{path}: node must be an object")
            return
        count += 1
        if count > max_nodes:
            errors.append(f"{path}: tree exceeds max_nodes={max_nodes}")
            return
        t = n.get("node")
        if not isinstance(t, str) or t not in _NODES:
            errors.append(f"{path}: unknown node type {t!r}")
            return
        fields = {
            "sequence": {"children"},
            "fallback": {"children"},
            "retry": {"max_attempts", "child"},
            "condition": {"check"},
            "skill": {"skill", "parameters"},
        }
        if set(n) - fields[t] - {"node"}:
            errors.append(f"{path}: unexpected node fields")
        if t in ("sequence", "fallback"):
            ch = n.get("children")
            if not isinstance(ch, list) or not ch:
                errors.append(f"{path}: {t} needs non-empty children")
                return
            for i, c in enumerate(ch):
                walk(c, f"{path}.{i}")
        elif t == "retry":
            ma = n.get("max_attempts", 2)
            if type(ma) is not int or not 1 <= ma <= _MAX_ATTEMPTS:
                errors.append(f"{path}: max_attempts must be 1..{_MAX_ATTEMPTS}")
            if not isinstance(n.get("child"), dict):
                errors.append(f"{path}: retry needs a child object")
            else:
                walk(n["child"], path + ".child")
        elif t == "condition":
            if not isinstance(n.get("check"), str) or n.get("check") not in _CONDITIONS:
                errors.append(f"{path}: unknown condition {n.get('check')!r}")
        elif t == "skill":
            s = n.get("skill")
            if not isinstance(s, str) or s not in _SKILLS:
                errors.append(f"{path}: unregistered skill {s!r}")
                return
            st = skill_status(s) or {}
            if not st.get("registered"):
                errors.append(f"{path}: skill {s!r} not registered on this robot")
            p = n.get("parameters", {})
            if not isinstance(p, dict):
                errors.append(f"{path}: parameters must be an object")
            else:
                for k in p:
                    if k not in _PARAMS:
                        errors.append(f"{path}: parameter {k!r} not allowed")

    walk(tree, "root")
    return (not errors, errors, count)


class TaskTreeExecutor:
    """deps interface (injected):
    skill_status(skill) -> {"registered","physical","commissioned"}
    execute_skill(skill, params, dry_run) -> success|failure|running
        (must be poll-style/idempotent for a leaf that returns running)
    eval_condition(name) -> bool
    interrupt_leaf() -> None   (routes to the existing stop path)
    """

    def __init__(self, deps, tree, dry_run=True, max_nodes=40):
        self._d = deps
        self.dry_run = dry_run
        self.tree = copy.deepcopy(tree)
        self.state = READY
        self.reason = None
        self.errors = []
        self.blocked = []
        self.evidence = []
        self.tick_count = 0
        self._current = None
        self._cancel = False
        self._stop = False
        self._rt = {}
        ok, errors, _ = validate_tree(self.tree, deps.skill_status, max_nodes)
        if not ok:
            self.state, self.reason, self.errors = REFUSED, "invalid_tree", errors
            return
        self._assign_ids(self.tree)
        if not dry_run:
            self.blocked = self._uncommissioned(self.tree)
            if self.blocked:
                self.state, self.reason = REFUSED, "uncommissioned_leaves"
                return

    # ---- public API ----
    def start(self):
        if self.state == READY:
            self.state = RUNNING
        return self.status()

    def tick(self):
        if self.state != RUNNING:
            return self.state
        if self._cancel:
            self.state, self.reason = CANCELLED, "cancelled"
            return self.state
        if self._stop:
            self.state, self.reason = STOPPED, "stopped"
            return self.state
        self.tick_count += 1
        try:
            r = self._tick_node(self.tree)
        except _Interrupt:
            self.state = CANCELLED if self._cancel else STOPPED
            self.reason = "cancelled" if self._cancel else "stopped"
            return self.state
        if r == RUNNING:
            return RUNNING
        self.state = DONE if r == SUCCESS else NEEDS_HELP
        self.reason = "completed" if r == SUCCESS else "attempts_exhausted"
        return self.state

    def cancel(self):
        self._cancel = True
        if self._current is not None:
            self._d.interrupt_leaf()
        return self.status()

    def stop(self):
        self._stop = True
        self._d.interrupt_leaf()
        return self.status()

    def status(self):
        return {
            "state": self.state,
            "reason": self.reason,
            "dry_run": self.dry_run,
            "tick_count": self.tick_count,
            "current_skill": self._current,
            "evidence": list(self.evidence),
            "blocked": list(self.blocked),
            "errors": list(self.errors),
            "node_results": {i: rt["status"] for i, rt in self._rt.items()},
        }

    # ---- internals ----
    def _assign_ids(self, n):
        n["_id"] = len(self._rt)
        self._rt[n["_id"]] = {"status": None, "attempts": 0}
        for c in n.get("children", []):
            self._assign_ids(c)
        if isinstance(n.get("child"), dict):
            self._assign_ids(n["child"])

    def _uncommissioned(self, n):
        out = []
        if n.get("node") == "skill":
            st = self._d.skill_status(n["skill"]) or {}
            if st.get("physical") and not st.get("commissioned"):
                out.append(n["skill"])
        for c in n.get("children", []):
            out += self._uncommissioned(c)
        if isinstance(n.get("child"), dict):
            out += self._uncommissioned(n["child"])
        return out

    def _reset(self, n):
        rt = self._rt[n["_id"]]
        rt["status"] = None
        rt["attempts"] = 0
        for c in n.get("children", []):
            self._reset(c)
        if isinstance(n.get("child"), dict):
            self._reset(n["child"])

    def _tick_node(self, n):
        rt = self._rt[n["_id"]]
        if n["node"] == "condition" and rt["status"] == SUCCESS:
            if self._d.eval_condition(n["check"]) is not True:
                self.stop()
                raise _Interrupt
        if rt["status"] in (SUCCESS, FAILURE):
            return rt["status"]
        t = n["node"]
        if t == "skill":
            if self._cancel or self._stop:
                raise _Interrupt
            self._current = n["skill"]
            res = self._d.execute_skill(n["skill"], n.get("parameters", {}), self.dry_run)
            if self._cancel or self._stop:
                raise _Interrupt
            if res not in (SUCCESS, FAILURE, RUNNING):
                res = FAILURE  # fail closed on a bad executor return
            if res != RUNNING:
                rt["status"] = res
                self.evidence.append(
                    {
                        "skill": n["skill"],
                        "parameters": n.get("parameters", {}),
                        "result": res,
                        "dry_run": self.dry_run,
                        "tick": self.tick_count,
                    }
                )
                self._current = None
            return res
        if t == "condition":
            rt["status"] = SUCCESS if self._d.eval_condition(n["check"]) is True else FAILURE
            return rt["status"]
        if t == "sequence":
            for c in n["children"]:
                r = self._tick_node(c)
                if r == RUNNING:
                    return RUNNING
                if r == FAILURE:
                    rt["status"] = FAILURE
                    return FAILURE
            rt["status"] = SUCCESS
            return SUCCESS
        if t == "fallback":
            for c in n["children"]:
                r = self._tick_node(c)
                if r == RUNNING:
                    return RUNNING
                if r == SUCCESS:
                    rt["status"] = SUCCESS
                    return SUCCESS
            rt["status"] = FAILURE
            return FAILURE
        if t == "retry":
            r = self._tick_node(n["child"])
            if r == RUNNING:
                return RUNNING
            if r == SUCCESS:
                rt["status"] = SUCCESS
                return SUCCESS
            rt["attempts"] += 1
            if rt["attempts"] >= n.get("max_attempts", 2):
                rt["status"] = FAILURE
                return FAILURE
            self._reset(n["child"])
            return RUNNING
        return FAILURE
