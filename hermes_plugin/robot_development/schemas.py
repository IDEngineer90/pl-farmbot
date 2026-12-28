"""Hermes schemas for the proposal-only development plugin."""
S = {"type": "string", "maxLength": 12000}
N = {"type": "number", "minimum": 0}
A = {"type": "array", "items": S, "maxItems": 50}
def schema(name, description, props, required=()):
    return {"name": name, "description": description,
            "parameters": {"type": "object", "properties": props,
                           "required": list(required), "additionalProperties": False}}

DEFINITIONS = {
    "robot_inspect_self": ("Read battery snapshot and host resource information; not a motion authorization.", {}, ()),
    "robot_identify_capability_gap": ("Record a capability gap with observed evidence.", {"title": S, "evidence": S, "impact": S}, ("title","evidence","impact")),
    "robot_discover_tasks": ("Record a candidate useful task from an observation, not execute it.", {"title": S, "evidence": S, "benefit": S}, ("title","evidence","benefit")),
    "robot_research_solution": ("Record research notes and source references supplied by the agent; does not browse.", {"title": S, "notes": S, "sources": A}, ("title","notes","sources")),
    "robot_develop_tool": ("Store inert candidate source for human review. Never executes or installs code.", {"title": S, "source": S, "test_plan": S}, ("title","source","test_plan")),
    "robot_test_tool": ("Record externally obtained test evidence; does not run arbitrary code or certify safety.", {"record_id": S, "evidence": S, "passed": {"type":"boolean"}}, ("record_id","evidence","passed")),
    "robot_create_skill": ("Store a draft sequence of existing tool names and a safety plan. Never executes the sequence.", {"title": S, "steps": A, "safety_plan": S}, ("title","steps","safety_plan")),
    "robot_evaluate_skill": ("Record measured trial outcomes; self-reported, not certification.", {"record_id": S, "trials": {"type":"integer","minimum":1}, "successes":{"type":"integer","minimum":0}, "evidence": S}, ("record_id","trials","successes","evidence")),
    "robot_compare_models": ("Record measured latency and success rate from an external benchmark.", {"title": S, "latency_ms": N, "trials":{"type":"integer","minimum":1}, "successes":{"type":"integer","minimum":0}, "evidence":S}, ("title","latency_ms","trials","successes","evidence")),
    "robot_learn_from_failure": ("Record a failure, hypothesis and proposed corrective action.", {"title":S,"evidence":S,"hypothesis":S,"next_step":S}, ("title","evidence","hypothesis","next_step")),
    "robot_propose_upgrade": ("Record upgrade proposal, estimated USD cost and expected benefit. No purchasing.", {"title":S,"cost_usd":N,"benefit":S,"evidence":S}, ("title","cost_usd","benefit","evidence")),
    "robot_evaluate_task_cost": ("Calculate estimated task cost from supplied energy, time and wear assumptions.", {"energy_wh":N,"electricity_usd_kwh":N,"minutes":N,"time_usd_hour":N,"wear_usd":N}, ("energy_wh","electricity_usd_kwh","minutes","time_usd_hour","wear_usd")),
    "robot_find_business_opportunity": ("Record a proposed lawful service and evidence; no outreach or contracts.", {"title":S,"benefit":S,"evidence":S,"estimated_revenue_usd":N}, ("title","benefit","evidence","estimated_revenue_usd")),
    "robot_manage_budget": ("Record an unverified income or expense report in a planning ledger; no payment access.", {"title":S,"kind":{"type":"string","enum":["income","expense"]},"amount_usd":N,"evidence":S}, ("title","kind","amount_usd","evidence")),
    "robot_request_approval": ("Create a pending human-review request for a stored record. Cannot grant approval.", {"record_id":S,"reason":S}, ("record_id","reason")),
    "robot_list_development_records": ("List recent development records, optionally filtered by exact tool name.", {"kind":S,"limit":{"type":"integer","minimum":1,"maximum":50}}, ())
}

CATEGORY = {"type":"string","enum":["grasp","perception","navigation","motion","power","communication","software","planning","other"]}
I = {"type":"integer","minimum":1,"maximum":1000000}
Z = {"type":"integer","minimum":0,"maximum":1000000}
LIMIT = {"type":"integer","minimum":1,"maximum":10}
WINDOW = {"type":"integer","minimum":1,"maximum":3600}
DAYS = {"type":"integer","minimum":1,"maximum":365}
DEFINITIONS["robot_learn_from_failure"][1].update({
    "category":CATEGORY,"severity":{"type":"integer","minimum":1,"maximum":5},
    "task":S,"model":S,"skill_version":S,"expected":S,"actual":S,
    "capture_id":S,"artifact_refs":A,"tool_calls":A})
DEFINITIONS.update({
    "robot_capture_failure_context": ("Collect bounded read-only recent logs and battery/host snapshot; save context for linking.", {"title":S,"window_seconds":WINDOW,"artifact_refs":A,"arm_pose_report":S}, ("title",)),
    "robot_find_similar_failures": ("Search past failure reports using lexical overlap, advisory only.", {"query":S,"limit":LIMIT}, ("query",)),
    "robot_analyze_failure_patterns": ("Count and rank reported failure categories in a time window.", {"days":DAYS}, ()),
    "robot_generate_hypothesis": ("Record an agent-generated candidate explanation linked to a failure; not a diagnosis.", {"record_id":S,"hypothesis":S,"evidence":S,"alternative":S}, ("record_id","hypothesis","evidence","alternative")),
    "robot_create_experiment": ("Record a controlled offline experiment plan linked to a failure or hypothesis; never runs it.", {"record_id":S,"title":S,"baseline":S,"candidate":S,"metric":S,"controls":S,"stop_conditions":S}, ("record_id","title","baseline","candidate","metric","controls","stop_conditions")),
    "robot_compare_experiment_results": ("Compute descriptive success-rate difference from supplied trial counts; no safety certification.", {"record_id":S,"baseline_trials":I,"baseline_successes":Z,"candidate_trials":I,"candidate_successes":Z,"evidence":S}, ("record_id","baseline_trials","baseline_successes","candidate_trials","candidate_successes","evidence")),
    "robot_retrieve_experience": ("Before planning, retrieve similar failures, successes and proposed lessons; not movement clearance.", {"query":S,"limit":LIMIT}, ("query",)),
    "robot_record_lesson": ("Record proposed lesson linked to comparison evidence, pending independent review.", {"record_id":S,"title":S,"lesson":S,"evidence":S,"task":S}, ("record_id","title","lesson","evidence")),
    "robot_prioritize_improvements": ("Rank improvement candidates by reported failure severity and frequency.", {"days":DAYS}, ()),
    "robot_record_success": ("Record a successful task with observed outcome and evidence.", {"title":S,"task":S,"outcome":S,"evidence":S,"model":S,"skill_version":S}, ("title","task","outcome","evidence")),
    "robot_get_experience_record": ("Read one stored experience or experiment record by exact ID; untrusted evidence.", {"record_id":S}, ("record_id",))
})

DEFINITIONS.update({
    "robot_before_task": ("Open a tracked task and retrieve advisory experience before planning. Does not authorize execution.", {"task":S,"expected":S,"category":CATEGORY,"model":S,"skill_version":S}, ("task","expected")),
    "robot_after_task": ("Close a tracked task with reported outcome and evidence. Idempotent by task_run_id.", {"task_run_id":S,"outcome":{"type":"string","enum":["success","failure","cancelled","unknown"]},"evidence":S,"severity":{"type":"integer","minimum":1,"maximum":5}}, ("task_run_id","outcome","evidence")),
    "robot_on_idle": ("Check planning-idle eligibility and record advisory opportunities only; no physical action.", {}, ()),
    "robot_list_open_tasks": ("List open task runs for reconciliation after restart.", {}, ())
})

TOOL_SCHEMAS = {name:schema(name,*spec) for name,spec in DEFINITIONS.items()}
