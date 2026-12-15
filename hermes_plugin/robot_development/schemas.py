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
TOOL_SCHEMAS = {name:schema(name,*spec) for name,spec in DEFINITIONS.items()}
