"""Local human review of an exact GPS navigation plan (never run by the agent)."""
import argparse
import os
from pathlib import Path
import sys
import time

from hybrid_navigation import checked_config, inside_fence, distance
from autonomy_envelope import check_config

sys.path.insert(0, str(Path(__file__).resolve().parent / "hermes_plugin" / "rover_control"))
import operator_store as ops


def review(plan_id, expected):
    project = Path(os.getenv("ROVER_PROJECT_DIR", "."))
    with ops.action_lock():
        plan = ops.load_plan(plan_id)
        cfg = checked_config(ops.read(project / "gnss_navigation_config.json"))
        env = ops.read(project / "autonomy_envelope.json")
        check_config(env, time.time())
        if (plan.get("kind") != "gps_navigation" or plan["plan_sha256"] != expected
                or plan["gps_config"] != cfg or plan["envelope"] != env
                or not ops.lease() or ops.digest(ops.lease()) != plan["lease_digest"]
                or not inside_fence(plan["start"], cfg) or not inside_fence(plan["goal"], cfg)
                or distance(plan["start"], plan["goal"]) > env["max_distance_m"]):
            raise ValueError("GPS plan, lease, fence or configuration changed")
        print("Start:", plan["start"], "Goal:", plan["goal"], "Surveyed fallback:", plan.get("fallback_goal"))
        print("Review the physical route, outdoor depth coverage, arm park, measured heading, stopping margin and fence.")
        if input("Type AUTHORIZE GPS to approve this exact plan: ") != "AUTHORIZE GPS":
            raise PermissionError("not approved")
        ops.write(ops.plan_path(plan_id, "gps_navigation_grants"),
                  {"plan_sha256": expected, "reviewed_at": time.time()})


if __name__ == "__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("plan_id")
    parser.add_argument("plan_sha256")
    a=parser.parse_args()
    review(a.plan_id, a.plan_sha256)
