"""Conservative, opt-in joint-space geometric validator.

Checks the entire independent joint-angle box between endpoints, not merely
sampled poses. Requires independently measured, verified geometry and a
fresh complete scene in the arm-base frame. No stock AR4 dimensions are
assumed. Cartesian IK/wrist branch validation is intentionally unavailable.
"""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import time
import numpy as np

VALIDATOR = "local_conservative_joint_box_v1"


def vector(value, n):
    if not isinstance(value, (list, tuple)) or len(value) != n or any(
            type(v) not in (int, float) or not math.isfinite(v) for v in value):
        raise ValueError(f"expected {n} finite numeric values")
    return np.array(value, dtype=float)


def bounds(value):
    if not isinstance(value, list) or len(value) != 2:
        raise ValueError("expected [minimum, maximum] box")
    lo, hi = (vector(v, 3) for v in value)
    if not np.all(lo < hi):
        raise ValueError("invalid box bounds")
    return lo, hi


def intersects(a, b):
    return bool(np.all(a[0] <= b[1]) and np.all(b[0] <= a[1]))


def dh(a, d, alpha, theta):
    c, s, ca, sa = math.cos(theta), math.sin(theta), math.cos(alpha), math.sin(alpha)
    return np.array([[c,-s*ca,s*sa,a*c],[s,c*ca,-c*sa,a*s],
                     [0,sa,ca,d],[0,0,0,1]], dtype=float)


def validate(plan, geometry, scene, defaults_bytes, now=None):
    """Return a conservative pass/fail; never send hardware commands."""
    live_clock = now is None
    now = time.time() if live_clock else now
    if plan["kind"] not in ("saved_position", "joint_sequence", "arm_scan"):
        return {"path_validated": False, "reason": "CARTESIAN_IK_NOT_VALIDATED",
                "validator": VALIDATOR}
    digest = hashlib.sha256(defaults_bytes).hexdigest()
    if (geometry.get("verified") is not True or geometry.get("config_sha256") != digest
            or plan["start"]["config_sha256"] != digest):
        raise ValueError("independently verified geometry matching active arm configuration required")
    age = now - scene.get("timestamp", -1)
    if (scene.get("coverage_verified") is not True or scene.get("frame") != "ar4_base"
            or not 0 <= age <= 5 or scene.get("ext_axes") != plan["start"]["ext_axes"]
            or scene.get("config_sha256") != digest):
        raise ValueError("fresh verified complete scene, matching frame/configuration/carriage required")
    if plan.get("target_ext_axes") != plan["start"]["ext_axes"]:
        raise ValueError("external-axis motion is not supported by this validator")
    rows = geometry.get("dh", [])
    if len(rows) != 6:
        raise ValueError("six verified standard-DH rows required")
    # row: [a_mm,d_mm,alpha_deg,theta_offset_deg,joint_sign]
    rows = [vector(row, 5) for row in rows]
    if any(row[4] not in (-1,1) for row in rows):
        raise ValueError("joint signs must be +/-1")
    capsules = geometry.get("capsules", [])
    if not capsules or len(capsules) > 64:
        raise ValueError("complete reviewed capsule envelope required")
    bodies = []
    for c in capsules:
        link = c.get("link")
        radius = c.get("radius_mm")
        if type(link) is not int or not 0 <= link <= 6 or type(radius) not in (int,float) or not math.isfinite(radius) or radius <= 0:
            raise ValueError("invalid capsule link or radius")
        bodies.append((link, vector(c["a_mm"],3), vector(c["b_mm"],3), radius))
    if set(c[0] for c in bodies) != set(range(7)):
        raise ValueError("capsules must cover base and all six moving links/tools")
    # Explicit reviewed exclusions only, e.g. intended adjacent contact.
    excluded = set()
    for pair in geometry.get("allowed_contact_pairs", []):
        if not isinstance(pair,list) or len(pair)!=2 or any(type(i) is not int or not 0<=i<=6 for i in pair):
            raise ValueError("invalid allowed contact pair")
        excluded.add(tuple(sorted(pair)))
    margin = geometry.get("margin_mm")
    if type(margin) not in (int,float) or not math.isfinite(margin) or margin <= 0:
        raise ValueError("positive reviewed uncertainty margin required")
    workspace = bounds(scene["workspace_mm"])
    obstacles = [bounds(b) for b in scene["obstacles_mm"]]
    if len(obstacles) > 5000:
        raise ValueError("too many scene obstacles")
    defaults = json.loads(defaults_bytes)
    limits = [(-float(defaults[f"J{i}NegLim"]),float(defaults[f"J{i}PosLim"])) for i in range(1,7)]
    if any(not math.isfinite(a) or not math.isfinite(b) or a>=b for a,b in limits):
        raise ValueError("invalid calibrated limits")
    start = vector(plan["start"]["joints"],6)
    targets = plan["waypoints"] if plan["kind"] in ("joint_sequence", "arm_scan") else [plan["target_joints"]]
    if not 1 <= len(targets) <= 20:
        raise ValueError("expected 1-20 waypoints")
    # An upper bound on any distance from any preceding joint axis to any
    # capsule endpoint. Arc length R*angle bounds displacement, even when
    # joints do not progress synchronously. This deliberately overestimates.
    reach = sum(abs(r[0])+abs(r[1]) for r in rows) + max(max(np.linalg.norm(a),np.linalg.norm(b)) for _,a,b,_ in bodies)
    violations = []
    for step, values in enumerate(targets):
        end = vector(values,6)
        if any(not lo<=q<=hi for q,(lo,hi) in zip(start,limits)) or any(not lo<=q<=hi for q,(lo,hi) in zip(end,limits)):
            violations.append({"segment":step+1,"reason":"JOINT_LIMIT"})
            break
        mid = (start+end)/2
        radians = np.radians(np.abs(start-end)/2)
        transforms = [np.eye(4)]
        for row,q in zip(rows,mid):
            a,d,alpha,offset,sign = row
            transforms.append(transforms[-1] @ dh(a,d,math.radians(alpha),math.radians(sign*q+offset)))
        boxes = []
        for link,a,b,r in bodies:
            t = transforms[link]
            pa,pb = (t[:3,:3] @ v + t[:3,3] for v in (a,b))
            inflate = r + margin + reach * float(radians[:link].sum())
            box = (np.minimum(pa,pb)-inflate, np.maximum(pa,pb)+inflate)
            boxes.append((link,box))
            if np.any(box[0]<workspace[0]) or np.any(box[1]>workspace[1]):
                violations.append({"segment":step+1,"link":link,"reason":"OUTSIDE_VERIFIED_WORKSPACE"})
            elif any(intersects(box,o) for o in obstacles):
                violations.append({"segment":step+1,"link":link,"reason":"POSSIBLE_SCENE_COLLISION"})
        for i,(la,a) in enumerate(boxes):
            for lb,b in boxes[i+1:]:
                if la != lb and tuple(sorted((la,lb))) not in excluded and intersects(a,b):
                    violations.append({"segment":step+1,"links":[la,lb],"reason":"POSSIBLE_SELF_COLLISION"})
        if violations:
            break
        start = end
    if live_clock and not 0 <= time.time()-scene["timestamp"] <= 5:
        violations.append({"reason":"SCENE_EXPIRED_DURING_VALIDATION"})
    return {"validator":VALIDATOR, "path_validated":not violations,
            "violations":violations[:30], "scene_sha256":fingerprint({k:v for k,v in scene.items() if k!="timestamp"}),
            "geometry_sha256":fingerprint(geometry),
            "method":"conservative capsule AABBs inflated over independent joint-angle box",
            "note":"Valid only for reviewed geometry, complete fresh scene and fixed carriage. False rejections expected; not a safety-rated interlock."}


def fingerprint(value):
    return hashlib.sha256(json.dumps(value,sort_keys=True,separators=(",",":"),allow_nan=False).encode()).hexdigest()


def load_inputs(project, runtime):
    def load(path):
        return json.loads(path.read_text())
    return (load(Path(project)/"trajectory_geometry.json"),
            load(Path(runtime)/"trajectory_scene.json"),
            (Path(project)/"ar4_v8_defaults.json").read_bytes())


def check_local(plan, project, runtime):
    return validate(plan,*load_inputs(project,runtime))


def main():
    parser=argparse.ArgumentParser(description="Independent local trajectory review. No hardware access.")
    parser.add_argument("plan_id")
    parser.add_argument("--approve",action="store_true",help="Write approval ONLY after operator-reviewed geometry/scene and a passing result")
    args=parser.parse_args()
    project=Path(os.environ.get("ROVER_PROJECT_DIR","."))
    import sys
    sys.path.insert(0,str(project/"hermes_plugin"))
    # Import the filesystem-only module directly, avoiding rover_control __init__
    sys.path.insert(0,str(project/"hermes_plugin"/"rover_control"))
    import operator_store as ops
    plan=ops.load_plan(args.plan_id)
    result=check_local(plan,project,ops.ROOT)
    print(json.dumps(result,indent=2))
    if args.approve and result["path_validated"]:
        with ops.action_lock():
            plan=ops.load_plan(args.plan_id)
            result=check_local(plan,project,ops.ROOT)
            if not result["path_validated"]:
                raise ValueError("validation changed before approval")
            ops.write(ops.plan_path(args.plan_id,"approvals"),
                      {"plan_sha256":plan["plan_sha256"],"path_validated":True,
                       "validator":VALIDATOR,"scene_sha256":result["scene_sha256"],
                       "geometry_sha256":result["geometry_sha256"],"validated_at":time.time()})
    return 0 if result["path_validated"] else 1

if __name__=="__main__":
    raise SystemExit(main())
