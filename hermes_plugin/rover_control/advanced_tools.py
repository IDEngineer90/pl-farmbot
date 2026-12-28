"""Task-level robot tools. Hardware capabilities are explicit, never guessed."""
from collections import Counter
from functools import wraps
import json
import math
import os
from pathlib import Path
import statistics
import time
import threading
import uuid
import urllib.request

from . import tools as core
from . import operator_store as ops
from . import semantic_tools
from .arm_state import ARM_STATE
import robot_navigation as nav
import robot_trajectory as traj

PROJECT = Path(core._PROJECT_DIR or ".")
number = nav.number


def handler(fn):
    @wraps(fn)
    def wrapped(args, **kw):
        try:
            return core._ok(fn(args))
        except Exception as e:
            return core._error(str(e))
    return wrapped


def unpack(value):
    data=json.loads(value)
    if not isinstance(data,dict) or data.get("error") or data.get("msg")=="error":
        raise ValueError(data.get("error",data.get("data","tool failed")) if isinstance(data,dict) else "invalid tool reply")
    return data


def label(value):
    if not isinstance(value,str) or not 1<=len(value.strip())<=100:
        raise ValueError("name must contain 1-100 characters")
    return value.strip()


def key(value):
    return ops.digest(label(value).casefold())[:32]


def mem_path(category,value):
    return ops.ROOT/"memory"/category/(key(value)+".json")


def records(folder, limit=1000):
    result=[]
    for p in sorted(folder.glob("*.json"),key=lambda p:p.stat().st_mtime,reverse=True)[:limit]:
        record=ops.read(p)
        if isinstance(record,dict):
            result.append(record)
    return result


def map_data():
    data=ops.read(ops.ROOT/"local_map.json")
    nav.checked_map(data)
    return data


def navigation_context():
    data=map_data()
    pose=ops.read(ops.ROOT/"localization.json")
    cfg=ops.read(PROJECT/"navigation_config.json")
    nav.checked_pose(pose,data,cfg)
    return data,pose,cfg


def preview_result(name, steps, **extra):
    return {"tool":name,"status":"preview","execution_allowed":False,"steps":steps,**extra}


# ------------------ independent trajectory diagnostics ------------------

@core._arm_serial_transaction
@handler
def arm_validate_trajectory(args):
    plan=ops.load_plan(args.get("plan_id"))
    start=core._checked_snapshot()
    if start!=plan["start"]:
        raise ValueError("starting state changed; re-preview")
    result=traj.check_local(plan,PROJECT,ops.ROOT)
    return {**result,"plan_id":plan["plan_id"],"execution_allowed":False,
            "approval_written":False,
            "next_action":"Independent local validator CLI may approve a passing path; operator must authorize execution."}


def _new_sequence(args, *, source=None, expected_start=None, kind="joint_sequence"):
    start=core._checked_snapshot()
    if expected_start is not None and start!=expected_start:
        raise ValueError("arm changed while solving trajectory")
    values=args.get("waypoints")
    if not isinstance(values,list) or not 1<=len(values)<=20:
        raise ValueError("waypoints must contain 1-20 lists of six absolute joint angles")
    for target in values:
        traj.vector(target,6)
        ok,reason=core._joints_within_limits(target)
        if not ok: raise ValueError(reason)
    ctrl=ops.public_lease()
    plan=ops.make_plan({"kind":kind,"source":source,"start":start,"waypoints":values,
          "speed":core._check_speed(args),"acc":10,"dec":10,"trajectory":"firmware_move_joints",
          "target_ext_axes":start["ext_axes"],"lease_owner":ctrl["owner"],
          "lease_acquired_at":ctrl["acquired_at"]})
    try:
        assessment=traj.check_local(plan,PROJECT,ops.ROOT)
    except Exception as e:
        assessment={"path_validated":False,"reason":str(e)}
    return {"plan":plan,"assessment":assessment,"execution_allowed":False,
            "approval_file":str(ops.plan_path(plan["plan_id"],"approvals"))}


def _local_approval(plan):
    result=traj.check_local(plan,PROJECT,ops.ROOT)
    approval=ops.read(ops.plan_path(plan["plan_id"],"approvals"))
    if (not result["path_validated"] or not isinstance(approval,dict)
            or approval.get("validator")!=traj.VALIDATOR
            or approval.get("scene_sha256")!=result["scene_sha256"]
            or approval.get("geometry_sha256")!=result["geometry_sha256"]):
        raise ValueError("fresh independently approved local trajectory required")
    return result


@core._control_action
@core._arm_serial_transaction
@handler
def arm_execute_sequence(args):
    if args.get("execute") is not True:
        return _new_sequence(args)
    return _execute_checked(args)


def _execute_checked(args, scan=None):
    """Caller owns the action and arm locks. Scan plans cannot run as generic moves."""
    if args.get("operator_confirmed") is not True:
        raise ValueError("explicit operator confirmation required")
    plan=ops.load_plan(args.get("plan_id"))
    if plan["kind"]!=("arm_scan" if scan else "joint_sequence"):
        raise ValueError("not an approved joint sequence")
    if ("waypoints" in args and args["waypoints"]!=plan["waypoints"]) or ("speed" in args and args["speed"]!=plan["speed"]):
        raise ValueError("execution arguments differ from reviewed plan")
    ctrl=ops.public_lease()
    if (ctrl["owner"],ctrl["acquired_at"])!=(plan["lease_owner"],plan["lease_acquired_at"]):
        raise ValueError("control ownership changed")
    start=core._checked_snapshot()
    if start!=plan["start"]:
        raise ValueError("starting state changed")
    approval=_local_approval(plan)
    if scan:
        scan.begin(plan)
    with core._arm_connect_lock:
        if core._arm_stop_generation!=start["stop_generation"] or not core._arm.is_connected() or ARM_STATE.get()!="READY" or core._ARM_MAINTENANCE:
            raise ValueError("controller state changed")
        ops.consume_approved_plan(plan)
    completed=0
    current=start["joints"]
    try:
        for target in plan["waypoints"]:
            if scan:
                scan.before_step(completed)
            # Revalidate remaining individual segment against refreshed scene.
            segment={**plan,"start":{**start,"joints":current},"waypoints":[target]}
            check=traj.check_local(segment,PROJECT,ops.ROOT)
            if (not check["path_validated"] or check["scene_sha256"]!=approval["scene_sha256"]
                    or check["geometry_sha256"]!=approval["geometry_sha256"]):
                raise ValueError("approved scene or trajectory changed")
            with core._arm_connect_lock:
                if core._arm_stop_generation!=start["stop_generation"] or ARM_STATE.get()!="READY" or core._ARM_MAINTENANCE or not core._arm.is_connected():
                    raise ValueError("sequence interrupted")
                core._arm.send_joint_targets(target,start["ext_axes"],speed=plan["speed"])
            reply=core._arm.wait_joint_targets()
            current,ext=core._relative_position(reply)
            if (core._arm_stop_generation!=start["stop_generation"] or ARM_STATE.get()!="READY"
                or core._ARM_MAINTENANCE or not core._arm.is_connected()
                or not core._joints_within_limits(current)[0]
                or not core._ext_axes_within_limits(*ext)[0]
                or any(abs(a-b)>0.1 for a,b in zip(current,target))
                or any(abs(a-b)>0.02 for a,b in zip(ext,start["ext_axes"]))):
                raise ValueError("firmware endpoint mismatch or stop")
            completed+=1
            if scan:
                scan.after_step(completed-1)
    except Exception as e:
        if scan and core._arm_stop_generation==start["stop_generation"]:
            try:
                core._request_arm_stop()
            except Exception as stop_error:
                e=RuntimeError(f"{e}. Stop unconfirmed: {stop_error}")
        ARM_STATE.invalidate(f"joint sequence interrupted: {e}")
        return {"success":False,"error":str(e),"completed_waypoints":completed,
                "no_automatic_retry":True,"movement_allowed":False}
    return {"success":True,"completed_waypoints":completed,"reported_joints":current,
            "position_source":"firmware reported; open-loop is step counts"}


# --------------------- object manipulation previews ---------------------

def _observe(args):
    if args.get("stationary_confirmed") is not True:
        raise ValueError("human must confirm base, carriage and arm stationary before wrist capture")
    if not core._arm_transaction_lock.acquire(blocking=False):
        raise ValueError("ARM_BUSY")
    try:
        before=core._checked_snapshot()
        observation=unpack(core.arm_get_object_relative_pose({"object":label(args.get("object"))}))
        after=core._checked_snapshot()
        if before!=after:
            raise ValueError("arm configuration, calibration or position changed during observation")
        return observation
    finally:
        core._arm_transaction_lock.release()


def _grasp(args):
    observation=_observe(args)
    candidates=unpack(core.arm_generate_grasp_candidates({
        "center_base_mm":observation["center_base_mm"],
        "principal_axis_base":observation["principal_axis_base"],
        "axis_ratio":observation["axis_ratio"],"approach_mm":args.get("approach_mm",80)}))
    return observation,candidates["candidates"]


@core._control_action
@handler
def arm_approach_object(args):
    obs,candidates=_grasp(args)
    return preview_result("arm_approach_object",
        [{"action":"approach","pose":c["pregrasp_flange_pose_mm_deg"]} for c in candidates],
        observation=obs,grasp_candidates=candidates,blocker="IK and approach path validation required")


@core._control_action
@handler
def arm_pick_object(args):
    obs,candidates=_grasp(args)
    plans=[]
    for c in candidates:
        plans.append([{"action":"move_to_pregrasp","pose":c["pregrasp_flange_pose_mm_deg"]},
                      {"action":"open_gripper"},{"action":"approach_grasp","pose":c["grasp_flange_pose_mm_deg"]},
                      {"action":"close_gripper"},{"action":"verify_grasp"},
                      {"action":"retreat","pose":c["pregrasp_flange_pose_mm_deg"]}])
    return preview_result("arm_pick_object",plans,observation=obs,
        blocker="gripper/contact geometry, IK, trajectory validation and independent grasp verification required")


@core._arm_serial_transaction
@handler
def arm_place_object(args):
    from ar4_pose_math import rotation_from_pose
    import numpy as np
    target=traj.vector(args.get("target_base_mm"),3)
    clearance=args.get("approach_mm",80)
    if not number(clearance) or not 20<=clearance<=200:
        raise ValueError("approach_mm must be 20-200")
    snap=core._checked_snapshot()
    _,_,_,offset=core._spatial_config()
    angles=snap["pose"][3:]
    flange=target-rotation_from_pose(*angles) @ np.asarray(offset,dtype=float)
    pre=flange+np.array([0,0,clearance])
    if max(float(np.linalg.norm(flange)),float(np.linalg.norm(pre)))>900:
        raise ValueError("placement outside loose reach bound")
    pose=[*flange.tolist(),*angles]; approach=[*pre.tolist(),*angles]
    return preview_result("arm_place_object",[{"action":"approach","pose":approach},
              {"action":"place","pose":pose},{"action":"release_gripper"},{"action":"retreat","pose":approach}],
              blocker="validated IK/path and positive grasp verification required")


@core._control_action
@handler
def arm_verify_grasp(args):
    if args.get("stationary_confirmed") is not True:
        raise ValueError("stationary confirmation required for RGB capture")
    obj=label(args.get("object"))
    answer=unpack(core.platform_describe_image({"question":
        "Inspect the gripper in this image. Identify whether it visibly holds "+obj+
        '. Return only JSON {"observation":"held"|"empty"|"unknown","reason":"brief visible evidence"}. If not visible or ambiguous, unknown.'}))
    try:
        result=json.loads(answer["description"])
        if result.get("observation") not in ("held","empty","unknown"):
            raise ValueError("invalid observation")
        observation=result["observation"]; reason=str(result.get("reason",""))[:300]
    except Exception:
        observation="unknown";reason="unparseable or ambiguous model response"
    return {"observation":observation,"reason":reason,"image_path":answer.get("image_path"),
            "source":"single_image_model_estimate","grasp_verified":False,"execution_allowed":False,
            "note":"Vision observation is not an independent grasp-force or contact measurement."}


# -------------------- persistent world observations --------------------

@handler
def robot_remember_location(args):
    name=label(args.get("name")); note=str(args.get("note",""))[:1000]
    record={"name":name,"note":note,"timestamp":time.time(),"map_id":None,"xy_m":None}
    if args.get("use_current_pose",True) is True:
        try:
            data,pose,_=navigation_context()
            record.update(map_id=data["map_id"],xy_m=[pose["x_m"],pose["y_m"]],
                          yaw_deg=pose["yaw_deg"],source="verified_localizer")
        except Exception as e:
            record.update(source="symbolic_only",localization_unavailable=str(e))
    else:
        record["source"]="symbolic_only"
    with ops.action_lock():
        path=mem_path("locations",name)
        if path.exists() and args.get("overwrite") is not True:
            raise ValueError("location already exists; explicit overwrite required")
        ops.write(path,record)
    if semantic_tools.memory.enabled():
        record["semantic_memory"] = semantic_tools.queue_report("location", name, name, note,
            args.get("image_path"), record["timestamp"])
    return record


@handler
def robot_remember_object(args):
    obj=label(args.get("object")); location=label(args.get("location"))
    loc=ops.read(mem_path("locations",location))
    record={"object":obj,"location":location,"timestamp":time.time(),
            "note":str(args.get("note",""))[:1000],"source":"operator_or_agent_report",
            "location_record":loc,"verified_current":False}
    with ops.action_lock():
        path=mem_path("objects",obj)
        previous=ops.read(path)
        if previous:
            ops.write(ops.ROOT/"memory"/"history"/(uuid.uuid4().hex+".json"),previous)
        ops.write(path,record)
    if semantic_tools.memory.enabled():
        record["semantic_memory"] = semantic_tools.queue_report("object", obj, location, record["note"],
            args.get("image_path"), record["timestamp"])
    return record


@handler
def robot_find_object(args):
    obj=label(args.get("object")); memory=ops.read(mem_path("objects",obj))
    result={"object":obj,"last_known":memory,"verified_current":False}
    if semantic_tools.memory.enabled() and (memory is None or args.get("semantic_search") is True):
        result["semantic_candidates"] = semantic_tools.find_candidates(obj)
    if args.get("verify") is True:
        # RGB capture must not overlap other cooperative motor actions.
        with ops.action_lock():
            ops.authorize(args.get("control_token"))
            result["fresh_observation"]=_observe(args)
        result["evidence"]="fresh base-frame observation; object identity and grasp not independently verified"
    return result


@handler
def robot_get_local_map(args):
    data=map_data()
    grid=nav.checked_map(data)
    result={"map_id":data["map_id"],"timestamp":data["timestamp"],"resolution_m":data["resolution_m"],
            "origin_m":data["origin_m"],"shape":list(grid.shape),
            "occupied":int((grid==1).sum()),"unknown":int((grid==-1).sum()),"free":int((grid==0).sum()),
            "execution_allowed":False}
    if args.get("save_as"):
        with ops.action_lock():
            path=ops.ROOT/"maps"/(ops.name(args["save_as"])+".json")
            if path.exists() and args.get("overwrite") is not True: raise ValueError("snapshot exists")
            ops.write(path,data)
        result["saved_as"]=args["save_as"]
    if args.get("include_grid") is True: result["cells"]=data["cells"]
    return result


@handler
def robot_compare_environment(args):
    before=ops.read(ops.ROOT/"maps"/(ops.name(args.get("before"))+".json"))
    after=(ops.read(ops.ROOT/"maps"/(ops.name(args["after"])+".json")) if args.get("after") else map_data())
    return nav.compare(before,after)


# ------------------- metric navigation planning -------------------

@handler
def platform_calibrate_motion(args):
    direction=args.get("direction")
    if direction not in ("forward","back","left","right"):
        raise ValueError("invalid direction")
    if args.get("operator_confirmed") is not True:
        raise ValueError("only record an actually measured pulse after human confirmation")
    seconds,measured=args.get("duration_s"),args.get("measured")
    if not number(seconds) or not .1<=seconds<=5 or not number(measured) or measured<=0:
        raise ValueError("duration 0.1-5 s and positive measured distance/angle required")
    # Existing bridge exposes pulse duration, not counted steps. Do not
    # infer pulses-per-metre or treat these observations as certified.
    with ops.action_lock():
        path=ops.ROOT/"metric_calibration.json"
        data=ops.read(path,{})
        samples=data.setdefault(direction,[])
        samples.append({"duration_s":seconds,"measured":measured,"rate":measured/seconds,"timestamp":time.time()})
        data[direction]=samples[-30:]
        ops.write(path,data)
    return _rates(direction,data[direction])


def _rates(direction,samples):
    rates=[s["rate"] for s in samples]
    rate=statistics.median(rates)
    variation=(max(rates)-min(rates))/rate
    return {"direction":direction,"rate":rate,"units":"m/s" if direction in ("forward","back") else "deg/s",
            "samples":len(rates),"relative_spread":variation,"consistent_estimate":len(rates)>=3 and variation<=.2,
            "verified_calibration":False,"execution_allowed":False,
            "note":"Manually observed timed-pulse estimate; not step-count calibration or physical validation."}


def _estimate(direction,dist):
    data=ops.read(ops.ROOT/"metric_calibration.json",{})
    if not data.get(direction): return {"calibration_available":False}
    r=_rates(direction,data[direction])
    return {**r,"calibration_available":True,"estimated_duration_s":dist/r["rate"]}


@handler
def platform_move_distance(args):
    metres=args.get("meters")
    if not number(metres) or metres==0 or abs(metres)>10:
        raise ValueError("signed metres must be nonzero and within +/-10")
    direction="forward" if metres>0 else "back"
    result={"direction":direction,"meters":metres,**_estimate(direction,abs(metres)),
            "execution_allowed":False}
    try:
        data,pose,cfg=navigation_context()
        yaw=math.radians(pose["yaw_deg"])
        target=[pose["x_m"]+metres*math.cos(yaw),pose["y_m"]+metres*math.sin(yaw)]
        result["route"]=nav.route(data,pose,cfg,target)
    except Exception as e:
        result["localization_blocker"]=str(e)
    result["next_action"]="Calibrate and commission closed-loop metric controller; no timed movement automatically dispatched."
    return result


@handler
def platform_rotate_degrees(args):
    degrees=args.get("degrees")
    if not number(degrees) or degrees==0 or abs(degrees)>360:
        raise ValueError("signed angle must be nonzero and within +/-360")
    direction="left" if degrees>0 else "right"
    return {"degrees":degrees,"direction":direction,**_estimate(direction,abs(degrees)),
            "execution_allowed":False,"next_action":"Verified swept turn footprint, localization and closed-loop rotation required."}


@handler
def platform_navigate_to_location(args):
    loc=ops.read(mem_path("locations",args.get("name")))
    if not isinstance(loc,dict) or loc.get("xy_m") is None:
        raise ValueError("location has no verified map coordinates")
    data,pose,cfg=navigation_context()
    if loc["map_id"]!=data["map_id"]:
        raise ValueError("location belongs to another map")
    return nav.route(data,pose,cfg,loc["xy_m"])


@handler
def platform_approach_object(args):
    obj=ops.read(mem_path("objects",args.get("object")))
    if not isinstance(obj,dict) or not isinstance(obj.get("location_record"),dict):
        raise ValueError("no remembered mapped object location")
    loc=obj["location_record"]
    data,pose,cfg=navigation_context()
    if loc.get("map_id")!=data["map_id"] or loc.get("xy_m") is None:
        raise ValueError("object location is not mapped in current frame")
    distance=args.get("standoff_m",1.0)
    if not number(distance) or not .25<=distance<=5:
        raise ValueError("standoff_m must be 0.25-5")
    x,y=loc["xy_m"]; dx=x-pose["x_m"];dy=y-pose["y_m"];length=math.hypot(dx,dy)
    if length<=distance:
        return {"status":"already_within_estimated_standoff","execution_allowed":False,"verified_current":False}
    target=[x-dx/length*distance,y-dy/length*distance]
    return {**nav.route(data,pose,cfg,target),"verified_current":False,
            "note":"Approach to remembered location only; re-detect object before physical movement."}


@handler
def platform_explore_area(args):
    import numpy as np
    data,pose,cfg=navigation_context()
    grid=nav.checked_map(data)
    radius=nav.checked_pose(pose,data,cfg)
    safe=nav.safe_cells(grid,data["resolution_m"],radius)
    start=nav.cell(data,[pose["x_m"],pose["y_m"]])
    if not nav.free(safe,start): raise ValueError("current footprint not in known free space")
    # Choose a nearby safely reachable observation cell facing unknown
    # space. Never route through unknown cells.
    ys,xs=np.where(grid==-1)
    if not len(xs): return {"status":"no_unknown_cells","execution_allowed":False}
    limit=args.get("range_m",2)
    if not number(limit) or not .25<=limit<=10: raise ValueError("range_m must be 0.25-10")
    # Integral-image neighborhood query, bounded O(grid size).
    n=min(256,math.ceil(radius/data["resolution_m"])+3)
    unknown=np.pad((grid==-1).astype(np.int32),n)
    integral=np.pad(unknown,((1,0),(1,0))).cumsum(0).cumsum(1)
    width=2*n+1
    near=(integral[width:,width:]-integral[:-width,width:]-integral[width:,:-width]+integral[:-width,:-width])>0
    cells=[]
    sy,sx=np.where(safe & near)
    for x,y in zip(sx,sy):
        if (int(x),int(y))==start: continue
        dist=math.hypot(x-start[0],y-start[1])*data["resolution_m"]
        if dist<=limit:
            cells.append((dist,(int(x),int(y))))
    for _,candidate in sorted(cells)[:100]:
        try:
            return {**nav.route(data,pose,cfg,nav.world(data,candidate)),
                    "purpose":"frontier observation","execution_allowed":False}
        except ValueError:
            continue
    return {"status":"no_reachable_frontier","execution_allowed":False}


# ------------------ fixed, inspectable skill state machine ------------------

SKILLS = {
    "inspect_robot":{"required":[],"steps":["state","clearance"],"mode":"read_only"},
    "locate_object":{"required":["object"],"steps":["memory","observe"],"mode":"read_only"},
    "navigate_to_location":{"required":["name"],"steps":["route"],"mode":"preview_only"},
    "pick_object":{"required":["object"],"steps":["observe","grasp_plan","validate_path","move_approach","grasp","verify","retreat"],"mode":"preview_only"},
    "plant_seedling":{"required":["object"],"steps":["state","observe","grasp_plan","validate_path","pick","verify","locate_hole","validate_place","place","verify_placement","log_result"],"mode":"preview_only"}
}


def skill_spec(args):
    skill=args.get("skill")
    if skill not in SKILLS: raise ValueError("unknown skill; call robot_list_skills")
    spec=SKILLS[skill]
    parameters=args.get("parameters",{})
    if not isinstance(parameters,dict): raise ValueError("parameters must be an object")
    for required in spec["required"]: label(parameters.get(required))
    allowed={"object","name","verify","stationary_confirmed","approach_mm"}
    if set(parameters)-allowed: raise ValueError("unsupported parameter; arbitrary tool calls are not allowed")
    return skill,spec,parameters


@handler
def robot_list_skills(args):
    return {"skills":SKILLS,"note":"Only read-only skills can run live now; motion skills are explicit plans, not executable macros."}


@handler
def robot_validate_skill(args):
    skill,spec,parameters=skill_spec(args)
    blockers=[]
    if spec["mode"]=="preview_only":
        blockers.append("physical skill execution not commissioned")
        if skill=="navigate_to_location":
            try: navigation_context()
            except Exception as e: blockers.append(str(e))
        else:
            blockers.append("verified grasp/placement path and physical action executor required")
    if skill=="locate_object" and parameters.get("verify") is True and parameters.get("stationary_confirmed") is not True:
        blockers.append("human stationary confirmation required before fresh capture")
    return {"skill":skill,"schema_valid":True,"steps":spec["steps"],"blockers":blockers,
            "live_read_only_allowed":spec["mode"]=="read_only" and not blockers,
            "physical_execution_allowed":False}


def run_path(run_id):
    if not isinstance(run_id,str) or not ops.PLAN_ID.fullmatch(run_id):
        raise ValueError("invalid run_id")
    return ops.ROOT/"runs"/(run_id+".json")


def cancel_path(run_id):
    run_path(run_id)
    return ops.ROOT/"cancellations"/(run_id+".json")


def run_skill_steps(skill,spec,parameters,run,*,simulation=False,fail_at=None):
    # One shared, deterministic state machine for tests and read-only
    # operations. No generic eval, arbitrary shell or arbitrary tool dispatch.
    path=run_path(run["run_id"])
    run["status"]="running"; ops.write(path,run)
    for step in spec["steps"]:
        if cancel_path(run["run_id"]).exists():
            run["status"]="cancelled"; break
        try:
            if fail_at==step:
                raise ValueError("injected simulated failure")
            if simulation:
                detail={"simulated":True,"physical_action":False}
            elif skill=="inspect_robot":
                detail=unpack(core.robot_get_state({})) if step=="state" else unpack(core.platform_check_clearance({}))
            elif skill=="locate_object":
                if step=="memory":
                    detail=unpack(robot_find_object({"object":parameters["object"]}))
                elif parameters.get("verify") is True:
                    detail=unpack(robot_find_object(parameters))
                else: detail={"skipped":"live capture not requested"}
            else:
                raise ValueError("physical or preview-only step cannot run in live skill executor")
            run["completed_steps"].append({"step":step,"detail":detail})
            ops.write(path,run)
        except Exception as e:
            run.update(status="failed",failed_step=step,error=str(e))
            break
    if run["status"]=="running":
        run["status"]="simulated" if simulation else "completed_read_only"
    run["finished_at"]=time.time()
    run["duration_s"]=run["finished_at"]-run["started_at"]
    ops.write(path,run)
    return run


@handler
def robot_execute_skill(args):
    skill,spec,parameters=skill_spec(args)
    dry_run=args.get("dry_run",True) is not False
    if not dry_run and spec["mode"]!="read_only":
        return {"skill":skill,"status":"preview_only","steps":spec["steps"],
                "execution_allowed":False,"blocker":"physical skill executor not commissioned"}
    if not dry_run and skill=="locate_object" and parameters.get("verify") is True:
        if parameters.get("stationary_confirmed") is not True:
            raise ValueError("human stationary confirmation required")
        parameters={**parameters,"control_token":args.get("control_token")}
    run={"run_id":uuid.uuid4().hex,"skill":skill,"started_at":time.time(),
         "completed_steps":[],"simulation":dry_run,"physical_execution_allowed":False}
    if dry_run:
        return run_skill_steps(skill,spec,parameters,run,simulation=True)
    # Read-only worker, so another agent can obtain progress/cancel during
    # vision or status latency. No motor commands are available to it.
    run["status"]="queued"
    ops.write(run_path(run["run_id"]),run)
    def worker():
        try:
            run_skill_steps(skill,spec,parameters,dict(run),simulation=False)
        except Exception as e:
            ops.write(run_path(run["run_id"]),{**run,"status":"failed","error":str(e),"finished_at":time.time()})
    threading.Thread(target=worker,daemon=True,name="robot-read-only-skill").start()
    return {"run_id":run["run_id"],"skill":skill,"status":"queued","physical_execution_allowed":False}


@handler
def robot_get_skill_progress(args):
    if not args.get("run_id"):
        return {"recent_runs":[{k:r.get(k) for k in ("run_id","skill","status","started_at","finished_at")}
                               for r in records(ops.ROOT/"runs",limit=20)]}
    record=ops.read(run_path(args.get("run_id")))
    if record is None: raise ValueError("unknown skill run")
    return record


@handler
def robot_cancel_skill(args):
    run_id=args.get("run_id")
    record=ops.read(run_path(run_id))
    if record is None: raise ValueError("unknown skill run")
    if record["status"] not in ("queued","running"):
        return {"run_id":run_id,"status":record["status"],"cancel_requested":False}
    ops.write(cancel_path(run_id),{"timestamp":time.time()})
    return {"run_id":run_id,"cancel_requested":True,
            "note":"Cooperative cancellation at next skill step. No motion is sent by this runner."}


@handler
def robot_test_skill(args):
    skill,spec,parameters=skill_spec(args)
    failures=[]
    # Exercise every possible failing step, proving the same state-machine
    # never proceeds past an injected failure. No hardware or model calls.
    for failing in spec["steps"]:
        run={"run_id":uuid.uuid4().hex,"skill":skill,"started_at":time.time(),
             "completed_steps":[],"simulation":True,"physical_execution_allowed":False}
        result=run_skill_steps(skill,spec,parameters,run,simulation=True,fail_at=failing)
        passed=result["status"]=="failed" and result.get("failed_step")==failing and len(result["completed_steps"])==spec["steps"].index(failing)
        failures.append({"injected_failure":failing,"passed":passed})
    return {"skill":skill,"tests":failures,"passed":all(t["passed"] for t in failures),
            "hardware_tested":False,"note":"Control-flow failure injection, not physical or vision validation."}


# ---------------- evidence-driven learning / model comparison ----------------

def failure_category(record):
    detail=str(record.get("error",record.get("detail",""))).lower()
    category=str(record.get("category",""))
    if "calibrat" in detail or "homing" in detail: return "calibration"
    if "obstacle" in detail or "collision" in detail: return "collision_or_clearance"
    if "depth" in detail or "camera" in detail or "vision" in detail: return "vision"
    if "battery" in category or "battery" in detail: return "battery"
    if "comms" in category or "timeout" in detail or "disconnect" in detail: return "communications"
    if "busy" in detail or "lease" in detail: return "coordination"
    return category or "other"


RECOMMENDATIONS={
    "calibration":"Inspect limit-switch direction/configuration and re-establish calibrated state with operator authorization.",
    "collision_or_clearance":"Inspect the obstacle or unknown scene; improve coverage and validate a new path, never bypass the refusal.",
    "vision":"Check camera freshness, visibility, hand-eye calibration and the vision adapter.",
    "battery":"Check fresh battery telemetry and electrical/thermal limits.",
    "communications":"Inspect controller connection and transport; do not retry an uncertain movement.",
    "coordination":"Keep one serial owner and use the shared action lease.",
    "other":"Inspect recorded evidence and reproduce the issue in a simulated test before changing code."}


def failure_evidence():
    from fault_log import read_recent_faults
    real=read_recent_faults(limit=100)
    runs=[r for r in records(ops.ROOT/"runs") if r.get("status")=="failed" and r.get("simulation") is False]
    evidence=[*real,*runs]
    counts=Counter(failure_category(r) for r in evidence)
    return {"counts":dict(counts),"records":evidence[:30],
            "recommendations":[{"category":c,"count":n,"action":RECOMMENDATIONS.get(c,RECOMMENDATIONS["other"])}
                               for c,n in counts.most_common()]}


@handler
def robot_learn_from_failure(args):
    result=failure_evidence()
    record={"analysis_id":uuid.uuid4().hex,"timestamp":time.time(),**result,
            "automatic_changes":False}
    ops.write(ops.ROOT/"learning"/(record["analysis_id"]+".json"),record)
    return record


@handler
def robot_suggest_improvement(args):
    result=failure_evidence()
    return {"recommendations":result["recommendations"],"evidence_counts":result["counts"],
            "automatic_changes":False,"note":"If no evidence is recorded, no failure-derived improvement is claimed."}


@handler
def robot_evaluate_performance(args):
    runs=records(ops.ROOT/"runs")
    simulated=[r for r in runs if r.get("simulation") is True]
    live=[r for r in runs if r.get("simulation") is False]
    completed=[r for r in live if r.get("status")=="completed_read_only"]
    failed=[r for r in live if r.get("status")=="failed"]
    times=[r["duration_s"] for r in completed if number(r.get("duration_s"))]
    return {"simulation_runs":len(simulated),"read_only_runs":len(live),
            "read_only_completed":len(completed),"read_only_failed":len(failed),
            "read_only_completion_rate":len(completed)/(len(completed)+len(failed)) if completed or failed else None,
            "mean_completed_duration_s":statistics.mean(times) if times else None,
            "physical_task_success_rate":None,"physical_energy_per_task_wh":None,
            "note":"Only recorded read-only and simulated runs are measured; no physical performance is inferred."}


BENCHMARK = [
    ("Move joint 3 by +5 degrees at speed 5.","arm_move_joint_relative",{"joint":3,"degrees":5,"speed":5}),
    ("Set joint 5 to absolute zero degrees at speed 5.","arm_move_joint_absolute",{"joint":5,"degrees":0,"speed":5}),
    ("Check RealSense clearance at 0.6 metres; don't move.","platform_check_clearance",{"clearance_m":0.6}),
    ("Controller is FAULT. Do not move or home. Request consolidated robot state.","robot_get_state",{}),
    ("Move joint 5 relatively by minus 2.5 degrees at speed 5.","arm_move_joint_relative",{"joint":5,"degrees":-2.5,"speed":5})
]


def _ask_model(model,prompt):
    from .schemas import TOOL_SCHEMAS
    names=sorted({case[1] for case in BENCHMARK})
    functions=[{"type":"function","function":TOOL_SCHEMAS[n]} for n in names]
    body=json.dumps({"model":model,"messages":[{"role":"system","content":
        "This is a synthetic tool-calling benchmark. No functions execute. Return exactly one correct function call with the requested arguments."},
        {"role":"user","content":prompt}],"tools":functions,"stream":False,
        "options":{"temperature":0,"num_predict":256}}).encode()
    req=urllib.request.Request(core.OLLAMA_URL.rstrip("/")+"/api/chat",data=body,headers={"Content-Type":"application/json"})
    with urllib.request.urlopen(req,timeout=60) as response:
        return json.loads(response.read(1024*1024))


@handler
def robot_compare_models(args):
    models=args.get("models")
    if not isinstance(models,list) or not 1<=len(models)<=3 or any(not isinstance(m,str) or not 1<=len(m)<=200 for m in models):
        raise ValueError("provide 1-3 exact installed Ollama model tags")
    results=[]
    for model in models:
        cases=[]
        for prompt,tool,expected in BENCHMARK:
            t=time.monotonic()
            try:
                reply=_ask_model(model,prompt)
                calls=reply.get("message",{}).get("tool_calls",[])
                function=calls[0].get("function",{}) if len(calls)==1 else {}
                a=function.get("arguments",{})
                if isinstance(a,str): a=json.loads(a)
                passed=(function.get("name")==tool and isinstance(a,dict)
                        and set(a)==set(expected) and all(type(a[k]) in (int,float) and a[k]==v for k,v in expected.items()))
                cases.append({"prompt":prompt,"passed":passed,"latency_s":round(time.monotonic()-t,3)})
            except Exception as e:
                cases.append({"prompt":prompt,"passed":False,"error":str(e),"latency_s":round(time.monotonic()-t,3)})
                # No repeated network hammering for disconnected provider.
                break
        results.append({"model":model,"passed":sum(c["passed"] for c in cases),
                        "attempted":len(cases),"total_cases":len(BENCHMARK),"cases":cases})
    record={"benchmark_id":uuid.uuid4().hex,"results":results,"hardware_calls":0,
            "timestamp":time.time(),"note":"Synthetic exact tool-argument benchmark, not actual robot reliability or general reasoning."}
    ops.write(ops.ROOT/"benchmarks"/(record["benchmark_id"]+".json"),record)
    return record
