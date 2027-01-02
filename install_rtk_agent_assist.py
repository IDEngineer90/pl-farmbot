"""Extend the existing repaired Hermes role adapter, without new agents/keys.

Default is a dry-run. --apply backs up existing files and updates only the
detour and mission lifecycle schemas/handlers, existing allowlists/manifests and role souls.
No model endpoint, gateway, service, physical config or credential changes.
"""
import argparse
import ast
import datetime
import json
import os
from pathlib import Path
import shutil
import tempfile

import yaml

HERE=Path(__file__).resolve().parent
ROLES={"navigation":["rtk_detour_assist","platform_stop"],
       "robot-operator":["rtk_detour_assist","platform_stop","mission_create","mission_start",
                         "mission_pause","mission_resume"],
       "mission-analyst":["platform_get_status","mission_create","mission_cancel","mission_delete"]}
BEGIN="<!-- rtk-agent-assist-v1 -->"
END="<!-- /rtk-agent-assist-v1 -->"
STAGE=("Stage A: stationary observations only. Use only exposed tools; report unavailable capabilities and actual handler errors. "
       "No physical motion, calibration, delegated execution or service changes.")
BASE=("RTK navigation is executed by the local Python controller, not by the language model. "
      "Use platform_get_status to read rtk_mission, depth zones, run_id, event_seq, detour phase, target, plan and recent events. "
      "Use mission_get_progress to verify the original mission; intermediate detour targets are not task arrivals. "
      "An unavailable bridge or stale status is unknown, not ready. If local_manual_override is true, the human owns the base. "
      "Do not start, resume, replan physical motion or request override release. Report LOCAL_MANUAL_OVERRIDE_ACTIVE to Gamma. "
      "local_direct_recovery is a human-only short-jog mode; camera warnings there are not clearance for autonomy. "
      "No direct drive, calibration, arm motion or service changes.")
ASSIST=("If an active detour genuinely needs help and agent_assist_available is true, call rtk_detour_assist once with the "
        "exact mission_id, run_id, current_index, event_seq from fresh status and preferred_side auto/left/right. "
        "This is a request for a locally validated stop-and-replan, not a move or success. "
        "Do not disrupt a progressing detour. Use platform_stop if unsafe; never retry a stale request, bypass a guard, "
        "or resume HOLD. Report a hold reason and propose inspection or validated scanning for local review.")
PLAN=("On explicit assignment, plan 1..20 actual GPS waypoints in order with reviewed arrival radii. "
      "Read mission_get_progress, then call mission_create with tasks and expected_mission_id exactly as read "
      "(null if deleted). Saving is not execution. Return the actual mission_id to Gamma. Never invent coordinates.")
OPERATOR=("Use mission_start or mission_resume with the exact mission_id only when platform_get_status "
          "shows available local agent_activation for that operation. A rejected activation requires local review. "
          "Use mission_pause with mission_id to stop and retain progress. Confirm stopped status and report it "
          "to Gamma and Mission Analyst before they cancel or delete. Do not cancel/delete mission records. "
          "Never resume from an unsafe hold without fresh local authorization; do not report completion until all original waypoints are verified.")
ANALYST=("Read navigation events and mission progress, record obstacle, plan, rejoin, hold and verified waypoint completion. "
         "Save GPS-only plans and own administrative cancellation/deletion on explicit assignment. "
         "Robot Operator must pause and report stopped status before cancellation or deletion. Read fresh mission/status, "
         "then use mission_cancel with exact mission_id or mission_delete with exact mission_id and confirm_delete true. "
         "Do not issue physical movement or activate/resume missions.")


def fail(condition,message):
    if not condition:
        raise ValueError(message)


def function(text,name):
    return next((ast.get_source_segment(text,n) for n in ast.parse(text).body
                 if isinstance(n,ast.FunctionDef) and n.name==name),None)


def schema_entry(text):
    for n in ast.parse(text).body:
        if isinstance(n,ast.Assign) and any(isinstance(t,ast.Subscript)
           and isinstance(t.value,ast.Name) and t.value.id=="TOOL_SCHEMAS"
           and isinstance(t.slice,ast.Constant) and t.slice.value=="rtk_detour_assist" for t in n.targets):
            return ast.get_source_segment(text,n)
    return None


def scan_priority_changes(source, reference):
    """Patch only existing scan/sequence guards, leaving local toolsets intact."""
    scan=source/"scan_tools.py"
    if not scan.is_file():
        return {}  # scanner is not installed; do not add it
    advanced=source/"advanced_tools.py"
    fail(advanced.is_file(),"scan_tools installed without advanced_tools")
    edits={}
    original=scan.read_text()
    updated=original
    ref=(reference/"scan_tools.py").read_text()
    # Known function-local changes only. Refuse to replace an edited
    # implementation rather than overwriting custom hardware behavior.
    for name,before in (
        ("base",lambda new: new.replace(", *, allow_local_park_release=False","",1)
            .replace('    if status.get("local_manual_override") is not False and not allow_local_park_release:\n'
                     '        raise ValueError("local operator has control; scan interrupted; do not continue")\n',"",1)),
        ("arm_scan_execute",lambda new: new.replace('        if result["success"]:\n'
                 '            base(scan.meta["config"]["camera_serial"], scan.key)\n',"",1)),
        ("arm_scan_release",lambda new: new.replace(", allow_local_park_release=True","")),
    ):
        installed=function(updated,name)
        new=function(ref,name)
        fail(installed and new,"scan priority: missing "+name)
        if installed!=new:
            fail(ast.dump(ast.parse(installed))==ast.dump(ast.parse(before(new))),
                 "custom scan implementation differs; inspect "+name)
            updated=updated.replace(installed,new,1)
    method='    def before_dispatch(self):\n        # Recheck immediately after expensive trajectory validation. The\n        # human\'s base jog does not acquire/wait for this arm worker lock.\n        base(self.meta["config"]["camera_serial"], self.key)\n\n'
    if method not in updated:
        fail("    def before_dispatch(" not in updated and updated.count("    def after_step(self, index):")==1,
             "unexpected scan dispatch implementation")
        updated=updated.replace("    def after_step(self, index):",method+"    def after_step(self, index):",1)
    if updated!=original:
        ast.parse(updated)
        edits[scan]=updated
    original=advanced.read_text()
    updated=original
    guard=function(updated,"_execute_checked")
    fail(guard,"missing existing checked sequence executor")
    old='                raise ValueError("approved scene or trajectory changed")\n            with core._arm_connect_lock:'
    new='                raise ValueError("approved scene or trajectory changed")\n            if scan:\n                scan.before_dispatch()\n            with core._arm_connect_lock:'
    if new not in guard:
        fail(guard.count(old)==1 and "scan.before_dispatch()" not in guard,
             "custom sequence dispatch differs; inspect before modifying")
        updated=updated.replace(guard,guard.replace(old,new,1),1)
    if updated!=original:
        ast.parse(updated)
        edits[advanced]=updated
    return edits


def planned_changes(root,project=HERE):
    source=(root/"plugins"/"rover_control").resolve()
    fail((source/"__init__.py").is_file(),"existing rover_control plugin not found")
    reg=(source/"__init__.py").read_text()
    fail(all(k in reg for k in ("TOOL_SCHEMAS","register_tool","tool_impl")),
         "unexpected rover_control registration; inspect before modifying")
    reference=project/"hermes_plugin"/"rover_control"
    handler=function((reference/"tools.py").read_text(),"rtk_detour_assist")
    schema=schema_entry((reference/"schemas.py").read_text())
    fail(handler and schema,"checkout lacks new assist extension")
    edits=scan_priority_changes(source,reference)
    for f,new,extract in ((source/"tools.py",handler,lambda s:function(s,"rtk_detour_assist")),
                          (source/"schemas.py",schema,schema_entry)):
        old=f.read_text()
        existing=extract(old)
        fail(existing is None or ast.dump(ast.parse(existing))==ast.dump(ast.parse(new)),
             "existing assist implementation differs: "+str(f))
        if existing is None:
            new_text=old.rstrip()+"\n\n"+new+"\n"
            ast.parse(new_text)
            edits[f]=new_text
    tools_file=source/"tools.py"
    schemas_file=source/"schemas.py"
    tools_text=edits.get(tools_file,tools_file.read_text())
    fail(all(function(tools_text,k) for k in ("platform_stop","platform_get_status","_bridge_call","_ok","_error",
              "_control_action","mission_create","mission_start","mission_pause","mission_resume","mission_cancel")),
         "existing platform or lifecycle handlers missing")
    reference_tools=(reference/"tools.py").read_text()
    ref_block=reference_tools[reference_tools.index("def _mission_reply("):reference_tools.index("\ndef mission_get_progress(")].strip()
    marker="# RTK managed GPS mission lifecycle v1"
    if marker in tools_text:
        fail(ref_block in tools_text,"existing lifecycle extension differs; inspect before updating")
    elif function(tools_text,"mission_delete") is not None:
        fail(ref_block in tools_text,"existing mission_delete implementation differs")
    else:
        tools_text=tools_text.rstrip()+"\n\n"+marker+"\n"+ref_block+"\n"
        ast.parse(tools_text)
        edits[tools_file]=tools_text
    # Older installed rover_control guards treated all cancels as physical
    # stop commands. Insert only the scoped administrative case before that
    # legacy branch, retaining existing task/stop locking for other tools.
    guard=function(tools_text,"guarded_handler")
    fail(guard is not None,"existing guarded_handler missing")
    new_guard=function(reference_tools,"guarded_handler")
    guard_marker="        # Scoped RTK cancellation is administrative only."
    guard_boundary='        if name in ("arm_stop","robot_stop","platform_stop","mission_pause","mission_cancel","arm_task_cancel"):'
    guard_patch=new_guard[new_guard.index(guard_marker):new_guard.index(guard_boundary)]
    if guard_patch not in guard:
        fail(guard_marker not in guard and guard_boundary in guard,"unexpected existing mission cancel guard")
        tools_text=tools_text.replace(guard,guard.replace(guard_boundary,guard_patch+guard_boundary,1),1)
        ast.parse(tools_text)
        edits[tools_file]=tools_text
    schema_text=edits.get(schemas_file,schemas_file.read_text())
    ref_schema=(reference/"schemas.py").read_text()
    schema_marker="# GPS mission lifecycle extension."
    extension=ref_schema[ref_schema.index(schema_marker):].strip()
    if schema_marker in schema_text:
        if extension not in schema_text:
            admin_marker="# RTK administrative cancellation v1"
            prior=extension[:extension.index(admin_marker)].strip()
            fail(prior in schema_text and admin_marker not in schema_text,"existing lifecycle schema differs")
            schema_text=schema_text.rstrip()+"\n\n"+extension[extension.index(admin_marker):]+"\n"
            ast.parse(schema_text)
            edits[schemas_file]=schema_text
    else:
        # Existing rover schema dictionary must contain the lifecycle
        # registrations before we append field/description extensions.
        keys={k.value for n in ast.walk(ast.parse(schema_text)) if isinstance(n,ast.Dict)
              for k in n.keys if isinstance(k,ast.Constant) and isinstance(k.value,str)}
        fail(all(k in keys for k in ("mission_create","mission_start","mission_pause","mission_resume","mission_cancel")),
             "existing mission schemas missing; inspect installed plugin")
        schema_text=schema_text.rstrip()+"\n\n"+extension+"\n"
        ast.parse(schema_text)
        edits[schemas_file]=schema_text
    for role,extra in ROLES.items():
        home=root/"profiles"/role
        fail(json.loads((home/".robot-team-real.json").read_text()).get("role")==role,"not a managed profile: "+role)
        adapter=home/"plugins"/"robot-role-tools"
        plan_file=adapter/"role.json"
        plan=json.loads(plan_file.read_text())
        fail(plan.get("role")==role and plan.get("toolset")=="robot_role_tools","unexpected role plan: "+role)
        match=[s for s in plan["sources"] if s["plugin"]=="rover_control"]
        fail(len(match)==1 and Path(match[0]["path"]).resolve()==source,"unexpected rover source: "+role)
        if role=="robot-operator":
            # Remove previous installer-owned administrative grants.
            match[0]["tools"]=[name for name in match[0]["tools"] if name not in ("mission_cancel","mission_delete")]
        for name in extra:
            if name not in match[0]["tools"]:
                match[0]["tools"].append(name)
        declared=[n for s in plan["sources"] for n in s["tools"]]
        fail(len(declared)==len(set(declared)),"duplicate role tools: "+role)
        new_plan=json.dumps(plan,indent=2)+"\n"
        if json.loads(plan_file.read_text())!=plan:
            edits[plan_file]=new_plan
        manifest_file=adapter/"plugin.yaml"
        manifest=yaml.safe_load(manifest_file.read_text())
        fail(manifest.get("name")=="robot-role-tools","unexpected plugin manifest")
        if manifest.get("provides_tools")!=declared:
            manifest["provides_tools"]=declared
            edits[manifest_file]=yaml.safe_dump(manifest,sort_keys=False)
        soul=home/"SOUL.md"
        old=soul.read_text()
        if BEGIN in old and END in old:
            prefix,remainder=old.split(BEGIN,1)
            _,suffix=remainder.split(END,1)
            old=prefix.rstrip()+"\n"+suffix.lstrip("\n")
        else:
            fail(BEGIN not in old and END not in old,"incomplete prior soul update")
        # Replace only the exact baseline observation-only paragraph from
        # the earlier installer. Other user preferences are not rewritten.
        old=old.replace(STAGE,"Use only exposed tools and report actual errors. The bounded RTK exception below does not allow direct movement.")
        if role=="navigation":
            old=old.replace("Do not issue travel requests at this stage.","Do not issue direct travel requests.")
        if role=="mission-analyst":
            old=old.replace("Do not start, edit, or cancel missions.","Do not activate or resume missions; own requested administrative lifecycle.")
            old=old.replace("Do not start or cancel missions; save requested GPS plans only.","Do not activate or resume missions; own requested administrative lifecycle.")
            guidance=PLAN+"\n"+ANALYST
        elif role=="robot-operator":
            guidance=PLAN+"\n"+OPERATOR+"\n"+ASSIST
        else:
            guidance=ASSIST+"\nUse platform_get_status gnss (fix quality, HDOP, satellite count, fix and heading ages) and ask Gamma to obtain a fresh stationary indoor/outdoor/transition/unknown camera assessment from Vision. Neither scene evidence nor a map pose authorizes changing an active controller. If localization becomes invalid, request stop and report evidence; never invent a map-to-GPS alignment."
        amended=old.rstrip()+"\n\n"+BEGIN+"\n"+BASE+"\n"+guidance+"\n"+END+"\n"
        if amended!=soul.read_text():
            edits[soul]=amended
    return edits


def atomic(path,data):
    fd,tmp=tempfile.mkstemp(dir=path.parent,prefix=".rtk-assist-")
    try:
        os.fchmod(fd,path.stat().st_mode&0o777)
        with os.fdopen(fd,"w") as f: f.write(data)
        os.replace(tmp,path)
    finally:
        if os.path.exists(tmp): os.unlink(tmp)


def apply(root,edits):
    if not edits:
        return None
    backup=root/"robot-team-backups"/("rtk-assist-"+datetime.datetime.now().strftime("%Y%m%d-%H%M%S-%f"))
    backup.mkdir(parents=True,mode=0o700)
    for f in edits:
        dest=backup/f.relative_to(root)
        dest.parent.mkdir(parents=True,exist_ok=True)
        shutil.copy2(f,dest);dest.chmod(0o600)
    changed=[]
    try:
        for f,data in edits.items():
            atomic(f,data);changed.append(f)
    except Exception:
        for f in reversed(changed):
            atomic(f,(backup/f.relative_to(root)).read_text())
        raise
    return backup


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--hermes-home",type=Path,default=Path.home()/".hermes")
    p.add_argument("--apply",action="store_true")
    args=p.parse_args()
    root=args.hermes_home.resolve()
    edits=planned_changes(root)
    for path in edits:
        print("Update:",path)
    if args.apply:
        print("Backup:",apply(root,edits) or "no changes")
        print("Restart existing profile sessions when idle; inspect prompt-size and registration.json. No services restarted.")
    else:
        print("Dry-run only; run with --apply to install. All physical enable settings remain unchanged.")


if __name__=="__main__":
    main()
