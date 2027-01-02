"""Extend the existing repaired Hermes role adapter, without new agents/keys.

Default is a dry-run. --apply backs up existing files and updates only the
detour tool schema/handler, the existing allowlists/manifests and role souls.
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
       "robot-operator":["rtk_detour_assist","platform_stop"],
       "mission-analyst":["platform_get_status"]}
BEGIN="<!-- rtk-agent-assist-v1 -->"
END="<!-- /rtk-agent-assist-v1 -->"
STAGE=("Stage A: stationary observations only. Use only exposed tools; report unavailable capabilities and actual handler errors. "
       "No physical motion, calibration, delegated execution or service changes.")
BASE=("RTK navigation is executed by the local Python controller, not by the language model. "
      "Use platform_get_status to read rtk_mission, depth zones, run_id, event_seq, detour phase, target, plan and recent events. "
      "Use mission_get_progress to verify the original mission; intermediate detour targets are not task arrivals. "
      "An unavailable bridge or stale status is unknown, not ready. No direct drive, calibration, arm motion or service changes.")
ASSIST=("If an active detour genuinely needs help and agent_assist_available is true, call rtk_detour_assist once with the "
        "exact mission_id, run_id, current_index, event_seq from fresh status and preferred_side auto/left/right. "
        "This is a request for a locally validated stop-and-replan, not a move or success. "
        "Do not disrupt a progressing detour. Use platform_stop if unsafe; never retry a stale request, bypass a guard, "
        "or resume HOLD. Report a hold reason and propose inspection or validated scanning for local review.")
ANALYST=("Read navigation events and mission progress, record obstacle, plan, rejoin, hold and verified waypoint completion. "
         "Recommend improvements; do not call motion tools or start, cancel or edit missions.")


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
    edits={}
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
    tools_text=(source/"tools.py").read_text()
    fail(all(function(tools_text,k) for k in ("platform_stop","platform_get_status","_bridge_call","_ok","_error")),
         "existing platform handlers missing")
    for role,extra in ROLES.items():
        home=root/"profiles"/role
        fail(json.loads((home/".robot-team-real.json").read_text()).get("role")==role,"not a managed profile: "+role)
        adapter=home/"plugins"/"robot-role-tools"
        plan_file=adapter/"role.json"
        plan=json.loads(plan_file.read_text())
        fail(plan.get("role")==role and plan.get("toolset")=="robot_role_tools","unexpected role plan: "+role)
        match=[s for s in plan["sources"] if s["plugin"]=="rover_control"]
        fail(len(match)==1 and Path(match[0]["path"]).resolve()==source,"unexpected rover source: "+role)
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
        guidance=ANALYST if role=="mission-analyst" else ASSIST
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
