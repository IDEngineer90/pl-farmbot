"""Run locally on the Pi as the physically present operator. Never run via AI."""
import argparse
import json
import time
from pathlib import Path
from arm_pick_place import approval_digest, atomic_json

def main():
    p=argparse.ArgumentParser()
    p.add_argument("--project",default=str(Path(__file__).resolve().parent))
    a=p.parse_args()
    root=Path(a.project)/"logs"
    task=json.loads((root/"arm_task.json").read_text())
    if task["state"]!="awaiting_approval": raise SystemExit("no stage awaiting approval")
    step=task["steps"][task["index"]]
    digest=approval_digest(task)
    print(json.dumps({"object":task["object"],"start_flange":task["expected_pose"],
                      "carriage":task["ext_axes"],"next_step":step},indent=2))
    print("Confirm actual robot pose, clear complete swept path, fixed base/carriage, physical E-stop and safe grip/release.")
    print("For verify stages, confirm actual physical grasp or placement, not merely a motor ACK.")
    if input("Physically present operator only: type APPROVE to authorize this ONE stage: ")!="APPROVE":
        raise SystemExit("not approved")
    atomic_json(root/"arm_task_approval.json",{"digest":digest,"issued_at":time.time()})
    print("One stage approved for 90 seconds. Call arm_task_step.")
if __name__=="__main__":main()
