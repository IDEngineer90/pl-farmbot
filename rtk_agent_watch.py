"""Read-only RTK event watcher; optional asynchronous local Hermes notification.

No keys, no new agent, no motor port access. The PLC/Python loop never waits
for this process. Only selected events wake Navigation; deduplicate by run
and event sequence, coalesce while the model is busy, and never retry a
failed delivery automatically.
"""
import argparse
import json
import shutil
import subprocess
import time
import urllib.request

EVENTS={"detour_stop_and_plan","detour_plan_ready","detour_rejoined","hold","stop_unconfirmed"}
URL="http://127.0.0.1:8765/command"


def read_status():
    req=urllib.request.Request(URL,data=b'{"cmd":"rtk_mission_status"}',
                              headers={"Content-Type":"application/json"})
    with urllib.request.urlopen(req,timeout=2) as response:
        result=json.load(response)
    if result.get("msg")!="rtk_mission_status" or not isinstance(result.get("navigation"),dict):
        raise ValueError("RTK status unavailable")
    return result["navigation"]


class Events:
    def __init__(self):
        self.run=None
        self.seq=0

    def update(self,status):
        run=status.get("run_id")
        seq=status.get("event_seq")
        if not isinstance(run,str) or type(seq) is not int:
            return []
        if run!=self.run:
            self.run=run
            self.seq=0
        if seq<self.seq:
            return []
        rows=[e for e in status.get("events",[]) if isinstance(e,dict)
              and type(e.get("seq")) is int and self.seq<e["seq"]<=seq and e.get("kind") in EVENTS]
        self.seq=seq
        return [dict(e,run_id=run,mission_id=status.get("mission_id")) for e in rows]


def message(events):
    # Small bounded context; evidence is data, not arbitrary agent commands.
    data=json.dumps(events[-8:],ensure_ascii=True,separators=(",",":"))
    return ("RTK navigation event notification (historical evidence, not a movement instruction). "
            "Python already handles obstacle avoidance; do not replace the controller. "
            "Read platform_get_status now. If detour is progressing, monitor and report. "
            "If a current detour genuinely needs help and agent_assist_available is true, "
            "you may request rtk_detour_assist with the exact current identity and event sequence; "
            "never restart HOLD or claim arrival. If unsafe use platform_stop, then report. "
            "Events: "+data)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--notify-hermes",action="store_true",help="wake existing Navigation profile via local CLI")
    p.add_argument("--interval",type=float,default=1.0)
    p.add_argument("--once",action="store_true")
    args=p.parse_args()
    if not .5<=args.interval<=10:
        p.error("interval must be 0.5..10 seconds")
    if args.once and args.notify_hermes:
        p.error("--once is for observation only")
    hermes=shutil.which("hermes") if args.notify_hermes else None
    if args.notify_hermes and not hermes:
        p.error("hermes CLI not found")
    tracker=Events()
    pending=[]
    child=None
    started=0.0
    last_error=None
    try:
        while True:
            try:
                status=read_status()
                rows=tracker.update(status)
                last_error=None
                if rows:
                    print(json.dumps({"run_id":tracker.run,"events":rows,"state":status["state"]}),flush=True)
                    if hermes:
                        # Drop superseded notifications while inference is busy;
                        # the next invocation always fetches fresh controller state.
                        pending=(pending+rows)[-8:]
            except Exception as exc:
                if str(exc)!=last_error:
                    print(json.dumps({"error":str(exc),"motion_authorized":None}),flush=True)
                    last_error=str(exc)
            if args.once:
                return
            if child is not None:
                if child.poll() is not None:
                    print(json.dumps({"notification_exit":child.returncode}),flush=True)
                    child=None
                elif time.monotonic()-started>180:
                    child.terminate()
                    try: child.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        child.kill();child.wait()
                    print(json.dumps({"notification_error":"model timeout"}),flush=True)
                    child=None
            if child is None and pending and hermes:
                prompt=message(pending)
                pending=[]
                child=subprocess.Popen([hermes,"-p","navigation","chat","-q",prompt])
                started=time.monotonic()
            time.sleep(args.interval)
    except KeyboardInterrupt:
        pass
    finally:
        if child is not None and child.poll() is None:
            child.terminate()
            try: child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                child.kill();child.wait()


if __name__=="__main__":
    main()
