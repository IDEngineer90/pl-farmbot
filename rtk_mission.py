"""Hardware-free RTK mission decision logic. PL owns the only motion writer."""
from dataclasses import dataclass
import math
import threading
import uuid
from collections import deque

from mission_tracker import number


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def distance(a, b):
    lat1, lon1 = a
    lat2, lon2 = b
    p, q = map(math.radians, (lat1, lat2))
    d, l = math.radians(lat2-lat1), math.radians(lon2-lon1)
    h = math.sin(d/2)**2 + math.cos(p)*math.cos(q)*math.sin(l/2)**2
    return 2*6371000*math.asin(math.sqrt(max(0, min(1, h))))


def bearing(a, b):
    p, q = map(math.radians, (a[0], b[0]))
    l = math.radians(b[1]-a[1])
    return math.degrees(math.atan2(math.sin(l)*math.cos(q),
          math.cos(p)*math.sin(q)-math.sin(p)*math.cos(q)*math.cos(l))) % 360


def angle(target, heading):
    return (target-heading+180) % 360-180


@dataclass(frozen=True)
class Policy:
    origin: tuple
    radius_m: float
    max_distance_m: float
    max_duration_s: float
    position_error_m: float
    stopping_margin_m: float
    speed_mps: float
    clearance_m: float
    min_soc: float
    heading_qualities: tuple
    heading_offset_deg: float
    turn_sign: int
    allow_turns: bool
    valid_until: float
    detour: dict | None = None
    allow_agent_activation: bool = False

    @classmethod
    def from_dict(cls, p, now):
        require(isinstance(p, dict) and p.get("commissioned") is True
                and p.get("camera_geometry_verified") is True
                and p.get("stationary_arm_secured") is True
                and p.get("auxiliary_isolated") is True
                and p.get("precision_speed_measured") is True
                and p.get("local_stop_tested") is True, "RTK commissioning not complete")
        require(number(p.get("reviewed_at"), now-86400, now)
                and number(p.get("valid_until"), now, now+86400)
                and p["valid_until"] > p["reviewed_at"], "expired local commissioning")
        for k, lo, hi in [
            ("origin_lat",-90,90),("origin_lon",-180,180),("radius_m",1,30),
            ("max_distance_m",1,50),("max_duration_s",5,600),("position_error_m",.02,.25),
            ("stopping_margin_m",.20,2),("speed_mps",.02,.25),("clearance_m",.85,6),
            ("min_soc",20,90),("heading_offset_deg",-180,180)]:
            require(number(p.get(k),lo,hi), "invalid commissioning field: "+k)
        require(p["clearance_m"] >= p["stopping_margin_m"]+.5, "clearance below measured stopping reserve")
        q = p.get("heading_qualities")
        require(isinstance(q,list) and 1<=len(q)<=8
                and all(type(x) is int and 1<=x<=99 for x in q),
                "verify receiver heading quality codes locally")
        require(type(p.get("turn_sign")) is int and p["turn_sign"] in (-1,1),
                "verify physical steering direction")
        require(type(p.get("allow_turns")) is bool, "allow_turns must be explicit")
        if p["allow_turns"]:
            require(p.get("turn_swept_area_verified") is True,
                    "turning requires separately reviewed swept-area coverage")
        detour = p.get("detour")
        require(detour is None or (isinstance(detour,dict) and type(detour.get("enabled")) is bool),
                "detour enable setting must be explicit")
        require(type(p.get("allow_agent_activation",False)) is bool,
                "agent activation setting must be explicit")
        policy = cls((p["origin_lat"],p["origin_lon"]), p["radius_m"], p["max_distance_m"],
                   p["max_duration_s"],p["position_error_m"],p["stopping_margin_m"],
                   p["speed_mps"],p["clearance_m"],p["min_soc"],tuple(q),
                   p["heading_offset_deg"],p["turn_sign"],p["allow_turns"],p["valid_until"],
                   detour if detour and detour["enabled"] else None,p.get("allow_agent_activation",False))
        if policy.detour is not None:
            from rtk_detours import validate
            validate(policy.detour,policy,now)
        return policy

    @property
    def margin(self):
        return self.position_error_m+self.stopping_margin_m+self.speed_mps*.30

    def inside(self, point):
        return distance(self.origin, point)+self.margin < self.radius_m


def fix_check(f, p, now):
    require(isinstance(f,dict) and f.get("fix_quality")==4
            and type(f.get("fix_quality")) is int, "RTK_FIXED_LOST")
    require(number(f.get("lat"),-90,90) and number(f.get("lon"),-180,180)
            and number(f.get("heading_deg"),0,360), "GNSS_POSITION_OR_HEADING_UNKNOWN")
    require(number(f.get("fix_ts"),now-1.0,now) and number(f.get("heading_ts"),now-1.0,now),
            "GNSS_STALE")
    require(isinstance(f.get("fix_epoch"),str) and f["fix_epoch"]
            and isinstance(f.get("heading_epoch"),str) and f["heading_epoch"], "GNSS_EPOCH_UNKNOWN")
    require(type(f.get("heading_quality")) is int and f["heading_quality"] in p.heading_qualities,
            "HEADING_QUALITY_UNVERIFIED")
    require(type(f.get("satellites")) is int and f["satellites"] >= 8
            and number(f.get("hdop"),.01,2.0), "GNSS_QUALITY_DEGRADED")
    return (f["lat"],f["lon"]), (f["heading_deg"]+p.heading_offset_deg)%360


def depth_check(c, p, now):
    require(isinstance(c,dict) and c.get("fresh") is True and c.get("state")=="clear"
            and number(c.get("frame_timestamp"),now-.35,now)
            and number(c.get("clearance_m"),p.clearance_m,6), "DEPTH_BLOCKED_OR_UNKNOWN")
    for key in ("left","center","right"):
        z = c.get("zones",{}).get(key,{})
        require(z.get("state")=="clear" and number(z.get("distance_m"),p.clearance_m,6)
                and number(z.get("valid_fraction"),.80,1), "DEPTH_COVERAGE_INSUFFICIENT")


class RtkMission:
    """Bound to one immutable mission ID and contiguous goto segment."""
    def __init__(self, progress, policy, fix, depth, wall, mono):
        self.p = policy
        position, hdg = fix_check(fix, policy, wall)
        depth_check(depth,policy,wall)
        require(progress.get("mission_status")=="running", "MISSION_NOT_RUNNING")
        require(policy.inside(position), "OUTSIDE_REVIEWED_AREA")
        self.mission_id = progress["mission_id"]
        self.index = progress["current_index"]
        self.tasks = progress["tasks_spec"]
        require(type(self.index) is int and 0<=self.index<len(self.tasks)
                and self.tasks[self.index]["type"]=="goto", "CURRENT_TASK_NOT_GOTO")
        # Review all contiguous waypoints, never execute beyond an action.
        remaining = 0
        prev = position
        for t in self.tasks[self.index:]:
            if t["type"]!="goto":
                break
            point = (t["lat"],t["lon"])
            require(policy.inside(point), "WAYPOINT_OUTSIDE_REVIEWED_AREA")
            require(t["radius_m"]>policy.position_error_m+.05, "ARRIVAL_RADIUS_BELOW_ERROR_BUDGET")
            remaining += distance(prev,point)
            prev = point
        require(remaining+policy.margin<=policy.max_distance_m, "ROUTE_EXCEEDS_DISTANCE_BUDGET")
        self.started = mono
        self.run_id = uuid.uuid4().hex
        self.event_seq = 0
        self.events = deque(maxlen=8)
        self.observed_at = wall
        self.depth_summary = self._depth_summary(depth)
        self.travel = 0.0
        self.last_position = position
        self.travel_anchor = position
        self.last_fix = fix["fix_epoch"]
        self.last_fix_ts = fix["fix_ts"]
        self.state = "NAVIGATING"
        self.reason = None
        self.command = "S"
        self.command_since = mono
        self.command_origin = position
        self.command_heading = None
        self.neutral_until = mono
        self.arrival_samples = []
        self.settle = None
        self.last_arrival = None
        self.detour = None
        if policy.detour is not None:
            from rtk_detours import Detour
            self.detour = Detour(policy,wall)
            self.detour.observe(position,hdg,fix,depth,wall)
            # All waypoints must be inside the surveyed free area.
            from robot_navigation import cell, free
            for task in self.tasks[self.index:]:
                if task["type"]!="goto":
                    break
                point=(task["lat"],task["lon"])
                require(free(self.detour.safe(),cell(self.detour.map,self.detour.xy(point))),
                        "DETOUR_WAYPOINT_NOT_SURVEYED_FREE")
        self._event("run_started",wall)

    @staticmethod
    def _depth_summary(depth):
        if not isinstance(depth,dict):
            return {"state":"unknown"}
        zones={}
        source=depth.get("zones",{})
        if not isinstance(source,dict):
            source={}
        for key in ("left","center","right"):
            z=source.get(key,{})
            d=z.get("distance_m") if isinstance(z,dict) else None
            zones[key]=round(d,2) if number(d,0,6) else None
        stamp=depth.get("frame_timestamp")
        state=depth.get("state")
        return {"state":state if state in ("clear","blocked","unknown") else "unknown",
                "distances_m":zones,"observed_at":stamp if number(stamp,0,1e12) else None}

    def _event(self,kind,wall,reason=None):
        self.event_seq+=1
        record={"seq":self.event_seq,"at":wall,"kind":kind,"index":self.index}
        if reason is not None:
            record["reason"]=str(reason)[:200]
        if kind in ("detour_stop_and_plan","detour_plan_ready","detour_rejoined","hold","agent_replan_requested"):
            record["depth"]=dict(self.depth_summary)
            if self.detour is not None:
                d=self.detour.status()
                record["detour"]={k:d[k] for k in ("phase","target","planned_length_m","run_attempts","preferred_side","remaining_local_waypoints")}
        self.events.append(record)

    def status(self):
        detour=self.detour.status() if self.detour else {"enabled":False}
        if self.state!="NAVIGATING":
            detour["agent_assist_available"]=False
        return {"state":self.state,"reason":self.reason,"mission_id":self.mission_id,
                "run_id":self.run_id,"event_seq":self.event_seq,"events":list(self.events),
                "observed_at":self.observed_at,"depth":self.depth_summary,
                "original_goal":{"lat":self.tasks[self.index]["lat"],"lon":self.tasks[self.index]["lon"]}
                    if self.tasks[self.index]["type"]=="goto" else None,
                "current_index":self.index,"command":self.command,
                "travel_m":round(self.travel,3),"arrival_samples":len(self.arrival_samples),
                "detour":detour}

    def hold(self, reason, state="HOLD"):
        self.state, self.reason, self.command = state, reason, "S"
        return {"code":"S","state":state,"reason":reason}

    def check_assist(self,request,progress,wall,mono):
        require(isinstance(request,dict)
                and request.get("run_id")==self.run_id
                and request.get("mission_id")==self.mission_id
                and type(request.get("current_index")) is int and request["current_index"]==self.index
                and type(request.get("event_seq")) is int and request["event_seq"]==self.event_seq,
                "ASSIST_STALE_RUN_OR_EVENT")
        require(request.get("preferred_side") in ("auto","left","right"),"ASSIST_INVALID_SIDE")
        require(self.state=="NAVIGATING" and self.detour is not None and self.detour.can_assist(),
                "DETOUR_ASSIST_NOT_AVAILABLE")
        require(0<=wall-self.observed_at<=1.0 and wall<=self.p.valid_until
                and 0<=mono-self.started<self.p.max_duration_s,"ASSIST_RUN_STALE_OR_EXPIRED")
        require(progress.get("mission_id")==self.mission_id and progress.get("current_index")==self.index
                and progress.get("mission_status")=="running" and progress.get("tasks_spec")==self.tasks,
                "ASSIST_MISSION_CHANGED")

    def accept_assist(self,request,progress,wall,mono):
        # PL calls only after its stop writer succeeds. No actuator access.
        self.check_assist(request,progress,wall,mono)
        self.detour.assist(request["preferred_side"],mono)
        self.command="S"
        self.neutral_until=mono+.5
        self.observed_at=wall
        self._event("agent_replan_requested",wall,request["preferred_side"])

    def tick(self, progress, fix, depth, wall, mono, interlock=True):
        self.depth_summary=self._depth_summary(depth)
        before=self.detour.status() if self.detour else {}
        old_state=self.state
        result=self._tick(progress,fix,depth,wall,mono,interlock)
        self.observed_at=wall
        if self.detour is not None:
            after=self.detour.status()
            if after["phase"]=="settling" and (before.get("phase")!="settling" or before.get("trigger")!=after["trigger"]):
                self._event("detour_stop_and_plan",wall,after["trigger"])
            if after["run_attempts"]!=before.get("run_attempts") and after["phase"]=="following":
                self._event("detour_plan_ready",wall,after["preferred_side"])
            if after["rejoined"]!=before.get("rejoined"):
                self._event("detour_rejoined",wall)
        if self.state!=old_state:
            if self.state=="HOLD":
                self._event("hold",wall,self.reason)
            elif self.state=="ARRIVED":
                self._event("arrival_evidence_ready",wall)
        return result

    def finalize_status(self,reason,pause,wall,stop_failed=False):
        # Used by PL's local stop/finish path, after the stop write attempt.
        if pause:
            if self.state!="HOLD" or self.reason!=str(reason):
                self._event("hold",wall,reason)
            self.state="HOLD"
            self.reason=str(reason)
        else:
            self._event("segment_finished",wall,reason)
        if stop_failed:
            self._event("stop_unconfirmed",wall,reason)
        self.command="UNKNOWN" if stop_failed else "S"
        self.observed_at=wall

    def _tick(self, progress, fix, depth, wall, mono, interlock=True):
        if self.state not in ("NAVIGATING","VERIFYING"):
            return {"code":"S","state":self.state,"reason":self.reason}
        try:
            require(interlock is True, "LOCAL_INTERLOCK_LOST")
            require(wall<=self.p.valid_until and 0<=mono-self.started<self.p.max_duration_s, "TIME_BUDGET_EXPIRED")
            require(progress.get("mission_id")==self.mission_id, "MISSION_CHANGED")
            require(progress.get("mission_status")=="running", "MISSION_PAUSED_OR_CANCELLED")
            require(progress.get("current_index")==self.index
                    and progress.get("tasks_spec")==self.tasks, "MISSION_TASK_CHANGED")
            t = progress["current_task"]
            require(t and t["type"]=="goto" and t["status"]=="in_progress", "GOTO_TASK_NOT_ACTIVE")
            pos, hdg = fix_check(fix,self.p,wall)
            if self.detour is None:
                depth_check(depth,self.p,wall)
            require(self.p.inside(pos), "OUTSIDE_REVIEWED_AREA")
            new_fix = fix["fix_epoch"]!=self.last_fix
            if new_fix:
                dt = fix["fix_ts"]-self.last_fix_ts
                require(dt>0, "GNSS_TIME_REGRESSED")
                delta = distance(pos,self.last_position)
                require(delta<=self.p.speed_mps*dt+2*self.p.position_error_m+.10, "GNSS_POSITION_JUMP")
                # Avoid counting ordinary stationary RTK jitter as travel.
                travelled = distance(pos,self.travel_anchor)
                if travelled>self.p.position_error_m:
                    self.travel += travelled
                    self.travel_anchor = pos
                self.last_position = pos
                self.last_fix, self.last_fix_ts = fix["fix_epoch"],fix["fix_ts"]
            require(self.travel+self.p.margin<self.p.max_distance_m, "DISTANCE_BUDGET_EXPIRED")
            goal = (t["lat"],t["lon"])
            if self.detour is not None:
                self.detour.observe(pos,hdg,fix,depth,wall)
            d = distance(pos,goal)
            require(self.travel+d+self.p.margin<=self.p.max_distance_m, "REMAINING_ROUTE_EXCEEDS_BUDGET")
            if d+self.p.position_error_m<=t["radius_m"]:
                # Do not count final GPS arrival while perception is blocked.
                depth_check(depth,self.p,wall)
                # Stop first. Count distinct fresh receiver epochs only
                # after settling; repeated control-loop ticks do not count.
                if self.settle is None:
                    self.settle = mono
                    self.arrival_samples = []
                    self.command = "S"
                    self.state = "VERIFYING"
                    self.last_arrival = fix["fix_epoch"]
                elif mono-self.settle>=.5 and new_fix and fix["fix_epoch"]!=self.last_arrival:
                    if self.arrival_samples and distance(pos,self.arrival_samples[0][1])>2*self.p.position_error_m+.05:
                        self.arrival_samples = []
                    self.arrival_samples.append((fix["fix_epoch"],pos))
                    self.last_arrival = fix["fix_epoch"]
                if len(self.arrival_samples)>=3:
                    self.state = "ARRIVED"
                    return {"code":"S","state":"ARRIVED","arrival":{
                        "fix_quality":4,"stationary_command":True,"fix_count":len(self.arrival_samples),
                        "distance_m":d,"lat":pos[0],"lon":pos[1],"observed_at":wall,
                        "fix_epochs":[v[0] for v in self.arrival_samples]}}
                return {"code":"S","state":"VERIFYING","distance_m":d}
            self.state = "NAVIGATING"
            self.settle = None
            self.arrival_samples = []
            steering_goal=goal
            if self.detour is not None:
                # Budget includes remaining contiguous GPS tasks, not just this detour.
                tail=0.0
                previous=goal
                for task in self.tasks[self.index+1:]:
                    if task["type"]!="goto":
                        break
                    point=(task["lat"],task["lon"])
                    tail+=distance(previous,point)
                    previous=point
                steering_goal=self.detour.next(pos,goal,depth,mono,self.travel,tail)
                if steering_goal is None:
                    if self.command!="S":
                        self.neutral_until=mono+.5
                    self.command="S"
                    return {"code":"S","state":"NAVIGATING","reason":"detour_stop_and_plan"}
            err = angle(bearing(pos,steering_goal),hdg)
            code = "F" if abs(err)<=12 else ("R" if err*self.p.turn_sign>0 else "L")
            if code != "F":
                require(self.p.allow_turns,"TURN_REQUIRES_REVIEWED_SWEEP")
            if self.detour is not None and code=="F":
                # A blocked forward sector is never overridden by map planning.
                depth_check(depth,self.p,wall)
                xy=self.detour.xy(pos)
                rad=math.radians(hdg)
                length=self.p.stopping_margin_m+self.p.speed_mps*.30
                projected=(xy[0]+length*math.sin(rad),xy[1]+length*math.cos(rad))
                require(self.detour.segment(xy,projected),"DETOUR_ACTUAL_FORWARD_SWEEP_BLOCKED")
            if self.command!="S" and self.command!=code:
                self.command="S"
                self.neutral_until=mono+.25
                return {"code":"S","state":"NAVIGATING","reason":"direction_change_settle"}
            if mono<self.neutral_until:
                return {"code":"S","state":"NAVIGATING","reason":"direction_change_settle"}
            # An actual turn must change the measured heading in the
            # commanded direction. No blind repeated recovery.
            if self.command==code and mono-self.command_since>=4:
                if code=="F":
                    require(distance(pos,self.command_origin) >= max(.05, self.p.position_error_m),
                            "NO_MEASURED_FORWARD_PROGRESS")
                else:
                    signed = angle(hdg,self.command_heading)*(1 if code=="R" else -1)*self.p.turn_sign
                    require(signed>=3,"TURN_STALLED_OR_WRONG_DIRECTION")
                self.command_since,self.command_origin,self.command_heading = mono,pos,hdg
            elif self.command!=code:
                self.command_since,self.command_origin,self.command_heading = mono,pos,hdg
            self.command = code
            return {"code":code,"state":"NAVIGATING","distance_m":d,"heading_error_deg":err}
        except (ValueError,TypeError,KeyError,OverflowError) as exc:
            return self.hold(str(exc))

    def advance(self, progress):
        """After the tracker atomically saved verified arrival."""
        require(self.state=="ARRIVED" and progress["mission_id"]==self.mission_id,
                "arrival not committed")
        require(progress["tasks"][self.index]["status"]=="done", "tracker did not commit arrival")
        self._event("waypoint_committed",self.observed_at)
        if progress["mission_status"]=="completed":
            return self.hold("mission_complete","COMPLETED")
        require(progress["current_index"]==self.index+1, "unexpected task progression")
        self.index += 1
        if self.detour is not None:
            self.detour.reset_goal()
        if progress["current_task"]["type"]!="goto":
            return self.hold("action_requires_its_own_executor","AWAIT_ACTION")
        self.state,self.command = "NAVIGATING","S"
        self.settle,self.last_arrival = None,None
        self.arrival_samples = []
        return {"code":"S","state":"NAVIGATING"}


class PulseWindow:
    """Independent short motion watchdog; caller shares PL serial RLock."""
    def __init__(self, lock, write, expired, clock, timer_factory=threading.Timer):
        self.lock,self.write,self.expired,self.clock = lock,write,expired,clock
        self.timer_factory = timer_factory
        self.deadline = 0.0
        self.generation = 0
        self.timer = None

    def cancel(self):
        with self.lock:
            self.generation += 1
            if self.timer:
                self.timer.cancel()
            self.timer = None
            self.deadline = 0.0

    def renew(self, code):
        require(code in ("F","L","R"),"invalid RTK command")
        with self.lock:
            if self.timer and self.clock()>=self.deadline:
                self.cancel()
                self.expired("rtk_motion_deadline")
                return False
            self.cancel()
            self.deadline = self.clock()+.30
            generation = self.generation
            self.timer = self.timer_factory(.30,self.expire,args=(generation,))
            self.timer.daemon = True
            self.timer.start()
            try:
                self.write(code)
            except Exception:
                self.cancel()
                self.expired("rtk_serial_write_failed")
                raise
            return True

    def expire(self, generation):
        with self.lock:
            if generation==self.generation and self.timer:
                self.cancel()
                self.expired("rtk_motion_watchdog")
