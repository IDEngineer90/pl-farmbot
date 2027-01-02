"""RTK-local detours on a reviewed ENU grid, augmented by live depth.

No motor writer. Unknown cells stay blocked, new obstacles are never cleared
during an authorized run. A reviewed static survey alone cannot detect moving
objects behind the camera; the controlled test-area/turn review is mandatory.
"""
import math
import numpy as np

from robot_navigation import checked_map, safe_cells, cell, world, free, astar
from mapping.clearance import mount

EARTH = 6371000.0


def _need(ok, reason):
    if not ok:
        raise ValueError(reason)


def _num(v, lo, hi):
    return type(v) in (int, float) and math.isfinite(v) and lo <= v <= hi


def enu(origin, point):
    """Local east/north; valid only in the small reviewed test area."""
    lat, lon = origin
    _need(abs(lat) < 85, "DETOUR_POLAR_FRAME_UNSUPPORTED")
    return (EARTH*math.cos(math.radians(lat))*math.radians((point[1]-lon+180)%360-180),
            EARTH*math.radians(point[0]-lat))


def gps(origin, xy):
    lat, lon = origin
    return (lat+math.degrees(xy[1]/EARTH),
            (lon+math.degrees(xy[0]/(EARTH*math.cos(math.radians(lat))))+180)%360-180)


def validate(cfg, p, now):
    _need(isinstance(cfg, dict) and cfg.get("enabled") is True and p.allow_turns,
          "DETOUR_REQUIRES_REVIEWED_TURNS")
    _need(type(cfg.get("allow_agent_assist",False)) is bool,"DETOUR_AGENT_ASSIST_SETTING_INVALID")
    for key in ("survey_verified", "gnss_base_reference_verified", "camera_projection_verified",
                "controlled_area_verified"):
        _need(cfg.get(key) is True, "DETOUR_COMMISSIONING_REQUIRED: "+key)
    for key, lo, hi in (("footprint_radius_m", .1, 4), ("height_m", .15, 4),
                        ("floor_tolerance_m", .005, .05), ("projection_error_m", .05, .75),
                        ("static_projection_error_m", .01, .5), ("max_turn_rate_deg_s", 1, 90),
                        ("max_extra_distance_m", .5, 15), ("max_detour_s", 5, 180)):
        _need(_num(cfg.get(key),lo,hi), "DETOUR_CONFIG_INVALID: "+key)
    _need(cfg["height_m"] > 2*cfg["floor_tolerance_m"], "DETOUR_HEIGHT_INVALID")
    _need(type(cfg.get("max_attempts")) is int and 1 <= cfg["max_attempts"] <= 5,
          "DETOUR_ATTEMPTS_INVALID")
    _need(isinstance(cfg.get("camera_serial"),str) and bool(cfg["camera_serial"]),
          "DETOUR_CAMERA_SERIAL_REQUIRED")
    _need(_num(cfg.get("reviewed_at"), now-86400,now), "DETOUR_SURVEY_REVIEW_EXPIRED")
    _need(cfg["static_projection_error_m"]<=cfg["projection_error_m"],"DETOUR_PROJECTION_ERROR_BUDGET_INVALID")
    _need(isinstance(cfg.get("survey"),dict) and cfg["survey"].get("frame")=="rtk_enu"
          and cfg["survey"].get("gnss_origin")==list(p.origin),
          "DETOUR_SURVEY_FRAME_MISMATCH")
    survey = cfg["survey"]
    # Survey is static and explicitly reviewed with this run; obstacle points
    # added from the live camera have independent frame/pose freshness checks.
    _need(not survey.get("native_session"), "DETOUR_EXPECTS_PROJECTED_SURVEY_NOT_RAW_SLAM")
    grid = checked_map(survey,now=now,fresh=False)
    _need(.10 <= survey["resolution_m"] <= .5, "DETOUR_GRID_RESOLUTION_INVALID")
    _need(now-survey["timestamp"] <= 86400 and survey["timestamp"]<=cfg["reviewed_at"],
          "DETOUR_SURVEY_STALE_OR_UNREVIEWED")
    if "alignment_max_error_m" in survey:
        _need(_num(survey["alignment_max_error_m"],0,cfg["static_projection_error_m"]),
              "DETOUR_SURVEY_ALIGNMENT_ERROR_EXCEEDS_BUDGET")
    r,t=mount(cfg)
    _need(np.linalg.norm(t)<=5, "DETOUR_CAMERA_OFFSET_INVALID")
    enu(p.origin,p.origin)
    return grid,r,t


def project(raw,intr,cfg,scale,serial):
    """Project full depth image into base x-forward/y-left obstacle points.

    The reviewed optical-to-base transform and projection uncertainty must
    cover actual intrinsics, distortion and timing. Floor returns are not
    obstacles; holes/invalid depth never mark the grid free.
    """
    _need(serial==cfg["camera_serial"], "DETOUR_CAMERA_IDENTITY_CHANGED")
    _need(raw is not None and raw.shape==(480,640) and intr is not None
          and len(intr)==4 and all(_num(v,0,2000) for v in intr)
          and min(intr[:2])>0 and _num(scale,.000001,.1), "DETOUR_DEPTH_GEOMETRY_INVALID")
    r,t=mount(cfg)
    fx,fy,cx,cy=intr
    z=raw.astype(np.float32)*scale
    u=(np.arange(640,dtype=np.float32)-cx)/fx
    v=(np.arange(480,dtype=np.float32)[:,None]-cy)/fy
    x,y,h=[(a*u+b*v+c)*z+offset for (a,b,c),offset in zip(r.astype(np.float32),t.astype(np.float32))]
    # Any point above the reviewed floor, below it (drop/uneven terrain),
    # or up to the full parked robot height is conservatively occupied.
    valid=(z>0)&(z<=6)
    hazard=valid & (h <= cfg["height_m"]+cfg["projection_error_m"]) & (abs(h)>cfg["floor_tolerance_m"])
    return np.column_stack((x[hazard],y[hazard]))


def observed(depth,p,now):
    _need(isinstance(depth,dict) and depth.get("fresh") is True
          and depth.get("state") in ("clear","blocked")
          and _num(depth.get("frame_timestamp"),now-.35,now)
          and _num(depth.get("clearance_m"),p.clearance_m,6),
          "DETOUR_DEPTH_UNKNOWN_OR_STALE")
    states=[]
    for k in ("left","center","right"):
        zone=depth.get("zones",{}).get(k,{})
        _need(zone.get("state") in ("clear","blocked") and _num(zone.get("valid_fraction"),.80,1)
              and _num(zone.get("distance_m"),0,6), "DETOUR_DEPTH_COVERAGE_INSUFFICIENT")
        _need(zone["distance_m"] > max(.25,p.stopping_margin_m), "DETOUR_EMERGENCY_CLEARANCE")
        states.append(zone["state"])
    _need(depth["state"]==("blocked" if "blocked" in states else "clear"),"DETOUR_DEPTH_STATE_INCONSISTENT")
    points=depth.get("detour_points")
    _need(isinstance(points,np.ndarray) and points.ndim==2 and points.shape[1]==2
          and len(points)<=640*480 and np.isfinite(points).all(), "DETOUR_OBSERVATION_MISSING")
    _need(depth["state"]!="blocked" or len(points)>0, "DETOUR_OBSTACLE_UNLOCALIZED")
    return points


class Detour:
    def __init__(self,p,now):
        self.p=p
        self.cfg=p.detour
        self.grid,_,_=validate(self.cfg,p,now)
        self.map=self.cfg["survey"]
        # Include full rotating vehicle, positioning, projection, stopping
        # and short-pulse travel uncertainties; square inflation is larger.
        self.radius=self.cfg["footprint_radius_m"]+p.margin+self.cfg["projection_error_m"]
        self.res=self.map["resolution_m"]
        self._safe=None
        self.last_stamp=None
        self.path=[]
        self.active=False
        self.pending=None
        self.started=None
        self.attempts=0
        self.run_attempts=0
        self.assist_requests=0
        self.preferred_side="auto"
        self.assist_pending=False
        self.planned_length_m=None
        self.trigger=None
        self.target=None
        self.last_goal=None
        self.rejoined=0
        self.obstacles=0

    def xy(self,point):
        return enu(self.p.origin,point)

    def safe(self):
        if self._safe is None:
            mask=safe_cells(self.grid,self.res,self.radius)
            h,w=mask.shape
            ox,oy=self.map["origin_m"]
            x=ox+(np.arange(w)+.5)*self.res
            y=oy+(np.arange(h)+.5)*self.res
            # Entire footprint and grid-cell uncertainty must be inside
            # the reviewed geofence, not merely the GNSS antenna.
            mask &= (x[None,:]**2+y[:,None]**2 <
                     (max(0,self.p.radius_m-self.radius-math.sqrt(2)*self.res))**2)
            self._safe=mask
        return self._safe

    def observe(self,pos,heading,fix,depth,now):
        pts=observed(depth,self.p,now)
        stamp=depth["frame_timestamp"]
        pos_skew=abs(stamp-fix["fix_ts"])
        heading_skew=abs(stamp-fix["heading_ts"])
        _need(pos_skew<=.25 and heading_skew<=.25, "DETOUR_POSE_DEPTH_UNSYNCHRONIZED")
        # Bound rotation-induced displacement at the maximum depth range,
        # in addition to calibrated static errors and translational skew.
        timing=self.p.speed_mps*pos_skew+12*math.sin(math.radians(
                   self.cfg["max_turn_rate_deg_s"]*heading_skew)/2)
        _need(self.cfg["static_projection_error_m"]+timing<=self.cfg["projection_error_m"]+1e-9,
              "DETOUR_PROJECTION_TIMING_ERROR_EXCEEDS_BUDGET")
        _need(self.last_stamp is None or stamp>=self.last_stamp, "DETOUR_DEPTH_TIME_REGRESSED")
        if stamp==self.last_stamp:
            return
        self.last_stamp=stamp
        ex,ny=self.xy(pos)
        theta=math.radians(heading)
        x,y=pts[:,0],pts[:,1]
        east=ex+x*math.sin(theta)-y*math.cos(theta)
        north=ny+x*math.cos(theta)+y*math.sin(theta)
        ox,oy=self.map["origin_m"]
        ix=np.floor((east-ox)/self.res).astype(int)
        iy=np.floor((north-oy)/self.res).astype(int)
        ok=(ix>=0)&(ix<self.grid.shape[1])&(iy>=0)&(iy<self.grid.shape[0])
        ix,iy=ix[ok],iy[ok]
        # Obstacles are sticky, including those seen during turns.
        changed=self.grid[iy,ix]!=1
        if changed.any():
            old_count=int((self.grid==1).sum())
            self.grid[iy,ix]=1
            self.obstacles+=int((self.grid==1).sum())-old_count
            self._safe=None
        _need(free(self.safe(),cell(self.map,self.xy(pos))),"DETOUR_CURRENT_SWEEP_NOT_FREE")

    def segment(self,a,b):
        """Conservative grid centreline check; no diagonal corner cutting."""
        safe=self.safe()
        n=max(1,math.ceil(math.dist(a,b)/(self.res/4)))
        if n>4096:
            return False
        prev=None
        for i in range(n+1):
            q=cell(self.map,(a[0]+(b[0]-a[0])*i/n,a[1]+(b[1]-a[1])*i/n))
            if not free(safe,q):
                return False
            if prev and q[0]!=prev[0] and q[1]!=prev[1]:
                if not free(safe,(q[0],prev[1])) or not free(safe,(prev[0],q[1])):
                    return False
            prev=q
        return True

    def reset_goal(self):
        self.preferred_side="auto"
        self.assist_pending=False
        self.path=[]
        self.active=False
        self.pending=None
        self.started=None
        self.attempts=0
        self.trigger=None
        self.target=None
        self.last_goal=None
        self.planned_length_m=None

    def request(self,mono,reason):
        if self.started is None:
            self.started=mono
        self.active=True
        self.pending=mono
        self.path=[]
        self.target=None
        self.trigger=reason

    def can_assist(self):
        return bool(self.cfg.get("allow_agent_assist") is True and self.active
                    and not self.assist_pending and self.run_attempts<self.cfg["max_attempts"]
                    and self.assist_requests<self.cfg["max_attempts"])

    def assist(self,side,mono):
        _need(side in ("auto","left","right") and self.can_assist(), "DETOUR_ASSIST_NOT_AVAILABLE")
        self.assist_requests+=1
        self.preferred_side=side
        self.assist_pending=True
        self.request(mono,"agent_replan")

    def _plan(self,a,b,travel,remaining,mono):
        _need(self.run_attempts<self.cfg["max_attempts"],"DETOUR_ATTEMPTS_EXHAUSTED")
        self.attempts+=1
        self.run_attempts+=1
        # Select continuous safe segments through A*'s known-free cells.
        path,length=self._candidate(a,b,self.preferred_side)
        if self.preferred_side!="auto" and (
                length>math.dist(a,b)+self.cfg["max_extra_distance_m"] or
                travel+length+remaining+self.p.margin>self.p.max_distance_m):
            path,length=self._candidate(a,b,"auto")
            self.preferred_side="auto"
        _need(length<=math.dist(a,b)+self.cfg["max_extra_distance_m"],"DETOUR_EXTRA_DISTANCE_EXCEEDED")
        _need(travel+length+remaining+self.p.margin <= self.p.max_distance_m,
              "DETOUR_DISTANCE_BUDGET_EXCEEDED")
        self.path=path
        self.pending=None
        self.assist_pending=False
        self.planned_length_m=length

    def _candidate(self,a,b,side):
        route=astar(self.safe(),cell(self.map,a),cell(self.map,b),side)
        candidates=[tuple(world(self.map,q)) for q in route[1:]]+[b]
        path=[]
        start=a
        # Linear pass: extend visibility until first blocked segment,
        # then retain the previous reachable cell as a turning point.
        i=0
        while i<len(candidates):
            best=None
            while i<len(candidates) and self.segment(start,candidates[i]):
                best=candidates[i]
                i+=1
            _need(best is not None and math.dist(start,best)>1e-6,"DETOUR_NO_SAFE_SEGMENT")
            path.append(best)
            start=best
        length=sum(math.dist(x,y) for x,y in zip([a]+path,path))
        return path,length

    def next(self,pos,goal,depth,mono,travel,remaining):
        """Return temporary GPS target or None to issue/maintain a stop."""
        a,b=self.xy(pos),self.xy(goal)
        if self.last_goal!=goal:
            self.reset_goal()
            self.last_goal=goal
        if self.active:
            _need(mono-self.started<=self.cfg["max_detour_s"],"DETOUR_TIME_EXPIRED")
        # Rejoin the original GPS leg only with both a verified corridor and
        # clear current sectors. This does not report an arrival.
        direct=self.segment(a,b)
        if direct and depth["state"]=="clear":
            _need(travel+math.dist(a,b)+remaining+self.p.margin<=self.p.max_distance_m,
                  "DETOUR_DISTANCE_BUDGET_EXCEEDED")
            if self.active:
                self.rejoined+=1
                self.reset_goal()
                self.last_goal=goal
            self.target=goal
            return goal
        if not self.active:
            self.request(mono,"obstacle" if depth["state"]=="blocked" else "survey_corridor_blocked")
            return None
        if self.pending is not None:
            if mono-self.pending<.5:
                return None
            self._plan(a,b,travel,remaining,mono)
        # Intermediate positions are internal only; final arrival remains
        # governed by RtkMission's original task and verified GPS epochs.
        while len(self.path)>1 and math.dist(a,self.path[0])<=max(self.res*.45,self.p.position_error_m+.03):
            # Do not cut a corner early unless the next segment is free.
            if not self.segment(a,self.path[1]):
                break
            self.path.pop(0)
        _need(bool(self.path),"DETOUR_PATH_EMPTY")
        if not self.segment(a,self.path[0]):
            self.request(mono,"detour_corridor_changed")
            return None
        remaining_length=sum(math.dist(x,y) for x,y in zip([a]+self.path,self.path))
        _need(travel+remaining_length+remaining+self.p.margin<=self.p.max_distance_m,
              "DETOUR_DISTANCE_BUDGET_EXCEEDED")
        self.target=gps(self.p.origin,self.path[0])
        return self.target

    def status(self):
        return {"enabled":True,"active":self.active,"phase":"settling" if self.pending is not None else
                ("following" if self.active else "direct"),"attempts":self.attempts,
                "run_attempts":self.run_attempts,"rejoined":self.rejoined,"added_obstacle_cells":self.obstacles,
                "trigger":self.trigger,"remaining_local_waypoints":len(self.path),
                "agent_assist_enabled":self.cfg.get("allow_agent_assist",False),
                "agent_assist_available":self.can_assist(),"agent_assist_requests":self.assist_requests,
                "preferred_side":self.preferred_side,
                "planned_length_m":self.planned_length_m,
                "target":list(self.target) if self.target is not None else None}
