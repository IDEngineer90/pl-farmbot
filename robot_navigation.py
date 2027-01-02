"""Deterministic read-only grid route planning for a verified local map.

No motor commands. Unknown cells and map edges are blocked, obstacles are
conservatively inflated by the reviewed circular footprint + pose error.
Map/pose producer (e.g. validated SLAM/odometry) is not included.
"""
import heapq
import math
import time
import numpy as np


def number(x):
    try:
        return type(x) in (float,int) and math.isfinite(x)
    except OverflowError:
        return False


def checked_map(data, now=None, fresh=True, *, provisional=False):
    now=time.time() if now is None else now
    # Provisional parsing is restricted to advisory first-map selection;
    # route() and checked_pose() still require verified localization.
    expected_verified = not provisional
    if not isinstance(data,dict) or data.get("verified") is not expected_verified:
        raise ValueError("provisional survey grid required" if provisional else "verified occupancy map required")
    if not isinstance(data.get("map_id"),str) or not data["map_id"]:
        raise ValueError("map_id required")
    timestamp=data.get("timestamp")
    if not number(timestamp) or not 0<=now-timestamp or (fresh and now-timestamp>5):
        raise ValueError("stale or future occupancy map")
    if data.get("native_session") and fresh:
        if not number(data.get("grid_timestamp")) or not 0<=now-data["grid_timestamp"]<=1.5:
            raise ValueError("stale native grid")
    resolution=data.get("resolution_m")
    origin=data.get("origin_m")
    if not number(resolution) or not 0.01<=resolution<=1 or not isinstance(origin,list) or len(origin)!=2 or not all(map(number,origin)):
        raise ValueError("invalid map resolution/origin")
    cells=data.get("cells")
    if not isinstance(cells,list) or not 1<=len(cells)<=256 or not isinstance(cells[0],list) or not 1<=len(cells[0])<=256:
        raise ValueError("expected grid at most 256x256")
    if any(not isinstance(row,list) or len(row)!=len(cells[0]) or any(type(v) is not int or v not in (-1,0,1) for v in row) for row in cells):
        raise ValueError("grid values must be -1 unknown, 0 free, 1 occupied")
    return np.array(cells,dtype=np.int8)


def checked_pose(pose, map_data, cfg, now=None):
    now=time.time() if now is None else now
    if not isinstance(cfg,dict) or cfg.get("verified") is not True:
        raise ValueError("reviewed footprint/localization configuration required")
    if not isinstance(pose,dict) or pose.get("verified") is not True or pose.get("map_id")!=map_data["map_id"]:
        raise ValueError("verified localization in current map required")
    if pose.get("native_session") or map_data.get("native_session"):
        if (pose.get("tracking_ok") is not True or
            not all(pose.get(k) is not None and pose[k]==map_data.get(k)
                    for k in ("native_session","camera_session","sequence","timestamp","grid_timestamp"))):
            raise ValueError("native map and pose are from different observations")
    stamp=pose.get("timestamp")
    if not number(stamp) or not 0<=now-stamp<=(.5 if pose.get("native_session") else 2):
        raise ValueError("localization stale or missing")
    if not all(number(pose.get(k)) for k in ("x_m","y_m","yaw_deg","position_error_m")):
        raise ValueError("invalid localization pose")
    max_error=cfg.get("max_pose_error_m")
    radius=cfg.get("footprint_radius_m")
    if not number(max_error) or not number(radius) or radius<=0 or max_error<=0 or not 0<=pose["position_error_m"]<=max_error:
        raise ValueError("invalid footprint or excessive localization uncertainty")
    return radius+max_error


def safe_cells(grid, resolution, radius):
    # Integral-image square inflation: overapproximates a circular
    # footprint, also excludes unknown cells and map boundaries.
    n=math.ceil(radius/resolution)+1
    if n>64:
        raise ValueError("footprint too large for map resolution")
    bad=(grid!=0).astype(np.int32)
    padded=np.pad(bad,n,constant_values=1)
    summed=np.pad(padded,((1,0),(1,0))).cumsum(0).cumsum(1)
    w=2*n+1
    return (summed[w:,w:]-summed[:-w,w:]-summed[w:,:-w]+summed[:-w,:-w])==0


def cell(data, xy):
    if not isinstance(xy,(list,tuple)) or len(xy)!=2 or not all(map(number,xy)):
        raise ValueError("expected finite map x/y")
    x,y=xy
    ox,oy=data["origin_m"]
    res=data["resolution_m"]
    result=((x-ox)/res,(y-oy)/res)
    if not all(map(number,result)):
        raise ValueError("coordinate outside numeric range")
    return math.floor(result[0]),math.floor(result[1])


def world(data, xy):
    x,y=xy
    ox,oy=data["origin_m"]
    res=data["resolution_m"]
    return [ox+(x+.5)*res,oy+(y+.5)*res]


def free(safe,p):
    x,y=p
    return 0<=y<safe.shape[0] and 0<=x<safe.shape[1] and bool(safe[y,x])


def astar(safe,start,goal,preferred_side="auto"):
    # Advisory tie/route bias relative to the start-to-goal line. Never
    # changes which cells are traversable; cost is still >= unit distance.
    if preferred_side not in ("auto","left","right"):
        raise ValueError("invalid route side preference")
    gx,gy=goal[0]-start[0],goal[1]-start[1]
    def step_cost(q):
        cross=gx*(q[1]-start[1])-gy*(q[0]-start[0])
        penalized=(preferred_side=="left" and cross<0) or (preferred_side=="right" and cross>0)
        return 2 if penalized else 1
    if not free(safe,start) or not free(safe,goal):
        raise ValueError("start or goal outside conservatively free footprint")
    todo=[(0,0,start)]
    came={start:None}
    costs={start:0}
    while todo:
        _,cost,p=heapq.heappop(todo)
        if cost!=costs[p]:
            continue
        if p==goal:
            path=[]
            while p is not None:
                path.append(p); p=came[p]
            return path[::-1]
        for dx,dy in ((1,0),(-1,0),(0,1),(0,-1)):
            nxt=p[0]+dx,p[1]+dy
            new_cost=cost+step_cost(nxt)
            if not free(safe,nxt) or (nxt in costs and costs[nxt]<=new_cost):
                continue
            costs[nxt]=new_cost
            came[nxt]=p
            heapq.heappush(todo,(new_cost+abs(nxt[0]-goal[0])+abs(nxt[1]-goal[1]),new_cost,nxt))
    raise ValueError("no conservatively free path")


def route(data,pose,cfg,target):
    grid=checked_map(data)
    radius=checked_pose(pose,data,cfg)
    safe=safe_cells(grid,data["resolution_m"],radius)
    path=astar(safe,cell(data,[pose["x_m"],pose["y_m"]]),cell(data,target))
    return {"map_id":data["map_id"],"map_timestamp":data["timestamp"],
            "start_pose":pose,"target_xy_m":target,"waypoints_m":[world(data,p) for p in path],
            "grid_path_length_m":(len(path)-1)*data["resolution_m"],
            "footprint_radius_with_uncertainty_m":radius,
            "collision_checked_on_snapshot":True,"execution_allowed":False,
            "note":"Grid preview only. Needs verified localizer, current scene, arm parked, closed-loop navigation controller and operator approval."}


def compare(a,b):
    ga,gb=checked_map(a,fresh=False),checked_map(b,fresh=False)
    if ga.shape!=gb.shape or any(a[k]!=b[k] for k in ("map_id","resolution_m","origin_m")):
        raise ValueError("map snapshots not aligned")
    appeared=(ga==0)&(gb==1); disappeared=(ga==1)&(gb==0)
    def positions(mask):
        ys,xs=np.where(mask)
        return [world(b,[int(x),int(y)]) for y,x in zip(ys[:100],xs[:100])]
    return {"newly_occupied_count":int(appeared.sum()),"newly_free_count":int(disappeared.sum()),
            "newly_occupied_examples_m":positions(appeared),"newly_free_examples_m":positions(disappeared),
            "unknown_transition_count":int(((ga==-1)!=(gb==-1)).sum()),
            "note":"Unknown cells are not treated as cleared obstacles."}

