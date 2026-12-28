"""Object geometry and supervised pick/place planning. No motion or IK here."""
import json
import hashlib
import os
import time
import uuid
from pathlib import Path
import numpy as np
from arm_spatial_planning import vec, rotation, grasp_candidates
from ar4_pose_math import rotation_from_pose

def geometry(pose, r_cam, t_cam, offset, points, expected_samples):
    p=np.asarray(points,dtype=float)
    if p.ndim!=2 or p.shape[1]!=3 or not np.isfinite(p).all() or len(p)<24 or len(p)<.75*expected_samples:
        raise ValueError("insufficient reliable object depth")
    # Reject depth layers rather than letting background points bias centroid.
    median=np.median(p[:,2])
    mad=np.median(np.abs(p[:,2]-median))
    keep=np.abs(p[:,2]-median)<=max(12.,3*1.4826*mad)
    p=p[keep]
    if len(p)<24 or len(p)<.75*expected_samples:
        raise ValueError("inconsistent depth layers")
    pose=vec(pose,6)
    r=rotation_from_pose(*pose[3:])
    flange=p@rotation(r_cam).T+vec(t_cam,3)
    base=flange@r.T+pose[:3]
    center=np.median(base,axis=0)
    xy=base[:,:2]-center[:2]
    _,s,v=np.linalg.svd(xy,full_matrices=False)
    axis=v[0]
    lateral=v[1]
    a=xy@axis
    b=xy@lateral
    length=float(np.ptp(np.percentile(a,[5,95])))
    width=float(np.ptp(np.percentile(b,[5,95])))
    return {"center_base_mm":center.tolist(),
            "relative_tcp_flange_axes_mm":np.median(flange-vec(offset,3),axis=0).tolist(),
            "distance_mm":float(np.linalg.norm(np.median(flange-vec(offset,3),axis=0))),
            "principal_axis_base":[float(axis[0]),float(axis[1]),0.],
            "axis_ratio":float(s[0]/max(s[1],1e-9)),
            "visible_length_mm":length,"visible_width_mm":width,
            "visible_z_span_mm":float(np.ptp(np.percentile(base[:,2],[5,95]))),
            "sample_count":len(p),"expected_samples":expected_samples,
            "geometry":"visible surface only; not full object dimensions"}

def pose_matches(a,b,translation_mm=2.,angle_deg=2.):
    a,b=vec(a,6),vec(b,6)
    rel=rotation_from_pose(*a[3:]).T@rotation_from_pose(*b[3:])
    angle=np.degrees(np.arccos(np.clip((np.trace(rel)-1)/2,-1,1)))
    return bool(np.linalg.norm(a[:3]-b[:3])<=translation_mm and angle<=angle_deg)

def plan_pick(observation,cfg,offset,object_name):
    # Offset is the physically reviewed top-surface-to-grasp-center correction
    # for this object class, not inferred from a single visible depth surface.
    profile=cfg["objects"][object_name]
    zoff=float(profile["center_z_offset_mm"])
    if not np.isfinite(zoff) or not -60<=zoff<=0: raise ValueError("invalid reviewed center offset")
    if not 0<observation["visible_width_mm"]<=float(profile["max_visible_width_mm"]):
        raise ValueError("object width outside reviewed gripper range")
    center=vec(observation["center_base_mm"],3)
    center[2]+=zoff
    candidates=grasp_candidates(center,observation["principal_axis_base"],offset,
                                float(profile["approach_mm"]),observation["axis_ratio"])
    return candidates

def make_steps(candidate,placement=None,include_pick=True):
    steps=[]
    if include_pick:
        pre=candidate["pregrasp_flange_pose_mm_deg"]
        grasp=candidate["grasp_flange_pose_mm_deg"]
        steps=[{"action":"open","label":"open empty gripper"},
               {"action":"move","label":"approach above object","pose":pre},
               {"action":"reobserve","label":"redetect target and compare base position"},
               {"action":"move","label":"lower to grasp","pose":grasp},
               {"action":"close","label":"close fingers"},
               {"action":"verify","label":"physically verify grasp before lift"},
               {"action":"move","label":"lift vertically","pose":pre},
               {"action":"verify","label":"verify object retained after lift"}]
    if placement is not None:
        pre=vec(placement["preplace_flange_mm_deg"],6).tolist()
        place=vec(placement["place_flange_mm_deg"],6).tolist()
        if not pose_matches([*pre[:2],place[2],*pre[3:]],place,1,1) or not 20<=pre[2]-place[2]<=200:
            raise ValueError("taught placement must use same XY/orientation and vertical retreat")
        steps += [{"action":"move","label":"transfer to taught preplace","pose":pre},
                  {"action":"move","label":"lower to taught placement","pose":place},
                  {"action":"open","label":"release onto support surface"},
                  {"action":"move","label":"retreat vertically","pose":pre},
                  {"action":"verify","label":"verify object stable and released"}]
    return steps

def atomic_json(path,data):
    path=Path(path)
    path.parent.mkdir(parents=True,exist_ok=True)
    temp=path.with_name(path.name+"."+uuid.uuid4().hex+".tmp")
    try:
        with temp.open("w") as f:
            json.dump(data,f,allow_nan=False,indent=2)
            f.flush()
            os.fsync(f.fileno())
        os.replace(temp,path)
    finally:
        if temp.exists(): temp.unlink()

def approval_digest(task):
    return hashlib.sha256(json.dumps({"id":task["id"],"index":task["index"],
        "step":task["steps"][task["index"]],"expected_pose":task["expected_pose"],
        "ext_axes":task["ext_axes"],"object":task["object"]},
        sort_keys=True,separators=(",",":")).encode()).hexdigest()

def check_approval(ticket,task,now=None):
    now=time.time() if now is None else now
    if ticket.get("digest")!=approval_digest(task) or not 0<=now-float(ticket["issued_at"])<=90:
        raise ValueError("missing, expired or mismatched local approval")
