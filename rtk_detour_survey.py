"""Read-only conversion of a verified local occupancy grid to RTK ENU.

Use at least two measured alignment points and a separate third check.
Does not start mapping, command hardware, or authorize motion. The resulting
survey is still subject to local terrain/coverage and footprint review.
"""
import argparse
import json
import math
import time
from pathlib import Path

import numpy as np
from robot_navigation import checked_map
from rtk_detours import enu, _need, _num


def align(data, origin, anchors, now=None):
    now=time.time() if now is None else now
    grid=checked_map(data,now=now,fresh=False)
    _need(now-data["timestamp"]<=86400, "survey source older than 24 hours")
    _need(isinstance(origin,list) and len(origin)==2 and _num(origin[0],-84.99,84.99)
          and _num(origin[1],-180,180), "valid GNSS origin required")
    _need(isinstance(anchors,list) and len(anchors)>=3, "two alignment points and independent check required")
    src=[]; dst=[]
    for a in anchors:
        xy,ll=a.get("map_xy_m"),a.get("rtk_lat_lon")
        _need(isinstance(xy,list) and len(xy)==2 and all(_num(x,-1000,1000) for x in xy)
              and isinstance(ll,list) and len(ll)==2 and _num(ll[0],-90,90) and _num(ll[1],-180,180),
              "invalid alignment point")
        e=enu(origin,ll)
        _need(math.hypot(*e)<=40, "alignment point outside small local area")
        src.append(xy); dst.append(e)
    src=np.asarray(src); dst=np.asarray(dst)
    u=src[1]-src[0]; v=dst[1]-dst[0]
    baseline=float(np.linalg.norm(u))
    _need(baseline>=2 and abs(float(np.linalg.norm(v))-baseline)<=.10,
          "alignment baseline too short or metric scale disagrees")
    theta=math.atan2(v[1],v[0])-math.atan2(u[1],u[0])
    c,s=math.cos(theta),math.sin(theta)
    r=np.array([[c,-s],[s,c]])
    t=dst[0]-r@src[0]
    errors=np.linalg.norm(src@r.T+t-dst,axis=1)
    _need(np.max(errors)<=.10, "alignment residual exceeds 10 cm")
    _need(abs(float(np.linalg.det(np.stack([u,src[2]-src[0]]))))/baseline>=1,
          "independent check must be at least 1 metre off baseline")
    # Conservatively rotate grid cells. A destination cell is free only
    # when its whole bounding box in the source covers known free cells.
    res=max(.10,data["resolution_m"])
    _need(res<=.5,"survey resolution too coarse")
    sr=data["resolution_m"]
    ox,oy=data["origin_m"]
    h,w=grid.shape
    corners=np.asarray([[ox,oy],[ox+w*sr,oy],[ox,oy+h*sr],[ox+w*sr,oy+h*sr]])
    mapped=corners@r.T+t
    start=np.floor(mapped.min(0)/res)*res
    stop=np.ceil(mapped.max(0)/res)*res
    nw,nh=np.rint((stop-start)/res).astype(int)
    _need(1<=nw<=256 and 1<=nh<=256, "aligned grid exceeds 256 x 256; crop source locally")
    out=np.full((nh,nw),-1,dtype=np.int8)
    # Reverse-transform each destination rectangle into a source bounding box.
    # Include boundary-touching source cells (small numerical epsilon).
    offsets=np.asarray([[0,0],[res,0],[0,res],[res,res]])
    for y in range(nh):
        for x in range(nw):
            ll=start+np.asarray([x,y])*res
            q=(ll+offsets-t)@r
            low=np.floor((q.min(0)-[ox,oy]-1e-8)/sr).astype(int)
            high=np.floor((q.max(0)-[ox,oy]+1e-8)/sr).astype(int)
            x0,y0=low;x1,y1=high
            if x0<0 or y0<0 or x1>=w or y1>=h:
                continue
            block=grid[y0:y1+1,x0:x1+1]
            if (block==1).any():
                out[y,x]=1
            elif (block==0).all():
                out[y,x]=0
    return {"verified":True,"map_id":data["map_id"]+":rtk_enu",
            "timestamp":data["timestamp"],"frame":"rtk_enu","gnss_origin":origin,
            "resolution_m":res,"origin_m":start.tolist(),"cells":out.tolist(),
            "alignment_max_error_m":float(np.max(errors)),
            "note":"Source grid converted with conservative resampling; separate local survey and motion review required."}


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--map",required=True,type=Path,help="verified existing occupancy grid JSON")
    p.add_argument("--alignment",required=True,type=Path,help="JSON with gnss_origin and anchors")
    a=p.parse_args()
    source=json.loads(a.map.read_text())
    calibration=json.loads(a.alignment.read_text())
    print(json.dumps(align(source,calibration["gnss_origin"],calibration["anchors"]),allow_nan=False))


if __name__=="__main__":
    main()
