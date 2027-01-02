"""Stationary sensor check for Pi without the base Arduino or arm.

Use only after stopping other processes that own the GNSS or selected camera.
Reuses the existing UM982 module and camera clearance function. No PL import,
serial access to the base, motor commands, mission changes or commissioning.
"""
import argparse
import json
import math
import time


def receiver_snapshot(gnss, now):
    with gnss.state_lock:
        return dict(lat=gnss.lat,lon=gnss.lon,heading_deg=gnss.current_heading,
                    fix_quality=gnss.fix_quality,heading_quality=gnss.hpr_quality,
                    satellites=gnss.sats,hdop=gnss.hdop,
                    fix_epoch=gnss.gga_epoch,heading_epoch=gnss.hpr_epoch,
                    fix_age_s=now-gnss.last_gga_ts if gnss.last_gga_ts else None,
                    heading_age_s=now-gnss.last_hpr_ts if gnss.last_hpr_ts else None,
                    commissioned=False)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--duration",type=float,default=30)
    p.add_argument("--camera",action="store_true")
    p.add_argument("--camera-serial",help="optional specific RealSense device")
    p.add_argument("--detour-geometry",help="optional local JSON containing measured detour camera geometry; read-only projection check")
    a=p.parse_args()
    if not math.isfinite(a.duration) or not 5<=a.duration<=300:
        p.error("duration 5..300 seconds")
    geometry=None
    if a.detour_geometry:
        if not a.camera:
            p.error("--detour-geometry requires --camera")
        from pathlib import Path
        from rtk_detours import _num, mount
        geometry=json.loads(Path(a.detour_geometry).read_text())
        geometry=geometry.get("detour",geometry)
        mount(geometry)
        if not all(_num(geometry.get(k),lo,hi) for k,lo,hi in
                   (("height_m",.15,4),("floor_tolerance_m",.005,.05),("projection_error_m",.05,.75))):
            p.error("measured height, floor tolerance and projection error required")
    # Existing module owns receiver and NTRIP only; deliberately not PL.
    import gnss_rtk
    pipeline=None
    camera_error=None
    try:
        if a.camera:
            try:
                import numpy as np
                import pyrealsense2 as rs
                from platform_clearance import describe_clearance
                cfg=rs.config()
                if a.camera_serial:cfg.enable_device(a.camera_serial)
                cfg.enable_stream(rs.stream.depth,640,480,rs.format.z16,30)
                candidate=rs.pipeline()
                profile=candidate.start(cfg)
                pipeline=candidate
                scale=profile.get_device().first_depth_sensor().get_depth_scale()
                serial=profile.get_device().get_info(rs.camera_info.serial_number)
            except Exception as e:
                camera_error=str(e)
                if pipeline:
                    pipeline.stop()
                    pipeline=None
        deadline=time.monotonic()+a.duration
        while time.monotonic()<deadline:
            report={"gps":receiver_snapshot(gnss_rtk,time.time()),
                    "motion_authorized":False}
            if camera_error:
                report["depth"]={"state":"unknown","error":camera_error}
            if pipeline:
                try:
                    frame=pipeline.wait_for_frames(1500).get_depth_frame()
                    stamp=time.time()
                    raw=np.asanyarray(frame.get_data()).copy() if frame else None
                    report["depth"]=describe_clearance(raw,None,scale,None,frame_ts=stamp,
                        now=time.time(),max_age_s=.35,expect_right=False,band_half=100,
                        clearance_m=1.0,minimum_valid_fraction=.80)
                    report["depth"]["commissioned"]=False
                    if frame:
                        intr=frame.profile.as_video_stream_profile().get_intrinsics()
                        report["camera_geometry"]={"serial":serial,"depth_scale":scale,
                            "fx":intr.fx,"fy":intr.fy,"cx":intr.ppx,"cy":intr.ppy,
                            "distortion":str(intr.model)}
                        if geometry is not None:
                            from rtk_detours import project
                            started=time.monotonic()
                            points=project(raw,(intr.fx,intr.fy,intr.ppx,intr.ppy),geometry,scale,serial)
                            report["detour_projection"]={"obstacle_points":len(points),
                                "projection_ms":round((time.monotonic()-started)*1000,2),
                                "bounds_xy_m":[points.min(0).tolist(),points.max(0).tolist()] if len(points) else None,
                                "motion_authorized":False}
                except Exception as e:
                    report["depth"]={"state":"unknown","error":str(e)}
            print(json.dumps(report,allow_nan=False),flush=True)
            time.sleep(.5)
    finally:
        if pipeline:
            pipeline.stop()


if __name__=="__main__":
    main()
