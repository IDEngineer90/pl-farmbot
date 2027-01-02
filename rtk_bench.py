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
    a=p.parse_args()
    if not math.isfinite(a.duration) or not 5<=a.duration<=300:
        p.error("duration 5..300 seconds")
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
                except Exception as e:
                    report["depth"]={"state":"unknown","error":str(e)}
            print(json.dumps(report,allow_nan=False),flush=True)
            time.sleep(.5)
    finally:
        if pipeline:
            pipeline.stop()


if __name__=="__main__":
    main()
