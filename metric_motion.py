"""Initial bounded forward metric controller. No hardware imports or LLM timing.
Depth estimates are diagnostic, not certified free-space or global localization.
"""
import json
import math
import os
import threading
import time
import uuid
from pathlib import Path
import numpy as np

def clearance(frames, now, reserve_m, verified):
    """frames: (depth array, scale, monotonic capture time) per required camera."""
    result = {"safe": False, "safe_distance_m": 0.0, "direction": "forward",
              "coverage_verified": bool(verified), "reason": "unverified camera geometry"}
    if not frames:
        return result
    mins, medians = [], []
    for depth, scale, stamp in frames:
        if depth is None or stamp is None or not 0 <= now-stamp <= 0.35:
            result["reason"] = "missing/stale depth"
            return result
        h, w = depth.shape
        band = depth[max(0,h//2-100):min(h,h//2+100), :] * scale
        for row in np.array_split(band, 4, axis=0):
            for tile in np.array_split(row, 8, axis=1):
                valid = tile[np.isfinite(tile) & (tile > 0) & (tile <= 6)]
                if valid.size < 0.8*tile.size or not valid.size:
                    result["reason"] = "insufficient depth coverage"
                    return result
                mins.append(float(valid.min()))
        center = band[:, w//3:2*w//3]
        good = center[np.isfinite(center) & (center > 0) & (center <= 6)]
        if good.size >= 0.9*center.size and good.size:
            p10, p90 = np.percentile(good, [10,90])
            if p90-p10 <= 0.04:
                medians.append(float(np.median(good)))
    nearest = min(mins)
    result.update(nearest_depth_m=nearest,
                  wall_depth_m=medians[0] if len(frames)==1 and len(medians)==1 else None)
    if verified:
        result["safe_distance_m"] = max(0., min(0.5, nearest-reserve_m))
        result["safe"] = result["safe_distance_m"] > 0
        result["reason"] = "forward ROI only" if result["safe"] else "obstacle within reserve"
    return result

class MetricController:
    def __init__(self, snapshot, exchange, halt, permitted, path):
        self.snapshot, self.exchange, self.halt, self.permitted = snapshot, exchange, halt, permitted
        self.path = Path(path)
        self.lock = threading.RLock()
        self.cancel_event = threading.Event()
        self.active = False
        self.last = {"state":"idle"}
        self.factor = None
        try:
            saved = json.loads(self.path.read_text())
            v = float(saved["forward_pulses_per_m"])
            if math.isfinite(v) and v > 0: self.factor = v
        except (OSError, ValueError, KeyError, TypeError):
            pass

    def status(self):
        with self.lock:
            return dict(self.last, active=self.active, forward_pulses_per_m=self.factor,
                        localization="not available; no global pose or encoders")

    def cancel(self):
        self.cancel_event.set()

    def start(self, kind, args):
        with self.lock:
            if self.active: raise ValueError("metric job already active")
            if not self.permitted(): raise ValueError("platform not ready for metric motion")
            if args.get("direction","forward") != "forward":
                raise ValueError("reverse and rotation disabled pending directional sensing and odometry")
            if kind == "calibrate":
                if args.get("operator_confirmed") is not True:
                    raise ValueError("supervised stationary wall calibration required")
                raw = args.get("steps", 0)
                if type(raw) is not int or not 100 <= raw <= 3000:
                    raise ValueError("steps must be an integer from 100 to 3000")
                steps = raw
                requested = None
            else:
                requested = float(args["distance_m"])
                if not math.isfinite(requested) or not 0 < requested <= 0.5 or self.factor is None:
                    raise ValueError("calibrate first; distance must be >0 and <=0.5 m")
                steps = round(requested*self.factor)
                if not 1 <= steps <= 4000: raise ValueError("pulse limit exceeded; request a shorter segment")
            before = self.snapshot()
            if not before["safe"] or before["safe_distance_m"] < (requested or 0.20):
                raise ValueError("insufficient verified forward clearance")
            if kind == "calibrate" and before.get("wall_depth_m") is None:
                raise ValueError("single camera must see a flat perpendicular stationary wall")
            self.cancel_event.clear()
            self.active = True
            job = uuid.uuid4().int % 2147483646 + 1
            self.last = {"id":job,"state":"running","kind":kind,"requested_m":requested,"requested_pulses":steps}
            threading.Thread(target=self._run,args=(job,kind,steps,requested,before),daemon=True).start()
            return self.status()

    def _run(self, job, kind, steps, requested, before):
        outcome = {"state":"failed", "reason":"unverified movement"}
        try:
            if self.cancel_event.is_set() or not self.permitted() or not self.snapshot()["safe"]:
                raise RuntimeError("preflight canceled/unsafe")
            initial = self.exchange({"cmd":"metric_status"})
            if initial.get("busy") != 0 or initial.get("watchdog") != 0:
                raise RuntimeError("firmware not idle or watchdog tripped")
            if self.cancel_event.is_set() or not self.permitted() or not self.snapshot()["safe"]:
                raise RuntimeError("preflight canceled/unsafe")
            reply = self.exchange({"cmd":"metric_start","id":job,"steps":steps})
            deadline = time.monotonic()+8.0
            while True:
                if reply.get("id") != job: raise RuntimeError("firmware did not acknowledge job")
                if reply.get("watchdog"): raise RuntimeError("firmware watchdog tripped")
                if self.cancel_event.is_set() or not self.permitted():
                    raise RuntimeError("canceled or interlock lost")
                if reply.get("state") == 2: break
                if reply.get("state") != 1 or time.monotonic() >= deadline:
                    raise RuntimeError("firmware canceled or deadline exceeded")
                if not self.snapshot()["safe"]: raise RuntimeError("obstacle or invalid depth")
                if self.cancel_event.wait(0.06): raise RuntimeError("canceled")
                if not self.snapshot()["safe"] or not self.permitted(): raise RuntimeError("unsafe")
                reply = self.exchange({"cmd":"metric_tick","id":job})
            if reply.get("a") != steps or reply.get("b") != -steps:
                raise RuntimeError("pulse count mismatch")
            # Pulse counts are commanded motor steps, NOT encoder measurements.
            if self.cancel_event.wait(0.45): raise RuntimeError("canceled while settling")
            after = self.snapshot()
            measured = None
            if before.get("wall_depth_m") is not None and after.get("wall_depth_m") is not None and after["safe"]:
                measured = before["wall_depth_m"]-after["wall_depth_m"]
            outcome.update(state="completed_pulses",reason=None,emitted_pulses=steps,
                           estimated_m=(steps/self.factor if self.factor else None),
                           measured_wall_delta_m=measured)
            if kind == "calibrate":
                if measured is None or not 0.025 <= measured <= 0.20:
                    raise RuntimeError("wall displacement outside reliable calibration range")
                factor = steps/measured
                temp = self.path.with_suffix(".tmp")
                temp.write_text(json.dumps({"forward_pulses_per_m":factor,"wall_delta_m":measured,"steps":steps}))
                os.replace(temp,self.path)
                self.factor = factor
                outcome.update(state="calibrated",estimated_m=measured)
            elif measured is not None:
                outcome["verification"] = "wall_delta_consistent" if abs(measured-requested) <= max(0.025,requested*0.2) else "motion_mismatch"
            else:
                outcome["verification"] = "physical_displacement_unknown"
        except Exception as exc:
            outcome.update(state="failed",reason=str(exc))
        finally:
            try: self.halt()
            except Exception as exc: outcome.update(state="failed",reason="stop transport failed: "+str(exc))
            with self.lock:
                self.last.update(outcome)
                self.active=False
