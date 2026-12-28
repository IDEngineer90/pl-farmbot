"""Single-owner sensor adapters. All optional imports stay off the control path."""

import json
import math
import os
from pathlib import Path
import queue
import threading
import time

from d435_vo import D435Vo
from gnss_vo_fusion import GnssVoFusion
from robot_navigation import number, checked_map


def publish(path, data):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(f".{os.getpid()}.{threading.get_ident()}.tmp")
    tmp.write_text(json.dumps(data, allow_nan=False))
    os.replace(tmp, path)


def runtime():
    return Path(
        os.environ.get("ROVER_RUNTIME_DIR")
        or Path(os.environ.get("ROVER_PROJECT_DIR", ".")) / ".robot_runtime"
    )


def read_config():
    return json.loads(
        (Path(os.environ.get("ROVER_PROJECT_DIR", ".")) / "localization_config.json").read_text()
    )


def gnss_sample(gnss):
    with gnss.state_lock:
        return (
            (gnss.lat, gnss.lon, gnss.fix_quality, gnss.last_gga_ts),
            (gnss.current_heading, gnss.hpr_quality, gnss.last_hpr_ts),
        )


class SensorWorker:
    """Drop frames under load. Never block PL's depth acquisition."""

    def __init__(self, gnss, scale, config, feed=None):
        self.gnss, self.scale, self.cfg, self.feed = gnss, scale, config, feed
        self.frames = queue.Queue(1)
        self.epoch = 0
        self.fusion = self.vo = None
        self.distance = 0.0
        self.last_frame = None
        if config.get("source") == "gnss_vo":
            origin = config["origin"]
            if (
                len(origin) != 3
                or not all(map(number, origin))
                or abs(origin[0]) > 90
                or abs(origin[1]) > 180
                or not config["map_id"]
                or type(config["heading_quality"]) is not int
            ):
                raise ValueError("surveyed origin and heading quality required")
            self.fusion = GnssVoFusion(
                config["map_id"],
                config["heading_offset_deg"],
                config["baseline_m"],
                origin=origin,
                antenna_xy_m=config["antenna_xy_m"],
            )
        threading.Thread(target=self._run, daemon=True).start()

    def invalidate(self):
        self.epoch += 1
        if self.feed:
            self.feed.invalidate()

    def offer(self, depth, infrared=None, stamp=None):
        if self.feed:
            self.feed.offer(depth, infrared, stamp)
        if self.fusion:
            try:
                self.frames.put_nowait((depth, time.time(), self.epoch))
            except queue.Full:
                pass

    def _run(self):
        epoch = self.epoch
        while self.fusion:
            frame, stamp, frame_epoch = self.frames.get()
            try:
                if frame_epoch != self.epoch or not 0 <= time.time() - stamp < 0.25:
                    continue
                if epoch != frame_epoch:
                    # A reconfigured wrist may have moved. Require operator restart.
                    raise ValueError("wrist stream invalidated")
                frame_id = frame.get_frame_number()
                if frame_id == self.last_frame:
                    continue
                self.last_frame = frame_id
                import numpy as np

                if self.vo is None:
                    intr = frame.profile.as_video_stream_profile().intrinsics
                    self.vo = D435Vo(
                        (intr.fx, intr.fy, intr.ppx, intr.ppy),
                        self.scale,
                        self.cfg["R_body_camera"],
                        self.cfg["t_body_camera_m"],
                    )
                delta = self.vo.step(None, np.asanyarray(frame.get_data()), stamp)
                f = self.fusion
                if delta["tracking_ok"]:
                    f.add_vo(delta["dx"], delta["dy"], delta["dyaw"], stamp)
                    self.distance += math.hypot(delta["dx"], delta["dy"])
                g, h = gnss_sample(self.gnss)
                now = time.time()
                if 0 <= now - g[3] < 1:
                    f.add_gnss(*g)
                if 0 <= now - h[2] < 1:
                    f.add_heading(h[0], h[1] == self.cfg["heading_quality"], h[2])
                doc = f.contract(now)
                doc.update(
                    source="gnss_vo",
                    vo_distance_m=self.distance,
                    tracking_ok=delta["tracking_ok"],
                    capture_ts=stamp,
                )
                if (
                    self.cfg.get("verified") is not True
                    or not delta["tracking_ok"]
                    or now - stamp > 0.3
                    or self.epoch != epoch
                ):
                    doc.update(verified=False, reason="uncommissioned_or_tracking_lost")
                publish(runtime() / "localization.json", doc)
            except Exception as exc:
                self.vo = None
                if self.epoch != epoch:
                    publish(
                        runtime() / "localization.json",
                        dict(verified=False, reason=str(exc), timestamp=time.time()),
                    )
                    return
                publish(
                    runtime() / "localization.json",
                    dict(verified=False, reason=str(exc), timestamp=time.time()),
                )


def start(gnss, scale, rs, rgbd_serial=None):
    feed = None
    if os.getenv("ROVER_RTAB_FEED") == "1" or rgbd_serial:
        from mapping.frame_feed import FrameFeed, runtime_dir

        if rgbd_serial and os.getenv("ROVER_GNSS_VO") == "1":
            raise ValueError("use only one localization source")
        feed = FrameFeed(runtime_dir(), rs, rgbd_serial)
    cfg = read_config() if os.getenv("ROVER_GNSS_VO") == "1" else {}
    if cfg and cfg.get("source") != "gnss_vo":
        raise ValueError("conflicting localization sources")
    return SensorWorker(gnss, scale, cfg, feed)


def rtab_snapshot(cfg, stamp, frame, resolution, width, height, origin, cells, pose, now):
    """Convert a ROS RTAB-Map occupancy grid + timestamp-matched map->base TF."""
    if (
        cfg.get("source") != "rtabmap"
        or frame != cfg["frame"]
        or not cfg["map_id"]
        or cfg["base_frame"] == frame
        or not 0 <= now - stamp <= 1
        or not 1 <= width <= 256
        or not 1 <= height <= 256
        or len(cells) != width * height
        or not all(map(number, pose))
        or len(pose) != 3
    ):
        raise ValueError("invalid RTAB-Map snapshot")
    values = [0 if c == 0 else 1 if 50 <= c <= 100 else -1 for c in cells]
    data = dict(
        verified=True,
        map_id=cfg["map_id"],
        timestamp=stamp,
        source="rtabmap",
        resolution_m=resolution,
        origin_m=origin,
        cells=[values[i : i + width] for i in range(0, len(values), width)],
    )
    checked_map(data, now)
    err = cfg["position_error_m"]
    if not number(err) or err <= 0:
        raise ValueError("measured RTAB error required")
    data["verified"] = cfg.get("verified") is True
    return data, dict(
        verified=data["verified"],
        source="rtabmap",
        position_error_m=err,
        timestamp=stamp,
        map_id=data["map_id"],
        x_m=pose[0],
        y_m=pose[1],
        yaw_deg=pose[2],
    )


def run_rtabmap():
    """Optional ROS 2 subscriber, same robot clock, no camera/serial ownership."""
    import rclpy
    from rclpy.time import Time
    from nav_msgs.msg import OccupancyGrid
    from tf2_ros import Buffer, TransformListener

    cfg = read_config()
    if cfg["source"] != "rtabmap" or cfg.get("adapter")=="native":
        raise ValueError("configure RTAB-Map as sole localizer first")
    rclpy.init()
    node = rclpy.create_node("farmbot_rtabmap")
    buffer = Buffer()
    listener = TransformListener(buffer, node)

    def update(msg):
        try:
            stamp = Time.from_msg(msg.header.stamp)
            frame = msg.header.frame_id
            tf = buffer.lookup_transform(frame, cfg["base_frame"], stamp)
            info = msg.info
            p, q = tf.transform.translation, tf.transform.rotation
            o = info.origin.orientation
            if not all(number(v) for v in (q.x, q.y, q.z, q.w, o.x, o.y, o.z, o.w)):
                raise ValueError("nonfinite transform")
            if (
                max(abs(o.x), abs(o.y), abs(o.z), abs(abs(o.w) - 1)) > 1e-6
                or abs(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w - 1) > 1e-4
            ):
                raise ValueError("aligned occupancy grid and unit transform required")
            yaw = math.degrees(
                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            )
            data, loc = rtab_snapshot(
                cfg,
                stamp.nanoseconds / 1e9,
                frame,
                info.resolution,
                info.width,
                info.height,
                [info.origin.position.x, info.origin.position.y],
                msg.data,
                [p.x, p.y, yaw],
                time.time(),
            )
            publish(runtime() / "local_map.json", data)
            publish(runtime() / "localization.json", loc)
        except Exception as exc:
            publish(
                runtime() / "localization.json",
                dict(verified=False, reason=str(exc), timestamp=time.time()),
            )
            node.get_logger().warning(str(exc))

    node.create_subscription(OccupancyGrid, cfg["topic"], update, 1)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    run_rtabmap()
