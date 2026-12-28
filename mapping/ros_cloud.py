"""Relay PL's depth-only PLSCAN1 stream to RTAB-Map ICP without a second pipeline."""

import time
import numpy as np
from .frame_feed import runtime_dir


def decode(payload, now):
    header, raw = payload.split(b"\n", 1)
    magic, session, seq, stamp, n = header.decode("ascii").split()
    seq, stamp, n = int(seq), float(stamp), int(n)
    if (
        magic != "PLSCAN1"
        or len(session) != 32
        or not session.isalnum()
        or not 100 <= n <= 30000
        or len(raw) != 12 * n
        or not 0 <= now - stamp <= 0.5
        or not np.isfinite(np.frombuffer(raw, "<f4")).all()
    ):
        raise ValueError("invalid or stale PL scan")
    return session, seq, stamp, n, raw


def main():
    import rclpy
    from sensor_msgs.msg import PointCloud2, PointField
    from rclpy.qos import qos_profile_sensor_data

    rclpy.init()
    node = rclpy.create_node("farmbot_scan_relay")
    pub = node.create_publisher(PointCloud2, "/farmbot/cloud", qos_profile_sensor_data)
    folder = runtime_dir()
    last, session = 0, None

    def tick():
        nonlocal last, session
        if not (folder / "capture.enabled").exists():
            return
        try:
            key, seq, stamp, n, raw = decode((folder / "frame.bin").read_bytes(), time.time())
        except (OSError, ValueError):
            return
        if session is not None and key != session:
            raise RuntimeError("camera reconfigured, recheck wrist pose and restart mapping")
        if seq <= last:
            return
        session, last = key, seq
        msg = PointCloud2()
        msg.header.frame_id = "farmbot_camera_mount"
        msg.header.stamp.sec = int(stamp)
        msg.header.stamp.nanosec = int((stamp - int(stamp)) * 1e9)
        msg.width, msg.height = n, 1
        msg.is_dense = True
        msg.is_bigendian = False
        msg.fields = [
            PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
            for i, name in enumerate("xyz")
        ]
        msg.point_step, msg.row_step = 12, 12 * n
        msg.data = raw
        pub.publish(msg)

    node.create_timer(0.05, tick)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
