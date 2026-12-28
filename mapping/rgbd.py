"""A complete synchronized left-IR and registered metric depth sample."""

import math
import re
import numpy as np


def encode(depth, ir, session, token, seq, stamp, serial):
    if not ir or not re.fullmatch("[0-9a-f]{32}", token) or not serial.isdigit():
        raise ValueError("missing mapping stream or capture token")
    if depth.get_frame_timestamp_domain() != ir.get_frame_timestamp_domain():
        raise ValueError("mixed camera clock domains")
    skew = abs(depth.get_timestamp() - ir.get_timestamp())
    if not skew <= 5.0:
        raise ValueError("IR / depth skew exceeds 5 ms")
    a = depth.profile.as_video_stream_profile()
    b = ir.profile.as_video_stream_profile()
    # Only support rectified D435 left IR and depth sharing a pixel grid.
    ext = a.get_extrinsics_to(b)
    if not (
        np.allclose(ext.rotation, np.eye(3).ravel(), atol=1e-5)
        and np.allclose(ext.translation, 0, atol=1e-5)
    ):
        raise ValueError("depth is not registered to left IR")

    def params(k):
        return (k.fx, k.fy, k.ppx, k.ppy)

    k = b.intrinsics
    for model in (k, a.intrinsics):
        if (
            (model.width, model.height) != (640, 480)
            or not np.allclose(model.coeffs, 0, atol=1e-6)
            or not np.allclose(params(model), params(k), atol=0.01, rtol=0)
        ):
            raise ValueError("unsupported camera intrinsics")
    scale = depth.get_units()
    if not (
        all(map(math.isfinite, params(k)))
        and k.fx > 0
        and k.fy > 0
        and 0 <= k.ppx < 640
        and 0 <= k.ppy < 480
        and 0 < scale <= 0.01
    ):
        raise ValueError("invalid depth calibration")
    image = np.asanyarray(ir.get_data())
    raw = np.asanyarray(depth.get_data())
    if (
        image.dtype != np.uint8
        or raw.dtype != np.uint16
        or image.shape != (480, 640)
        or image.shape != raw.shape
    ):
        raise ValueError("expected synchronized VGA Y8 and Z16")
    head = " ".join(
        map(str, ("PLRGBD1", session, token, seq, f"{stamp:.9f}", serial, *params(k), scale))
    )
    return (head + "\n").encode("ascii") + image.tobytes() + raw.astype("<u2", copy=False).tobytes()


def unpack(payload):
    head, raw = payload.split(b"\n", 1)
    magic, session, token, seq, stamp, serial, *values = head.decode("ascii").split()
    if (
        magic != "PLRGBD1"
        or len(raw) != 640 * 480 * 3
        or len(values) != 5
        or not all(re.fullmatch("[0-9a-f]{32}", s) for s in (session, token))
    ):
        raise ValueError("invalid RGBD packet")
    return (
        session,
        token,
        int(seq),
        float(stamp),
        serial,
        tuple(map(float, values)),
        np.frombuffer(raw, "<u2", offset=640 * 480).reshape(480, 640),
    )
