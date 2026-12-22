# test_frame_feed.py - unit/integration tests for mapping/frame_feed.py's
# wire-format encoders and the FrameFeed background writer, using fake
# pyrealsense2 objects - no real camera/SDK needed.

import os
import tempfile
import time
import unittest
from pathlib import Path

import numpy as np

from mapping.frame_feed import FrameFeed, encode_ir, encode_scan


class EncodeIrTests(unittest.TestCase):
    def test_round_trip_header_and_payload_size(self):
        image = np.zeros((4, 3), dtype=np.uint8)
        image[1, 2] = 200
        payload = encode_ir("a" * 32, 7, 123.5, image)
        header, _, body = payload.partition(b"\n")
        self.assertEqual(header.decode("ascii"), f"PLIR1 {'a'*32} 7 123.500000000 3 4")
        self.assertEqual(len(body), image.nbytes)
        self.assertEqual(body, image.tobytes())

    def test_rejects_non_uint8(self):
        with self.assertRaises(ValueError):
            encode_ir("a" * 32, 1, 0.0, np.zeros((2, 2), dtype=np.float32))

    def test_rejects_non_2d(self):
        with self.assertRaises(ValueError):
            encode_ir("a" * 32, 1, 0.0, np.zeros((2, 2, 3), dtype=np.uint8))

    def test_rejects_empty(self):
        with self.assertRaises(ValueError):
            encode_ir("a" * 32, 1, 0.0, np.zeros((0, 4), dtype=np.uint8))


class _FakeIntrinsics:
    def __init__(self, width, height):
        self.width, self.height = width, height


class _FakeStreamProfile:
    def __init__(self, width, height):
        self.intrinsics = _FakeIntrinsics(width, height)


class _FakeProfile:
    def __init__(self, width, height):
        self._sp = _FakeStreamProfile(width, height)

    def as_video_stream_profile(self):
        return self._sp


class _FakeDepthFrame:
    # width*height, after frame_feed.py's own [::4,::4] decimation, must
    # still clear encode_scan's 100-point minimum - 64x64 -> 16x16=256.
    def __init__(self, frame_id, width=64, height=64):
        self._id = frame_id
        self.profile = _FakeProfile(width, height)
        self.width, self.height = width, height

    def get_frame_number(self):
        return self._id


class _FakeIrFrame:
    def __init__(self, width=64, height=64, fill=42):
        self._data = np.full((height, width), fill, dtype=np.uint8)

    def get_data(self):
        return self._data


class _FakePoints:
    def __init__(self, width, height):
        self._xyz = np.zeros((width * height, 3), dtype=np.float32)
        self._xyz[:, 2] = 1.0  # within encode_scan's 0.25-4.0m band

    def get_vertices(self):
        return self._xyz


class _FakePointcloud:
    def calculate(self, depth):
        return _FakePoints(depth.width, depth.height)


class _FakeRs:
    def pointcloud(self):
        return _FakePointcloud()


class FrameFeedTests(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.directory = Path(self._tmp.name)
        (self.directory / "capture.enabled").write_text("tok1")
        self.feed = FrameFeed(self.directory, _FakeRs())

    def tearDown(self):
        self._tmp.cleanup()

    def _wait_for(self, path, timeout=2.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if path.exists():
                return True
            time.sleep(0.02)
        return False

    def test_depth_only_offer_writes_frame_but_not_ir(self):
        self.feed.offer(_FakeDepthFrame(1))
        self.assertTrue(self._wait_for(self.directory / "frame.bin"))
        self.assertFalse((self.directory / "ir.bin").exists())

    def test_synchronized_offer_writes_both_frame_and_ir(self):
        self.feed.offer(_FakeDepthFrame(1), _FakeIrFrame(fill=99))
        self.assertTrue(self._wait_for(self.directory / "frame.bin"))
        self.assertTrue(self._wait_for(self.directory / "ir.bin"))
        header = (self.directory / "ir.bin").read_bytes().split(b"\n", 1)[0]
        self.assertTrue(header.startswith(b"PLIR1 "))

    def test_offer_without_capture_marker_writes_nothing(self):
        os.remove(self.directory / "capture.enabled")
        self.feed.offer(_FakeDepthFrame(1), _FakeIrFrame())
        time.sleep(0.3)
        self.assertFalse((self.directory / "frame.bin").exists())
        self.assertFalse((self.directory / "ir.bin").exists())

    def test_invalidate_changes_session_so_stale_offers_are_dropped(self):
        stale_session = self.feed.session
        self.feed.invalidate()
        self.assertNotEqual(self.feed.session, stale_session)
        # Simulate an offer that was queued under the old session.
        self.feed.q.put_nowait((_FakeDepthFrame(1), None, time.time(), stale_session))
        time.sleep(0.3)
        self.assertFalse((self.directory / "frame.bin").exists())


class EncodeScanSanityTests(unittest.TestCase):
    def test_still_rejects_too_few_points(self):
        with self.assertRaises(ValueError):
            encode_scan("a" * 32, 1, 0.0, np.zeros((10, 3), dtype=np.float32))


if __name__ == "__main__":
    unittest.main()
