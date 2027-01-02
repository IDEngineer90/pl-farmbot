"""Camera initialization only; no actual sensor, serial or UI is opened."""
import os
from pathlib import Path
from types import SimpleNamespace
import unittest

class CameraBoot(unittest.TestCase):
    def run_camera_init(self, devices, pipeline):
        path=Path(__file__).resolve().parents[1]/"PL3.7.py"
        source=path.read_text()
        start=source.index("try:\n    ctx = rs.context()")
        end=source.index("\nlatest_left = None",start)
        fake=SimpleNamespace(context=lambda:SimpleNamespace(query_devices=lambda:devices),
                             camera_info=SimpleNamespace(serial_number="serial"),
                             pipeline=pipeline)
        ns=dict(rs=fake,os=os,_native_rgbd=False,_local_manual_override=False,
                _camera_start_error=None)
        exec(compile(source[start:end],str(path),"exec"),ns)
        return ns

    def test_no_camera_starts_local_only(self):
        ns=self.run_camera_init([],lambda:None)
        self.assertTrue(ns["_local_manual_override"])
        self.assertIsNone(ns["left_serial"])
        self.assertEqual(ns["pipelines"],{})
        self.assertTrue(ns["_camera_start_error"])

    def test_camera_pipeline_failure_starts_local_only(self):
        def pipeline():
            raise RuntimeError("fake failed pipeline")
        ns=self.run_camera_init([SimpleNamespace(get_info=lambda _: "camera123")],pipeline)
        self.assertTrue(ns["_local_manual_override"])
        self.assertEqual(ns["pipelines"],{})
        self.assertEqual(ns["_camera_start_error"],"fake failed pipeline")

if __name__=="__main__":
    unittest.main()
