"""Offline tests: never import the robot client or open physical hardware."""
import contextlib
import copy
import io
import json
from pathlib import Path
import tempfile
import types
import unittest
from unittest.mock import patch
import cv2
import numpy as np
import hand_eye_calibration as h

HERE = Path(__file__).resolve().parent


def config():
    c = h.load_json(HERE / 'calibration_config.example.json')
    return c


def synthetic_dataset(root, corrupt_validation=False, degenerate=False):
    cfg = config()
    X = h.pose_matrix([35, -42, 108, 15, -24, 33])
    C = h.pose_matrix([480, 140, 300, -20, 5, 8])
    rng = np.random.default_rng(948)
    h.save_json(root/'session.json', {
        'schema_version': 2, 'config': cfg, 'camera': {'serial': 'SYNTHETIC'},
        'frames': {'camera': 'realsense_color_optical', 'hand': 'flange', 'robot_base': 'ar4_base'},
        'robot_rotation_convention':'Rx@Ry@Rz_degrees'})
    for i in range(24):
        angles = [0, 0, i*3] if degenerate else rng.uniform(-45,45,3)
        G = h.pose_matrix([*rng.uniform(-200,200,3), *angles])
        T = np.linalg.inv(X) @ np.linalg.inv(G) @ C
        role = 'fit' if i<20 else 'validation'
        if corrupt_validation and role=='validation':
            T[:3,3] += [150,0,0]
        name=f'sample_{i+1:03d}'
        cv2.imwrite(str(root/(name+'.png')), np.zeros((8,8,3),np.uint8))
        h.save_json(root/(name+'.json'), {'sample_id':name,'role':role,'accepted':True,
            'image':name+'.png','T_gripper2base_mm':G.tolist(), 'board':{'T_target2cam_mm':T.tolist()}})
    return X


class FakeFrame:
    def get_data(self): return np.zeros((32,32,3),np.uint8)
    def get_timestamp(self): return 123.0
    def get_frame_timestamp_domain(self): return 'hardware_clock'
    def get_frame_number(self): return 17


class FakeFrames:
    def get_color_frame(self): return FakeFrame()


class FakePipe:
    def wait_for_frames(self,*args): return FakeFrames()


class FakeArm:
    def get_pose(self): return [100,200,300,0,20,30]
    def get_joints(self): return [0,20,-20,0,60,0]


class Tests(unittest.TestCase):
    def test_unverified_example_cannot_move(self):
        with self.assertRaises(ValueError): h.validate_config(config())

    def test_rotation_roundtrip_transform(self):
        T=h.pose_matrix([10,20,30,40,-25,10])
        np.testing.assert_allclose(h.checked_transform(T), T)
        with self.assertRaises(ValueError): h.checked_transform(np.full((4,4),np.nan))

    def test_stationarity_detects_motion(self):
        cfg=config()
        self.assertTrue(h.pose_stable([0]*6,[0]*6,cfg)[0])
        self.assertFalse(h.pose_stable([0]*6,[10,0,0,0,0,0],cfg)[0])
        self.assertFalse(h.pose_stable([0]*6,[0,0,0,10,0,0],cfg)[0])

    def test_solve_recovers_known_transform_and_keeps_history(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp); X=synthetic_dataset(root)
            with contextlib.redirect_stdout(io.StringIO()):
                self.assertTrue(h.solve(root)['passed'])
                self.assertTrue(h.solve(root)['passed'])
            files=list(root.glob('solves/*/handeye_calibration_result.json'))
            self.assertEqual(len(files),2)
            for file in files:
                result=h.load_json(file)
                np.testing.assert_allclose(result['T_cam2gripper_mm'],X,atol=1e-7)
                self.assertFalse(result['physical_grasp_verified'])

    def test_bad_validation_cannot_produce_result(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp); synthetic_dataset(root,corrupt_validation=True)
            with contextlib.redirect_stdout(io.StringIO()): report=h.solve(root)
            self.assertFalse(report['passed'])
            self.assertTrue(list(root.glob('solves/*/validation_report.json')))
            self.assertFalse(list(root.glob('solves/*/handeye_calibration_result.json')))

    def test_single_axis_rotation_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp); synthetic_dataset(root,degenerate=True)
            with contextlib.redirect_stdout(io.StringIO()): report=h.solve(root)
            self.assertFalse(report['passed'])
            self.assertIn('rotational diversity',report['error'])

    def test_missing_image_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp); synthetic_dataset(root)
            (root/'sample_001.png').unlink()
            with self.assertRaises(ValueError): h.solve(root)

    def test_rejected_board_image_and_pose_persist(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp); cfg=config()
            camera={'camera_matrix':np.eye(3).tolist(),'dist_coeffs':[0]*5}
            rec=h.capture_sample(FakeArm(),FakePipe(),None,cfg,root,1,cfg['poses'][0],camera)
            self.assertFalse(rec['accepted'])
            self.assertEqual(rec['status'],'rejected')
            saved=h.load_json(root/'sample_001.json')
            self.assertEqual(saved['actual_joints_deg'],[0,20,-20,0,60,0])
            self.assertTrue((root/'sample_001.png').exists())
            self.assertIn('arm_pose_before',saved)
            self.assertIn('arm_pose_after',saved)

    def test_capture_interrupt_preserves_image_and_error(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp); cfg=config()
            camera={'camera_matrix':np.eye(3).tolist(),'dist_coeffs':[0]*5}
            with patch.object(h,'detect_board',side_effect=KeyboardInterrupt):
                with self.assertRaises(KeyboardInterrupt):
                    h.capture_sample(FakeArm(),FakePipe(),None,cfg,root,1,cfg['poses'][0],camera)
            self.assertTrue((root/'sample_001.png').exists())
            self.assertIn('KeyboardInterrupt',h.load_json(root/'sample_001.json')['error'])

    def test_pose_motion_aborts_capture_and_preserves_record(self):
        class MovingArm(FakeArm):
            reads = 0
            def get_pose(self):
                self.reads += 1
                return [self.reads*20,200,300,0,20,30]
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp); cfg=config()
            camera={'camera_matrix':np.eye(3).tolist(),'dist_coeffs':[0]*5}
            with self.assertRaisesRegex(RuntimeError,'pose changed'):
                h.capture_sample(MovingArm(),FakePipe(),None,cfg,root,1,cfg['poses'][0],camera)
            self.assertFalse(h.load_json(root/'sample_001.json')['accepted'])
            self.assertTrue((root/'sample_001.png').exists())

    def test_motion_timeout_aborts_loop_and_attempts_stop(self):
        calls=[]
        class Arm(FakeArm):
            def __init__(self,**kwargs): pass
            def connect(self): return True
            def move_joints(self,*args,**kwargs): calls.append('move'); return None
            def stop(self): calls.append('arm.stop')
            def disconnect(self): calls.append('arm.disconnect')
        class Pipe:
            def start(self,*args): return object()
            def stop(self): calls.append('pipe.stop')
        class Config:
            def enable_device(self,*args): pass
            def enable_stream(self,*args): pass
        rs=types.SimpleNamespace(pipeline=Pipe,config=Config,
            stream=types.SimpleNamespace(color=1),format=types.SimpleNamespace(bgr8=1))
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp); cfg=config(); cfg['output_root']=str(root/'datasets')
            for key in ('poses_verified','robot_pose_convention_verified',
                        'move_joints_blocks_until_complete_verified','board_size_measured'):
                cfg[key]=True
            cfg['camera_serial']='FAKE'
            path=root/'config.json'; h.save_json(path,cfg)
            with patch.dict('sys.modules',{'pyrealsense2':rs,'ar4_v8_client':types.SimpleNamespace(AR4RobotV8=Arm)}), \
                 patch('builtins.input',return_value='yes'), \
                 patch.object(h,'camera_metadata',return_value={'serial':'FAKE'}), \
                 contextlib.redirect_stdout(io.StringIO()):
                with self.assertRaisesRegex(RuntimeError,'Move failed'):
                    h.capture(path)
            self.assertEqual(calls,['move','arm.stop','pipe.stop','arm.disconnect'])
            session=next((root/'datasets').glob('session_*'))
            self.assertEqual(h.load_json(session/'session.json')['state'],'capture_error')
            self.assertTrue((session/'move_001_failure.json').exists())

    def test_cleanup_attempts_all_actions_arm_first(self):
        calls=[]
        class Arm:
            def stop(self): calls.append('arm.stop'); raise RuntimeError('test failure')
            def disconnect(self): calls.append('arm.disconnect')
        class Pipe:
            def stop(self): calls.append('pipe.stop'); raise RuntimeError('test failure')
        errors=h.cleanup(Arm(),Pipe())
        self.assertEqual(calls,['arm.stop','pipe.stop','arm.disconnect'])
        self.assertEqual(len(errors),2)

    def test_atomic_json_rejects_nan_preserves_old_file(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'record.json'; h.save_json(path,{'good':1})
            with self.assertRaises(ValueError): h.save_json(path,{'bad':float('nan')})
            self.assertEqual(h.load_json(path),{'good':1})

if __name__=='__main__': unittest.main(verbosity=2)
