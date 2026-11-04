"""Offline regression tests: no camera, CUDA model or robot is started."""
import importlib.util
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import Mock, patch
import numpy as np

SCRIPT = Path(__file__).resolve().parents[1] / 'sam3' / 'realsense-sam.py'
spec = importlib.util.spec_from_file_location('grab_pipeline', SCRIPT)
grab = importlib.util.module_from_spec(spec)
spec.loader.exec_module(grab)


class PipelineTests(unittest.TestCase):
    def app(self):
        app = grab.RealSenseAlignAdvanced.__new__(grab.RealSenseAlignAdvanced)
        app.robot = Mock()
        app.end_effector = Mock()
        app.is_master_mode = False
        app._minimum_capture_time = 0
        app.depth_clipping_distance = 1.0
        app.last_masks = [np.ones((20, 20), np.uint8)]
        app.last_obj_ids = [0]
        depth = np.full((20, 20), .3, np.float32)
        app.last_snapshot = dict(rgb=np.zeros((20, 20, 3), np.uint8), depth_m=depth,
                                 T_camera=np.eye(4), intrinsics=(100., 100., 10., 10.),
                                 captured_at=time.monotonic(), id=1)
        app._marker_array_pub = None
        app._publish_aabb_marker = Mock()
        app._publish_grasp_pose_markers = Mock()
        app.best_grasp_snapshot = app.last_snapshot
        app._T_j6_to_camera = np.eye(4)
        app.robot.get_flange_pose.return_value.msg = [0.0] * 6
        app.best_grasp_T = np.eye(4)
        return app

    def test_invalid_pose(self):
        for pose in ([0]*5, [0]*7, [float('nan')]*6):
            with self.assertRaises(ValueError):
                grab.pose_to_homogeneous_matrix(pose)

    def test_pose_roundtrip(self):
        pose = [.1, -.2, -.05, .4, -.6, .8]
        np.testing.assert_allclose(grab.homogeneous_to_pose(grab.pose_to_homogeneous_matrix(pose)), pose, atol=1e-6)

    def test_missing_observation_aborts(self):
        app = self.app()
        app.recorded_j6_pose = None
        with self.assertRaises(RuntimeError): app._restore_recorded_pose()
        app.robot.move_p.assert_not_called()

    def test_shared_observation_requires_execution_ready(self):
        profile = grab.json.loads(Path(grab.OBSERVATION_PROFILE_FILE).read_text(encoding='utf-8'))
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'poses.json'
            profile['execution_ready'] = False
            path.write_text(grab.json.dumps(profile), encoding='utf-8')
            with self.assertRaises(RuntimeError): grab.load_shared_grab_observation(path)
            joints = grab.load_shared_grab_observation(path, require_ready=False)
            np.testing.assert_allclose(np.rad2deg(joints), profile['grab']['joint_degrees'])
            profile['execution_ready'] = True
            path.write_text(grab.json.dumps(profile), encoding='utf-8')
            joints = grab.load_shared_grab_observation(path)
        np.testing.assert_allclose(np.rad2deg(joints), profile['grab']['joint_degrees'])
        self.assertAlmostEqual(np.rad2deg(joints[0]), -90.0)

    def test_shared_observation_uses_joint_motion(self):
        app = self.app()
        app.observation_joints = list(np.deg2rad([-90, 62, -62, -1, 59, 2]))
        app.robot.get_joint_angles.return_value.msg = app.observation_joints
        app._move_to_observation()
        app.robot.move_j.assert_called_once_with(app.observation_joints)
        app.robot.move_p.assert_not_called()

    def test_shared_observation_not_reached_is_failure(self):
        app = self.app()
        app.observation_joints = [0.5] * 6
        with patch.object(grab, 'wait_for_joint_angles', return_value=False):
            with self.assertRaises(RuntimeError): app._move_to_observation()

    def test_gripper_failure_propagates(self):
        app = self.app()
        app.end_effector.move_gripper.side_effect = OSError('CAN unavailable')
        for method in (app._gripper_max, app._gripper_min):
            with self.assertRaises(RuntimeError): method()

    def test_missing_gripper_aborts(self):
        app = self.app()
        app.end_effector = None
        with self.assertRaises(RuntimeError): app._gripper_min()

    def test_cloud_uses_snapshot_not_latest_depth(self):
        app = self.app()
        # A direct-RS result has metric depth in its inference packet, without ROS depth.
        app._latest_depth = None
        found, points, _ = app._compute_grasp_from_current_frame(None)
        self.assertTrue(found)
        self.assertAlmostEqual(float(np.concatenate(points)[:, 2].mean()), .3, places=5)

    def test_stale_result_invalidates_previous_target(self):
        app = self.app()
        app.last_snapshot['captured_at'] -= 60
        self.assertFalse(app._compute_grasp_from_current_frame(None)[0])
        self.assertIsNone(app.best_grasp_T)

    def test_pre_motion_frame_is_rejected(self):
        app = self.app()
        app._minimum_capture_time = time.monotonic() + 1
        self.assertFalse(app._compute_grasp_from_current_frame(None)[0])

    def test_invalid_depth_is_not_graspable(self):
        for value in (0, float('nan'), float('inf'), 2.0):
            app = self.app()
            app.last_snapshot['depth_m'][:] = value
            self.assertFalse(app._compute_grasp_from_current_frame(None)[0])

    def test_small_cloud_does_not_crash(self):
        app = self.app()
        app.last_masks[0][:] = 0
        app.last_masks[0][0, 0] = 1
        self.assertFalse(app._compute_grasp_from_current_frame(None)[0])

    def test_motion_timeout_is_failure(self):
        app = self.app()
        with patch.object(grab, 'wait_for_flange_pose', return_value=False):
            with self.assertRaises(RuntimeError): app._do_grasp_move()

    def test_cleanup_only_signals_owned_group(self):
        proc = Mock(pid=12345, stderr=None)
        with patch.object(grab.os, 'killpg') as kill, patch.object(grab.subprocess, 'run') as run:
            grab.stop_camera_launch(proc)
        self.assertEqual({c.args[0] for c in kill.call_args_list}, {12345})
        run.assert_not_called()

    def test_quaternion_is_normalized(self):
        rotation = grab.quaternion_to_rotation_matrix(0, 0, 1, 1)
        np.testing.assert_allclose(rotation.T @ rotation, np.eye(3), atol=1e-6)

    def test_shutdown_preserves_grip_and_stops_on_failure(self):
        robot, effector = Mock(), Mock()
        grab.safe_shutdown_robot(robot, effector)
        robot.electronic_emergency_stop.assert_called_once()
        robot.disconnect.assert_called_once()
        robot.disable.assert_not_called()
        effector.disable_gripper.assert_not_called()

    def auto_app(self, state):
        app = self.app()
        app._auto_state = state
        app._auto_state_ts = 0
        app._auto_p_retries = 0
        app._last_attempt_id = None
        app.fx = 100
        app._use_direct_rs = True
        app._pcd_pub = None
        app.running = True
        app.workflow_completed = False
        return app

    def test_auto_orders_actions_and_completes(self):
        app = self.auto_app(0)
        actions = []
        for method in ('_move_to_observation', '_gripper_max', '_do_grasp_move',
                       '_gripper_min', '_move_to_home'):
            setattr(app, method, Mock(side_effect=lambda m=method: actions.append(m)))
        app._compute_grasp_from_current_frame = Mock(return_value=(True, [], []))
        for tick in range(10):
            with patch.object(grab.time, 'monotonic', return_value=10 * (tick + 1)):
                if app._auto_state == 3:
                    app.last_snapshot = {'id': tick}
                app._advance_auto(None)
            if not app.running: break
        self.assertTrue(app.workflow_completed)
        self.assertEqual(actions, ['_move_to_observation', '_gripper_max',
                                   '_do_grasp_move', '_gripper_min', '_move_to_home'])

    def test_auto_motion_failure_never_closes_gripper(self):
        app = self.auto_app(4)
        app._do_grasp_move = Mock(side_effect=RuntimeError('unreachable'))
        app._gripper_min = Mock()
        with self.assertRaises(RuntimeError): app._advance_auto(None)
        self.assertEqual(app._auto_state, 4)
        app._gripper_min.assert_not_called()

    def test_retries_require_different_camera_frames(self):
        app = self.auto_app(3)
        app._compute_grasp_from_current_frame = Mock(return_value=(False, [], []))
        for _ in range(20): app._advance_auto(None)
        self.assertEqual(app._auto_p_retries, 1)
        for i in range(2, 11):
            app.last_snapshot['id'] = i
            app._advance_auto(None)
        self.assertEqual(app._auto_state, 10)
        app._move_to_home = Mock()
        base_time = time.monotonic()
        with patch.object(grab.time, 'monotonic', return_value=base_time + 1):
            app._advance_auto(None)
        with patch.object(grab.time, 'monotonic', return_value=base_time + 5):
            with self.assertRaises(RuntimeError): app._advance_auto(None)
        self.assertFalse(app.workflow_completed)

    def test_changing_pose_after_observation_blocks_motion(self):
        app = self.app()
        app.robot.get_flange_pose.return_value.msg = [.2, 0, 0, 0, 0, 0]
        with self.assertRaises(RuntimeError): app._do_grasp_move()
        app.robot.move_p.assert_not_called()

    def test_new_inference_does_not_refresh_selected_target_age(self):
        app = self.app()
        app.best_grasp_snapshot = dict(app.last_snapshot, captured_at=time.monotonic()-60)
        with self.assertRaises(RuntimeError): app._do_grasp_move()
        app.robot.move_p.assert_not_called()

    def test_pca_rejects_nonfinite(self):
        self.assertIsNone(grab.compute_grasp_from_pca_aabb(np.full((10, 3), np.nan)))


if __name__ == '__main__':
    unittest.main()
