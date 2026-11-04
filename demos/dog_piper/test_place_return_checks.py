"""Real collision tests on a small synthetic arm; no hardware imports or access."""
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np
from arm_only_plan_grasp import collision_check


def write_arm(path, *, dropped_object_interference=False):
    # Ten joints preserve the shared checker's existing flange/finger indices.
    links = ['<link name="piper_base_link"><inertial><mass value="0"/><inertia ixx="0" iyy="0" izz="0" ixy="0" ixz="0" iyz="0"/></inertial></link>']
    joints = []
    for index in range(10):
        collision = ''
        if index == 0:
            position = '0 -.075 -.018' if dropped_object_interference else '.15 0 0'
            size = '.01 .01 .03' if dropped_object_interference else '.01 .01 .01'
            collision = f'<collision><origin xyz="{position}"/><geometry><box size="{size}"/></geometry></collision>'
        elif index in (8, 9):
            collision = '<collision><geometry><box size=".01 .02 .04"/></geometry></collision>'
        links.append(f'<link name="piper_link{index}"><inertial><mass value=".1"/><inertia ixx=".001" iyy=".001" izz=".001" ixy="0" ixz="0" iyz="0"/></inertial>{collision}</link>')
        parent = 'piper_base_link' if index == 0 else f'piper_link{7 if index == 9 else index-1}'
        kind = 'prismatic' if index in (0, 8, 9) else ('fixed' if index in (6, 7) else 'revolute')
        axis = '0 1 0' if index == 0 else ('1 0 0' if index in (8, 9) else '0 0 1')
        origin = '0 0 .3' if index == 0 else '0 0 0'
        joints.append(f'<joint name="piper_joint{index}" type="{kind}"><parent link="{parent}"/><child link="piper_link{index}"/><origin xyz="{origin}"/><axis xyz="{axis}"/><limit lower="-1" upper="1" effort="10" velocity="1"/></joint>')
    path.write_text('<robot name="test_arm">' + ''.join(links + joints) + '</robot>')


def scene(obstacle=None):
    return dict(center_xy=np.array([0., 0.]), normal=np.array([0., 0., 1.]),
        table_z=.25, height=.02, release_clearance=.04, top_z=.38,
        extents=np.array([.02, .02, .02]), width=.03,
        points=np.array([[[0., 0., 0.] if obstacle is None else obstacle]]),
        valid=np.array([[obstacle is not None]]), mask=np.zeros((1, 1), dtype=bool))


class PlaceReturnTests(unittest.TestCase):
    def check_path(self, path, geometry, *, reuse, model=None):
        observe, pre, release = np.zeros((3, 6))
        observe[0], pre[0] = .1, .05
        options = {} if model is None else dict(collision_scene=model)
        return collision_check(path, observe, dict(pregrasp=pre, grasp=release), geometry,
            .08, placement=True, reuse_return_checks=reuse, **options)

    def test_shared_model_loads_once_and_failed_candidate_does_not_leave_obstacles(self):
        import arm_only_plan_grasp as planner
        import pybullet as physics
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'arm.urdf'
            write_arm(path)
            with patch.object(physics, 'loadURDF', wraps=physics.loadURDF) as load:
                with planner.collision_model(path) as model:
                    with self.assertRaisesRegex(RuntimeError, 'visible clutter'):
                        self.check_path(path, scene([.04, .075, .3]), reuse=True, model=model)
                    self.assertEqual(physics.getNumBodies(physicsClientId=model[0]), 1)
                    self.check_path(path, scene(), reuse=True, model=model)
                    self.assertEqual(physics.getNumBodies(physicsClientId=model[0]), 1)
                self.assertEqual(load.call_count, 1)

    def test_private_model_does_not_touch_an_existing_physics_connection(self):
        from arm_only_plan_grasp import collision_model
        import pybullet as physics
        other = physics.connect(physics.DIRECT)
        try:
            physics.createMultiBody(0, physicsClientId=other)
            with tempfile.TemporaryDirectory() as directory:
                path = Path(directory) / 'arm.urdf'
                write_arm(path)
                with collision_model(path) as model:
                    self.assertNotEqual(model[0], other)
                    self.check_path(path, scene(), reuse=True, model=model)
            self.assertTrue(physics.isConnected(other))
            self.assertEqual(physics.getNumBodies(physicsClientId=other), 1)
        finally:
            physics.disconnect(other)

    def test_exact_reverse_preserves_clearance_and_reuses_static_checks(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'arm.urdf'
            write_arm(path)
            full = self.check_path(path, scene(), reuse=False)
            reused = self.check_path(path, scene(), reuse=True)
            self.assertEqual([item['phase'] for item in reused], [item['phase'] for item in full])
            np.testing.assert_allclose([item['table_clearance_m'] for item in reused],
                [item['table_clearance_m'] for item in full], atol=1e-10)
            self.assertEqual([item.get('reused_static_samples', 0) for item in reused],
                [0, 0, 201, 201, 0, 0])

    def test_open_finger_hits_obstacle_only_during_return(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'arm.urdf'
            write_arm(path)
            for reuse in (False, True):
                with self.assertRaisesRegex(RuntimeError, 'retract:.*visible clutter'):
                    self.check_path(path, scene([.04, .075, .3]), reuse=reuse)

    def test_newly_placed_object_still_blocks_return(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'arm.urdf'
            write_arm(path, dropped_object_interference=True)
            for reuse in (False, True):
                with self.assertRaisesRegex(RuntimeError, 'retract: unexpected object collision'):
                    self.check_path(path, scene(), reuse=reuse)


if __name__ == '__main__':
    unittest.main()
