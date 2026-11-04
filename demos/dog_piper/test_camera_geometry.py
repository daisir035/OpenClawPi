"""Camera math stays equivalent to the established hand-eye pipeline."""
import ast
import unittest
from pathlib import Path
import numpy as np
from arm_only_camera import flange_transform, flange_to_camera, flange_pose_error


class CameraGeometryTests(unittest.TestCase):
    def test_matches_existing_calibration_math_without_importing_pipeline(self):
        path = Path(__file__).resolve().parents[2] / 'skills/grab_skill/sam3/realsense-sam.py'
        tree = ast.parse(path.read_text())
        names = {'euler_to_rotation_matrix', 'pose_to_homogeneous_matrix',
                 'quat_pose_to_homogeneous_matrix', 'quaternion_to_rotation_matrix', 'flange_pose_error'}
        nodes = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name in names]
        calibration = next(n for n in tree.body if isinstance(n, ast.Assign)
            and any(isinstance(t, ast.Name) and t.id == 'J6_TO_CAMERA' for t in n.targets))
        namespace = {'np': np}
        exec(compile(ast.Module(body=[calibration, *nodes], type_ignores=[]), str(path), 'exec'), namespace)
        np.testing.assert_allclose(flange_to_camera(), namespace['quat_pose_to_homogeneous_matrix'](
            namespace['J6_TO_CAMERA']), atol=1e-7)
        rng = np.random.default_rng(0)
        for _ in range(20):
            before, after = rng.uniform(-1, 1, (2, 6))
            np.testing.assert_allclose(flange_transform(before), namespace['pose_to_homogeneous_matrix'](before), atol=1e-7)
            np.testing.assert_allclose(flange_pose_error(before, after), namespace['flange_pose_error'](before, after), atol=1e-7)


if __name__ == '__main__':
    unittest.main()
