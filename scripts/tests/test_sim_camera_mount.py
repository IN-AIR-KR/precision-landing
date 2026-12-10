"""Check the rendered camera mounting against the controller and HUD extrinsics."""
from pathlib import Path
import math
import unittest
import xml.etree.ElementTree as ET

import numpy as np
import yaml


ROOT = Path(__file__).resolve().parents[2]


class PortraitCameraMountTest(unittest.TestCase):
    def test_sdf_mount_matches_optical_to_frd_configuration(self):
        model = ET.parse(ROOT / 'simulation/gz/models/x500_mono_cam_down/model.sdf').getroot().find('model')
        camera = next(i for i in model.findall('include') if i.findtext('uri') == 'model://mono_cam')
        x, y, z, roll, pitch, yaw = map(float, camera.findtext('pose').split())
        self.assertEqual(roll, 0.)
        ry = np.array([[math.cos(pitch), 0, math.sin(pitch)], [0, 1, 0],
                       [-math.sin(pitch), 0, math.cos(pitch)]])
        rz = np.array([[math.cos(yaw), -math.sin(yaw), 0], [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]])
        # Gazebo camera: X forward, Y left, Z up. ROS optical: X right, Y down, Z forward.
        optical_to_gazebo = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
        flu_to_frd = np.diag([1., -1., -1.])
        rendered = flu_to_frd @ rz @ ry @ optical_to_gazebo
        config = yaml.safe_load((ROOT / 'src/pl_bringup/config/sim.yaml').read_text())
        mount = config['control']['camera_extrinsic']
        self.assertEqual(mount['rotation'], [0., 0., 0., 1.])
        np.testing.assert_allclose(rendered, np.diag([-1., -1., 1.]), atol=1e-12)
        np.testing.assert_allclose(flu_to_frd @ [x, y, z], mount['position'], atol=1e-12)
        # The wide horizontal optical axis is along body X, not body Y.
        np.testing.assert_allclose(rendered[:, 0], [-1, 0, 0], atol=1e-12)
        np.testing.assert_allclose(rendered[:, 2], [0, 0, 1], atol=1e-12)


if __name__ == '__main__':
    unittest.main()
