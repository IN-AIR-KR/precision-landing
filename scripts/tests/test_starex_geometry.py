"""Check that simulated contact and the logged marker plane agree."""
import ast
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]


class StarexGeometryTest(unittest.TestCase):
    def test_landing_plate_fits_cabin_and_marker_fits_plate(self):
        link = ET.parse(ROOT/'simulation/gz/models/starex_moving_target/model.sdf').find('model/link')

        def bounds(element, geometry):
            center = list(map(float, element.findtext('pose').split()))[:2]
            size = list(map(float, element.findtext(geometry).split()))[:2]
            return [(c-s/2, c+s/2) for c, s in zip(center, size)]

        cabin = bounds(link.find("visual[@name='cabin_visual']"), 'geometry/box/size')
        plate = bounds(link.find("visual[@name='roof_visual']"), 'geometry/box/size')
        contact = bounds(link.find("collision[@name='roof_collision']"), 'geometry/box/size')
        marker = bounds(link.find("visual[@name='aruco_tag_visual']"), 'geometry/plane/size')
        self.assertEqual(plate, contact)
        for (c0, c1), (p0, p1), (m0, m1) in zip(cabin, plate, marker):
            self.assertGreaterEqual(p0-c0, .1-1e-9)
            self.assertGreaterEqual(c1-p1, .1-1e-9)
            self.assertGreater(m0, p0)
            self.assertLess(m1, p1)

    def test_roof_contact_and_ground_truth_use_same_height(self):
        link = ET.parse(ROOT/'simulation/gz/models/starex_moving_target/model.sdf').find('model/link')
        roof = link.find("collision[@name='roof_collision']")
        z = float(roof.findtext('pose').split()[2])
        depth = float(roof.findtext('geometry/box/size').split()[2])
        self.assertAlmostEqual(z + depth/2, 1.925)
        marker = link.find("visual[@name='aruco_tag_visual']")
        marker_z = float(marker.findtext('pose').split()[2])
        self.assertAlmostEqual(marker_z-(z+depth/2), .003)
        code = ast.parse((ROOT/'src/pl_camera/pl_camera/sim_ground_truth.py').read_text())
        mapping = next(ast.literal_eval(node) for node in ast.walk(code)
                       if isinstance(node, ast.Dict) and any(isinstance(key, ast.Constant) and key.value=='starex_moving' for key in node.keys))
        self.assertEqual(mapping['starex_moving'], ('aruco_moving_target',marker_z))

    def test_world_preserves_runtime_target_name_and_roof_has_tire_support(self):
        world = ET.parse(ROOT/'simulation/gz/worlds/starex_moving.sdf').getroot().find('world')
        target = world.find('include')
        self.assertEqual(target.findtext('name'),'aruco_moving_target')
        self.assertEqual(target.findtext('uri'),'model://starex_moving_target')
        link = ET.parse(ROOT/'simulation/gz/models/starex_moving_target/model.sdf').find('model/link')
        wheels = [el for el in link.findall('collision') if el.get('name').startswith('wheel_')]
        self.assertEqual(len(wheels),4)
        for wheel in wheels:
            self.assertAlmostEqual(float(wheel.findtext('pose').split()[2]), float(wheel.findtext('geometry/cylinder/radius')))
