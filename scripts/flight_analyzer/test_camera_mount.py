import unittest

from app import camera_mount


class CameraMountTest(unittest.TestCase):
    def test_saved_mount_is_normalized(self):
        mount = camera_mount('control:\n  camera_extrinsic:\n    position: [0, 0, 0.1]\n    rotation: [2, 0, 0, 0]\n')
        self.assertEqual(mount, {'position': [0, 0, .1], 'rotation': [1, 0, 0, 0]})

    def test_missing_malformed_and_invalid_mounts_are_unavailable(self):
        for text in ('', '[', 'control: {}', 'control: null',
                     'control: {camera_extrinsic: {position: [0, 0, .inf], rotation: [1, 0, 0, 0]}}',
                     'control: {camera_extrinsic: {position: [0, 0, 0], rotation: [0, 0, 0, 0]}}'):
            with self.subTest(text=text):
                self.assertIsNone(camera_mount(text))
