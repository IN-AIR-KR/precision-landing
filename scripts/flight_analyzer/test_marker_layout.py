import unittest

from app import app, marker_layout


class MarkerLayoutTest(unittest.TestCase):
    def test_saved_size_and_ids_are_used(self):
        config = 'detection: {dictionary: 14, aruco_id: 35, small_marker_id: 228, marker_size: 0.9, small_marker_size: 0.1}'
        self.assertEqual(marker_layout(config, {}), {'outer_size_m': .9, 'assumed': False})
        self.assertIsNone(marker_layout(config.replace('aruco_id: 35', 'aruco_id: 0'), {}))

    def test_known_old_log_has_explicit_default_but_unknown_marker_has_no_texture(self):
        self.assertEqual(marker_layout('', {'/pl/detection/status': {'fields': {'marker_id': [35]}}}),
                         {'outer_size_m': .9, 'assumed': True})
        self.assertIsNone(marker_layout('', {'/pl/detection/status': {'fields': {'marker_id': [0]}}}))

    def test_marker_asset_can_be_served(self):
        with app.test_client() as client:
            response = client.get('/api/landing-marker.png')
            self.assertEqual(response.status_code, 200)
            self.assertTrue(response.data.startswith(b'\x89PNG'))
            response.close()
