import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from app import _records, start_altitude_metadata


class SidebarMetadataTest(unittest.TestCase):
    def test_prefers_declared_start_height_and_preserves_reference(self):
        self.assertEqual(start_altitude_metadata({'start_altitude_m':5.,
            'start_altitude_source':'command','start_altitude_reference':'target',
            'takeoff_altitude_m':6.94}), (5.,'command','target'))
        self.assertEqual(start_altitude_metadata({'height_above_target_m':5.,
            'takeoff_altitude_m':6.94}), (5.,'command','target'))
        self.assertEqual(start_altitude_metadata({'takeoff_altitude_m':15.}), (15.,'command','takeoff'))
        self.assertEqual(start_altitude_metadata({}), (None,None,None))

    def test_record_list_never_opens_bag_or_uses_viewer_cache(self):
        with TemporaryDirectory() as directory:
            root = Path(directory).resolve()
            for name, metadata in [('known', {'start_altitude_m':5.,'start_altitude_reference':'target'}),
                                   ('unknown', {})]:
                record=root/name; (record/'bag').mkdir(parents=True)
                (record/'bag/test.db3').write_bytes(b'not even a SQLite database')
                (record/'flight_metadata.json').write_text(json.dumps(metadata))
                (record/'.viewer-summary.json').write_text(json.dumps({'start_altitude_m':123.}))
            with patch('sqlite3.connect', side_effect=AssertionError('must not inspect bag')):
                records={row['name']:row for row in _records(root)}
            self.assertEqual(records['known']['start_altitude_m'],5.)
            self.assertIsNone(records['unknown']['start_altitude_m'])
