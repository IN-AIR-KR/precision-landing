import json
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest
from unittest.mock import patch

import app


class VideoExportTest(unittest.TestCase):
    @unittest.skipUnless(shutil.which('ffmpeg') and shutil.which('ffprobe'), 'FFmpeg required')
    def test_encodes_irregular_frame_times_and_downloads_mp4(self):
        # PPM is self-contained and lets FFmpeg identify the image from its header.
        image = b'P6\n2 2\n255\n' + bytes([255, 0, 0])*4
        data={'video':{'t':[0.,.04,.15,.30]},'_frames':[('test',i) for i in range(4)]}
        with tempfile.TemporaryDirectory() as tmp, patch.object(app.bag_reader,'read_frame',return_value=(image,'image/jpeg')):
            output=app._encode_hud(shutil.which('ffmpeg'),data,Path(tmp))
            info=json.loads(subprocess.check_output([
                shutil.which('ffprobe'),'-v','error','-select_streams','v:0',
                '-show_frames','-show_streams','-of','json',str(output)]))
            self.assertEqual(info['streams'][0]['codec_name'],'h264')
            times=[float(frame['best_effort_timestamp_time']) for frame in info['frames']]
            self.assertGreaterEqual(len(times),4)
            for actual,expected in zip(times,[0.,.04,.15,.30]):
                self.assertAlmostEqual(actual,expected,places=3)
            with patch.object(app,'_record_path',return_value=Path('test-record')), patch.object(app,'_load_cached',return_value=data):
                response=app.app.test_client().get('/api/video.mp4?id=test-record')
                self.assertEqual(response.status_code,200)
                self.assertEqual(response.mimetype,'video/mp4')
                self.assertIn('test-record-hud.mp4',response.headers['Content-Disposition'])
                self.assertIn(b'ftyp',response.data[:32])
                self.assertEqual(len(response.data),response.content_length)
                response.close()

    def test_old_ffmpeg_fallback_is_only_for_unsupported_option(self):
        image=b'P6\n2 2\n255\n'+bytes([0,0,0])*4
        data={'video':{'t':[0.]},'_frames':[('test',0)]}
        for message,retries in [(b"Unrecognized option 'fps_mode'.",True),(b'Unknown encoder libx264',False)]:
            error=subprocess.CalledProcessError(1,['ffmpeg'],stderr=message)
            with tempfile.TemporaryDirectory() as tmp, patch.object(app.bag_reader,'read_frame',return_value=(image,'image/jpeg')), patch.object(app.subprocess,'run',side_effect=[error,None]) as run:
                if retries:
                    app._encode_hud('ffmpeg',data,Path(tmp))
                    self.assertEqual(run.call_count,2)
                    self.assertIn('-vsync',run.call_args.args[0])
                else:
                    with self.assertRaises(subprocess.CalledProcessError):
                        app._encode_hud('ffmpeg',data,Path(tmp))
                    self.assertEqual(run.call_count,1)
