"""Check time domains shared by the profile and capture/filter adapters."""
from pathlib import Path
import copy
import sys
import unittest
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'src/pl_bringup'))
from pl_bringup.parameters import control_parameters


class ClockProfilesTest(unittest.TestCase):
    def test_sim_and_real_select_their_correct_px4_epoch(self):
        for profile, expected in [('sim','ros'), ('real','system')]:
            config = yaml.safe_load((ROOT/f'src/pl_bringup/config/{profile}.yaml').read_text())
            self.assertEqual(control_parameters(config['control'])['px4_sample_clock'], expected)

    def test_invalid_clock_cannot_silently_fall_back(self):
        config = yaml.safe_load((ROOT/'src/pl_bringup/config/sim.yaml').read_text())
        control = copy.deepcopy(config['control'])
        control['target_estimation']['px4_sample_clock'] = 'receipt_time'
        with self.assertRaisesRegex(ValueError, 'sample_clock'):
            control_parameters(control)
