from pathlib import Path
import copy
import sys
import unittest
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'src/pl_bringup'))
from pl_bringup.parameters import control_parameters


class HorizontalGainProfilesTest(unittest.TestCase):
    def test_real_and_sim_use_separate_pitch_roll_parameters(self):
        for profile in ('real', 'sim'):
            config=yaml.safe_load((ROOT/f'src/pl_bringup/config/{profile}.yaml').read_text())
            p=control_parameters(config['control'])
            for axis,expected in [('pitch',(.6,0.,.7)),('roll',(.3,0.,.35))]:
                for term,value in zip(('p','i','d'),expected):
                    self.assertEqual(p[f'{axis}_vel_{term}_gain'],value)

    def test_old_saved_configuration_keeps_its_common_gains(self):
        control=yaml.safe_load((ROOT/'src/pl_bringup/config/sim.yaml').read_text())['control']
        control=copy.deepcopy(control)
        control['horizontal_tracking']=dict(velocity_p_gain=1.4,velocity_i_gain=.02,
                                            velocity_d_gain=.9,max_speed_mps=10.)
        p=control_parameters(control)
        for axis in ('pitch','roll'):
            self.assertEqual([p[f'{axis}_vel_{term}_gain'] for term in ('p','i','d')],[1.4,.02,.9])
