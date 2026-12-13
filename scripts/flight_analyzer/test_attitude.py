import math
import unittest
from bag_reader import attitude_degrees


def flat(q):
    return {f'q_{i}':v for i,v in enumerate(q)}


class AttitudeTest(unittest.TestCase):
    def test_identity_and_each_axis_in_px4_wxyz_order(self):
        self.assertEqual(attitude_degrees(flat([1,0,0,0])),
                         dict(roll_deg=0.,pitch_deg=0.,yaw_deg=0.))
        for index,field in [(1,'roll_deg'),(2,'pitch_deg'),(3,'yaw_deg')]:
            for angle in [-30,30]:
                q=[math.cos(math.radians(angle)/2),0,0,0]
                q[index]=math.sin(math.radians(angle)/2)
                result=attitude_degrees(flat(q))
                for key,value in result.items():
                    self.assertAlmostEqual(value,angle if key==field else 0.)

    def test_combined_rotations_normalization_and_quaternion_sign(self):
        roll,pitch,yaw=map(math.radians,[20,-15,130])
        cr,sr=math.cos(roll/2),math.sin(roll/2)
        cp,sp=math.cos(pitch/2),math.sin(pitch/2)
        cy,sy=math.cos(yaw/2),math.sin(yaw/2)
        q=[cr*cp*cy+sr*sp*sy,sr*cp*cy-cr*sp*sy,
           cr*sp*cy+sr*cp*sy,cr*cp*sy-sr*sp*cy]
        for scale in [1,2,-1]:
            result=attitude_degrees(flat([v*scale for v in q]))
            for key,expected in zip(['roll_deg','pitch_deg','yaw_deg'],[20,-15,130]):
                self.assertAlmostEqual(result[key],expected)

    def test_missing_zero_and_nonfinite_samples_remain_gaps(self):
        for sample in [{},flat([0,0,0,0]),flat([1,None,0,0]),
                       flat([float('nan'),0,0,0]),flat([float('inf'),0,0,0])]:
            self.assertTrue(all(v is None for v in attitude_degrees(sample).values()))
