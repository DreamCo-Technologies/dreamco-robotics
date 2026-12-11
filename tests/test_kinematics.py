import unittest
from dreamco_robotics.kinematics import differential_drive,within_speed_limit
class KinematicsTests(unittest.TestCase):
 def test_straight_line(self):
  c=differential_drive(1,0,.5);self.assertEqual((c.left_mps,c.right_mps),(1,1))
 def test_turn(self):
  c=differential_drive(0,2,.5);self.assertAlmostEqual(c.left_mps,-.5);self.assertTrue(within_speed_limit(c,.5))
 def test_invalid_geometry(self):
  with self.assertRaises(ValueError):differential_drive(1,0,0)
if __name__=="__main__":unittest.main()
