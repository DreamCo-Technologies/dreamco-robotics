import unittest
from dreamco_robotics.planning import astar
class PlanningTests(unittest.TestCase):
    def test_path_avoids_obstacle(self):
        path=astar(4,3,(0,0),(3,0),obstacles={(1,0),(2,0)})
        self.assertEqual(path[0],(0,0)); self.assertEqual(path[-1],(3,0))
        self.assertFalse(any(point in {(1,0),(2,0)} for point in path))
    def test_blocked_goal_returns_none(self):
        self.assertIsNone(astar(2,2,(0,0),(1,1),obstacles={(1,1)}))
    def test_invalid_grid_rejected(self):
        with self.assertRaises(ValueError): astar(0,2,(0,0),(1,1))
if __name__=="__main__": unittest.main()
