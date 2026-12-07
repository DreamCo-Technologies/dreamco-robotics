import unittest
from dreamco_robotics.envelope import BuddyEnvelope, sign_envelope, verify_envelope
from dreamco_robotics.planner import Grid, plan_path, validate_path
class RoboticsPlannerTests(unittest.TestCase):
    def test_astar_routes_around_obstacle(self):
        grid=Grid(5,5,frozenset({(1,0),(1,1),(1,2)})); result=plan_path(grid,(0,0),(4,0))
        self.assertEqual(result.status,"READY_FOR_REVIEW"); self.assertTrue(result.collision_free); self.assertTrue(validate_path(grid,result.path))
        self.assertTrue(result.requires_human_approval); self.assertFalse(result.actuation_performed)
    def test_unreachable_goal_is_blocked(self):
        grid=Grid(3,3,frozenset({(1,0),(1,1),(1,2)})); self.assertEqual(plan_path(grid,(0,1),(2,1)).status,"BLOCKED_NO_SAFE_PATH")
    def test_invalid_endpoint_is_blocked(self):
        grid=Grid(2,2,frozenset({(1,1)})); self.assertEqual(plan_path(grid,(0,0),(1,1)).status,"BLOCKED_INVALID_ENDPOINT")
    def test_signed_buddy_envelope_is_repository_bound(self):
        env=BuddyEnvelope("task-1","DreamCo-Technologies/dreamco-robotics","Plan a safe route","2026-12-03T00:00:00Z",{"grid":"fixture"})
        signed=sign_envelope(env,b"test-key")
        self.assertTrue(verify_envelope(signed,b"test-key","DreamCo-Technologies/dreamco-robotics"))
        self.assertFalse(verify_envelope(signed,b"wrong-key","DreamCo-Technologies/dreamco-robotics"))
        self.assertFalse(verify_envelope(signed,b"test-key","another/repository"))
if __name__=="__main__": unittest.main()
