import unittest

from dreamco_robotics.envelope import BuddyEnvelope, sign_envelope, verify_envelope
from dreamco_robotics.planner import Grid, MAX_GRID_CELLS, plan_path, validate_path


class RoboticsPlannerTests(unittest.TestCase):
    def test_astar_routes_around_obstacle(self):
        grid = Grid(5, 5, {(1, 0), (1, 1), (1, 2)})
        result = plan_path(grid, (0, 0), (4, 0))
        self.assertEqual(result.status, "READY_FOR_REVIEW")
        self.assertTrue(result.collision_free)
        self.assertTrue(validate_path(grid, result.path))
        self.assertEqual(result.cost, len(result.path) - 1)
        self.assertTrue(result.requires_human_approval)
        self.assertFalse(result.actuation_performed)

    def test_unreachable_goal_is_blocked(self):
        grid = Grid(3, 3, {(1, 0), (1, 1), (1, 2)})
        self.assertEqual(plan_path(grid, (0, 1), (2, 1)).status, "BLOCKED_NO_SAFE_PATH")

    def test_invalid_endpoint_is_blocked(self):
        grid = Grid(2, 2, {(1, 1)})
        self.assertEqual(plan_path(grid, (0, 0), (1, 1)).status, "BLOCKED_INVALID_ENDPOINT")

    def test_grid_dimensions_and_obstacles_are_bounded_and_typed(self):
        with self.assertRaises(ValueError):
            Grid(True, 2)
        with self.assertRaises(ValueError):
            Grid(0, 2)
        with self.assertRaises(ValueError):
            Grid(MAX_GRID_CELLS + 1, 1)
        with self.assertRaises(ValueError):
            Grid(2, 2, {(2, 0)})
        with self.assertRaises(ValueError):
            Grid(2, 2, {("1", 0)})

    def test_malformed_coordinates_and_paths_fail_closed(self):
        grid = Grid(3, 3)
        with self.assertRaises(ValueError):
            plan_path(grid, (False, 0), (2, 2))
        self.assertFalse(validate_path(grid, [(0, 0), (0, 1)]))
        self.assertFalse(validate_path(grid, [(0, 0), (2, 2)]))
        self.assertFalse(validate_path(grid, [(0, 0), (1, 0), (1, 1)] ) is False)

    def test_signed_buddy_envelope_is_repository_bound(self):
        envelope = BuddyEnvelope(
            "task-1",
            "DreamCo-Technologies/dreamco-robotics",
            "Plan a safe route",
            "2026-12-03T00:00:00Z",
            {"grid": "fixture"},
        )
        signed = sign_envelope(envelope, b"test-key")
        self.assertTrue(verify_envelope(signed, b"test-key", "DreamCo-Technologies/dreamco-robotics"))
        self.assertFalse(verify_envelope(signed, b"wrong-key", "DreamCo-Technologies/dreamco-robotics"))
        self.assertFalse(verify_envelope(signed, b"test-key", "another/repository"))


if __name__ == "__main__":
    unittest.main()
