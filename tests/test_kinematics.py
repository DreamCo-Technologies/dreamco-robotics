import unittest
from dreamco_robotics.kinematics import (
    WheelCommand,
    clamp_wheel_command,
    differential_drive,
    within_speed_limit,
)


class KinematicsTests(unittest.TestCase):
    def test_straight_and_turning_commands(self):
        straight = differential_drive(1.0, 0.0, 0.5)
        self.assertEqual(straight, WheelCommand(1.0, 1.0))
        turn = differential_drive(0.0, 2.0, 0.5)
        self.assertEqual(turn, WheelCommand(-0.5, 0.5))

    def test_invalid_geometry_and_nonfinite_values_fail_closed(self):
        for args in ((1, 0, 0), (1, float("nan"), 0.5), (1, 0, float("inf")), (True, 0, 0.5)):
            with self.subTest(args=args), self.assertRaises(ValueError):
                differential_drive(*args)

    def test_speed_limit_and_proportional_clamp(self):
        command = differential_drive(2.0, 2.0, 0.5)
        self.assertFalse(within_speed_limit(command, 1.0))
        clamped = clamp_wheel_command(command, 1.0)
        self.assertTrue(within_speed_limit(clamped, 1.0))
        self.assertAlmostEqual(
            clamped.left_mps / clamped.right_mps,
            command.left_mps / command.right_mps,
        )

    def test_invalid_limit_is_rejected_or_blocked(self):
        command = WheelCommand(0.1, 0.1)
        self.assertFalse(within_speed_limit(command, float("nan")))
        with self.assertRaises(ValueError):
            clamp_wheel_command(command, -1.0)


if __name__ == "__main__":
    unittest.main()
