import unittest

from navcore.metrics import (
    final_distance,
    max_speed,
    path_length,
    success_flags,
)
from navcore.models import Pose2D


class TestMetrics(unittest.TestCase):
    def test_final_distance(self):
        self.assertAlmostEqual(final_distance(Pose2D(0, 0, 0), (3, 4, 0)), 5.0)

    def test_path_length(self):
        self.assertAlmostEqual(
            path_length([Pose2D(0, 0, 0), Pose2D(1, 0, 0), Pose2D(2, 0, 0)]),
            2.0,
        )

    def test_max_speed(self):
        v = max_speed([(0.0, Pose2D(0, 0, 0)), (1.0, Pose2D(2, 0, 0))])
        self.assertAlmostEqual(v, 2.0)

    def test_success_flags(self):
        self.assertTrue(success_flags(1.0, True)["strict_success"])
        self.assertFalse(success_flags(2.0, True)["strict_success"])
        self.assertTrue(success_flags(2.0, True)["r2r_success"])
        self.assertFalse(success_flags(1.0, False)["strict_success"])


if __name__ == "__main__":
    unittest.main()
