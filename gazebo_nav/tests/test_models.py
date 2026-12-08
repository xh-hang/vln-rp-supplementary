import unittest

from navcore.models import Pose2D, Decision, PlannerStatus


class TestModels(unittest.TestCase):
    def test_pose2d_is_frozen(self):
        p = Pose2D(1.0, 2.0, 0.5)
        self.assertEqual((p.x, p.y, p.yaw), (1.0, 2.0, 0.5))
        with self.assertRaises(Exception):
            p.x = 3.0

    def test_decision_to_dict_serializes_node_xyz(self):
        d = Decision("goto", 7, (1.0, 2.0, 0.1), "s1", "because", False, 12, 1.5, "raw")
        out = d.to_dict()
        self.assertEqual(out["action"], "goto")
        self.assertEqual(out["node_xyz"], [1.0, 2.0, 0.1])
        self.assertEqual(out["fallback"], False)

    def test_status_defaults(self):
        s = PlannerStatus("running", 0, 0, 0, 0, ["go"])
        self.assertEqual(s.current_subgoal, 0)


if __name__ == "__main__":
    unittest.main()
