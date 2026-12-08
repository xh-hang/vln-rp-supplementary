import unittest

import numpy as np

from navcore.deepseek_client import LLMResponse
from navcore.geometry import GridSpec
from navcore.graph import GlobalGraph
from navcore.models import Pose2D
from navcore.vln_planner import VLNConfig, VLNPlanner


class SeqClient:
    def __init__(self, replies):
        if isinstance(replies, str):
            replies = [replies]
        self.replies = list(replies)
        self.calls = 0

    def complete(self, messages, image_path=None, image_paths=None,
                 max_tokens=1200, temperature=0.2):
        self.calls += 1
        text = self.replies[min(self.calls - 1, len(self.replies) - 1)]
        return LLMResponse(text, 10, 10, 0.01)


def make_planner(reply, cfg=None):
    spec = GridSpec((0.0, 0.0), 0.05, 60, 60)
    free = np.ones((60, 60), dtype=bool)
    graph = GlobalGraph({"nodes": [], "edges": []}, free, spec)
    return VLNPlanner(graph, SeqClient(reply), cfg or VLNConfig())


LOOSE = VLNConfig(min_subtask_decisions=0, min_subtask_move_m=0.0)


class TestVLNPlanner(unittest.TestCase):
    def test_parse_action_variants(self):
        ids = {1, 2, 3}
        self.assertEqual(
            VLNPlanner.parse_action({"action": 2}, ids), ("goto", 2, None)
        )
        self.assertEqual(
            VLNPlanner.parse_action({"action": "3"}, ids), ("goto", 3, None)
        )
        self.assertEqual(
            VLNPlanner.parse_action({"action": "L"}, ids), ("turn", None, "L")
        )
        self.assertEqual(
            VLNPlanner.parse_action({"action": "b"}, ids), ("turn", None, "B")
        )
        self.assertEqual(
            VLNPlanner.parse_action({"action": -1}, ids),
            ("subgoal", None, None),
        )
        for bad in ({"action": 9}, {"action": "steer"}, {}, {"action": True}):
            with self.assertRaises(ValueError):
                VLNPlanner.parse_action(bad, ids)

    def test_decide_goto_waypoint(self):
        p = make_planner(
            '{"subtasks":["go"],"action":1,"plan":"ahead","curr_step":"move"}'
        )
        p.start("walk to the kitchen", Pose2D(1.5, 1.5, 0.0))
        d = p.decide(Pose2D(1.5, 1.5, 0.0))
        self.assertEqual(d.action, "goto")
        self.assertEqual(d.waypoint_id, 1)
        self.assertIsNotNone(d.target_xyz)
        self.assertLessEqual(abs(d.target_xyz[0] - 1.5), 1.6)
        self.assertIsNotNone(p.pending)

    def test_decide_turn_and_subgoal_and_stop(self):
        p = make_planner('{"subtasks":["a","b"],"action":"L"}')
        p.start("go somewhere", Pose2D(1.5, 1.5, 0.0))
        d = p.decide(Pose2D(1.5, 1.5, 0.0))
        self.assertEqual((d.action, d.turn), ("turn", "L"))

        p2 = make_planner('{"subtasks":["a","b"],"action":-1}', LOOSE)
        p2.start("stop in front of barstools", Pose2D(1.5, 1.5, 0.0))
        self.assertEqual(p2.current_subgoal, 0)
        d = p2.decide(Pose2D(1.5, 1.5, 0.0))
        self.assertEqual(d.action, "subgoal")
        self.assertEqual(p2.current_subgoal, 1)
        p2.semantic_objs = [{"label": "barstool", "dist": 1.0}]
        d = p2.decide(Pose2D(1.5, 1.5, 0.0))
        self.assertEqual(d.action, "stop")
        self.assertEqual(p2.outcome, "success_stop")

    def test_invalid_output_falls_back_to_a_waypoint(self):
        p = make_planner('{"subtasks":["a"],"action":99}')
        p.start("go", Pose2D(1.5, 1.5, 0.0))
        d = p.decide(Pose2D(1.5, 1.5, 0.0))
        self.assertEqual(d.action, "goto")
        self.assertTrue(d.fallback)
        self.assertIn(d.waypoint_id, {w.id for w in p.last_waypoints})

    def test_loop_is_reported_as_stuck(self):
        p = make_planner('{"subtasks":["a"],"action":1}')
        p.decision_positions = [(1.5, 1.5)] + [(2.0, 1.5)] * 8 + [(1.5, 1.5)]
        p.last_positions = [(2.0, 1.5), (1.9, 1.5), (1.5, 1.5)]
        self.assertTrue(p._stuck())

    def test_intermediate_completion_advances(self):
        p = make_planner('{"subtasks":["a","b"],"action":-1}')
        p.start("turn right after couch, stop in front of barstools",
                Pose2D(1.5, 1.5, 0.0))
        p.subgoals = ["a", "b"]
        d = p.decide(Pose2D(1.5, 1.5, 0.0))
        self.assertEqual(d.action, "subgoal")
        self.assertEqual(p.current_subgoal, 1)
        self.assertFalse(p.rejected_completion)


if __name__ == "__main__":
    unittest.main()
