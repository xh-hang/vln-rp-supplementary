import json
import os
import unittest

from navcore.deepseek_client import LLMResponse
from navcore.graph import GlobalGraph
from navcore.models import Pose2D
from navcore.planner import Planner, PlannerConfig

HERE = os.path.dirname(__file__)
POSE = Pose2D(0.2, 0.2, 0.0)


def load_graph():
    return GlobalGraph.load(
        os.path.join(HERE, "fixtures/graph.json"),
        os.path.join(HERE, "fixtures/occupancy.pgm"),
        os.path.join(HERE, "fixtures/occupancy.yaml"),
    )


class FakeClient:
    def __init__(self, responses):
        self.responses = list(responses)
        self.calls = []

    def complete(
        self,
        messages,
        image_path=None,
        max_tokens=1200,
        temperature=0.2,
    ):
        self.calls.append(messages)
        if not self.responses:
            raise AssertionError("FakeClient ran out of responses")
        return LLMResponse(self.responses.pop(0), 10, 5, 0.01)


def make(responses, cfg=None):
    client = FakeClient(responses)
    planner = Planner(load_graph(), client, cfg or PlannerConfig())
    return planner, client


class TestPlanner(unittest.TestCase):
    def test_decompose_sets_subgoals(self):
        p, _ = make(['{"subgoals":["s1","s2"]}'])
        p.start("go there", POSE)
        self.assertEqual(p.status().subgoals, ["s1", "s2"])

    def test_goto_returns_node_xyz(self):
        p, _ = make(
            [
                '{"subgoals":["s1"]}',
                '{"action":"goto","node_id":2,"reason":"ahead","subgoal_done":false}',
            ]
        )
        p.start("go there", POSE)
        d = p.decide(POSE, None)
        self.assertEqual(d.action, "goto")
        self.assertEqual(d.node_id, 2)
        self.assertEqual(d.node_xyz, p.graph.node_xyz(2))

    def test_invalid_node_retries_then_fallback(self):
        p, client = make(
            [
                '{"subgoals":["s1"]}',
                '{"action":"goto","node_id":999}',
                '{"action":"goto","node_id":998}',
            ]
        )
        p.start("go there", POSE)
        d = p.decide(POSE, None)
        self.assertTrue(d.fallback)
        self.assertEqual(d.action, "goto")
        self.assertIn(d.node_id, {2, 3, 5})
        self.assertEqual(len(client.calls), 3)

    def test_subgoal_done_advances_only_before_last(self):
        p, _ = make(
            [
                '{"subgoals":["s1","s2"]}',
                '{"action":"goto","node_id":2,"subgoal_done":true}',
                '{"action":"goto","node_id":3,"subgoal_done":true}',
            ]
        )
        p.start("go there", POSE)
        p.decide(POSE, None)
        self.assertEqual(p.status().current_subgoal, 1)
        p.on_nav_result(True, "ok")
        p.decide(POSE, None)
        self.assertEqual(p.status().current_subgoal, 1)
        self.assertTrue(p.final_subgoal_reached)

    def test_stop_before_last_subgoal_invalid(self):
        p, _ = make(
            [
                '{"subgoals":["s1","s2"]}',
                '{"action":"stop"}',
                '{"action":"goto","node_id":2}',
            ]
        )
        p.start("go there", POSE)
        d = p.decide(POSE, None)
        self.assertEqual(d.action, "goto")
        self.assertEqual(p.status().stop_attempts, 0)

    def test_stop_requires_confirmation(self):
        p, _ = make(
            [
                '{"subgoals":["only"]}',
                '{"action":"stop"}',
                '{"at_destination":false}',
                '{"action":"goto","node_id":2}',
                '{"action":"stop"}',
                '{"at_destination":true}',
            ]
        )
        p.start("go there", POSE)
        d1 = p.decide(POSE, None)
        self.assertEqual(d1.action, "stop_rejected")
        self.assertEqual(p.status().stop_attempts, 1)
        d2 = p.decide(POSE, None)
        self.assertEqual(d2.action, "goto")
        p.on_nav_result(True, "ok")
        d3 = p.decide(POSE, None)
        self.assertEqual(d3.action, "stop")
        self.assertEqual(p.status().outcome, "success_stop")

    def test_visited_limit_blocks_node(self):
        p, client = make(
            [
                '{"subgoals":["s1"]}',
                '{"action":"goto","node_id":3}',
            ]
        )
        p.start("go there", POSE)
        p.visits[2] = 2
        d = p.decide(POSE, None)
        self.assertEqual(d.node_id, 3)
        user = next(m for m in client.calls[-1] if m["role"] == "user")
        payload = json.loads(user["content"])
        ids = {c["id"] for c in payload["candidates"]}
        self.assertNotIn(2, ids)

    def test_loop_detection_blocks_cycle(self):
        p, _ = make(['{"subgoals":["s1"]}'])
        p.start("go there", POSE)
        for nid in (2, 5, 1, 2):
            p.pending_node_id = nid
            p.on_nav_result(True, "ok")
        self.assertIn((2, 5), p.blocked_edges)
        self.assertIn((1, 2), p.blocked_edges)

    def test_budget_max_decisions(self):
        p, _ = make(
            ['{"subgoals":["s1"]}', '{"action":"goto","node_id":2}'],
            cfg=PlannerConfig(max_decisions=1),
        )
        p.start("go there", POSE)
        p.decide(POSE, None)
        d = p.decide(POSE, None)
        self.assertEqual(p.status().outcome, "timeout")
        self.assertEqual(d.action, "stop")


if __name__ == "__main__":
    unittest.main()
