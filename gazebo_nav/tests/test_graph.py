import os
import unittest

from navcore.graph import GlobalGraph
from navcore.models import Pose2D

HERE = os.path.dirname(__file__)


class TestGraph(unittest.TestCase):
    def setUp(self):
        self.g = GlobalGraph.load(
            os.path.join(HERE, "fixtures/graph.json"),
            os.path.join(HERE, "fixtures/occupancy.pgm"),
            os.path.join(HERE, "fixtures/occupancy.yaml"),
        )

    def test_nearest_node(self):
        self.assertEqual(self.g.nearest_node(Pose2D(0.2, 0.2, 0.0)), 1)

    def test_candidates_relative_and_turn_class(self):
        cands = self.g.candidates(Pose2D(0.0, 0.0, 0.0), 1, {})
        self.assertTrue(cands)
        c = cands[0]
        self.assertAlmostEqual(
            (c.rel_forward_m**2 + c.rel_right_m**2) ** 0.5, c.dist_m, places=6
        )
        self.assertIn(
            c.turn_class,
            {
                "front",
                "front-right",
                "right",
                "back-right",
                "back",
                "back-left",
                "left",
                "front-left",
            },
        )

    def test_candidate_a_star_uses_same_pgm(self):
        # fixture: node 4 is behind a solid wall -> unreachable; node 2 is
        # on the same side as node 1 -> reachable.
        cands = {
            c.node_id: c
            for c in self.g.candidates(Pose2D(0.0, 0.0, 0.0), 1, {})
        }
        self.assertTrue(cands[2].a_star_reachable)
        self.assertIsNone(cands[4].a_star_len_m)

    def test_pgm_is_flipped_to_world_rows(self):
        # fixture PGM row 0 (image top) is an obstacle; after loading it must
        # land on world j = ny-1, not j = 0.
        ny = self.g.spec.ny
        self.assertFalse(self.g.free[ny - 1, 10])
        self.assertTrue(self.g.free[0, 10])

    def test_candidate_max_15(self):
        cands = self.g.candidates(Pose2D(0.0, 0.0, 0.0), 1, {}, max_n=15)
        self.assertLessEqual(len(cands), 15)


if __name__ == "__main__":
    unittest.main()
