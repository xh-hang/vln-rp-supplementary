import math
import unittest

import numpy as np

from navcore.accum_graph import AccNode, AccumGraph
from navcore.geometry import GridSpec
from navcore.models import Pose2D


def make_world(n=100):
    spec = GridSpec((0.0, 0.0), 0.05, n, n)
    free = np.ones((n, n), dtype=bool)
    floor = np.ones((n, n), dtype=bool)
    clearance = np.ones((n, n), dtype=np.float32)
    return spec, free, floor, clearance


class TestAccumGraph(unittest.TestCase):
    def test_update_adds_nodes_and_candidates(self):
        spec, free, floor, clearance = make_world()
        g = AccumGraph()
        g.update(Pose2D(2.5, 2.5, 0.0), free, floor, clearance, spec)
        self.assertGreater(len(g.nodes), 0)
        rows = g.candidates(Pose2D(2.5, 2.5, 0.0), max_dist=2.0)
        self.assertTrue(rows)
        for r in rows:
            self.assertLessEqual(r["dist_m"], 2.0 + 1e-6)
            self.assertLessEqual(abs(r["bearing_deg"]), 75.0 + 1e-6)

    def test_nodes_outside_forward_cone_are_excluded(self):
        spec, free, floor, clearance = make_world()
        g = AccumGraph()
        g.nodes.append(AccNode(1, 2.5, 4.0))
        rows = g.candidates(Pose2D(2.5, 2.5, 0.0), max_dist=2.5)
        self.assertFalse(rows, "a node directly behind must not be a candidate")

    def test_visited_marking(self):
        spec, free, floor, clearance = make_world()
        g = AccumGraph()
        g.update(Pose2D(2.5, 2.5, 0.0), free, floor, clearance, spec)
        for nd in g.nodes:
            g.mark_visited(nd.x, nd.y)
        self.assertTrue(all(n.visited for n in g.nodes))
        rows = g.candidates(Pose2D(2.5, 2.5, 0.0), max_dist=2.0)
        self.assertTrue(any(r["visited"] for r in rows))

    def test_explored_radius_limits_growth(self):
        spec, free, floor, clearance = make_world()
        g = AccumGraph()
        g.update(Pose2D(2.5, 2.5, 0.0), free, floor, clearance, spec,
                 explored_radius=1.0)
        for n in g.nodes:
            self.assertLessEqual(math.hypot(n.x - 2.5, n.y - 2.5), 1.0 + 1e-6)


if __name__ == "__main__":
    unittest.main()
