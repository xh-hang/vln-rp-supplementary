import unittest

import numpy as np

from navcore.geometry import GridSpec
from navcore.graph_build import build_edges, sample_nodes, segment_rooms
from navcore.occupancy import Occupancy


def two_room_occ():
    free = np.ones((20, 40), dtype=bool)
    free[:, 20] = False  # wall
    free[8:12, 20] = True  # door
    spec = GridSpec((0.0, 0.0), 0.10, 40, 20)
    return Occupancy(
        spec, 0.0, free, free.copy(), np.ones_like(free, dtype=float)
    )


class TestGraphBuild(unittest.TestCase):
    def test_segment_two_rooms(self):
        labels, rooms, portals = segment_rooms(two_room_occ(), door_erode_m=0.30)
        self.assertEqual(len(rooms), 2)
        self.assertTrue(
            any(abs(i - 20) <= 2 and 8 <= j <= 12 for i, j in portals)
        )

    def test_sample_nodes_avoid_obstacles(self):
        occ = two_room_occ()
        labels, rooms, portals = segment_rooms(occ, 0.30)
        nodes = sample_nodes(occ, rooms, portals, spacing_m=1.0)
        self.assertGreater(len(nodes), 2)
        for n in nodes:
            i, j = occ.spec.world_to_cell(n.xyz[0], n.xyz[1])
            self.assertTrue(occ.free[j, i])

    def test_edges_connect_rooms(self):
        occ = two_room_occ()
        labels, rooms, portals = segment_rooms(occ, 0.30)
        nodes = sample_nodes(occ, rooms, portals, spacing_m=1.0)
        edges = build_edges(occ, nodes, occ.spec, knn=8)
        left = [n.id for n in nodes if n.xyz[0] < 2.0]
        right = [n.id for n in nodes if n.xyz[0] > 2.0]
        self.assertTrue(
            any(
                (e.a in left and e.b in right)
                or (e.a in right and e.b in left)
                for e in edges
            )
        )
        for e in edges:
            for x, y, _ in e.path:
                i, j = occ.spec.world_to_cell(x, y)
                self.assertTrue(occ.free[j, i])


if __name__ == "__main__":
    unittest.main()
