import unittest

import numpy as np

from navcore.geometry import GridSpec, astar, path_length_cells


class TestGeometry(unittest.TestCase):
    def test_world_cell_roundtrip(self):
        spec = GridSpec((1.0, 2.0), 0.05, 10, 10)
        i, j = spec.world_to_cell(1.15, 2.20)
        self.assertEqual((i, j), (3, 4))
        self.assertAlmostEqual(spec.cell_to_world(3, 4)[0], 1.175)
        self.assertAlmostEqual(spec.cell_to_world(3, 4)[1], 2.225)

    def test_astar_straight(self):
        free = np.ones((10, 10), dtype=bool)
        cells = astar(free, (0, 0), (9, 0))
        self.assertEqual(len(cells), 10)
        self.assertAlmostEqual(
            path_length_cells(cells, GridSpec((0, 0), 0.05, 10, 10)), 0.45
        )

    def test_astar_around_wall(self):
        free = np.ones((10, 10), dtype=bool)
        free[:, 5] = False
        free[9, 5] = True
        cells = astar(free, (0, 0), (9, 0))
        self.assertIsNotNone(cells)
        self.assertTrue(all(free[j, i] for i, j in cells))
        self.assertGreater(
            path_length_cells(cells, GridSpec((0, 0), 0.05, 10, 10)), 0.45
        )

    def test_astar_unreachable(self):
        free = np.ones((10, 10), dtype=bool)
        free[:, 5] = False
        self.assertIsNone(astar(free, (0, 0), (9, 0)))


if __name__ == "__main__":
    unittest.main()
