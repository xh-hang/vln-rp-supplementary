import os
import tempfile
import unittest

import numpy as np

from navcore.geometry import GridSpec
from navcore.occupancy import Occupancy, floor_band


def read_pgm(path):
    with open(path, "rb") as f:
        data = f.read()
    assert data.startswith(b"P5")
    parts = data.split(b"\n", 3)
    w, h = map(int, parts[1].split())
    return w, h, parts[3]


class TestOccupancy(unittest.TestCase):
    def test_floor_band(self):
        eps = [
            {"start_xyz_yaw": [0, 0, 0.10, 0]},
            {"start_xyz_yaw": [0, 0, 0.11, 0]},
        ]
        self.assertAlmostEqual(floor_band(eps), 0.105)

    def test_pgm_orientation_and_origin(self):
        spec = GridSpec((1.0, 2.0), 0.05, 3, 2)
        # (i=1,j=1) is a non-floor obstacle -> 0; (i=1,j=0) navigable -> 254.
        floor = np.array([[True, True, True], [True, False, True]])
        free = floor.copy()
        occ = Occupancy(
            spec,
            0.1,
            free,
            floor,
            np.ones_like(free, dtype=float),
        )
        with tempfile.TemporaryDirectory() as d:
            pgm, yml = os.path.join(d, "m.pgm"), os.path.join(d, "m.yaml")
            occ.write_pgm_yaml(pgm, yml)
            w, h, raw = read_pgm(pgm)
            self.assertEqual((w, h), (3, 2))
            # cell (i=1,j=1) is obstacle; PGM row 0 = world y max (j=1)
            self.assertEqual(raw[0 * w + 1], 0)
            self.assertEqual(raw[1 * w + 1], 254)
            with open(yml) as fh:
                y = fh.read()
            self.assertIn("resolution: 0.05", y)
            self.assertIn("origin: [1.0, 2.0, 0.0]", y)

    def test_pgm_clearance_buffer_is_unknown(self):
        spec = GridSpec((1.0, 2.0), 0.05, 3, 2)
        floor = np.ones((2, 3), dtype=bool)
        free = np.array([[True, True, True], [True, False, True]])
        occ = Occupancy(
            spec, 0.1, free, floor, np.ones_like(free, dtype=float)
        )
        with tempfile.TemporaryDirectory() as d:
            pgm, yml = os.path.join(d, "m.pgm"), os.path.join(d, "m.yaml")
            occ.write_pgm_yaml(pgm, yml)
            w, h, raw = read_pgm(pgm)
            self.assertEqual(raw[0 * w + 1], 205)
            self.assertEqual(raw[1 * w + 1], 254)


if __name__ == "__main__":
    unittest.main()
