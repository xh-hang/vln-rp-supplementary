import math
import unittest

import numpy as np

from navcore.geometry import GridSpec
from navcore.models import Pose2D
from navcore.waypoints import sample_local_waypoints


def make_grid(n=60):
    spec = GridSpec((0.0, 0.0), 0.05, n, n)
    free = np.ones((n, n), dtype=bool)
    return spec, free


class TestWaypoints(unittest.TestCase):
    def test_forward_ring_candidates(self):
        spec, free = make_grid()
        pose = Pose2D(1.5, 1.5, 0.0)
        wps = sample_local_waypoints(free, spec, pose)
        self.assertGreaterEqual(len(wps), 1)
        self.assertLessEqual(len(wps), 12)
        self.assertEqual([w.id for w in wps], list(range(1, len(wps) + 1)))
        for w in wps:
            self.assertGreaterEqual(w.dist_m, 0.3 - 1e-9)
            self.assertLessEqual(w.dist_m, 1.5 + 1e-9)
            self.assertLessEqual(abs(w.bearing_deg), 75.0 + 1e-6)

    def test_wall_blocks_far_points(self):
        spec, free = make_grid()
        i = spec.world_to_cell(2.0, 1.5)[0]
        free[:, i] = False
        pose = Pose2D(1.5, 1.5, 0.0)
        wps = sample_local_waypoints(free, spec, pose)
        self.assertTrue(wps, "near points on this side of the wall should remain")
        for w in wps:
            self.assertLess(w.x, 2.0 - 1e-6, w)

    def test_full_circle_fallback_when_forward_blocked(self):
        spec, free = make_grid()
        i0 = spec.world_to_cell(1.5, 1.5)[0]
        free[:, i0 + 1:] = False
        pose = Pose2D(1.5, 1.5, 0.0)
        wps = sample_local_waypoints(free, spec, pose)
        self.assertTrue(wps, "fallback should find candidates behind")
        self.assertTrue(any(abs(w.bearing_deg) > 90 for w in wps))

    def test_bearing_follows_heading(self):
        spec, free = make_grid()
        pose = Pose2D(1.5, 1.5, math.pi / 2)
        wps = sample_local_waypoints(free, spec, pose)
        self.assertTrue(wps)
        for w in wps:
            self.assertLessEqual(abs(w.bearing_deg), 75.0 + 1e-6)

    def test_buffer_start_still_has_candidates(self):
        from scipy import ndimage

        spec, free = make_grid()
        floor = np.ones((60, 60), dtype=bool)
        floor[:, 40:] = False  # obstacle band at x >= 2.0
        clearance = ndimage.distance_transform_edt(floor) * spec.res
        cand = floor & (clearance >= 0.25)
        pose = Pose2D(1.95, 1.5, math.pi)  # in the 0.4 m buffer, facing away
        wps = sample_local_waypoints(cand, spec, pose, line_free=floor)
        self.assertTrue(
            wps,
            "a robot standing in the clearance buffer must still see candidates",
        )


if __name__ == "__main__":
    unittest.main()
