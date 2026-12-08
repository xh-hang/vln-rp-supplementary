"""Occupancy grid construction and Nav2 map (PGM/YAML) export."""

from __future__ import annotations

import os
import statistics
from dataclasses import dataclass

import numpy as np
from scipy import ndimage

from .geometry import GridSpec


@dataclass
class Occupancy:
    spec: GridSpec
    floor_z: float
    free: np.ndarray  # bool [ny, nx]
    floor: np.ndarray  # bool [ny, nx]
    clearance: np.ndarray  # float metres [ny, nx]

    def write_pgm_yaml(self, pgm_path: str, yaml_path: str) -> None:
        """Write a Nav2 map.

        PGM values: 254 = navigable free cell, 205 = floor but inside the
        robot-clearance buffer (unknown), 0 = non-floor obstacle. Mapping the
        buffer to 0 would double-count clearance with Nav2's inflation layer
        and make safe graph nodes look lethal.

        PGM row 0 is world y maximum (j = ny-1); PGM column i is grid i.
        YAML origin is the world coordinate of the lower-left image corner.
        """
        ny, nx = self.free.shape
        if self.floor.shape != (ny, nx) or self.clearance.shape != (ny, nx):
            raise ValueError("free/floor/clearance must share [ny, nx]")
        with open(pgm_path, "wb") as f:
            f.write(b"P5\n%d %d\n255\n" % (nx, ny))
            for r in range(ny):
                j = ny - 1 - r
                row = np.where(
                    self.free[j],
                    np.uint8(254),
                    np.where(self.floor[j], np.uint8(205), np.uint8(0)),
                )
                f.write(row.astype(np.uint8).tobytes())
        x0, y0 = self.spec.origin
        with open(yaml_path, "w") as f:
            f.write(f"image: {os.path.basename(pgm_path)}\n")
            f.write(f"resolution: {self.spec.res}\n")
            f.write(f"origin: [{x0}, {y0}, 0.0]\n")
            f.write("negate: 0\n")
            f.write("occupied_thresh: 0.65\n")
            f.write("free_thresh: 0.196\n")


def floor_band(episodes: list[dict]) -> float:
    """Median start height of the supplied episodes (metres)."""
    return float(statistics.median(float(e["start_xyz_yaw"][2]) for e in episodes))


def build_occupancy(
    collision_stl: str,
    floor_z: float,
    spec: GridSpec,
    robot_radius: float = 0.40,
    headroom_m: float = 0.30,
) -> Occupancy:
    """Raycast the collision mesh into a 2D free/floor/clearance grid.

    Requires Open3D; import is lazy so the pure-python unit tests and the ROS2
    runtime (system Python without Open3D) can import this module.
    """
    import open3d as o3d

    mesh = o3d.io.read_triangle_mesh(collision_stl)
    if len(mesh.triangles) == 0:
        raise ValueError(f"no triangles read from {collision_stl}")
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))

    nx, ny = spec.nx, spec.ny
    xs = spec.origin[0] + (np.arange(nx) + 0.5) * spec.res
    ys = spec.origin[1] + (np.arange(ny) + 0.5) * spec.res
    X, Y = np.meshgrid(xs, ys)
    n = nx * ny

    rays = np.stack(
        [
            X.ravel(),
            Y.ravel(),
            np.full(n, floor_z + 1.2, dtype=np.float32),
            np.zeros(n, dtype=np.float32),
            np.zeros(n, dtype=np.float32),
            -np.ones(n, dtype=np.float32),
        ],
        axis=1,
    ).astype(np.float32)
    hit = scene.cast_rays(o3d.core.Tensor(rays))
    t_hit = np.asarray(hit["t_hit"].numpy(), dtype=np.float32).reshape(ny, nx)
    z_hit = floor_z + 1.2 - t_hit
    floor = np.isfinite(t_hit) & (np.abs(z_hit - floor_z) <= 0.15)

    # True horizontal clearance: distance from each free cell to the nearest
    # non-floor cell in 2D. A point-to-mesh distance at one height is dominated
    # by the floor and overstates wall/table clearance, so do not use it here.
    clearance = ndimage.distance_transform_edt(floor).astype(np.float32)
    clearance *= np.float32(spec.res)
    free = floor & (clearance >= robot_radius)
    return Occupancy(spec, floor_z, free, floor, clearance)
