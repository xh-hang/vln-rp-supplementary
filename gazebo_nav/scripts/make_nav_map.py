#!/usr/bin/env python3
"""Bake the Nav2 map with correct free / obstacle / buffer semantics.

The offline PGM encodes:
  254 = navigable floor (clearance >= 0.4 m from any non-floor cell)
  205 = non-floor (actual furniture / walls / voids)
  0   = floor inside the 0.4 m clearance buffer

Nav2's map_server reads 0 as occupied, 205 as unknown and 254 as free, which
is exactly inverted for the obstacle/buffer pair. This script swaps 0 and 205
so the static layer marks the real obstacles as lethal and the clearance
buffer as unknown (treated as free with track_unknown_space=false, but
covered by the inflation layer). Free space (254) is unchanged and remains
0.4 m from every real obstacle.
"""

import argparse

import numpy as np
from PIL import Image


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--src", required=True)
    ap.add_argument("--dst", required=True)
    args = ap.parse_args()

    img = np.array(Image.open(args.src).convert("L"))
    nav = np.zeros_like(img)
    nav[img >= 240] = 254          # navigable free floor
    nav[(img >= 180) & (img < 240)] = 0   # non-floor -> occupied
    nav[img < 180] = 205           # clearance buffer -> unknown
    Image.fromarray(nav).save(args.dst)
    print(
        "wrote %s: free=%d occupied=%d unknown=%d"
        % (
            args.dst,
            int((nav == 254).sum()),
            int((nav == 0).sum()),
            int((nav == 205).sum()),
        )
    )


if __name__ == "__main__":
    main()
