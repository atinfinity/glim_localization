#!/usr/bin/env python3
"""Write a synthetic point cloud (ground and walls) as a binary PCD, for timing map_compiler on a large input.

  env -u PYTHONPATH $GLIM_LOC_PYTHON scripts/make_synthetic_cloud.py /ws/out/cloud.pcd --points 20000000

80 % of the points are on the ground of a square of --size m, 20 % on 20 walls across it (10 along x, 10 along y, 5 m
high), all with 2 cm of noise. The same seed, numbers and numpy version write the same file. The output is generated in
blocks, so the size does not matter for the memory. Do not commit the output.
"""
import argparse
import sys

import numpy as np

BLOCK = 1000000
WALLS = 20
WALL_HEIGHT = 5.0
NOISE = 0.02


def block(rng, n, size):
    """n points, float32 x y z: the first 80 % on the ground, the others on the walls."""
    p = np.empty((n, 3))
    ground = n * 4 // 5
    p[:ground, :2] = rng.uniform(-size / 2, size / 2, (ground, 2))
    p[:ground, 2] = 0.0
    m = n - ground
    wall = rng.integers(0, WALLS, m)
    across = ((wall // 2 + 0.5) / (WALLS // 2) - 0.5) * size
    along = rng.uniform(-size / 2, size / 2, m)
    along_x = wall % 2 == 0
    p[ground:, 0] = np.where(along_x, along, across)
    p[ground:, 1] = np.where(along_x, across, along)
    p[ground:, 2] = rng.uniform(0.0, WALL_HEIGHT, m)
    p += rng.normal(0.0, NOISE, p.shape)
    return rng.permutation(p).astype("<f4")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("out", help="the .pcd file; must not exist")
    parser.add_argument("--points", type=int, default=20000000)
    parser.add_argument("--size", type=float, default=400.0, help="edge of the square in m")
    parser.add_argument("--seed", type=int, default=106)
    args = parser.parse_args(argv)
    if args.points < 1 or not 0.0 < args.size < float("inf"):
        parser.error("--points and --size must be positive")
    rng = np.random.default_rng(args.seed)
    try:
        with open(args.out, "xb") as f:
            f.write(("# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
                     f"WIDTH {args.points}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {args.points}\nDATA binary\n").encode())
            for start in range(0, args.points, BLOCK):
                f.write(block(rng, min(BLOCK, args.points - start), args.size).tobytes())
    except OSError as e:
        print(f"cannot write {args.out}: {e}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
