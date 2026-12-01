#!/usr/bin/env python3
"""The STL of the mesh piece of sim/worlds/sim_eval_yard_mesh.sdf (docs/sim_eval.md, "Yard with a mesh"; issue 131).

  mesh_piece.py write <out dir>     writes <out dir>/yard_piece.stl (ASCII) and prints its triangle count and bounds
  mesh_piece.py info                prints the same without writing

The piece is a convex polygon table, extruded from z = 0 to a tilted top: the top height rises linearly with x, so
the top face is a plane that is neither horizontal nor vertical and the piece is not a box. The side faces are
vertical. Every width is far above the coarsest map voxel (2 m). Coordinates are world coordinates (the model pose
in the world is the identity). Standard library only, so that it runs in the simulation image without a build; the
file is generated under out/ and never committed.
"""
import os
import sys

# Footprint, counter-clockwise, in metres (x, y). East of the path (x = 42) and clear of the east wall (x = 60).
FOOTPRINT = ((47.0, 10.0), (55.0, 10.0), (56.0, 18.0), (52.0, 26.0), (46.5, 20.0))
TOP_Z0 = 2.0      # top height at x = TOP_X0
TOP_X0 = 46.0
TOP_SLOPE = 0.2   # d(top z) / dx
NAME = "yard_piece.stl"


def top_z(x):
    return TOP_Z0 + TOP_SLOPE * (x - TOP_X0)


def area2(polygon):
    return sum(x0 * y1 - x1 * y0 for (x0, y0), (x1, y1) in zip(polygon, polygon[1:] + polygon[:1]))


def triangles():
    """Outward-facing triangles ((x, y, z) x 3): a fan on the top and on the bottom, two per side face."""
    assert area2(FOOTPRINT) > 0, "the footprint must be counter-clockwise"
    n = len(FOOTPRINT)
    bottom = [(x, y, 0.0) for x, y in FOOTPRINT]
    top = [(x, y, top_z(x)) for x, y in FOOTPRINT]
    tris = []
    for i in range(1, n - 1):
        tris.append((top[0], top[i], top[i + 1]))
        tris.append((bottom[0], bottom[i + 1], bottom[i]))
    for i in range(n):
        j = (i + 1) % n
        tris.append((bottom[i], bottom[j], top[j]))
        tris.append((bottom[i], top[j], top[i]))
    return tris


def normal(tri):
    (ax, ay, az), (bx, by, bz), (cx, cy, cz) = tri
    ux, uy, uz, vx, vy, vz = bx - ax, by - ay, bz - az, cx - ax, cy - ay, cz - az
    nx, ny, nz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
    length = (nx * nx + ny * ny + nz * nz) ** 0.5
    return nx / length, ny / length, nz / length


def bounds():
    pts = [p for tri in triangles() for p in tri]
    return tuple((min(p[k] for p in pts), max(p[k] for p in pts)) for k in range(3))


def stl_text():
    lines = ["solid yard_piece"]
    for tri in triangles():
        lines.append("  facet normal %.6f %.6f %.6f" % normal(tri))
        lines.append("    outer loop")
        lines.extend("      vertex %.6f %.6f %.6f" % p for p in tri)
        lines.append("    endloop")
        lines.append("  endfacet")
    lines.append("endsolid yard_piece")
    return "\n".join(lines) + "\n"


def main(argv):
    if len(argv) == 3 and argv[1] == "write":
        os.makedirs(argv[2], exist_ok=True)
        path = os.path.join(argv[2], NAME)
        with open(path, "w") as handle:
            handle.write(stl_text())
        print(path)
    elif not (len(argv) == 2 and argv[1] == "info"):
        print(__doc__, file=sys.stderr)
        return 2
    print("triangles", len(triangles()), "bounds", bounds())
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
