#!/usr/bin/env python3
"""Generate meshes/chuck_cone.stl: the chuck as a (truncated) cone, in meters.

The URDF format has no cone primitive, so the chuck is a mesh. The cone has its base (diameter 0.08, where it meets
the F/T sensor) at z = 0 and narrows to the rod diameter at z = 0.10. Pure geometry, no ROS.

    python3 make_chuck_mesh.py [output.stl]
"""
import math
import os
import sys

BASE_RADIUS = 0.04      # base diameter 8 cm
TOP_RADIUS = 0.00125    # rod radius (rod diameter 2.5 mm): the cone ends where the rod leaves it
HEIGHT = 0.10           # 10 cm
SEGMENTS = 48


def sub(a, b):
    return [a[i] - b[i] for i in range(3)]


def cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def unit(v):
    n = math.sqrt(sum(c * c for c in v))
    return [c / n for c in v]


def facet(f, p0, p1, p2):
    """Write a triangle; the normal comes from the vertex order (counter-clockwise seen from outside)."""
    n = unit(cross(sub(p1, p0), sub(p2, p0)))
    f.write("  facet normal %.6e %.6e %.6e\n    outer loop\n" % tuple(n))
    for p in (p0, p1, p2):
        f.write("      vertex %.6e %.6e %.6e\n" % tuple(p))
    f.write("    endloop\n  endfacet\n")


def main():
    default = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "meshes", "chuck_cone.stl")
    out = sys.argv[1] if len(sys.argv) > 1 else default
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)

    bottom = []
    top = []
    for i in range(SEGMENTS):
        a = 2.0 * math.pi * i / SEGMENTS
        bottom.append([BASE_RADIUS * math.cos(a), BASE_RADIUS * math.sin(a), 0.0])
        top.append([TOP_RADIUS * math.cos(a), TOP_RADIUS * math.sin(a), HEIGHT])
    c_bottom = [0.0, 0.0, 0.0]
    c_top = [0.0, 0.0, HEIGHT]

    with open(out, "w") as f:
        f.write("solid chuck_cone\n")
        for i in range(SEGMENTS):
            j = (i + 1) % SEGMENTS
            # side wall (two triangles per segment), outward normals
            facet(f, bottom[i], bottom[j], top[j])
            facet(f, bottom[i], top[j], top[i])
            # base cap, normal -z
            facet(f, c_bottom, bottom[j], bottom[i])
            # top cap, normal +z
            facet(f, c_top, top[i], top[j])
        f.write("endsolid chuck_cone\n")
    print("wrote", out)


if __name__ == "__main__":
    main()
