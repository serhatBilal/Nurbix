"""A Nurbix plugin: six steps as an STL body.

Nurbix runs this with NURBIX_INPUT (the visible bodies as a STEP file) and NURBIX_OUTPUT (a
folder); the models left in the folder are imported.
"""
import os

steps, depth, rise, width = 6, 250.0, 180.0, 900.0

model = os.environ.get("NURBIX_INPUT", "")
if model and os.path.exists(model):
    print("model in: %d bytes of STEP" % os.path.getsize(model))


def box(x0, y0, z0, x1, y1, z1):
    """The twelve triangles of a box, outward."""
    c = [(x, y, z) for z in (z0, z1) for y in (y0, y1) for x in (x0, x1)]
    quads = [(0, 2, 3, 1), (4, 5, 7, 6), (0, 1, 5, 4), (2, 6, 7, 3), (0, 4, 6, 2), (1, 3, 7, 5)]
    for a, b, d, e in quads:
        yield c[a], c[b], c[d]
        yield c[a], c[d], c[e]


out = os.path.join(os.environ.get("NURBIX_OUTPUT", "."), "stairs.stl")
with open(out, "w") as f:
    f.write("solid stairs\n")
    for k in range(steps):
        # each step a block from the floor up to its tread
        for t in box(k * depth, 0.0, 0.0, (k + 1) * depth, width, (k + 1) * rise):
            f.write("facet normal 0 0 0\n outer loop\n")
            for p in t:
                f.write("  vertex %g %g %g\n" % p)
            f.write(" endloop\nendfacet\n")
    f.write("endsolid stairs\n")
print("wrote", out)
