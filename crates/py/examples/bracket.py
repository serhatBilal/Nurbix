"""A drilled, rounded bracket written as STEP and STL."""
import nurbix

base = nurbix.box(80, 40, 8)
upright = nurbix.box(8, 40, 50)
bracket = base + upright

# two bolt holes in the base, one in the upright
for x in (30, 60):
    bracket -= nurbix.cylinder(4.5, 20).moved(x, 20, -5)
bracket -= nurbix.cylinder(6, 20).rotated((0, 1, 0), 90).moved(-5, 20, 32)

# the outer upright edges of the upright rounded
outer = [
    e.index
    for e in bracket.edges
    if e.kind == "line" and abs(e.length - 50) < 1e-6 and e.midpoint[0] < 1e-6
]
bracket = bracket.fillet(4, outer)

print(bracket, "volume %.1f mm3" % bracket.volume, "closed", bracket.closed)
nurbix.write("bracket.step", [bracket.named("bracket")])
nurbix.write("bracket.stl", [bracket])
