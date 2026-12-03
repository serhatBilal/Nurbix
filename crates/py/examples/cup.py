"""A revolved cup hollowed out, and what a file's parts weigh."""
import nurbix

outline = nurbix.Profile.polygon([(0, 0), (30, 0), (40, 60), (0, 60)])
solid = outline.revolve(360, "y")
top = max(solid.faces, key=lambda f: f.center[1])
cup = solid.shell(2, open=[top.index])
print("cup: %.0f mm3 of material, holds %.0f mm3" % (cup.volume, solid.volume - cup.volume))

nurbix.write("cup.step", [cup.named("cup")])
for part in nurbix.read("cup.step"):
    lo, hi = part.bounds
    size = [round(b - a, 1) for a, b in zip(lo, hi)]
    print("%s: %d faces, box %s, %.1f g in aluminium" % (part.name, len(part.faces), size, part.volume * 2.7e-3))
