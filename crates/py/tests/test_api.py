"""Checks of the Python API; run with tests/run.sh (builds the module first)."""
import math
import os
import sys
import tempfile

import nurbix


def close(a, b, rel=1e-6):
    return abs(a - b) <= rel * max(1.0, abs(a), abs(b))


def test_primitives():
    b = nurbix.box(40, 30, 20)
    assert close(b.volume, 24000) and close(b.area, 2 * (1200 + 800 + 600))
    assert b.closed and b.bounds == ((0, 0, 0), (40, 30, 20))
    assert all(close(x, y) for x, y in zip(b.center, (20, 15, 10)))
    assert len(b.faces) == 6 and len(b.edges) == 12
    c = nurbix.cylinder(5, 10)
    assert close(c.volume, math.pi * 250, 5e-3)
    s = nurbix.sphere(3)
    assert close(s.volume, 4 / 3 * math.pi * 27, 1e-2)
    assert nurbix.cone(4, 9).closed and nurbix.torus(10, 2).closed
    for bad in (lambda: nurbix.box(0, 1, 1), lambda: nurbix.torus(1, 2)):
        try:
            bad()
            raise AssertionError("accepted")
        except ValueError:
            pass


def test_moves():
    b = nurbix.box(2, 3, 4)
    m = b.moved(10, 0, -1)
    assert m.bounds == ((10, 0, -1), (12, 3, 3)) and b.bounds[0] == (0, 0, 0)
    r = b.rotated((0, 0, 1), 90)
    lo, hi = r.bounds
    assert all(close(x, y, 1e-9) for x, y in zip(lo + hi, (-3, 0, 0, 0, 2, 4)))
    about = b.rotated((0, 0, 1), 180, origin=(1, 1.5, 0))
    assert all(close(x, y, 1e-9) for x, y in zip(about.bounds[0] + about.bounds[1], (0, 0, 0, 2, 3, 4)))
    assert close(b.scaled(2).volume, 8 * 24)


def test_booleans():
    plate = nurbix.box(40, 30, 10)
    hole = nurbix.cylinder(5, 20).moved(20, 15, -5)
    cut = plate - hole
    assert cut.closed and close(cut.volume, 12000 - math.pi * 250, 5e-3)
    assert close((plate + nurbix.box(10, 10, 10).moved(35, 0, 0)).volume, 12000 + 500)
    assert close((plate & nurbix.box(10, 10, 30).moved(35, 25, -10)).volume, 5 * 5 * 10)
    assert close(plate.cut(hole).volume, cut.volume) and close(plate.union(hole).volume, (plate + hole).volume)
    walls = [f for f in cut.faces if f.kind == "cylinder"]
    assert walls and all(close(f.radius, 5) for f in walls)
    assert close(sum(f.area for f in walls), 2 * math.pi * 5 * 10, 1e-6)


def test_stretched():
    rod = nurbix.cylinder(5, 10)
    s = rod.stretched((2, 1, 1), about=(0, 0, 5))
    assert s.closed and close(s.volume, 2 * rod.volume, 1e-3), s.volume
    assert close(rod.stretched((1, 1, 3)).volume, 3 * rod.volume)
    try:
        rod.stretched((1, 0, 1))
        raise AssertionError("accepted")
    except ValueError:
        pass


def test_flex():
    bar = nurbix.box(6, 10, 100).moved(-3, -5, -50)
    low = (0, 0, -30)
    bent = bar.bent(90, 40, start=low)
    assert bent.closed and close(bent.volume, 6000, 1e-6), bent.volume
    assert bent.bounds[1][0] > 60, bent.bounds
    assert close(bar.twisted(90, 40, start=low).volume, 6000, 1e-4)
    thin = 60 * (20 + 40 * 1.75 / 3 + 40 / 4)
    assert close(bar.tapered(0.5, 40, start=low).volume, thin, 1e-6)
    assert close(bar.drawn_out(70, 40, start=low).volume, 60 * 130, 1e-6)
    for bad in (lambda: bar.bent(180, 5), lambda: bar.bent(90, 40, towards=(0, 0, 1))):
        try:
            bad()
            raise AssertionError("accepted")
        except ValueError:
            pass


def test_full_round():
    fin = nurbix.box(6, 40, 25)
    top = [f.index for f in fin.faces if f.normal[2] > 0.9]
    r = fin.full_round(top[0])
    assert r.closed and close(r.volume, 6000 - (4 - math.pi) * 4.5 * 40), r.volume
    try:
        fin.full_round(99)
        raise AssertionError("accepted")
    except ValueError:
        pass


def test_wrap():
    rod = nurbix.cylinder(20, 60)
    wall = [f.index for f in rod.faces if f.kind == "cylinder"][0]
    pad = nurbix.Profile.polygon([(-6, -3), (6, -3), (6, 3), (-6, 3)])
    for h in (1.5, -1.5):
        r = rod.wrap(pad, wall, h, (0, 20, 30))
        grown = 72 * h * (1 + h / 40)
        assert r.closed and abs(r.volume - rod.volume - grown) < 0.05, r.volume
    assert len(rod.wrap(pad, wall, 0, (0, 20, 30)).faces) == 4
    try:
        rod.wrap(nurbix.Profile.circle(70), wall, 1, (0, 20, 30))
        raise AssertionError("accepted")
    except RuntimeError:
        pass


def test_fillet_chamfer_shell():
    b = nurbix.box(40, 30, 20)
    upright = [e.index for e in b.edges if e.kind == "line" and close(e.length, 20)]
    assert len(upright) == 4
    r = b.fillet(3, upright)
    lost = 4 * (9 - math.pi * 9 / 4) * 20
    assert r.closed and close(r.volume, 24000 - lost, 2e-3), (r.volume, 24000 - lost)
    assert len([f for f in r.faces if f.kind == "cylinder"]) == 4
    s = b.fillet(3, upright, smooth=True)
    assert s.closed and r.volume < s.volume < 24000, (r.volume, s.volume)
    c = b.chamfer(2, upright[:1])
    assert close(c.volume, 24000 - 2 * 2 / 2 * 20)
    c = b.chamfer(2, upright[:1], second=3)
    assert close(c.volume, 24000 - 2 * 3 / 2 * 20)
    c = b.chamfer(2, upright[:1], angle=60, swap=True)
    assert close(c.volume, 24000 - 2 * 2 * math.sqrt(3) / 2 * 20)
    top = [f.index for f in b.faces if f.kind == "plane" and f.normal[2] > 0.9]
    assert len(top) == 1 and close(b.faces[top[0]].center[2], 20)
    cup = b.shell(2, open=top)
    assert cup.closed and close(cup.volume, 24000 - 36 * 26 * 18)
    for bad in (lambda: b.fillet(1, [99]), lambda: b.shell(1, open=[6]),
                lambda: b.chamfer(1, [99], second=2), lambda: b.chamfer(1, [0], second=2, angle=9)):
        try:
            bad()
            raise AssertionError("accepted")
        except ValueError:
            pass
    try:
        b.fillet(100, upright)
        raise AssertionError("a radius larger than the box")
    except RuntimeError:
        pass


def test_profiles():
    p = nurbix.Profile.rectangle(30, 20).with_circular_hole(4, (15, 10))
    assert close(p.area, 600 - math.pi * 16, 1e-9)
    assert close(p.extrude(5).volume, 5 * p.area, 5e-3)
    tri = nurbix.Profile.polygon([(0, 0), (0, 3), (4, 0)])  # clockwise: turned round
    assert close(tri.area, 6) and close(tri.extrude(2).volume, 12)
    frame = nurbix.Profile.rectangle(10, 10).with_hole(nurbix.Profile.polygon([(2, 2), (8, 2), (8, 8), (2, 8)]))
    assert close(frame.extrude(1).volume, 64)
    ring = nurbix.Profile.polygon([(5, 0), (7, 0), (7, 3), (5, 3)])
    solid = ring.revolve(360, "y")
    assert solid.closed and close(solid.volume, math.pi * (49 - 25) * 3, 5e-3)
    assert close(ring.revolve(90).volume, solid.volume / 4, 5e-3)
    assert close(nurbix.Profile.regular(6, 10).area, 6 * math.sqrt(3) / 4 * 100)
    assert close(nurbix.Profile.slot(20, 6).area, 14 * 6 + math.pi * 9, 1e-9)
    assert nurbix.Profile.rounded_rectangle(20, 10, 2).extrude(3).closed


def test_planes_holes_patterns_overlaps():
    # on the front plane the profile's y runs up Z and the solid grows towards -Y
    plate = nurbix.Profile.rectangle(40, 20).extrude(10, plane="xz")
    lo, hi = plate.bounds
    assert all(close(a, b) for a, b in zip(lo, (0, -10, 0))) and all(close(a, b) for a, b in zip(hi, (40, 0, 20)))
    side = nurbix.Profile.circle(3).extrude(5, plane="yz", at=(10, 0, 0))
    assert close(side.bounds[0][0], 10) and close(side.bounds[1][0], 15)
    try:
        nurbix.Profile.circle(1).extrude(1, plane="ab")
        raise AssertionError("accepted")
    except ValueError:
        pass
    # a blind hole and a through hole
    block = nurbix.box(20, 20, 10)
    blind = block.hole((10, 10, 10), 6, depth=5)
    assert blind.closed and close(blind.volume, 4000 - math.pi * 9 * 5, 2e-3)
    through = block.hole((10, 0, 5), 4, direction=(0, 1, 0))
    assert close(through.volume, 4000 - math.pi * 4 * 20, 2e-3)
    try:
        block.hole((50, 50, 10), 6)
        raise AssertionError("a hole beside the part")
    except ValueError:
        pass
    # patterns keep the part first
    pins = nurbix.cylinder(1, 3).moved(10, 0, 0).pattern_circular(6)
    assert len(pins) == 6 and close(pins[3].center[0], -10, 1e-6)
    row = nurbix.box(1, 1, 1).pattern_linear(4, (2, 0, 0))
    assert close(row[-1].bounds[0][0], 6)
    fan = nurbix.box(1, 1, 1).moved(5, 0, 0).pattern_circular(3, angle=90)
    assert close(fan[-1].center[1], 5.5, 1e-6)
    # an exact mirror image: same volume, mirrored place, still a solid
    m = through.mirrored((1, 0, 0), origin=(30, 0, 0))
    assert m.closed and close(m.volume, through.volume, 1e-6) and close(m.bounds[0][0], 40)
    # overlaps
    a, b = nurbix.box(10, 10, 10), nurbix.box(10, 10, 10).moved(5, 0, 0)
    assert close(a.overlap(b), 500, 2e-3) and a.overlap(nurbix.box(1, 1, 1).moved(50, 0, 0)) == 0
    found = nurbix.interference([a, nurbix.sphere(1).moved(40, 0, 0), b])
    assert len(found) == 1 and found[0][:2] == (0, 2) and close(found[0][2], 500, 2e-3)


def test_constrained_sketch():
    # the tutorial's plate: 80 x 50, two equal holes of r 8, 30 apart, fully constrained
    s = nurbix.Sketch()
    bottom, right, top, left = s.rectangle(0, 0, 70, 45)
    s.fix(0, (0, 0))
    s.length(bottom, 80)
    s.length(right, 50)
    a, b = s.point(28, 23), s.point(58, 26)
    c1, c2 = s.circle(a, 6), s.circle(b, 5)
    s.radius(c1, 8)
    s.equal_radius(c1, c2)
    s.horizontal(a, b)
    s.horizontal_distance(0, a, 30)
    s.vertical_distance(0, a, 25)
    s.horizontal_distance(a, b, 30)
    assert s.solve() and s.dof() == 0
    assert all(close(u, v) for u, v in zip(s.position(b), (60, 25)))
    profiles = s.profiles()
    assert len(profiles) == 1
    plate = profiles[0].extrude(12)
    assert close(plate.volume, (4000 - 2 * math.pi * 64) * 12, 2e-3)
    # an open chain is a path
    p = nurbix.Sketch()
    q = [p.point(0, 0), p.point(10, 0), p.point(10, 5)]
    p.line(q[0], q[1]); p.line(q[1], q[2])
    assert close(p.path().length, 15) and p.profiles() == []
    # conflicting constraints do not hold
    bad = nurbix.Sketch()
    x, y = bad.point(0, 0), bad.point(5, 0)
    bad.distance(x, y, 5); bad.distance(x, y, 7)
    assert not bad.solve()


def test_sweeps_lofts_pipes_coils_roofs():
    bar = nurbix.Profile.rectangle(2, 2).sweep(nurbix.Path.polyline([(0, 0), (10, 0)]))
    assert bar.closed and close(bar.volume, 40, 1e-3)
    bent = nurbix.Path.polyline([(0, 0), (10, 0)]).then(nurbix.Path.arc((10, 5), 5, -90, 0))
    assert close(bent.length, 10 + 5 * math.pi / 2)
    frustum = nurbix.Profile.rectangle(10, 10).loft(10, scale=0.5)
    assert frustum.closed and close(frustum.volume, 10 / 3 * (100 + 25 + 50), 2e-3)
    tube = nurbix.pipe(nurbix.Path.polyline([(0, 0), (20, 0)]), 2, wall=0.5)
    # (the volume is measured on the triangles: about 0.6 % short on a thin cylinder)
    assert tube.closed and close(tube.volume, math.pi * (4 - 2.25) * 20, 1e-2)
    coil = nurbix.Profile.circle(0.5, (3, 0)).helix(2, 2)
    turn = math.hypot(2 * math.pi * 3, 2)
    assert coil.closed and close(coil.volume, math.pi * 0.25 * turn * 2, 2e-2)
    roof = nurbix.Profile.rectangle(20, 10).roof(30)
    assert close(roof.volume, 100 * math.tan(math.radians(30)) / 12 * 50, 1e-3)


def test_lattice():
    block = nurbix.box(24, 20, 16)
    top = [i for i, f in enumerate(block.faces) if f.normal and f.normal[2] > 0.9]
    with tempfile.TemporaryDirectory() as d:
        path = os.path.join(d, "light.stl")
        points, triangles = nurbix.lattice(block, size=8, open=top, path=path)
        assert os.path.getsize(path) == 84 + 50 * len(triangles)
    assert len(points) > 1000 and max(max(t) for t in triangles) < len(points)
    assert max(p[2] for p in points) <= 16 + 1e-9

    def volume(points, triangles):
        v = 0.0
        for a, b, c in triangles:
            (x, y, z), q, r = points[a], points[b], points[c]
            v += x * (q[1] * r[2] - q[2] * r[1]) + y * (q[2] * r[0] - q[0] * r[2])
            v += z * (q[0] * r[1] - q[1] * r[0])
        return v / 6

    share = volume(*nurbix.lattice(block, "octet", size=8, fills=0.15, skin=0)) / block.volume
    assert abs(share - 0.15) < 0.02
    for wrong in [dict(cell="sponge"), dict(size=-1), dict(open=[9]), dict(fills=2)]:
        try:
            nurbix.lattice(block, **wrong)
            assert False, wrong
        except ValueError:
            pass


def test_mesh_tools_drawings_and_gcode():
    cube = nurbix.box(10, 10, 10)
    grown = nurbix.minkowski(cube, nurbix.sphere(1))
    lo, hi = grown.bounds
    assert all(close(v, -1, 1e-6) for v in lo) and all(close(v, 11, 1e-6) for v in hi)
    d = cube.deviation([(2, 2, 10.05), (5, 5, 10.05)], tolerance=0.1)
    assert close(d["mean"], 0.05, 1e-6) and d["within"] == 2
    with tempfile.TemporaryDirectory() as tmp:
        table = os.path.join(tmp, "h.csv")
        open(table, "w").write("0,1,0\n1,2,1\n0,1,0\n")
        r = nurbix.relief(table, width=30)
        assert r.repaired().closed and r.volume > 0 and r.smoothed().volume > 0
        plate = nurbix.box(40, 30, 10).hole((20, 15, 10), 6)
        for ext, head in (("svg", b"<svg"), ("pdf", b"%PDF"), ("dxf", b"0")):
            path = os.path.join(tmp, "plate." + ext)
            nurbix.drawing([plate], path)
            data = open(path, "rb").read()
            assert head in data[:400], ext
    rough = nurbix.rough_gcode([nurbix.box(40, 30, 10)], tool_diameter=6, controller="grbl")
    assert "G1" in rough and rough.count("\n") > 20
    assert "G" in nurbix.finish_gcode([nurbix.box(20, 20, 5)], stepover=2)
    drill = nurbix.drill_gcode([plate])
    assert "G8" in drill or "G1" in drill
    for bad in (lambda: nurbix.rough_gcode([cube], controller="lathe"), lambda: nurbix.drawing([cube], "x.png")):
        try:
            bad()
            raise AssertionError("accepted")
        except ValueError:
            pass


def test_type_hints_match_the_module():
    import ast
    stub = ast.parse(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "nurbix.pyi")).read())
    hinted = {}
    for node in stub.body:
        if isinstance(node, ast.ClassDef):
            names = set()
            for item in node.body:
                if isinstance(item, ast.FunctionDef):
                    names.add(item.name)
                elif isinstance(item, ast.AnnAssign):
                    names.add(item.target.id)
            hinted[node.name] = names
        elif isinstance(node, ast.FunctionDef):
            hinted.setdefault("", set()).add(node.name)
    public = lambda obj: {n for n in dir(obj) if not n.startswith("_")}
    # (a wheel is a package around the module, which it has as `nurbix.nurbix`)
    module = {n for n in public(nurbix) if not isinstance(getattr(nurbix, n), (type, type(ast)))}
    assert module == hinted[""], (module ^ hinted[""])
    for cls in ("Part", "Profile", "Edge", "Face"):
        hints = {n for n in hinted[cls] if not n.startswith("_")}
        assert public(getattr(nurbix, cls)) == hints, (cls, public(getattr(nurbix, cls)) ^ hints)


def test_mesh():
    b = nurbix.box(1, 2, 3)
    points, triangles = b.mesh()
    assert len(triangles) == 12 and all(max(t) < len(points) for t in triangles)
    fine = nurbix.sphere(10).mesh(0.01)
    coarse = nurbix.sphere(10).mesh(1.0)
    assert len(fine[1]) > 4 * len(coarse[1])


def test_cage():
    c = nurbix.Cage.cylinder(30, 70)
    (top,) = c.looking((0, 0, 1))
    c.inset([top], 0.15)
    c.draw_out([top], -60)
    cup = c.part("cup")
    assert cup.name == "cup" and 3e4 < cup.volume < 9e4
    # the surface is the same from a net parted finer
    c.refine()
    assert close(c.part().volume, cup.volume, 1e-3)
    # a block with all its edges sharp is a block, one let go of is smaller
    block = nurbix.box(20, 30, 40)
    sharp, smooth = nurbix.Cage.of(block), nurbix.Cage.of(block, sharp=False)
    assert close(sharp.part().volume, 24000, 1e-9) and smooth.part().volume < 20000
    smooth.sharpen(smooth.round(smooth.looking((0, 0, -1))))
    low = min(p[2] for p in smooth.points)
    smooth.move_by((0, 0, 10), points=[k for k, p in enumerate(smooth.points) if p[2] == low])
    assert len(smooth.faces) == 6
    # a handle
    d = nurbix.Cage.box(40, 40, 60, (2, 2, 4))
    a, b = [f for f in d.looking((1, 0, 0)) if d.middle(f)[1] > 0 and abs(d.middle(f)[2]) > 20]
    d.draw_out([a], 20)
    d.draw_out([b], 20)
    d.join(a, b, 2)
    assert d.part().volume > nurbix.Cage.box(40, 40, 60, (2, 2, 4)).part().volume
    for bad in (lambda: d.join(0, 999), lambda: d.close(d.edges[0]), lambda: d.mirror("up"),
                lambda: nurbix.Cage([(0, 0, 0)], [[0, 1, 2]])):
        try:
            bad()
            raise AssertionError("accepted")
        except (ValueError, IndexError):
            pass


def test_files():
    part = (nurbix.box(40, 30, 10) - nurbix.cylinder(5, 20).moved(20, 15, -5)).named("plate")
    with tempfile.TemporaryDirectory() as d:
        for ext in ("step", "igs", "stl", "obj", "3mf"):
            path = os.path.join(d, "plate." + ext)
            nurbix.write(path, [part])
            back = nurbix.read(path)
            assert len(back) == 1, ext
            assert close(back[0].volume, part.volume, 2e-3), (ext, back[0].volume, part.volume)
            if ext == "step":
                assert back[0].name == "plate" and len(back[0].faces) == len(part.faces)
        glb = os.path.join(d, "plate.glb")
        nurbix.write(glb, [part, nurbix.sphere(3).moved(0, 0, 30)])
        assert open(glb, "rb").read(4) == b"glTF"
        for bad in (lambda: nurbix.read(os.path.join(d, "none.step")), lambda: nurbix.write(os.path.join(d, "x.xyz"), [part])):
            try:
                bad()
                raise AssertionError("accepted")
            except IOError:
                pass


def main():
    tests = [(n, f) for n, f in sorted(globals().items()) if n.startswith("test_")]
    for name, f in tests:
        f()
        print("ok", name)
    print(len(tests), "tests passed, nurbix", nurbix.__version__)


if __name__ == "__main__":
    sys.exit(main())
