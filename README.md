# Nurbix

A CAD application written in Rust, built on a NURBS kernel that follows Piegl & Tiller's *The NURBS Book*.

## What works today
- **Import / export:** STEP (AP203/AP214/AP242 solids, assemblies with placements, units, PMI), IGES, Parasolid XT (text `.x_t` and binary `.x_b`, read), JT 9 and 10 (`.jt`: tessellations, and exact B-Rep where the file carries Parasolid XT; read), DXF and DWG R14–R2018 (2D lines, arcs, circles, polylines, ellipses, splines and block inserts into a sketch; read), STL (binary + ASCII), OBJ, 3MF. STEP (with PMI) and IGES export of B-Rep bodies; glTF (`.glb`) export for web viewers; 3D PDF export (U3D in a PDF 3D annotation, with a rendered poster).
- **Sketching:** constrained 2D sketches on any plane or planar face (lines, rectangles, circles, arcs, polygons, slots, splines, ellipses, text from TrueType/OpenType fonts, trim; 23 constraint types, editable dimensions).
- **Solids from sketches:** **extrude** (optionally with draft angle), **revolve**, **loft** (taper / twist), **shell** (open container), **pipe** (tube along a line/arc path) **sweep** (any closed profile with holes along a line/arc path, optionally twisting and scaling) and **helix** (coils, springs, threads). Sketching on a face cuts pockets or adds bosses. Boxes, cylinders, spheres, cones and tori are exact B-Reps.
- **Modifying:** B-Rep boolean union / subtract / intersect (results stay exact B-Reps with analytic faces and export to STEP); fillet / chamfer on straight edges (also on rotated bodies, convex and concave, optionally with a radius that changes along the edge) and on circular rims (cylinder, boss, bore, cup, cone shoulders); spherical corner blends for any three-face convex corner. Select edges with View ▸ Select edges, then Modify; click an edge near its end to pick the corner for Modify ▸ Round corner.
- **Shell:** Modify ▸ Shell hollows any solid bounded by planes, cylinders, spheres and cones (boxes, L-shapes, plates with holes, cylinders, imported blocks; convex or not) to a wall thickness, optionally opening the selected face; sketch-based solids use the Shell sketch operation (any outline).
- **Feature history:** edit fillet / chamfer / blend sizes in place, remove any feature from the chain, failed features show their reason.
- **Viewport:** wgpu, MSAA, orbit / pan / zoom, picking, feature edges, section plane, measuring, axis gizmo. Large files are tessellated on background threads.
- **Documents:** native `.nbx` project files, undo / redo, duplicate, rotate, linear / circular patterns, mirror copies, centroid and volume read-outs. STEP export keeps colours.

## Crates
| crate | role |
|---|---|
| `nurbix-nurbs` | B-spline / NURBS curves and surfaces (basis functions, derivatives, knot insertion/refinement, revolve, extrude, …) |
| `nurbix-mesh` | triangle meshes, STL/OBJ I/O, tessellation, BSP boolean |
| `nurbix-brep` | surfaces, curves, topology, trimmed-face tessellation, extrude / revolve, transforms |
| `nurbix-step` | ISO 10303-21 parser, STEP reader (incl. assemblies) and writer |
| `nurbix-solver` | 2D geometric constraint solver (Levenberg–Marquardt, DOF analysis) |
| `nurbix-iges` | IGES 5.3 reader and writer, sewing of loose faces into bodies |
| `nurbix-xt` | Parasolid XT reader (text and binary files, V9 to V36) |
| `nurbix-dwg` | DWG reader (R14 to R2018: the three containers, 2D lines, arcs, circles, polylines, ellipses, splines and block inserts, units; ODA Open Design Specification 5.4.1) |
| `nurbix-jt` | JT reader (JT 9 and 10 tessellations: topology coder, assemblies, colours; JT File Format Reference © Siemens PLM Software) |
| `nurbix-fea` | tetrahedral meshing, linear static, modal, buckling and heat transfer analysis, bonded and frictionless-contact assemblies |
| `nurbix` | the application |
| `nurbix-py` | the Python module `nurbix` (PyO3) |

## Build & run
```sh
cargo run --release -p nurbix                      # empty demo scene
cargo run --release -p nurbix -- model.step        # open a STEP / STL / OBJ / .nbx file
cargo run --release -p nurbix -- --open model.step --screenshot out.png   # headless-style capture
cargo run --release -p nurbix -- convert model.step model.stl   # convert without a window
cargo run --release -p nurbix -- info model.step                # format, units, bodies, size, volume, PMI
cargo run --release -p nurbix -- mcp                           # MCP server for AI assistants (stdin/stdout)
cargo test --workspace
```
`crates/brep/tests/reference.rs` builds 28 reference parts with the kernel's own operations and checks their volume, area, centre of mass and bounding box against closed forms; the results are in `docs/REFERANS.md`.
`convert` reads STEP, IGES, Parasolid (`.x_t`), JT (`.jt`), STL, OBJ, 3MF and `.nbx` and writes those and glTF (`.glb`), by extension (a 3D PDF with `--3d`); a STEP written from an AP242 file keeps its PMI and saved views.
Requires the Rust toolchain pinned in `rust-toolchain.toml` and a GPU with Vulkan / Metal / DX12.

## Python
`crates/py` builds the module `nurbix`: primitives and profiles, moves, booleans
(`a + b`, `a - b`, `a & b`), fillets, chamfers, shells, measures, triangles, and STEP / IGES /
STL / OBJ / 3MF / glTF files.
```sh
cd crates/py && maturin develop --release      # into the active virtualenv, or:
sh crates/py/tests/run.sh                      # build, check and run the examples
```
```python
import nurbix
plate = nurbix.box(80, 40, 8) - nurbix.cylinder(4.5, 20).moved(30, 20, -5)
edges = [e.index for e in plate.edges if e.kind == "line" and abs(e.length - 8) < 1e-6]
plate = plate.fillet(3, edges)
print(plate.volume, plate.closed)
nurbix.write("plate.step", [plate])
```
`crates/py/examples` has a bracket and a hollowed cup; a `Part` never changes, every
operation gives a new one.

## Releases
A tag `vX.Y.Z` (or `vX.Y.Z-beta.N`, published as a pre-release) builds Nurbix for Linux
(x86_64, Ubuntu 22.04 baseline, plus an AppImage), Windows (x86_64, zip and installer) and macOS
(universal) and publishes them with SHA-256 files and the version's CHANGELOG section
(`.github/workflows/release.yml`); running that workflow by hand only builds them. The steps
are in `docs/SURUM.md`; `python3 scripts/release.py prepare <version>` sets the version and
dates the changelog. `nurbix --version` and Help ▸ About show the version and commit.

## Language
The interface is in English or Turkish (Help ▸ Language; `--lang en|tr`, `NURBIX_LANG`, the
saved choice, then the system locale). The texts in the code are the English ones;
`crates/app/src/i18n_tr.rs` holds their translations.

## Keys
`LMB` orbit · `MMB`/`RMB`/`Shift+LMB` pan · wheel zoom · `F` fit · `0 1 3 7` view presets · `Ctrl+Z / Shift+Z` undo / redo · `Ctrl+S / O` save / open · `Ctrl+D` duplicate · `Del` delete · `E` edge selection · `F2` face selection · `M` measure · `Ctrl+K` command search (by name, English or Turkish words).

See `docs/KULLANIM.md` (Turkish usage guide) and `PLAN.md` for the roadmap.

## Licence
Copyright © 2025–2026 Serhat Bilal.

Nurbix is free software: you can redistribute it and/or modify it under the terms of the GNU
General Public License as published by the Free Software Foundation, either version 3 of the
License, or (at your option) any later version. It is distributed in the hope that it will be
useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
FITNESS FOR A PARTICULAR PURPOSE. See [LICENSE](LICENSE) for the full text.

The open-source components it is built with, and their licences, are listed in
[THIRD-PARTY-NOTICES.txt](THIRD-PARTY-NOTICES.txt) (regenerate with
`python3 scripts/notices.py` after changing dependencies; CI checks it). Contributions are
welcome under the terms in [CONTRIBUTING.md](CONTRIBUTING.md).
