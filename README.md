<!-- languages -->
<p align="center"><b>English</b> · <a href="docs/readme/README.tr.md">Türkçe</a> · <a href="docs/readme/README.zh-CN.md">简体中文</a> · <a href="docs/readme/README.ja.md">日本語</a> · <a href="docs/readme/README.ko.md">한국어</a> · <a href="docs/readme/README.de.md">Deutsch</a> · <a href="docs/readme/README.fr.md">Français</a> · <a href="docs/readme/README.es.md">Español</a> · <a href="docs/readme/README.pt-BR.md">Português</a> · <a href="docs/readme/README.ru.md">Русский</a> · <a href="docs/readme/README.it.md">Italiano</a></p>
<!-- /languages -->

<p align="center">
  <img src="assets/icons/nurbix-128.png" width="96" height="96" alt="Nurbix">
</p>

<h1 align="center">Nurbix</h1>

<p align="center">
  <b>Exact CAD in one small download.</b><br>
  A parametric 3D CAD program on its own NURBS kernel, written in Rust:<br>
  sketch, extrude, fillet, assemble, draw, machine and analyse — on Windows, macOS and Linux, in English and Turkish.
</p>

<p align="center">
  <a href="https://github.com/serhatBilal/Nurbix/releases"><img src="https://img.shields.io/github/v/release/serhatBilal/Nurbix?include_prereleases&label=download" alt="Download"></a>
  <a href="LICENSE"><img src="https://img.shields.io/badge/licence-GPL--3.0--or--later-blue" alt="Licence: GPL-3.0-or-later"></a>
  <img src="https://img.shields.io/badge/written%20in-Rust-orange" alt="Written in Rust">
  <img src="https://img.shields.io/badge/platforms-Windows%20%7C%20macOS%20%7C%20Linux-lightgrey" alt="Windows, macOS, Linux">
  <img src="https://img.shields.io/badge/status-beta-yellow" alt="Beta">
</p>

<p align="center">
  <img src="site/src/assets/img/en/hero.webp" width="860" alt="Nurbix with a gear reducer of 68 parts">
</p>

## Why Nurbix
- **Exact solids.** Booleans, fillets, chamfers and shells keep exact B-Rep faces (planes, cylinders, cones, spheres, tori and NURBS), so what you export to STEP is the real geometry, not triangles.
- **Everything in one program.** Constrained sketches, parametric features with an editable history, assemblies with mates, technical drawings, CAM toolpaths with G-code, and FEA.
- **Opens what others send you.** STEP with PMI, IGES, Parasolid XT, SAT, JT, Rhino `.3dm`, DXF/DWG, SVG, STL, OBJ and 3MF. 3D scans too (E57, PLY, PCD, XYZ), laid together, compared with the model, and made a solid of exact faces or a smooth freeform body.
- **Small and private.** One download of a few tens of MB, no account, no licence server, no telemetry. Works offline.
- **Scriptable.** A command line, a Python module and an MCP server so AI assistants can model with it.

## A look around

<!-- gallery -->
|  |  |
|:---:|:---:|
| <img src="site/src/assets/img/en/g-part.webp" alt="A part with its editable history"><br>**A part with its editable history** | <img src="site/src/assets/img/en/g-assembly.webp" alt="An assembly held by mates"><br>**An assembly held by mates** |
| <img src="site/src/assets/img/en/g-drawing.webp" alt="A technical drawing with a section"><br>**A technical drawing with a section** | <img src="site/src/assets/img/en/g-cam.webp" alt="Roughing toolpaths on a part"><br>**Roughing toolpaths on a part** |
| <img src="site/src/assets/img/en/g-fea.webp" alt="The strength of a shaft under its loads"><br>**The strength of a shaft under its loads** | <img src="site/src/assets/img/en/g-light.webp" alt="The light theme"><br>**The light theme** |

<details open>
<summary><b>More</b></summary>

|  |  |  |
|:---:|:---:|:---:|
| <img src="docs/images/reducer-motion.webp" alt="A gear reducer in motion, with the forces in its joints"><br>**A gear reducer in motion, with the forces in its joints** | <img src="docs/images/turning.webp" alt="A shaft turned from bar"><br>**A shaft turned from bar** | <img src="docs/images/five-axis.webp" alt="Five axis milling with a leaning tool"><br>**Five axis milling with a leaning tool** |
| <img src="docs/images/gears.webp" alt="A pair of helical gears with true teeth"><br>**A pair of helical gears with true teeth** | <img src="docs/images/elements.webp" alt="Bearings, keys and seals that fit the shaft"><br>**Bearings, keys and seals that fit the shaft** | <img src="docs/images/lessons.webp" alt="A lesson inside the program"><br>**A lesson inside the program** |
| <img src="docs/images/text.webp" alt="Text from any font, made solid"><br>**Text from any font, made solid** | <img src="docs/images/helix.webp" alt="A spring along a helix"><br>**A spring along a helix** | <img src="docs/images/thread.webp" alt="A cut M10 thread"><br>**A cut M10 thread** |
| <img src="docs/images/sheet-metal.webp" alt="Sheet metal and its flat pattern"><br>**Sheet metal and its flat pattern** | <img src="docs/images/mold.webp" alt="A mould split into core and cavity"><br>**A mould split into core and cavity** | <img src="docs/images/motion.webp" alt="A motion study with collision check"><br>**A motion study with collision check** |
| <img src="docs/images/interference.webp" alt="Interference check of an assembly"><br>**Interference check of an assembly** | <img src="docs/images/drawing-aligned.webp" alt="A drawing with tolerances and an aligned section"><br>**A drawing with tolerances and an aligned section** | <img src="docs/images/drawing-more.webp" alt="Stepped section, auxiliary and broken views"><br>**Stepped section, auxiliary and broken views** |
| <img src="docs/images/finish.webp" alt="3-axis finishing toolpaths"><br>**3-axis finishing toolpaths** | <img src="docs/images/drill.webp" alt="Drilling cycles found from the holes"><br>**Drilling cycles found from the holes** | <img src="docs/images/vcarve.webp" alt="V-carving text"><br>**V-carving text** |
| <img src="docs/images/modal.webp" alt="Natural frequencies and mode shapes"><br>**Natural frequencies and mode shapes** | <img src="docs/images/thermal.webp" alt="Steady heat transfer"><br>**Steady heat transfer** | <img src="docs/images/bonded.webp" alt="Stress in a bonded assembly"><br>**Stress in a bonded assembly** |
| <img src="docs/images/curvature.webp" alt="Curvature analysis"><br>**Curvature analysis** | <img src="docs/images/zebra.webp" alt="Zebra stripes for surface quality"><br>**Zebra stripes for surface quality** | <img src="docs/images/draft.webp" alt="Draft analysis for moulding"><br>**Draft analysis for moulding** |
| <img src="docs/images/deviation.webp" alt="A 3D scan compared with the model"><br>**A 3D scan compared with the model** | <img src="docs/images/surfaces.webp" alt="Freeform surfaces: skin, Coons and Gordon"><br>**Freeform surfaces: skin, Coons and Gordon** | <img src="docs/images/sketch-pattern.webp" alt="A sketch with patterns and symmetry"><br>**A sketch with patterns and symmetry** |
| <img src="docs/images/weldment.webp" alt="A weldment frame from a sketch"><br>**A weldment frame from a sketch** | <img src="docs/images/mixedcorner.webp" alt="A blended corner where rounds meet"><br>**A blended corner where rounds meet** | <img src="docs/images/relief.webp" alt="A relief (lithophane) from a picture"><br>**A relief (lithophane) from a picture** |

</details>
<!-- /gallery -->

## Learn it in a few minutes
The **lessons** inside the program (Help ▸ Lessons) show step by step which button to press. The [tutorials](docs/tutorials/en.md) take you from an empty window to a finished part, a drawing and G-code; the [user guide](docs/guide/en.md) covers the rest.

| | | |
|:---:|:---:|:---:|
| <img src="site/src/assets/img/en/t-sketch.webp" alt="A constrained sketch"><br>**1. Sketch with constraints** | <img src="site/src/assets/img/en/t-plate.webp" alt="A plate with two holes"><br>**2. Your first part** | <img src="site/src/assets/img/en/t-sim.webp" alt="Stock simulation of the toolpaths"><br>**3. Toolpaths, simulated** |

## Features
- **Sketching:** constrained 2D sketches on any plane or planar face — lines, rectangles, circles, arcs, polygons, slots, splines, ellipses, text from TrueType/OpenType fonts, trim; 23 constraint types and editable dimensions.
- **Solids:** extrude (with draft), revolve, loft (taper, twist, or through sections of any shapes, led by guide curves or closed to a ring), sweep along a path or a curve in space (size, turn and dimensions by laws), pipe, helix (coils, springs, threads), shell; sketches on faces cut pockets or add bosses; exact boxes, cylinders, spheres, cones and tori.
- **Curves and surfaces:** splines in space, curves projected onto bodies, intersections, two views combined; surfaces through curves, fills, blends with G2 or G3 continuity, offset, thicken; faces shaped by their control points, exact trims, knitting and healing; freeform bodies pulled into shape by a cage, kept as exact smooth faces; lattice fillings (gyroid, honeycomb, octet and more) under a skin for light 3D prints.
- **Modifying:** exact boolean union, subtract and intersect; fillets and chamfers (many edges at once, variable radius, tangent chains, curvature-continuous G2), corner blends, holes, patterns, mirrors; failed features show why.
- **Assemblies:** components held by mates, used many times and edited in place; part files that follow their source, closed mechanisms, exploded views, interference checks, tolerance chains; motion simulation with motors, gears, belts, loads, springs and friction, giving speeds, joint forces, torque and power as curves.
- **Piping:** pipes from opening to opening with elbows, tees, reducers and flanges by EN or ASME, ways round obstacles, bent tubes with their bend table; hoses in the shape they take by themselves, as short as their bend radius allows; cable harnesses with their wire lists, bundle diameters and a flat board drawing; parts lists on drawings.
- **Machine elements:** pairs of gears with true involute teeth (spur, helical, herringbone, ring, rack, bevel, worm), checked for strength and put in mesh; bearings with their life, keys, retaining rings, pins and seals that fit the shaft picked and cut their own seats; bolts, nuts and washers.
- **Drawings:** several sheets with any number of views; projections, sections and details with exact hidden lines, dimensions made by the program or placed by hand, GD&T; the model's 3D tolerances go onto the drawing and into STEP; SVG, DXF and PDF out.
- **Presentation:** 43 ready-made looks for bodies and single faces (metals, plastics, paint, glass, wood, lamps), patterns in their true size, pictures stuck on as labels and signs, and photos of the model by path tracing in daylight, in studios or in the light of an HDRI, with depth of field and clear backgrounds; films of it going round, coming apart or moving, as MP4, AVI or GIF; the model as one web page that anyone can turn, cut open, measure and take apart in a browser.
- **Reuse and checks:** families of parts from one table, rules watched while you work (thinnest wall, gap, mass), and features of your own to place on any part.
- **CAM:** jobs from the blank to the part in several setups, each operation working on what the last one left, checked for collisions; four and five axis milling with a leaning tool; turning from bar with grooves, threads and parting off; wire cutting, upright and leaning, in several passes; 2.5D roughing and finishing, 3-axis finishing, drilling, nesting of plates and bent sheets, 2D cutting and V-carving; stock simulation; programs for GRBL, LinuxCNC, Mach3, Fanuc, Haas, Siemens and Heidenhain controls and for wire erosion machines, or for one you describe yourself.
- **Analysis:** strength studies of solids, thin walls and welded frames: stress, natural frequencies, buckling, heat, yielding and fatigue life, also of glued or touching parts; measuring, sections, zebra stripes, curvature combs, the continuity of joins and draft analysis; two versions of a part compared face by face.
- **Repeating work:** record a macro and play it on other bodies with other values, or in a whole list of files that are written in another format (also `nurbix batch` on the command line).
- **Working together:** projects in a shared folder tell who has them open, and nobody writes over what somebody else saved; comments with arrows and words drawn over the view, and an approval that the title blocks show. No server, no account.
- **Files:** STEP (AP203/AP214/AP242, assemblies, colours, PMI and saved views), IGES, Parasolid XT (`.x_t`, `.x_b`), SAT (up to version 7), JT 9/10, Rhino `.3dm`, DXF and DWG R14–R2018 (2D), SVG drawings, STL, OBJ, 3MF in; STEP, IGES, SAT, STL, OBJ, 3MF, glTF (`.glb`), web pages and 3D PDF out; native `.nbx` projects. Meshes are turned back into solids with exact faces.

## Build and run
Nurbix needs the Rust toolchain pinned in [`rust-toolchain.toml`](rust-toolchain.toml) (rustup installs it by itself) and a GPU with Vulkan, Metal or DirectX 12.

```sh
git clone https://github.com/serhatBilal/Nurbix.git
cd Nurbix
cargo run --release -p nurbix                          # the program
cargo run --release -p nurbix -- model.step            # open a file
cargo run --release -p nurbix -- convert a.step a.stl  # convert without a window
cargo run --release -p nurbix -- info model.step       # format, units, bodies, volume, PMI
cargo run --release -p nurbix -- mcp                   # MCP server for AI assistants
cargo test --workspace --release
```

**Download:** ready-made builds for Windows (installer or portable zip), macOS (universal) and Linux (AppImage or archive) are on the [Releases](https://github.com/serhatBilal/Nurbix/releases) page.

### Python
From 0.1.0-beta.7 on every [release](https://github.com/serhatBilal/Nurbix/releases) has the module ready-made for Windows, macOS and Linux (Python 3.9+): download the `.whl` file of your system and `pip install` it. To build it from the source ([PyO3](https://pyo3.rs)): `cd crates/py && maturin develop --release`.

```python
import nurbix
plate = nurbix.box(80, 40, 8) - nurbix.cylinder(4.5, 20).moved(30, 20, -5)
edges = [e.index for e in plate.edges if e.kind == "line" and abs(e.length - 8) < 1e-6]
plate = plate.fillet(3, edges)
print(plate.volume, plate.closed)
nurbix.write("plate.step", [plate])
```

### AI assistants
`nurbix mcp` is a Model Context Protocol server: register it once (for example
`claude mcp add nurbix -- nurbix mcp`) and an assistant can make, change, measure and
export solids, build assemblies of components, mate them and run mechanisms. What it makes
keeps its history: the steps open in the program with their sketches, dimensions and values.

## How it is built
| crate | role |
|---|---|
| `nurbix-nurbs` | B-spline and NURBS curves and surfaces, after Piegl & Tiller's *The NURBS Book* |
| `nurbix-brep` | surfaces, topology, exact booleans, fillets, shells, tessellation |
| `nurbix-mesh` | triangle meshes, mesh booleans, drawings, CAM toolpaths and G-code |
| `nurbix-solver` | 2D geometric constraint solver |
| `nurbix-fea` | tetrahedral meshing and finite element analysis |
| `nurbix-dynamics` | motion of rigid bodies held by joints, with their forces |
| `nurbix-step`, `nurbix-iges`, `nurbix-sat`, `nurbix-xt`, `nurbix-jt`, `nurbix-dwg`, `nurbix-threedm` | file formats |
| `nurbix` | the application (egui + wgpu) |
| `nurbix-py` | the Python module |

`crates/brep/tests/reference.rs` builds reference parts with the kernel's own operations and checks their volume, area, centre of mass and bounding box against closed forms.

## Other languages
This page in [Türkçe](docs/readme/README.tr.md), [简体中文](docs/readme/README.zh-CN.md),
[日本語](docs/readme/README.ja.md), [한국어](docs/readme/README.ko.md),
[Deutsch](docs/readme/README.de.md), [Français](docs/readme/README.fr.md),
[Español](docs/readme/README.es.md), [Português](docs/readme/README.pt-BR.md),
[Русский](docs/readme/README.ru.md) and [Italiano](docs/readme/README.it.md) (made with
`scripts/readme_i18n.py`). These are translations of this page only: the program itself is
in English and Turkish (Help ▸ Language), with Turkish [tutorials](docs/tutorials/tr.md) and
a Turkish [user guide](docs/guide/tr.md).

## Contributing
Bug reports, models that break something, translations and code are welcome — see
[CONTRIBUTING.md](CONTRIBUTING.md). The roadmap is in [docs/roadmap](docs/roadmap/en.md), the technical reference in
[docs/MANUAL.md](docs/MANUAL.md) and the changes in
[CHANGELOG.md](CHANGELOG.md).

## Licence
Copyright © 2025–2026 Serhat Bilal.

Nurbix is free software: you can redistribute it and/or modify it under the terms of the GNU
General Public License as published by the Free Software Foundation, either version 3 of the
License, or (at your option) any later version. It is distributed in the hope that it will be
useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
FITNESS FOR A PARTICULAR PURPOSE. See [LICENSE](LICENSE) for the full text.

The open-source components it is built with, and the projects some of its code follows, are
listed with their licences in [THIRD-PARTY-NOTICES.txt](THIRD-PARTY-NOTICES.txt) and
[licenses/adapted](licenses/adapted/README.md).
