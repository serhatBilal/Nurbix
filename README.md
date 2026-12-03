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
  <a href="LICENSE"><img src="https://img.shields.io/badge/licence-GPL--3.0--or--later-blue" alt="Licence: GPL-3.0-or-later"></a>
  <img src="https://img.shields.io/badge/written%20in-Rust-orange" alt="Written in Rust">
  <img src="https://img.shields.io/badge/platforms-Windows%20%7C%20macOS%20%7C%20Linux-lightgrey" alt="Windows, macOS, Linux">
  <img src="https://img.shields.io/badge/status-beta-yellow" alt="Beta">
</p>

<p align="center">
  <img src="site/src/assets/img/en/hero.webp" width="860" alt="Nurbix with a plastic case model open">
</p>

## Why Nurbix
- **Exact solids.** Booleans, fillets, chamfers and shells keep exact B-Rep faces (planes, cylinders, cones, spheres, tori and NURBS), so what you export to STEP is the real geometry, not triangles.
- **Everything in one program.** Constrained sketches, parametric features with an editable history, assemblies with mates, technical drawings, CAM toolpaths with G-code, and FEA.
- **Opens what others send you.** STEP with PMI, IGES, Parasolid XT, JT, Rhino `.3dm`, DXF/DWG, STL, OBJ and 3MF.
- **Small and private.** One download of a few tens of MB, no account, no licence server, no telemetry. Works offline.
- **Scriptable.** A command line, a Python module and an MCP server so AI assistants can model with it.

## A look around

| | |
|:---:|:---:|
| <img src="site/src/assets/img/en/g-part.webp" alt="A part with its editable history"><br>**A part with its editable history** | <img src="site/src/assets/img/en/g-assembly.webp" alt="An assembly held by mates"><br>**An assembly held by mates** |
| <img src="site/src/assets/img/en/g-drawing.webp" alt="A technical drawing with a section"><br>**A technical drawing with a section** | <img src="site/src/assets/img/en/g-cam.webp" alt="Roughing toolpaths on a part"><br>**Roughing toolpaths on a part** |
| <img src="site/src/assets/img/en/g-fea.webp" alt="A stress analysis"><br>**A stress analysis** | <img src="site/src/assets/img/en/g-light.webp" alt="The light theme"><br>**The light theme** |

## Learn it in a few minutes
The [tutorials](docs/tutorials/en.md) take you from an empty window to a finished part, a drawing and G-code; the [user guide](docs/guide/en.md) covers the rest.

| | | |
|:---:|:---:|:---:|
| <img src="site/src/assets/img/en/t-sketch.webp" alt="A constrained sketch"><br>**1. Sketch with constraints** | <img src="site/src/assets/img/en/t-plate.webp" alt="A plate with two holes"><br>**2. Your first part** | <img src="site/src/assets/img/en/t-sim.webp" alt="Stock simulation of the toolpaths"><br>**3. Toolpaths, simulated** |

## Features
- **Sketching:** constrained 2D sketches on any plane or planar face — lines, rectangles, circles, arcs, polygons, slots, splines, ellipses, text from TrueType/OpenType fonts, trim; 23 constraint types and editable dimensions.
- **Solids:** extrude (with draft), revolve, loft (taper, twist), sweep along a path, pipe, helix (coils, springs, threads), shell; sketches on faces cut pockets or add bosses; exact boxes, cylinders, spheres, cones and tori.
- **Modifying:** exact boolean union, subtract and intersect; fillets and chamfers (also variable-radius and along tangent chains), corner blends, holes, patterns, mirrors; failed features show why.
- **Assemblies:** parts held by mates, exploded views, interference checks.
- **Drawings:** projected views, sections and details with exact hidden lines, automatic dimensions and GD&T; SVG, DXF and PDF out.
- **CAM:** 2.5D roughing and finishing, 3-axis finishing, drilling, 2D cutting and V-carving; stock simulation; G-code for GRBL, LinuxCNC, Mach3, Fanuc and Haas.
- **Analysis:** linear static, modal, buckling and heat-transfer FEA on tetrahedral meshes, also of bonded assemblies; measuring, sections, zebra stripes and draft analysis.
- **Files:** STEP (AP203/AP214/AP242, assemblies, colours, PMI and saved views), IGES, Parasolid XT (`.x_t`, `.x_b`), JT 9/10, Rhino `.3dm`, DXF and DWG R14–R2018 (2D), STL, OBJ, 3MF in; STEP, IGES, STL, OBJ, 3MF, glTF (`.glb`) and 3D PDF out; native `.nbx` projects.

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

Ready-made downloads for Windows, macOS and Linux will be published on the [Releases](https://github.com/serhatBilal/Nurbix/releases) page.

### Python
`crates/py` builds the module `nurbix` ([PyO3](https://pyo3.rs)): `cd crates/py && maturin develop --release`.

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
`claude mcp add nurbix -- nurbix mcp`) and an assistant can make, change, measure and export solids.

## How it is built
| crate | role |
|---|---|
| `nurbix-nurbs` | B-spline and NURBS curves and surfaces, after Piegl & Tiller's *The NURBS Book* |
| `nurbix-brep` | surfaces, topology, exact booleans, fillets, shells, tessellation |
| `nurbix-mesh` | triangle meshes, mesh booleans, drawings, CAM toolpaths and G-code |
| `nurbix-solver` | 2D geometric constraint solver |
| `nurbix-fea` | tetrahedral meshing and finite element analysis |
| `nurbix-step`, `nurbix-iges`, `nurbix-xt`, `nurbix-jt`, `nurbix-dwg`, `nurbix-threedm` | file formats |
| `nurbix` | the application (egui + wgpu) |
| `nurbix-py` | the Python module |

`crates/brep/tests/reference.rs` builds reference parts with the kernel's own operations and checks their volume, area, centre of mass and bounding box against closed forms.

## Türkçe
Nurbix'in arayüzü Türkçe ve İngilizcedir (Yardım ▸ Dil). Türkçe kaynaklar:
[eğitimler](docs/tutorials/tr.md), [kullanım kılavuzu](docs/guide/tr.md) ve
[ayrıntılı kullanım belgesi](docs/KULLANIM.md).

## Contributing
Bug reports, models that break something, translations and code are welcome — see
[CONTRIBUTING.md](CONTRIBUTING.md). The roadmap is in [PLAN.md](PLAN.md) and the changes in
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
