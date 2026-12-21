//! FEA ▸ Static analysis: a solid meshed with quadratic tetrahedra, faces held or loaded,
//! solved for displacements and von Mises stress (shown on the body), exported for CalculiX and
//! ParaView. FEA ▸ Modal analysis: the same mesh and supports, its natural frequencies and mode
//! shapes (the shape shown on the body and as a moving outline). Heat transfer: the same mesh,
//! faces held at a temperature, heated or cooled by convection, heat made inside; the
//! steady temperature shown on the body with the heat through each face.

use super::NurbixApp;
use crate::i18n::{tf, tr};
use crate::model::Analysis;
use eframe::egui::{self, Color32, Pos2, Rect, Stroke};
use nurbix_brep::{Part, Surface};
use nurbix_fea::bvh::Bvh;
use nurbix_fea::mesh::BoundaryFace;
use nurbix_fea::{
    buckling, modes, solve, solve_thermal, Load, Material, Modes, Problem, Solution, Tet10Mesh,
    ThermalBc, ThermalProblem, ThermalSolution,
};
use nurbix_nurbs::Vec3;
use std::sync::mpsc::Receiver;
use std::sync::Arc;

/// What holds or acts on a face.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BcKind {
    Fixed,
    /// Total force (N).
    Force([f64; 3]),
    /// Pressure into the face (MPa).
    Pressure(f64),
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bc {
    /// The body the face is on (the analysed one, or one bonded to it).
    pub body: u64,
    pub face: usize,
    pub kind: BcKind,
}

/// Material presets: name, material, yield strength (MPa).
const MATERIALS: [(&str, Material, f64); 4] = [
    ("Steel (S235)", Material::STEEL, 235.0),
    ("Aluminium 6061-T6", Material::ALUMINIUM, 240.0),
    (
        "Titanium Ti-6Al-4V",
        Material {
            young: 114_000.0,
            poisson: 0.34,
            density: 4.43e-9,
        },
        830.0,
    ),
    (
        "ABS",
        Material {
            young: 2_300.0,
            poisson: 0.35,
            density: 1.05e-9,
        },
        40.0,
    ),
];

/// A finished analysis.
pub struct FeaResult {
    pub body: u64,
    pub rev: u64,
    pub mesh: Tet10Mesh,
    pub solution: Solution,
    pub fixed: Vec<u32>,
    pub loads: Vec<(Vec<BoundaryFace>, Load)>,
    pub material: Material,
    pub report: String,
    /// The boundary of the mesh (corner triangles) with the stress at their corners, to
    /// colour the body.
    pub skin: Vec<([Vec3; 3], [f64; 3])>,
    /// The other bodies of a bonded assembly: body, revision and stress skin. Empty for one
    /// body (whose mesh alone is in `mesh` for export).
    pub bonded: Vec<(u64, u64, Vec<Skin>)>,
}

/// A triangle of a mesh's boundary with a value at its corners (stress, or how far a mode
/// moves them).
type Skin = ([Vec3; 3], [f64; 3]);

/// A finished modal analysis.
pub struct ModalResult {
    pub body: u64,
    pub rev: u64,
    pub modes: Modes,
    pub report: String,
    pub nodes: Vec<Vec3>,
    /// The boundary of the mesh: corner nodes of its faces, and their edges once each.
    pub skin: Vec<[u32; 3]>,
    pub edges: Vec<[u32; 2]>,
    /// Where the supports were (none: a free part).
    pub held: bool,
    /// Buckling modes: each mode's `frequency` is its load factor.
    pub buckling: bool,
}

/// What holds on a face in a heat transfer analysis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum HeatKind {
    /// Held at this temperature (°C).
    Temperature(f64),
    /// This much heat flowing in (W).
    Heat(f64),
    /// Convection: film coefficient (W/(m²·K)) and the surroundings' temperature (°C).
    Convection(f64, f64),
}

/// Conductivity presets: name and W/(m·K).
const CONDUCTORS: [(&str, f64); 4] = [
    ("Steel (S235)", 50.0),
    ("Aluminium 6061-T6", 167.0),
    ("Titanium Ti-6Al-4V", 6.7),
    ("ABS", 0.17),
];

/// A finished heat transfer analysis.
pub struct ThermalResult {
    pub body: u64,
    pub rev: u64,
    pub solution: ThermalSolution,
    /// The faces' conditions in the order of `solution.heat_in`.
    pub bcs: Vec<(usize, HeatKind)>,
    pub report: String,
    pub skin: Vec<Skin>,
}

pub struct FeaState {
    pub open: bool,
    pub body: Option<u64>,
    /// Bond the visible bodies touching the analysed one into the static analysis.
    pub bonded: bool,
    /// Join them by frictionless contact instead of glue.
    pub contact: bool,
    pub size: f64,
    pub preset: usize,
    pub material: Material,
    pub yield_strength: f64,
    pub bcs: Vec<Bc>,
    pub force: [f64; 3],
    pub pressure: f64,
    pub result: Option<Arc<FeaResult>>,
    pub job: Option<Receiver<Result<FeaResult, String>>>,
    /// How many modes to find, the last modal analysis, its job, and the mode shown (moving).
    pub mode_count: usize,
    pub modal: Option<Arc<ModalResult>>,
    pub modal_job: Option<Receiver<Result<ModalResult, String>>>,
    pub shown_mode: usize,
    pub animate: bool,
    /// Heat transfer: conductivity (W/(m·K)) and its preset, the faces' conditions, the values
    /// the buttons add, heat made inside (W), the last result and its job.
    pub conductivity: f64,
    pub conductor: usize,
    pub heat_bcs: Vec<(usize, HeatKind)>,
    pub temperature: f64,
    pub heat: f64,
    pub film: f64,
    pub ambient: f64,
    pub made: f64,
    pub thermal: Option<Arc<ThermalResult>>,
    pub thermal_job: Option<Receiver<Result<ThermalResult, String>>>,
}

impl Default for FeaState {
    fn default() -> Self {
        FeaState {
            open: false,
            body: None,
            bonded: false,
            contact: false,
            size: 0.0,
            preset: 0,
            material: Material::STEEL,
            yield_strength: 235.0,
            bcs: Vec::new(),
            force: [0.0, 0.0, -1000.0],
            pressure: 1.0,
            result: None,
            job: None,
            mode_count: 6,
            modal: None,
            modal_job: None,
            shown_mode: 0,
            animate: true,
            conductivity: 50.0,
            conductor: 0,
            heat_bcs: Vec::new(),
            temperature: 100.0,
            heat: 10.0,
            film: 25.0,
            ambient: 20.0,
            made: 0.0,
            thermal: None,
            thermal_job: None,
        }
    }
}

/// Sharp edges of a part (faces meeting at more than 30°) as polylines, and their ends.
fn sharp_features(part: &Part, defl: f64) -> (Vec<Vec3>, Vec<Vec<Vec3>>) {
    let mut corners: Vec<Vec3> = Vec::new();
    let mut edges = Vec::new();
    for e in part.edges() {
        let mut normals = Vec::new();
        let (ta, tb) = e.range();
        let mid = e.curve.point(0.5 * (ta + tb));
        for f in &part.faces {
            if f.loops
                .iter()
                .flat_map(|l| &l.coedges)
                .any(|c| Arc::ptr_eq(&c.edge, &e))
            {
                let (u, v) = f.surface.inverse(mid, None);
                normals.push(f.surface.normal(u, v) * if f.same_sense { 1.0 } else { -1.0 });
            }
        }
        if let [a, b] = normals[..] {
            if a.dot(b) < 30f64.to_radians().cos() {
                edges.push(e.polyline(defl));
                for p in [e.start, e.end] {
                    if !corners.iter().any(|c| (*c - p).length() < defl) {
                        corners.push(p);
                    }
                }
            }
        }
    }
    (corners, edges)
}

/// A body meshed, with its supports and loads (in world space).
struct Prepared {
    mesh: Tet10Mesh,
    fixed: Vec<u32>,
    loads: Vec<(Vec<BoundaryFace>, Load)>,
    boundary: Vec<BoundaryFace>,
    /// The B-Rep face of every boundary face.
    face_of: Vec<usize>,
    dihedral: (f64, f64),
}

/// Mesh the part and give its faces' supports and loads to the mesh.
fn prepare(part: &Part, h: f64, bcs: &[Bc]) -> Result<Prepared, String> {
    let diag = part
        .bounds()
        .map_or(1.0, |(lo, hi)| (hi - lo).length())
        .max(1e-9);
    let params = nurbix_brep::TessParams {
        deflection: (0.05 * h).min(diag * 5e-4),
        max_angle: 0.15,
        refine: true,
    };
    let (surface, tags, rep) = nurbix_brep::tessellate_part_tagged(part, &params);
    if rep.failed_faces > 0 {
        return Err(tf!("{} faces could not be tessellated", rep.failed_faces));
    }
    let mut lin = nurbix_fea::stuff(&surface, h).map_err(|e| e.to_string())?;
    let (corners, edges) = sharp_features(part, params.deflection);
    lin.snap_features(&corners, &edges, h, 8.0);
    let tris: Vec<[Vec3; 3]> = (0..surface.triangles.len())
        .map(|t| surface.triangle_vertices(t))
        .collect();
    let bvh = Bvh::new(tris.clone());
    let mesh = Tet10Mesh::from_linear(&lin, &|p| bvh.nearest(p).map_or(p, |(q, _)| q));
    // the B-Rep face of every boundary face of the mesh: the face nearest its middle
    let boundary = lin.boundary();
    let face_of: Vec<usize> = boundary
        .iter()
        .map(|b| {
            let c = b
                .nodes
                .iter()
                .fold(Vec3::ZERO, |a, &n| a + lin.nodes[n as usize])
                / 3.0;
            bvh.nearest(c)
                .map_or(usize::MAX, |(_, t)| tags[t as usize] as usize)
        })
        .collect();
    let mut true_area = vec![0.0; part.faces.len()];
    for (t, tri) in tris.iter().enumerate() {
        if let Some(a) = true_area.get_mut(tags[t] as usize) {
            *a += (tri[1] - tri[0]).cross(tri[2] - tri[0]).length() * 0.5;
        }
    }
    let mut fixed: Vec<u32> = Vec::new();
    let mut loads: Vec<(Vec<BoundaryFace>, Load)> = Vec::new();
    for bc in bcs {
        let faces: Vec<BoundaryFace> = boundary
            .iter()
            .zip(&face_of)
            .filter(|(_, &f)| f == bc.face)
            .map(|(b, _)| *b)
            .collect();
        if faces.is_empty() {
            return Err(tf!("face {} got no elements (mesh finer)", bc.face));
        }
        match bc.kind {
            BcKind::Fixed => {
                for b in &faces {
                    fixed.extend(nurbix_fea::solve::face_six(&mesh, b));
                }
            }
            BcKind::Force(f) => loads.push((faces, Load::Force(Vec3::new(f[0], f[1], f[2])))),
            BcKind::Pressure(p) => {
                // the load the face really carries, whatever the elements' facets round off
                let face = &part.faces[bc.face];
                let area = true_area[bc.face];
                match &face.surface {
                    Surface::Plane(fr) => {
                        let n = fr.z * if face.same_sense { 1.0 } else { -1.0 };
                        loads.push((faces, Load::Force(n * (-p * area))));
                    }
                    _ => {
                        let meshed = nurbix_fea::solve::faces_area(&mesh, &faces);
                        let scale = if meshed > 0.0 { area / meshed } else { 1.0 };
                        loads.push((faces, Load::Pressure(p * scale)));
                    }
                }
            }
        }
    }
    fixed.sort_unstable();
    fixed.dedup();
    Ok(Prepared {
        mesh,
        fixed,
        loads,
        boundary,
        face_of,
        dihedral: lin.dihedral_range(),
    })
}

/// Mesh, set up and solve: everything in world space.
fn run(part: &Part, h: f64, material: Material, bcs: &[Bc]) -> Result<FeaResult, String> {
    let clock = std::time::Instant::now();
    let Prepared {
        mesh,
        fixed,
        loads,
        boundary,
        dihedral: (lo, hi),
        ..
    } = prepare(part, h, bcs)?;
    let problem = Problem {
        mesh: &mesh,
        material,
        fixed,
        loads,
    };
    let solution = solve(&problem, 1e-8)?;
    let skin: Vec<([Vec3; 3], [f64; 3])> = boundary
        .iter()
        .map(|b| {
            (
                b.nodes.map(|n| mesh.nodes[n as usize]),
                b.nodes.map(|n| solution.von_mises[n as usize]),
            )
        })
        .collect();
    let report = tf!(
        "{} nodes, {} C3D10 elements (dihedral {:.0}°–{:.0}°), {} solver iterations, {:.1} s",
        mesh.nodes.len(),
        mesh.elems.len(),
        lo,
        hi,
        solution.iterations,
        clock.elapsed().as_secs_f64()
    );
    Ok(FeaResult {
        body: 0,
        rev: 0,
        fixed: problem.fixed,
        loads: problem.loads,
        material,
        mesh,
        solution,
        report,
        skin,
        bonded: Vec::new(),
    })
}

/// A bonded assembly: every part meshed on its own and tied where it touches another (within
/// a tenth of the element size), all of `material`; each condition on its own body's face.
/// With `contact` the parts are not glued but in frictionless contact where they face each
/// other within an element size. The first part is the one analysed.
fn run_bonded(
    parts: &[(u64, u64, Part)],
    h: f64,
    material: Material,
    bcs: &[Bc],
    contact: bool,
) -> Result<FeaResult, String> {
    let clock = std::time::Instant::now();
    let prepared: Vec<Prepared> = parts
        .iter()
        .map(|(id, _, part)| {
            let own: Vec<Bc> = bcs.iter().filter(|b| b.body == *id).copied().collect();
            prepare(part, h, &own)
        })
        .collect::<Result<_, _>>()?;
    let bodies: Vec<nurbix_fea::Body> = prepared
        .iter()
        .map(|p| nurbix_fea::Body {
            mesh: &p.mesh,
            material,
            boundary: p.boundary.clone(),
            fixed: p.fixed.clone(),
            loads: p.loads.clone(),
        })
        .collect();
    let (s, joined) = if contact {
        let c = nurbix_fea::solve_contact(&bodies, h, 1e-8)?;
        let mut how = format!(
            "frictionless contact: {} of {} points pressing, contact force {:.1} N, peak contact \
             pressure {:.1} MPa, {} rounds",
            c.pressing, c.points, c.force, c.max_pressure, c.rounds
        );
        if c.overlap > 0.0 {
            how.push_str(&format!(
                ", parts overlap by up to {:.3} mm (taken as preload)",
                c.overlap
            ));
        }
        (
            nurbix_fea::AssemblySolution {
                parts: c.parts,
                ties: 0,
                max_displacement: c.max_displacement,
                max_von_mises: c.max_von_mises,
                iterations: c.iterations,
                residual: c.residual,
            },
            how,
        )
    } else {
        let s = nurbix_fea::solve_assembly(&bodies, 0.1 * h, 1e-8)?;
        let how = format!("bonded at {} nodes", s.ties);
        (s, how)
    };
    let skin_of = |p: &Prepared, sol: &Solution| -> Vec<Skin> {
        p.boundary
            .iter()
            .map(|b| {
                (
                    b.nodes.map(|n| p.mesh.nodes[n as usize]),
                    b.nodes.map(|n| sol.von_mises[n as usize]),
                )
            })
            .collect()
    };
    let nodes: usize = prepared.iter().map(|p| p.mesh.nodes.len()).sum();
    let elems: usize = prepared.iter().map(|p| p.mesh.elems.len()).sum();
    let report = tf!(
        "{} bodies {}, {} nodes, {} C3D10 elements, {} solver iterations, {:.1} s",
        parts.len(),
        joined,
        nodes,
        elems,
        s.iterations,
        clock.elapsed().as_secs_f64()
    );
    let mut solution = s.parts[0].clone();
    solution.max_displacement = s.max_displacement;
    solution.max_von_mises = s.max_von_mises;
    let bonded = (1..parts.len())
        .map(|k| (parts[k].0, parts[k].1, skin_of(&prepared[k], &s.parts[k])))
        .collect();
    let first = prepared.into_iter().next().ok_or("no parts")?;
    Ok(FeaResult {
        body: parts[0].0,
        rev: parts[0].1,
        skin: skin_of(&first, &solution),
        fixed: first.fixed,
        loads: first.loads,
        material,
        mesh: first.mesh,
        solution,
        report,
        bonded,
    })
}

/// The lowest `count` modes of the part held at its fixed faces (loads play no part).
fn run_modes(
    part: &Part,
    h: f64,
    material: Material,
    bcs: &[Bc],
    count: usize,
) -> Result<ModalResult, String> {
    let clock = std::time::Instant::now();
    let held: Vec<Bc> = bcs
        .iter()
        .filter(|b| b.kind == BcKind::Fixed)
        .copied()
        .collect();
    let p = prepare(part, h, &held)?;
    let found = modes(&p.mesh, material, &p.fixed, count, 1e-4)?;
    let skin: Vec<[u32; 3]> = p.boundary.iter().map(|b| b.nodes).collect();
    let mut edges: Vec<[u32; 2]> = skin
        .iter()
        .flat_map(|t| [[t[0], t[1]], [t[1], t[2]], [t[2], t[0]]])
        .map(|[a, b]| if a < b { [a, b] } else { [b, a] })
        .collect();
    edges.sort_unstable();
    edges.dedup();
    let report = tf!(
        "{} nodes, {} C3D10 elements, {} iterations, {:.1} s",
        p.mesh.nodes.len(),
        p.mesh.elems.len(),
        found.iterations,
        clock.elapsed().as_secs_f64()
    );
    Ok(ModalResult {
        body: 0,
        rev: 0,
        held: !p.fixed.is_empty(),
        buckling: false,
        modes: found,
        report,
        nodes: p.mesh.nodes,
        skin,
        edges,
    })
}

/// The lowest `count` buckling modes of the part held at its fixed faces under its loads.
fn run_buckling(
    part: &Part,
    h: f64,
    material: Material,
    bcs: &[Bc],
    count: usize,
) -> Result<ModalResult, String> {
    let clock = std::time::Instant::now();
    let p = prepare(part, h, bcs)?;
    let problem = Problem {
        mesh: &p.mesh,
        material,
        fixed: p.fixed.clone(),
        loads: p.loads.clone(),
    };
    let found = buckling(&problem, count, 1e-6)?;
    let skin: Vec<[u32; 3]> = p.boundary.iter().map(|b| b.nodes).collect();
    let mut edges: Vec<[u32; 2]> = skin
        .iter()
        .flat_map(|t| [[t[0], t[1]], [t[1], t[2]], [t[2], t[0]]])
        .map(|[a, b]| if a < b { [a, b] } else { [b, a] })
        .collect();
    edges.sort_unstable();
    edges.dedup();
    let report = tf!(
        "{} nodes, {} C3D10 elements, {} iterations, {:.1} s",
        p.mesh.nodes.len(),
        p.mesh.elems.len(),
        found.iterations,
        clock.elapsed().as_secs_f64()
    );
    Ok(ModalResult {
        body: 0,
        rev: 0,
        held: true,
        buckling: true,
        modes: Modes {
            modes: found
                .modes
                .into_iter()
                .map(|m| nurbix_fea::Mode {
                    frequency: m.factor,
                    shape: m.shape,
                    mass_fraction: [0.0; 3],
                })
                .collect(),
            mass: 0.0,
            rigid: 0,
            iterations: found.iterations,
        },
        report,
        nodes: p.mesh.nodes,
        skin,
        edges,
    })
}

/// The steady temperature of the part with the faces' conditions; conductivity in W/(m·K),
/// film coefficients in W/(m²·K) and heat made inside (W, spread over the volume) as the dialog
/// gives them, turned into the millimetres of the model.
fn run_thermal(
    part: &Part,
    h: f64,
    conductivity: f64,
    bcs: &[(usize, HeatKind)],
    made: f64,
) -> Result<ThermalResult, String> {
    let clock = std::time::Instant::now();
    let p = prepare(part, h, &[])?;
    let mut faces = Vec::new();
    for (face, kind) in bcs {
        let set: Vec<BoundaryFace> = p
            .boundary
            .iter()
            .zip(&p.face_of)
            .filter(|(_, f)| *f == face)
            .map(|(b, _)| *b)
            .collect();
        if set.is_empty() {
            return Err(tf!("face {} got no elements (mesh finer)", face));
        }
        let bc = match *kind {
            HeatKind::Temperature(t) => ThermalBc::Temperature(t),
            HeatKind::Heat(q) => ThermalBc::Heat(q),
            HeatKind::Convection(film, ambient) => ThermalBc::Convection {
                film: film * 1e-6,
                ambient,
            },
        };
        faces.push((set, bc));
    }
    let volume: f64 = p
        .mesh
        .elems
        .iter()
        .map(|e| {
            let [a, b, c, d] = [e[0], e[1], e[2], e[3]].map(|i| p.mesh.nodes[i as usize]);
            nurbix_fea::mesh::tet_volume(a, b, c, d)
        })
        .sum();
    let problem = ThermalProblem {
        mesh: &p.mesh,
        conductivity: conductivity * 1e-3,
        faces,
        source: if volume > 0.0 { made / volume } else { 0.0 },
    };
    let solution = solve_thermal(&problem, 1e-9)?;
    let skin: Vec<Skin> = p
        .boundary
        .iter()
        .map(|b| {
            (
                b.nodes.map(|n| p.mesh.nodes[n as usize]),
                b.nodes.map(|n| solution.temperature[n as usize]),
            )
        })
        .collect();
    let report = tf!(
        "{} nodes, {} elements, {} iterations, {:.1} s",
        p.mesh.nodes.len(),
        p.mesh.elems.len(),
        solution.iterations,
        clock.elapsed().as_secs_f64()
    );
    Ok(ThermalResult {
        body: 0,
        rev: 0,
        solution,
        bcs: bcs.to_vec(),
        report,
        skin,
    })
}

/// Blue – cyan – green – yellow – red for `t` in 0..1.
fn stress_color(t: f64) -> [f32; 3] {
    let t = t.clamp(0.0, 1.0) as f32;
    let stops: [[f32; 3]; 5] = [
        [0.15, 0.25, 0.9],
        [0.1, 0.75, 0.9],
        [0.2, 0.8, 0.25],
        [0.95, 0.85, 0.15],
        [0.9, 0.15, 0.1],
    ];
    let x = t * 4.0;
    let i = (x.floor() as usize).min(3);
    let f = x - i as f32;
    let (a, b) = (stops[i], stops[i + 1]);
    [
        a[0] + (b[0] - a[0]) * f,
        a[1] + (b[1] - a[1]) * f,
        a[2] + (b[2] - a[2]) * f,
    ]
}

impl NurbixApp {
    fn fea_part(&self, id: u64) -> Option<Part> {
        let b = self.bodies.iter().find(|b| b.id == id)?;
        Some(b.geom.part()?.transformed(&b.world_xform()))
    }

    fn fea_start(&mut self) {
        let Some(id) = self.fea.body else {
            self.status = tr("Select a solid body first").into();
            return;
        };
        let Some(part) = self.fea_part(id) else {
            self.status = tr("The body has no B-Rep faces").into();
            return;
        };
        if !self.fea.bcs.iter().any(|b| b.kind == BcKind::Fixed) {
            self.status = tr("Fix at least one face").into();
            return;
        }
        let rev = self.bodies.iter().find(|b| b.id == id).map_or(0, |b| b.rev);
        let (h, material, contact) = (self.fea.size, self.fea.material, self.fea.contact);
        let parts = if self.fea.bonded {
            self.fea_bonded_parts(id)
        } else {
            Vec::new()
        };
        let bcs: Vec<Bc> = if parts.len() > 1 {
            self.fea.bcs.clone()
        } else {
            self.fea
                .bcs
                .iter()
                .filter(|b| b.body == id)
                .copied()
                .collect()
        };
        if !bcs.iter().any(|b| b.kind == BcKind::Fixed) {
            self.status = tr("Fix at least one face").into();
            return;
        }
        let (tx, rx) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let outcome = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                if parts.len() > 1 {
                    run_bonded(&parts, h, material, &bcs, contact)
                } else {
                    run(&part, h, material, &bcs)
                }
            }))
            .unwrap_or_else(|_| Err("the analysis failed".into()))
            .map(|mut r| {
                r.body = id;
                r.rev = rev;
                r
            });
            let _ = tx.send(outcome);
        });
        self.fea.job = Some(rx);
        self.status = tr("Meshing and solving…").into();
    }

    /// The analysed body and the visible bodies touching it, directly or through each other
    /// (their boxes meeting within a tenth of the element size): id, revision, world B-Rep.
    fn fea_bonded_parts(&self, id: u64) -> Vec<(u64, u64, Part)> {
        let gap = 0.1 * self.fea.size;
        let all: Vec<(u64, u64, Part, (Vec3, Vec3))> = self
            .bodies
            .iter()
            .filter(|b| b.visible || b.id == id)
            .filter_map(|b| {
                let part = self.fea_part(b.id)?;
                let bounds = part.bounds()?;
                Some((b.id, b.rev, part, bounds))
            })
            .collect();
        let touch = |a: &(Vec3, Vec3), b: &(Vec3, Vec3)| {
            a.0.x <= b.1.x + gap
                && b.0.x <= a.1.x + gap
                && a.0.y <= b.1.y + gap
                && b.0.y <= a.1.y + gap
                && a.0.z <= b.1.z + gap
                && b.0.z <= a.1.z + gap
        };
        let Some(start) = all.iter().position(|p| p.0 == id) else {
            return Vec::new();
        };
        let mut order = vec![start];
        let mut k = 0;
        while k < order.len() {
            let here = order[k];
            for (j, p) in all.iter().enumerate() {
                if !order.contains(&j) && touch(&all[here].3, &p.3) {
                    order.push(j);
                }
            }
            k += 1;
        }
        order
            .into_iter()
            .map(|j| (all[j].0, all[j].1, all[j].2.clone()))
            .collect()
    }

    fn fea_heat_start(&mut self) {
        let Some(id) = self.fea.body else {
            self.status = tr("Select a solid body first").into();
            return;
        };
        let Some(part) = self.fea_part(id) else {
            self.status = tr("The body has no B-Rep faces").into();
            return;
        };
        let holds = self.fea.heat_bcs.iter().any(|(_, k)| {
            matches!(k, HeatKind::Temperature(_))
                || matches!(k, HeatKind::Convection(f, _) if *f > 0.0)
        });
        if !holds {
            self.status = tr("Hold a face at a temperature or cool one by convection").into();
            return;
        }
        let rev = self.bodies.iter().find(|b| b.id == id).map_or(0, |b| b.rev);
        let (h, k, bcs, made) = (
            self.fea.size,
            self.fea.conductivity,
            self.fea.heat_bcs.clone(),
            self.fea.made,
        );
        let (tx, rx) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let outcome = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                run_thermal(&part, h, k, &bcs, made)
            }))
            .unwrap_or_else(|_| Err("the analysis failed".into()))
            .map(|mut r| {
                r.body = id;
                r.rev = rev;
                r
            });
            let _ = tx.send(outcome);
        });
        self.fea.thermal_job = Some(rx);
        self.status = tr("Meshing and solving…").into();
    }

    /// Take a finished analysis, and keep the body coloured by its stress.
    pub(super) fn fea_poll(&mut self, ctx: &egui::Context) {
        if let Some(rx) = &self.fea.thermal_job {
            match rx.try_recv() {
                Ok(Ok(r)) => {
                    self.fea.thermal_job = None;
                    let s = &r.solution;
                    self.status = tf!(
                        "Heat transfer: {:.2} to {:.2} °C; {}",
                        s.min,
                        s.max,
                        r.report
                    );
                    self.fea.thermal = Some(Arc::new(r));
                    self.analysis = Analysis::Temperature;
                    self.curv.retain(|k, _| k.2 != Analysis::Temperature);
                    self.upload_pending = true;
                }
                Ok(Err(e)) => {
                    self.fea.thermal_job = None;
                    self.status = tf!("Heat transfer failed: {}", e);
                }
                Err(std::sync::mpsc::TryRecvError::Empty) => {
                    ctx.request_repaint_after(std::time::Duration::from_millis(100));
                }
                Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                    self.fea.thermal_job = None;
                    self.status = tr("Heat transfer stopped").into();
                }
            }
        }
        if let Some(rx) = &self.fea.job {
            match rx.try_recv() {
                Ok(Ok(r)) => {
                    self.fea.job = None;
                    let s = &r.solution;
                    let sf = self.fea.yield_strength / s.max_von_mises.max(1e-300);
                    self.status = tf!("FEA: max displacement {:.4} mm, max von Mises {:.2} MPa (safety factor {:.2}); {}", s.max_displacement, s.max_von_mises, sf, r.report);
                    self.fea.result = Some(Arc::new(r));
                    self.analysis = Analysis::Stress;
                    self.curv.retain(|k, _| k.2 != Analysis::Stress);
                    self.upload_pending = true;
                }
                Ok(Err(e)) => {
                    self.fea.job = None;
                    self.status = tf!("FEA failed: {}", e);
                }
                Err(std::sync::mpsc::TryRecvError::Empty) => {
                    ctx.request_repaint_after(std::time::Duration::from_millis(100));
                }
                Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                    self.fea.job = None;
                    self.status = tr("FEA stopped").into();
                }
            }
        }
        if let Some(rx) = &self.fea.modal_job {
            match rx.try_recv() {
                Ok(Ok(r)) => {
                    self.fea.modal_job = None;
                    let f: Vec<String> = r
                        .modes
                        .modes
                        .iter()
                        .take(4)
                        .map(|m| format!("{:.1}", m.frequency))
                        .collect();
                    self.status = if r.buckling {
                        let f: Vec<String> = r
                            .modes
                            .modes
                            .iter()
                            .take(4)
                            .map(|m| format!("{:.3}", m.frequency))
                            .collect();
                        tf!("Buckling load factors: {}; {}", f.join(", "), r.report)
                    } else {
                        tf!(
                            "Modes: {} Hz{}; {}",
                            f.join(", "),
                            if r.modes.modes.len() > 4 { ", …" } else { "" },
                            r.report
                        )
                    };
                    self.fea.modal = Some(Arc::new(r));
                    self.fea.shown_mode = 0;
                    self.analysis = Analysis::Mode;
                    self.curv.retain(|k, _| k.2 != Analysis::Mode);
                    self.upload_pending = true;
                }
                Ok(Err(e)) => {
                    self.fea.modal_job = None;
                    self.status = tf!("Modal analysis failed: {}", e);
                }
                Err(std::sync::mpsc::TryRecvError::Empty) => {
                    ctx.request_repaint_after(std::time::Duration::from_millis(100));
                }
                Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                    self.fea.modal_job = None;
                    self.status = tr("Modal analysis stopped").into();
                }
            }
        }
        // the body's colours: stress, or how far the mode shown moves, at the nearest point of
        // the mesh's boundary
        type Target = (u64, u64, Vec<Skin>);
        let (targets, top, low): (Vec<Target>, f64, f64) = match self.analysis {
            Analysis::Temperature => {
                let Some(r) = self.fea.thermal.clone() else {
                    return;
                };
                let s = &r.solution;
                (
                    vec![(r.body, r.rev, r.skin.clone())],
                    (s.max - s.min).max(1e-300),
                    s.min,
                )
            }
            Analysis::Stress => {
                let Some(r) = self.fea.result.clone() else {
                    return;
                };
                let top = r.solution.max_von_mises.max(1e-300);
                let mut all = vec![(r.body, r.rev, r.skin.clone())];
                all.extend(r.bonded.iter().cloned());
                (all, top, 0.0)
            }
            Analysis::Mode => {
                let Some(r) = self.fea.modal.clone() else {
                    return;
                };
                let Some(m) = r.modes.modes.get(self.fea.shown_mode) else {
                    return;
                };
                let skin = r
                    .skin
                    .iter()
                    .map(|t| {
                        (
                            t.map(|n| r.nodes[n as usize]),
                            t.map(|n| m.shape[n as usize].length()),
                        )
                    })
                    .collect();
                (vec![(r.body, r.rev, skin)], 1.0, 0.0)
            }
            _ => return,
        };
        for (body, rev, skin) in targets {
            self.fea_colour(body, rev, &skin, top, low);
        }
    }

    /// Colours a body by the values on the nearest point of `skin` (its mesh's boundary).
    fn fea_colour(&mut self, body: u64, rev: u64, skin: &[Skin], top: f64, low: f64) {
        let Some(b) = self.bodies.iter().find(|b| b.id == body) else {
            return;
        };
        if b.rev != rev || self.curv.contains_key(&(b.id, b.rev, self.analysis)) {
            return;
        }
        let Some(built) = self.cache.get(b.id) else {
            return;
        };
        let wx = b.world_xform();
        let bvh = Bvh::new(skin.iter().map(|s| s.0).collect());
        let colors: Vec<[f32; 3]> = built
            .mesh
            .vertices
            .iter()
            .map(|v| {
                let p = wx.point(*v);
                let Some((q, t)) = bvh.nearest(p) else {
                    return stress_color(0.0);
                };
                let ([a, bb, c], s) = skin[t as usize];
                // barycentric weights of the nearest point
                let (v0, v1, v2) = (bb - a, c - a, q - a);
                let (d00, d01, d11) = (v0.dot(v0), v0.dot(v1), v1.dot(v1));
                let (d20, d21) = (v2.dot(v0), v2.dot(v1));
                let den = d00 * d11 - d01 * d01;
                let (wb, wc) = if den.abs() > 0.0 {
                    ((d11 * d20 - d01 * d21) / den, (d00 * d21 - d01 * d20) / den)
                } else {
                    (0.0, 0.0)
                };
                let val = s[0] * (1.0 - wb - wc) + s[1] * wb + s[2] * wc;
                stress_color((val - low) / top)
            })
            .collect();
        self.curv.insert((b.id, b.rev, self.analysis), colors);
        self.upload_pending = true;
    }

    fn fea_find_modes(&mut self, buckle: bool) {
        if buckle
            && !(self.fea.bcs.iter().any(|b| b.kind == BcKind::Fixed)
                && self.fea.bcs.iter().any(|b| b.kind != BcKind::Fixed))
        {
            self.status = tr("Buckling needs a fixed face and a load").into();
            return;
        }
        let Some(id) = self.fea.body else {
            self.status = tr("Select a solid body first").into();
            return;
        };
        let Some(part) = self.fea_part(id) else {
            self.status = tr("The body has no B-Rep faces").into();
            return;
        };
        let rev = self.bodies.iter().find(|b| b.id == id).map_or(0, |b| b.rev);
        let own: Vec<Bc> = self
            .fea
            .bcs
            .iter()
            .filter(|b| b.body == id)
            .copied()
            .collect();
        let (h, material, bcs, count) =
            (self.fea.size, self.fea.material, own, self.fea.mode_count);
        let (tx, rx) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let outcome = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                if buckle {
                    run_buckling(&part, h, material, &bcs, count)
                } else {
                    run_modes(&part, h, material, &bcs, count)
                }
            }))
            .unwrap_or_else(|_| Err("the analysis failed".into()))
            .map(|mut r| {
                r.body = id;
                r.rev = rev;
                r
            });
            let _ = tx.send(outcome);
        });
        self.fea.modal_job = Some(rx);
        self.status = if buckle {
            tr("Meshing and finding buckling loads…").into()
        } else {
            tr("Meshing and finding modes…").into()
        };
    }

    /// The mode shown, as the outline of the mesh's boundary swinging through it.
    pub(super) fn draw_mode_shape(&self, ui: &egui::Ui, rect: Rect) {
        if self.analysis != Analysis::Mode || !self.fea.animate {
            return;
        }
        let Some(r) = &self.fea.modal else { return };
        let Some(m) = r.modes.modes.get(self.fea.shown_mode) else {
            return;
        };
        if !self
            .bodies
            .iter()
            .any(|b| b.id == r.body && b.rev == r.rev && b.visible)
        {
            return;
        }
        let (lo, hi) = r.nodes.iter().fold(
            (
                Vec3::new(f64::MAX, f64::MAX, f64::MAX),
                Vec3::new(f64::MIN, f64::MIN, f64::MIN),
            ),
            |(lo, hi), p| {
                (
                    Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z)),
                    Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z)),
                )
            },
        );
        // a swing a tenth of the body's size, once every second and a half
        let t = ui.input(|i| i.time);
        let amp = 0.1 * (hi - lo).length() * (t * std::f64::consts::TAU / 1.5).sin();
        let painter = ui.painter_at(rect);
        let stroke = Stroke::new(1.0, Color32::from_rgba_unmultiplied(255, 255, 255, 150));
        let at = |n: u32| {
            let p = r.nodes[n as usize] + m.shape[n as usize] * amp;
            self.camera
                .project(p, rect.width() as f64, rect.height() as f64)
                .map(|q| Pos2::new(rect.left() + q[0] as f32, rect.top() + q[1] as f32))
        };
        for [a, b] in &r.edges {
            if let (Some(p), Some(q)) = (at(*a), at(*b)) {
                painter.line_segment([p, q], stroke);
            }
        }
        ui.ctx().request_repaint();
    }

    /// The colour scale of the stress (or of how far the mode shown moves) in the viewport.
    pub(super) fn fea_legend(&self, ui: &egui::Ui, rect: Rect) {
        let mut bottom = "0".to_string();
        let (top, title) = match self.analysis {
            Analysis::Temperature => {
                let Some(r) = &self.fea.thermal else { return };
                bottom = format!("{:.1}", r.solution.min);
                (format!("{:.1}", r.solution.max), "°C".to_string())
            }
            Analysis::Stress => {
                let Some(r) = &self.fea.result else { return };
                (
                    format!("{:.1}", r.solution.max_von_mises),
                    "von Mises MPa".to_string(),
                )
            }
            Analysis::Mode => {
                let Some(r) = &self.fea.modal else { return };
                let Some(m) = r.modes.modes.get(self.fea.shown_mode) else {
                    return;
                };
                (
                    "1".to_string(),
                    if r.buckling {
                        tf!(
                            "buckling mode {}: load factor {:.3}",
                            self.fea.shown_mode + 1,
                            m.frequency
                        )
                    } else {
                        tf!("mode {}: {:.1} Hz", self.fea.shown_mode + 1, m.frequency)
                    },
                )
            }
            _ => return,
        };
        // at the left, clear of the view cube, on a card so it reads over any model
        let pal = crate::ui::palette(ui.ctx());
        let painter = ui.painter_at(rect);
        let font = egui::FontId::proportional(12.0);
        let heading = painter.layout_no_wrap(title, font.clone(), pal.text);
        let hgt = (rect.height() - 180.0).clamp(80.0, 200.0);
        let at = rect.left_top() + egui::vec2(16.0, 16.0);
        let card = Rect::from_min_size(
            at,
            egui::vec2(heading.size().x.max(90.0) + 20.0, hgt + 46.0),
        );
        painter.rect(
            card,
            8.0,
            pal.panel.gamma_multiply(0.92),
            Stroke::new(1.0, pal.border),
            egui::StrokeKind::Inside,
        );
        painter.galley(at + egui::vec2(10.0, 8.0), heading, pal.text);
        let (x, y0, w) = (at.x + 10.0, at.y + 32.0, 14.0);
        let n = 40;
        for i in 0..n {
            let t0 = i as f32 / n as f32;
            let c = stress_color(1.0 - t0 as f64);
            painter.rect_filled(
                Rect::from_min_size(
                    Pos2::new(x, y0 + t0 * hgt),
                    egui::vec2(w, hgt / n as f32 + 1.0),
                ),
                0.0,
                Color32::from_rgb(
                    (c[0] * 255.0) as u8,
                    (c[1] * 255.0) as u8,
                    (c[2] * 255.0) as u8,
                ),
            );
        }
        // the ends, and even steps between them
        let ends = (top.parse::<f64>(), bottom.parse::<f64>());
        for k in 0..=4 {
            let t = k as f32 / 4.0;
            let text = match (k, &ends) {
                (0, _) => top.clone(),
                (4, _) => bottom.clone(),
                (_, (Ok(a), Ok(b))) => {
                    let v = a + (b - a) * t as f64;
                    if (a - b).abs() < 5.0 {
                        format!("{v:.2}")
                    } else {
                        format!("{v:.1}")
                    }
                }
                _ => continue,
            };
            let y = y0 + t * hgt;
            painter.line_segment(
                [Pos2::new(x + w, y), Pos2::new(x + w + 4.0, y)],
                Stroke::new(1.0, pal.text_dim),
            );
            painter.text(
                Pos2::new(x + w + 8.0, y),
                egui::Align2::LEFT_CENTER,
                text,
                font.clone(),
                pal.text,
            );
        }
    }

    pub(super) fn fea_dialog_ui(&mut self, ctx: &egui::Context) {
        if !self.fea.open {
            return;
        }
        let mut close = false;
        let mut solve_now = false;
        let mut export_inp = false;
        let mut export_vtk = false;
        let selected_face = self.selected_face;
        let body_name = self
            .fea
            .body
            .and_then(|id| self.bodies.iter().find(|b| b.id == id))
            .map(|b| b.name.clone());
        let busy = self.fea.job.is_some()
            || self.fea.modal_job.is_some()
            || self.fea.thermal_job.is_some();
        let mut solve_heat = false;
        // a bonded result is shown, not exported (its mesh is several)
        let has_result = self
            .fea
            .result
            .as_ref()
            .is_some_and(|r| r.bonded.is_empty());
        let names: Vec<(u64, String)> =
            self.bodies.iter().map(|b| (b.id, b.name.clone())).collect();
        let mut find_modes = false;
        let mut find_buckling = false;
        let mut show_mode = None;
        let st = &mut self.fea;
        crate::ui::task_window("FEA")
            .show(ctx, |ui| {
                ui.label(match &body_name {
                    Some(n) => tf!("Body: {}", n),
                    None => "Select a solid body, then open this again".into(),
                });
                ui.label(egui::RichText::new(tr("An estimate for design, not a certified analysis: check important parts by other means (hand calculation, a test, an accredited tool).")).small().weak());
                egui::Grid::new("fea").num_columns(2).show(ui, |ui| {
                    ui.label(tr("Element size (mm)"));
                    ui.add(
                        egui::DragValue::new(&mut st.size)
                            .speed(0.05)
                            .range(0.01..=1e4),
                    );
                    ui.end_row();
                    ui.label(tr("Material"));
                    egui::ComboBox::from_id_salt("mat")
                        .selected_text(tr(MATERIALS[st.preset].0))
                        .show_ui(ui, |ui| {
                            for (i, (name, m, y)) in MATERIALS.iter().enumerate() {
                                if ui.selectable_value(&mut st.preset, i, tr(name)).clicked() {
                                    st.material = *m;
                                    st.yield_strength = *y;
                                }
                            }
                        });
                    ui.end_row();
                    ui.label("E (MPa), ν");
                    ui.horizontal(|ui| {
                        ui.add(
                            egui::DragValue::new(&mut st.material.young)
                                .speed(100.0)
                                .range(1.0..=1e7),
                        );
                        ui.add(
                            egui::DragValue::new(&mut st.material.poisson)
                                .speed(0.005)
                                .range(0.0..=0.49),
                        );
                    });
                    ui.end_row();
                    ui.label(tr("Yield (MPa)"));
                    ui.add(
                        egui::DragValue::new(&mut st.yield_strength)
                            .speed(1.0)
                            .range(0.1..=1e5),
                    );
                    ui.end_row();
                });
                ui.checkbox(&mut st.bonded, tr("Bonded: the visible bodies touching it too"))
                    .on_hover_text(tr(
                        "Static analysis of the body with the visible bodies that touch it, each \
                         meshed on its own and glued where they meet; faces of any of them can be \
                         fixed or loaded. One material for all.",
                    ));
                ui.add_enabled(
                    st.bonded,
                    egui::Checkbox::new(&mut st.contact, tr("Frictionless contact instead of glue")),
                )
                .on_hover_text(tr(
                    "The bodies press on each other where they touch (or come within an element \
                     size) but may slide and come apart. Each body must be held: one held only by \
                     contact that opens or slides is reported.",
                ));
                ui.separator();
                ui.label(tr("Faces (select one with F2, then add):"));
                let bonded = st.bonded;
                let here = selected_face.filter(|(id, _)| bonded || Some(*id) == st.body);
                let face_here = here.map(|f| f.1);
                let body_here = here.map_or(0, |f| f.0);
                ui.horizontal_wrapped(|ui| {
                    if ui
                        .add_enabled(face_here.is_some(), egui::Button::new(tr("Fix")))
                        .clicked()
                    {
                        st.bcs.push(Bc {
                            body: body_here,
                            face: face_here.unwrap_or(0),
                            kind: BcKind::Fixed,
                        });
                    }
                    if ui
                        .add_enabled(face_here.is_some(), egui::Button::new(tr("Force (N)")))
                        .clicked()
                    {
                        st.bcs.push(Bc {
                            body: body_here,
                            face: face_here.unwrap_or(0),
                            kind: BcKind::Force(st.force),
                        });
                    }
                    for k in 0..3 {
                        ui.add(egui::DragValue::new(&mut st.force[k]).speed(10.0));
                    }
                });
                ui.horizontal_wrapped(|ui| {
                    if ui
                        .add_enabled(face_here.is_some(), egui::Button::new(tr("Pressure (MPa)")))
                        .clicked()
                    {
                        st.bcs.push(Bc {
                            body: body_here,
                            face: face_here.unwrap_or(0),
                            kind: BcKind::Pressure(st.pressure),
                        });
                    }
                    ui.add(egui::DragValue::new(&mut st.pressure).speed(0.1));
                });
                let mut remove = None;
                for (i, bc) in st.bcs.iter().enumerate() {
                    ui.horizontal_wrapped(|ui| {
                        if Some(bc.body) != st.body {
                            if let Some(name) = names.iter().find(|n| n.0 == bc.body) {
                                ui.weak(&name.1);
                            }
                        }
                        ui.label(match bc.kind {
                            BcKind::Fixed => tf!("face {}: fixed", bc.face),
                            BcKind::Force(f) => {
                                tf!("face {}: force ({}, {}, {}) N", bc.face, f[0], f[1], f[2])
                            }
                            BcKind::Pressure(p) => tf!("face {}: pressure {} MPa", bc.face, p),
                        });
                        if ui.small_button("×").clicked() {
                            remove = Some(i);
                        }
                    });
                }
                if let Some(i) = remove {
                    st.bcs.remove(i);
                }
                ui.separator();
                ui.horizontal_wrapped(|ui| {
                    solve_now = ui
                        .add_enabled(!busy && st.body.is_some(), egui::Button::new(tr("Solve")))
                        .clicked();
                    export_inp = ui
                        .add_enabled(has_result, egui::Button::new(tr("Export CalculiX .inp…")))
                        .clicked();
                    export_vtk = ui
                        .add_enabled(has_result, egui::Button::new(tr("Export VTK…")))
                        .clicked();
                    close = ui.button(tr("Close")).clicked();
                });
                ui.separator();
                ui.strong(tr("Modal analysis"));
                ui.weak(
                    tr("Natural frequencies of the part held at its fixed faces (loads play no \
                     part; with none fixed, a free part: its six rigid-body modes are left out)."),
                );
                ui.horizontal_wrapped(|ui| {
                    ui.label(tr("Modes"));
                    ui.add(egui::DragValue::new(&mut st.mode_count).range(1..=30));
                    find_modes = ui
                        .add_enabled(!busy && st.body.is_some(), egui::Button::new(tr("Find modes")))
                        .clicked();
                    find_buckling = ui
                        .add_enabled(
                            !busy && st.body.is_some(),
                            egui::Button::new(tr("Buckling loads")),
                        )
                        .on_hover_text(tr(
                            "Linear buckling under the loads: the factors that multiply them \
                             to buckle the part, and the shapes it buckles in.",
                        ))
                        .clicked();
                    ui.checkbox(&mut st.animate, tr("Animate"));
                });
                if let Some(r) = &st.modal {
                    if !r.held {
                        ui.weak(tr("Free part (no fixed face)."));
                    }
                    if r.buckling {
                        ui.weak(tr("Buckling: the loads times the factor buckle the part."));
                    }
                    egui::Grid::new("modes").striped(true).show(ui, |ui| {
                        let heads: &[&str] = if r.buckling {
                            &["#", "load factor"]
                        } else {
                            &["#", "Hz", "mass x", "y", "z"]
                        };
                        for h in heads {
                            ui.strong(tr(h));
                        }
                        ui.end_row();
                        for (i, m) in r.modes.modes.iter().enumerate() {
                            let on = st.shown_mode == i;
                            if ui.selectable_label(on, format!("{}", i + 1)).clicked() {
                                show_mode = Some(i);
                            }
                            let value = if r.buckling {
                                format!("{:.3}", m.frequency)
                            } else {
                                format!("{:.1}", m.frequency)
                            };
                            if ui.selectable_label(on, value).clicked() {
                                show_mode = Some(i);
                            }
                            if !r.buckling {
                                for f in m.mass_fraction {
                                    ui.label(format!("{:.0}%", f * 100.0));
                                }
                            }
                            ui.end_row();
                        }
                    });
                    if !r.buckling {
                        ui.weak(tr("Mass: the share of the part moving with a mode when the supports shake along that axis."));
                    }
                }
                ui.separator();
                ui.strong(tr("Heat transfer"));
                ui.weak(tr(
                    "Steady temperature: faces held at a temperature, heated, or cooled by \
                     convection; the other faces insulated.",
                ));
                egui::Grid::new("heat").num_columns(2).show(ui, |ui| {
                    ui.label(tr("Conductivity (W/(m·K))"));
                    ui.horizontal(|ui| {
                        egui::ComboBox::from_id_salt("conductor")
                            .selected_text(tr(CONDUCTORS[st.conductor].0))
                            .show_ui(ui, |ui| {
                                for (i, (name, k)) in CONDUCTORS.iter().enumerate() {
                                    if ui.selectable_value(&mut st.conductor, i, tr(name)).clicked()
                                    {
                                        st.conductivity = *k;
                                    }
                                }
                            });
                        ui.add(
                            egui::DragValue::new(&mut st.conductivity)
                                .speed(0.5)
                                .range(1e-3..=1e4),
                        );
                    });
                    ui.end_row();
                    ui.label(tr("Heat made inside (W)"));
                    ui.add(egui::DragValue::new(&mut st.made).speed(0.5));
                    ui.end_row();
                });
                ui.horizontal_wrapped(|ui| {
                    if ui
                        .add_enabled(face_here.is_some(), egui::Button::new(tr("Temperature (°C)")))
                        .clicked()
                    {
                        st.heat_bcs
                            .push((face_here.unwrap_or(0), HeatKind::Temperature(st.temperature)));
                    }
                    ui.add(egui::DragValue::new(&mut st.temperature).speed(1.0));
                    if ui
                        .add_enabled(face_here.is_some(), egui::Button::new(tr("Heat in (W)")))
                        .clicked()
                    {
                        st.heat_bcs.push((face_here.unwrap_or(0), HeatKind::Heat(st.heat)));
                    }
                    ui.add(egui::DragValue::new(&mut st.heat).speed(0.5));
                });
                ui.horizontal_wrapped(|ui| {
                    if ui
                        .add_enabled(face_here.is_some(), egui::Button::new(tr("Convection")))
                        .clicked()
                    {
                        st.heat_bcs.push((
                            face_here.unwrap_or(0),
                            HeatKind::Convection(st.film, st.ambient),
                        ));
                    }
                    ui.label(tr("h (W/(m²·K))"));
                    ui.add(
                        egui::DragValue::new(&mut st.film)
                            .speed(1.0)
                            .range(0.0..=1e6),
                    );
                    ui.label(tr("at (°C)"));
                    ui.add(egui::DragValue::new(&mut st.ambient).speed(1.0));
                });
                let mut remove = None;
                let flows = st.thermal.as_ref().filter(|r| r.bcs == st.heat_bcs);
                for (i, (face, kind)) in st.heat_bcs.iter().enumerate() {
                    ui.horizontal_wrapped(|ui| {
                        let what = match kind {
                            HeatKind::Temperature(t) => tf!("face {}: {} °C", face, t),
                            HeatKind::Heat(q) => tf!("face {}: {} W in", face, q),
                            HeatKind::Convection(h, t) => {
                                tf!("face {}: convection {} W/(m²·K) at {} °C", face, h, t)
                            }
                        };
                        ui.label(what);
                        if let Some(q) = flows.and_then(|r| r.solution.heat_in.get(i)) {
                            ui.weak(tf!("({:.3} W in)", q));
                        }
                        if ui.small_button("×").clicked() {
                            remove = Some(i);
                        }
                    });
                }
                if let Some(i) = remove {
                    st.heat_bcs.remove(i);
                }
                if let Some(r) = flows {
                    ui.weak(tf!(
                        "{:.2} to {:.2} °C; heat made inside {:.3} W",
                        r.solution.min,
                        r.solution.max,
                        r.solution.made
                    ));
                }
                solve_heat = ui
                    .add_enabled(!busy && st.body.is_some(), egui::Button::new(tr("Solve heat")))
                    .clicked();
                if busy {
                    ui.horizontal_wrapped(|ui| {
                        ui.spinner();
                        ui.label(tr("meshing and solving…"));
                    });
                }
            });
        if solve_heat {
            self.fea_heat_start();
        }
        if solve_now {
            self.fea_start();
        }
        if find_modes {
            self.fea_find_modes(false);
        }
        if find_buckling {
            self.fea_find_modes(true);
        }
        if let Some(i) = show_mode {
            self.fea.shown_mode = i;
            self.analysis = Analysis::Mode;
            self.curv.retain(|k, _| k.2 != Analysis::Mode);
            self.upload_pending = true;
        }
        if export_inp || export_vtk {
            self.fea_export(export_inp);
        }
        if close {
            self.fea.open = false;
        }
    }

    fn fea_export(&mut self, inp: bool) {
        let Some(r) = self.fea.result.clone() else {
            return;
        };
        let (filter, ext, name) = if inp {
            ("CalculiX input", "inp", "analysis.inp")
        } else {
            ("VTK", "vtk", "analysis.vtk")
        };
        let Some(path) = rfd::FileDialog::new()
            .add_filter(filter, &[ext])
            .set_file_name(name)
            .save_file()
        else {
            return;
        };
        let title = path
            .file_stem()
            .map(|s| s.to_string_lossy().into_owned())
            .unwrap_or_default();
        let text = if inp {
            nurbix_fea::export::calculix_inp(&title, &r.mesh, &r.material, &r.fixed, &r.loads)
        } else {
            nurbix_fea::export::vtk(&r.mesh, Some(&r.solution))
        };
        self.status = match std::fs::write(&path, text) {
            Ok(()) => tf!("Written {}", path.display()),
            Err(e) => tf!("Export failed: {}", e),
        };
    }

    /// FEA ▸ Static analysis… for the selected body.
    pub(super) fn fea_open(&mut self) {
        let Some(id) = self.selected else {
            self.status = tr("Select a solid body first").into();
            return;
        };
        if self.fea.body != Some(id) {
            self.fea.bcs.clear();
            self.fea.result = None;
            self.fea.heat_bcs.clear();
            self.fea.thermal = None;
            self.fea.body = Some(id);
            let diag = self
                .fea_part(id)
                .and_then(|p| p.bounds())
                .map_or(10.0, |(lo, hi)| (hi - lo).length());
            self.fea.size = (diag / 25.0 * 1000.0).round() / 1000.0;
        }
        self.fea.open = true;
    }

    /// `--demo modal`: the bracket of `--demo fea`, its first modes found.
    pub(super) fn demo_modal(&mut self) {
        self.demo_fea();
        let Some(id) = self.fea.body else { return };
        let Some(part) = self.fea_part(id) else {
            return;
        };
        if let Ok(mut r) = run_modes(&part, 3.0, self.fea.material, &self.fea.bcs, 6) {
            r.body = id;
            r.rev = self.bodies.iter().find(|b| b.id == id).map_or(0, |b| b.rev);
            let (tx, rx) = std::sync::mpsc::channel();
            let _ = tx.send(Ok(r));
            self.fea.modal_job = Some(rx);
        }
        // the static result arriving later would colour by stress: keep only the modes
        self.fea.job = None;
    }

    /// `--demo bonded`: a 20 × 20 × 30 block glued on a 60 × 20 × 10 plate held at its
    /// underside, pushed sideways at its top by 2 kN.
    pub(super) fn demo_bonded(&mut self) {
        self.demo_assembly(false);
    }

    /// `--demo contact`: the same block resting on the plate (frictionless contact), pressed
    /// down at its top by 20 kN.
    pub(super) fn demo_contact(&mut self) {
        self.demo_assembly(true);
    }

    fn demo_assembly(&mut self, contact: bool) {
        let plate = self.add(
            crate::model::Geometry::Box {
                sx: 60.0,
                sy: 20.0,
                sz: 10.0,
            },
            [0.0; 3],
        );
        let block = self.add(
            crate::model::Geometry::Box {
                sx: 20.0,
                sy: 20.0,
                sz: 30.0,
            },
            [20.0, 0.0, 10.0],
        );
        self.selected = Some(plate);
        self.fea_open();
        self.fea.bonded = true;
        self.fea.contact = contact;
        self.fea.size = 3.0;
        let face_at = |app: &Self, id: u64, z: f64| {
            app.fea_part(id).and_then(|part| {
                part.faces.iter().position(|f| {
                    let pts = f.loops[0].polyline(0.1);
                    pts.iter().all(|p| (p.z - z).abs() < 1e-6)
                })
            })
        };
        let (Some(bottom), Some(top)) = (face_at(self, plate, 0.0), face_at(self, block, 40.0))
        else {
            return;
        };
        self.fea.bcs = vec![
            Bc {
                body: plate,
                face: bottom,
                kind: BcKind::Fixed,
            },
            Bc {
                body: block,
                face: top,
                kind: BcKind::Force(if contact {
                    [0.0, 0.0, -20_000.0]
                } else {
                    [2000.0, 0.0, 0.0]
                }),
            },
        ];
        let parts = self.fea_bonded_parts(plate);
        let r = run_bonded(&parts, 3.0, self.fea.material, &self.fea.bcs, contact);
        if let Err(e) = &r {
            self.status = e.clone();
        }
        if let Ok(r) = r {
            let (tx, rx) = std::sync::mpsc::channel();
            let _ = tx.send(Ok(r));
            self.fea.job = Some(rx);
        }
        self.fit_view();
    }

    /// `--demo buckling`: a 200 long 10 × 10 steel column clamped at its foot and pushed down
    /// at its head by 10 kN (Euler: π² E I / 4 L² = 10.8 kN, a factor of 1.08; the second pair nine
    /// times that).
    pub(super) fn demo_buckling(&mut self) {
        let id = self.add(
            crate::model::Geometry::Box {
                sx: 10.0,
                sy: 10.0,
                sz: 200.0,
            },
            [0.0; 3],
        );
        self.selected = Some(id);
        self.fea_open();
        let Some(part) = self.fea_part(id) else {
            return;
        };
        let face_at = |z: f64| {
            part.faces
                .iter()
                .position(|f| {
                    let pts = f.loops[0].polyline(0.1);
                    pts.iter().all(|p| (p.z - z).abs() < 1e-6)
                })
                .unwrap_or(0)
        };
        self.fea.size = 4.0;
        self.fea.bcs = vec![
            Bc {
                body: id,
                face: face_at(0.0),
                kind: BcKind::Fixed,
            },
            Bc {
                body: id,
                face: face_at(200.0),
                kind: BcKind::Force([0.0, 0.0, -10_000.0]),
            },
        ];
        self.fea.mode_count = 4;
        if let Ok(mut r) = run_buckling(&part, 4.0, self.fea.material, &self.fea.bcs, 4) {
            r.body = id;
            r.rev = self.bodies.iter().find(|b| b.id == id).map_or(0, |b| b.rev);
            let (tx, rx) = std::sync::mpsc::channel();
            let _ = tx.send(Ok(r));
            self.fea.modal_job = Some(rx);
        }
        self.fit_view();
    }

    /// `--demo thermal`: the bar of `--demo fea` (steel) held at 100 °C at one end and cooled
    /// on its far end (500 W/(m²·K) at 20 °C): 10 K/W along the bar and 10 K/W through the
    /// film, so 4 W flow and the far end settles at 60 °C.
    pub(super) fn demo_thermal(&mut self) {
        let id = self.add(
            crate::model::Geometry::Box {
                sx: 100.0,
                sy: 20.0,
                sz: 10.0,
            },
            [0.0; 3],
        );
        self.selected = Some(id);
        self.fea_open();
        let Some(part) = self.fea_part(id) else {
            return;
        };
        let face_at = |x: f64| {
            part.faces
                .iter()
                .position(|f| {
                    let pts = f.loops[0].polyline(0.1);
                    pts.iter().all(|p| (p.x - x).abs() < 1e-6)
                })
                .unwrap_or(0)
        };
        self.fea.size = 3.0;
        self.fea.heat_bcs = vec![
            (face_at(0.0), HeatKind::Temperature(100.0)),
            (face_at(100.0), HeatKind::Convection(500.0, 20.0)),
        ];
        if let Ok(mut r) = run_thermal(&part, 3.0, 50.0, &self.fea.heat_bcs, 0.0) {
            r.body = id;
            r.rev = self.bodies.iter().find(|b| b.id == id).map_or(0, |b| b.rev);
            let (tx, rx) = std::sync::mpsc::channel();
            let _ = tx.send(Ok(r));
            self.fea.thermal_job = Some(rx);
        }
        self.fit_view();
    }

    /// `--demo fea`: a cantilevered bracket under a tip load.
    pub(super) fn demo_fea(&mut self) {
        let id = self.add(
            crate::model::Geometry::Box {
                sx: 100.0,
                sy: 20.0,
                sz: 10.0,
            },
            [0.0; 3],
        );
        self.selected = Some(id);
        self.fea_open();
        let Some(part) = self.fea_part(id) else {
            return;
        };
        // the x = 0 face held, the x = 100 face pulled down
        let face_at = |x: f64| {
            part.faces
                .iter()
                .position(|f| {
                    let pts = f.loops[0].polyline(0.1);
                    pts.iter().all(|p| (p.x - x).abs() < 1e-6)
                })
                .unwrap_or(0)
        };
        self.fea.size = 3.0;
        self.fea.bcs = vec![
            Bc {
                body: id,
                face: face_at(0.0),
                kind: BcKind::Fixed,
            },
            Bc {
                body: id,
                face: face_at(100.0),
                kind: BcKind::Force([0.0, 0.0, -500.0]),
            },
        ];
        if let Ok(mut r) = run(&part, 3.0, self.fea.material, &self.fea.bcs) {
            r.body = id;
            r.rev = self.bodies.iter().find(|b| b.id == id).map_or(0, |b| b.rev);
            let (tx, rx) = std::sync::mpsc::channel();
            let _ = tx.send(Ok(r));
            self.fea.job = Some(rx);
        }
        self.fit_view();
    }
}
