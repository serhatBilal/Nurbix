//! Solids by quadratic tetrahedra: one body, or several glued or pressing on each other.

use super::*;
use nurbix_fea::bvh::Bvh;
use nurbix_fea::{BoundaryFace, Hardening, Problem, Solution, Tet10Mesh, ThermalBc};
use nurbix_mesh::TriMesh;
use std::sync::Arc;

/// Sharp edges of a part (faces meeting at more than 30°) as polylines, and their ends.
fn sharp_features(part: &Part, defl: f64) -> (Vec<Vec3>, Vec<Vec<Vec3>>) {
    let mut beside: std::collections::HashMap<*const nurbix_brep::Edge, Vec<usize>> =
        Default::default();
    for (k, f) in part.faces.iter().enumerate() {
        for c in f.loops.iter().flat_map(|l| &l.coedges) {
            beside.entry(Arc::as_ptr(&c.edge)).or_default().push(k);
        }
    }
    let mut corners: Vec<Vec3> = Vec::new();
    let mut edges = Vec::new();
    for e in part.edges() {
        let mut on = beside.get(&Arc::as_ptr(&e)).cloned().unwrap_or_default();
        on.dedup();
        let (ta, tb) = e.range();
        let mid = e.curve.point(0.5 * (ta + tb));
        let normal = |k: usize| {
            let f = &part.faces[k];
            let (u, v) = f.surface.inverse(mid, None);
            f.surface.normal(u, v) * if f.same_sense { 1.0 } else { -1.0 }
        };
        if let [a, b] = on[..] {
            if normal(a).dot(normal(b)) < 30f64.to_radians().cos() {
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

/// Said of a mesh by the lattice.
pub(super) const ROUGH: &str =
    "the body's surface could not be meshed as it is: sharp edges may be bevelled, and stress beside them is rough";

/// A body meshed, with its supports and loads.
pub(super) struct Meshed {
    pub(super) mesh: Tet10Mesh,
    fixed: Vec<u32>,
    slides: Vec<(u32, Vec3)>,
    loads: Vec<(Vec<BoundaryFace>, Load)>,
    boundary: Vec<BoundaryFace>,
    /// The body's face of every face on the outside of the mesh.
    face_of: Vec<usize>,
    /// The nodes each support holds, by its number in the study.
    held: Vec<(usize, Vec<u32>)>,
    /// Whether its edges may be bevelled.
    pub(super) rough: bool,
    /// The size of its elements.
    pub(super) h: f64,
    /// The outside in triangles that was filled, the body's face of each, and how near they
    /// are to it.
    pub(super) surface: (TriMesh, Vec<u32>, f64),
}

impl Meshed {
    pub(super) fn faces(&self, face: usize) -> Result<Vec<BoundaryFace>, String> {
        let own = self.boundary.iter().zip(&self.face_of);
        let own: Vec<BoundaryFace> = own.filter(|(_, f)| **f == face).map(|(b, _)| *b).collect();
        match own.is_empty() {
            true => Err("a face something was put on got no elements: make them smaller".into()),
            false => Ok(own),
        }
    }

    fn body(&self, material: Material, bulk: nurbix_fea::Bulk) -> nurbix_fea::Body<'_> {
        nurbix_fea::Body {
            mesh: &self.mesh,
            material,
            boundary: self.boundary.clone(),
            fixed: self.fixed.clone(),
            slides: self.slides.clone(),
            loads: self.loads.clone(),
            bulk,
        }
    }

    pub(super) fn problem(&self, material: Material, bulk: nurbix_fea::Bulk) -> Problem<'_> {
        Problem {
            mesh: &self.mesh,
            material,
            fixed: self.fixed.clone(),
            slides: self.slides.clone(),
            loads: self.loads.clone(),
            bulk,
        }
    }

    /// The outside in triangles, and the mesh's node at each of its corners.
    pub(super) fn skin(&self, body: u64) -> (Skin, Vec<u32>) {
        let mut at = std::collections::HashMap::new();
        let mut nodes = Vec::new();
        let mut skin = Skin {
            body,
            ..Skin::default()
        };
        let mut lines = std::collections::HashSet::new();
        for b in &self.boundary {
            let six = nurbix_fea::solve::face_six(&self.mesh, b);
            let [a, b, c, ab, bc, ca] = six.map(|n| {
                *at.entry(n).or_insert_with(|| {
                    nodes.push(n);
                    skin.at.push(self.mesh.nodes[n as usize]);
                    nodes.len() as u32 - 1
                })
            });
            skin.tris
                .extend([[a, ab, ca], [ab, b, bc], [ca, bc, c], [ab, bc, ca]]);
            for [p, q] in [[a, ab], [ab, b], [b, bc], [bc, c], [c, ca], [ca, a]] {
                lines.insert([p.min(q), p.max(q)]);
            }
        }
        skin.lines = lines.into_iter().collect();
        skin.lines.sort_unstable();
        (skin, nodes)
    }

    pub(super) fn size(&self) -> String {
        format!(
            "{} nodes, {} elements of {} mm",
            self.mesh.nodes.len(),
            self.mesh.elems.len(),
            short(self.h)
        )
    }
}

/// The size of the elements, and the share of it they may shrink to at bends, that makes as
/// many of them as are solved in good time; a size that was asked for is kept.
fn budget(skin: &nurbix_fea::skin::Skin, h: f64, given: bool) -> (f64, f64) {
    let count = |h: f64, fine: f64| nurbix_fea::skin::count(skin, &|_| h, fine);
    let (mut h, most) = (h, if given { 25_000.0 } else { 3500.0 });
    let mut many = count(h, 1.0);
    while !given && many > 0.6 * most {
        let fewer = count(1.1 * h, 1.0);
        // (what is round keeps its small elements: where they are most of them, larger ones
        // elsewhere help little)
        if fewer > 0.96 * many {
            break;
        }
        (h, many) = (1.1 * h, fewer);
    }
    let fine = [0.2, 0.28, 0.4, 0.55, 0.75]
        .into_iter()
        .find(|f| count(h, *f) <= most);
    (h, fine.unwrap_or(1.0))
}

fn mesh(set: &Set, h: f64, given: bool) -> Result<Meshed, String> {
    let part = &set.part;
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
        return Err("some of the body's faces could not be put in triangles".into());
    }
    let areas = nurbix_brep::massprops::face_areas(part, &surface, &tags);
    mesh_of(set, (surface, tags, params.deflection), &areas, h, given)
}

/// Fills `surface`: its triangles, the body's face each is on (beyond the last one: new ones,
/// inside the body) and how near they are to it. `true_area`: of every face of the body.
pub(super) fn mesh_of(
    set: &Set,
    (surface, tags, deflection): (TriMesh, Vec<u32>, f64),
    true_area: &[f64],
    h: f64,
    given: bool,
) -> Result<Meshed, String> {
    let part = &set.part;
    let tris: Vec<[Vec3; 3]> = (0..surface.triangles.len())
        .map(|t| surface.triangle_vertices(t))
        .collect();
    let points: Vec<Vec3> = tris.iter().flatten().copied().collect();
    let own: Vec<[u32; 3]> = (0..tris.len() as u32)
        .map(|t| [3 * t, 3 * t + 1, 3 * t + 2])
        .collect();
    let mut skin = nurbix_fea::skin::weld(&points, &own, &tags, 1e-3 * deflection);
    skin.rough = Some(part.faces.len() as u32);
    let (even, fine) = budget(&skin, h, given);
    let filled = nurbix_fea::fill::fill(&skin, &|_| even, fine, 1.4 * even);
    let rough = filled.is_err();
    let h = if rough { h } else { even };
    let (mesh, boundary, face_of) = match filled {
        Ok(f) => {
            let boundary = f.mesh.boundary();
            let face_of = f
                .faces_of(&boundary)
                .into_iter()
                .map(|f| f as usize)
                .collect();
            // (every node where the body's own faces are, not the triangles in between)
            let on = |face: u32, p: Vec3| {
                let own = &part.faces.get(face as usize)?.surface;
                if matches!(own, Surface::Plane(_)) {
                    return None;
                }
                let (u, v) = own.inverse(p, None);
                Some(own.point(u, v))
            };
            let mesh = f.quadratic_on(&on, (4.0 * deflection).min(0.2 * h));
            (mesh, boundary, face_of)
        }
        Err(_) => {
            // a lattice cut at the surface: it takes any, but leaves some edges bevelled
            let mut lin = nurbix_fea::stuff(&surface, h).map_err(|e| e.to_string())?;
            if lin.tets.is_empty() {
                return Err("the elements are too large for the body: make them smaller".into());
            }
            let cut = tags.iter().any(|t| *t as usize >= part.faces.len());
            let (corners, edges) = match cut {
                true => Default::default(),
                false => sharp_features(part, deflection),
            };
            lin.snap_features(&corners, &edges, h, 8.0);
            let bvh = Bvh::new(tris);
            let mesh = Tet10Mesh::from_linear(&lin, &|p| bvh.nearest(p).map_or(p, |(q, _)| q));
            // the body's face of every one on the outside of the mesh: the one nearest its middle
            let boundary = lin.boundary();
            let middle = |b: &BoundaryFace| {
                b.nodes
                    .iter()
                    .fold(Vec3::ZERO, |a, &n| a + lin.nodes[n as usize])
                    / 3.0
            };
            let near = |b| {
                bvh.nearest(middle(b))
                    .map_or(usize::MAX, |(_, t)| tags[t as usize] as usize)
            };
            let face_of = boundary.iter().map(near).collect();
            (mesh, boundary, face_of)
        }
    };
    let mut out = Meshed {
        mesh,
        fixed: Vec::new(),
        slides: Vec::new(),
        loads: Vec::new(),
        boundary,
        face_of,
        held: Vec::new(),
        rough,
        h,
        surface: (surface, tags, deflection),
    };
    for &(k, face, what) in &set.acts {
        if what.is_heat() {
            continue;
        }
        let faces = out.faces(face)?;
        let f = &part.faces[face];
        // (where the mesh cuts a corner off, nodes beside the face are not on it)
        let nodes = || {
            let all = faces
                .iter()
                .flat_map(|b| nurbix_fea::solve::face_six(&out.mesh, b));
            let mut all: Vec<u32> = all.collect();
            all.sort_unstable();
            all.dedup();
            let off = |n: &u32| {
                let p = out.mesh.nodes[*n as usize];
                let (u, v) = f.surface.inverse(p, None);
                (f.surface.point(u, v) - p).length()
            };
            let on: Vec<u32> = all.iter().copied().filter(|n| off(n) < 0.01 * h).collect();
            if on.len() < 3 {
                all
            } else {
                on
            }
        };
        let axis = axis_of(part, face);
        let round = !matches!(f.surface, Surface::Plane(_));
        match what {
            What::Fixed => {
                let on = nodes();
                out.held.push((k, on.clone()));
                out.fixed.extend(on);
            }
            What::Slides { end } => {
                let on = nodes();
                let mut more: Vec<(u32, Vec3)> = Vec::new();
                for &n in &on {
                    let (u, v) = f.surface.inverse(out.mesh.nodes[n as usize], None);
                    more.push((n, f.surface.normal(u, v)));
                    if let (true, true, Some((_, z))) = (end, round, axis) {
                        more.push((n, z));
                    }
                }
                out.held.push((k, on));
                out.slides.extend(more);
            }
            What::Held(along) => {
                let on = nodes();
                let ways = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
                for (w, _) in ways.iter().zip(along).filter(|w| w.1) {
                    out.slides.extend(on.iter().map(|n| (*n, v3(*w))));
                }
                out.held.push((k, on));
            }
            What::Force(v) => out.loads.push((faces, Load::Force(v3(v)))),
            What::Pressure(p) => {
                // the load the face really carries, whatever the elements' facets round off
                let area = true_area[face];
                let load = match &f.surface {
                    Surface::Plane(fr) => {
                        Load::Force(fr.z * if f.same_sense { -p * area } else { p * area })
                    }
                    _ => {
                        let meshed = nurbix_fea::solve::faces_area(&out.mesh, &faces);
                        Load::Pressure(p * if meshed > 0.0 { area / meshed } else { 1.0 })
                    }
                };
                out.loads.push((faces, load));
            }
            What::Torque(m) => {
                let (at, axis) = axis.ok_or("a torque needs a round or a flat face")?;
                let moment = m * 1000.0;
                out.loads.push((faces, Load::Torque { at, axis, moment }));
            }
            What::Bearing(v) => {
                if !round || axis.is_none() {
                    return Err("a bearing load needs a round face".into());
                }
                let (across, along) = leaned(&f.surface, v3(v))?;
                if along != Vec3::ZERO {
                    out.loads.push((faces.clone(), Load::Force(along)));
                }
                out.loads.push((faces, Load::Bearing(across)));
            }
            _ => {}
        }
    }
    out.fixed.sort_unstable();
    out.fixed.dedup();
    Ok(out)
}

/// The steady temperature of a meshed body.
fn heat(
    study: &Study,
    set: &Set,
    m: &Meshed,
) -> Result<(nurbix_fea::ThermalSolution, Vec<usize>), String> {
    let (mut faces, mut which) = (Vec::new(), Vec::new());
    for &(k, face, what) in &set.acts {
        let bc = match what {
            What::Temperature(t) => ThermalBc::Temperature(t),
            What::Heat(q) => ThermalBc::Heat(q),
            What::Convection(film, ambient) => ThermalBc::Convection {
                film: film * 1e-6,
                ambient,
            },
            _ => continue,
        };
        faces.push((m.faces(face)?, bc));
        which.push(k);
    }
    let corner = |e: &[u32; 10]| [e[0], e[1], e[2], e[3]].map(|i| m.mesh.nodes[i as usize]);
    let volume: f64 = (m.mesh.elems.iter())
        .map(|e| {
            let [a, b, c, d] = corner(e);
            nurbix_fea::mesh::tet_volume(a, b, c, d)
        })
        .sum();
    let problem = nurbix_fea::ThermalProblem {
        mesh: &m.mesh,
        conductivity: study.stuff.conducts * 1e-3,
        faces,
        source: if volume > 0.0 {
            study.made / volume
        } else {
            0.0
        },
    };
    Ok((nurbix_fea::solve_thermal(&problem, 1e-9)?, which))
}

/// The analysed body and the visible ones touching it, directly or through each other (their
/// boxes meeting within `gap`).
fn touching(study: &Study, bodies: &[Body], cache: &BuiltCache, gap: f64) -> Vec<u64> {
    let all: Vec<(u64, (Vec3, Vec3))> = (bodies.iter())
        .filter(|b| b.visible || b.id == study.body)
        .filter_map(|b| Some((b.id, part(b, cache).ok()?.bounds()?)))
        .collect();
    let touch = |a: &(Vec3, Vec3), b: &(Vec3, Vec3)| {
        let one = |a: (f64, f64), b: (f64, f64)| a.0 <= b.1 + gap && b.0 <= a.1 + gap;
        one((a.0.x, a.1.x), (b.0.x, b.1.x))
            && one((a.0.y, a.1.y), (b.0.y, b.1.y))
            && one((a.0.z, a.1.z), (b.0.z, b.1.z))
    };
    let mut order: Vec<usize> = all
        .iter()
        .position(|p| p.0 == study.body)
        .into_iter()
        .collect();
    let mut k = 0;
    while k < order.len() {
        for j in 0..all.len() {
            if !order.contains(&j) && touch(&all[order[k]].1, &all[j].1) {
                order.push(j);
            }
        }
        k += 1;
    }
    order.into_iter().map(|j| all[j].0).collect()
}

pub fn work(
    study: &Study,
    bodies: &[Body],
    cache: &BuiltCache,
    told: &dyn Fn(f64) -> bool,
) -> Result<Outcome, String> {
    let first = set(study, bodies, cache, study.body)?;
    let h = size_of(study, &first.part);
    let mut out = Outcome::default();
    if study.join != Join::Alone && study.kind == Kind::Static {
        return several(study, bodies, cache, h, told);
    }
    if study
        .acts
        .iter()
        .any(|a| matches!(a.on, On::Face(f) if f.body != study.body))
    {
        return Err(
            "a face of another body holds something: join the bodies, or take that away".into(),
        );
    }
    let m = mesh(&first, h, study.size > 0.0)?;
    if !told(0.2) {
        return Err("stopped".into());
    }
    let material = study.stuff.material();
    let own = body(bodies, study.body)?;
    let mut load = bulk(study, own);
    let (mut skin, nodes) = m.skin(study.body);
    let pick = |v: &[f64]| -> Vec<f64> { nodes.iter().map(|n| v[*n as usize]).collect() };
    let move_of = |v: &[Vec3]| -> Vec<Vec3> { nodes.iter().map(|n| v[*n as usize]).collect() };
    if study.kind == Kind::Shape {
        shape::work(study, &first, &m, own, &mut out, told)?;
        return Ok(out);
    }
    out.figure("mesh", m.size());
    if m.rough {
        out.notes.push(ROUGH.into());
    }
    // the heat, for itself or for the stress it makes
    let steady = study.kind != Kind::Modes && !study.kind.shaken();
    let flows = matches!(study.warm, Some(Warm::Flow(_))) && steady;
    if study.kind == Kind::Heat || flows {
        let (t, which) = heat(study, &first, &m)?;
        out.figure(
            "temperature",
            format!("{} to {} °C", short(t.min), short(t.max)),
        );
        if t.made != 0.0 {
            out.figure("heat made inside", format!("{} W", short(t.made)));
        }
        out.heat = which.into_iter().zip(t.heat_in.iter().copied()).collect();
        skin.fields.push((Measure::Warmth, pick(&t.temperature)));
        if let (true, Some(Warm::Flow(free))) = (flows, study.warm) {
            let warmer = t.temperature.iter().map(|v| v - free).collect();
            load.warm = Some((warmer, study.stuff.grows * 1e-6));
        }
    }
    if let (Some(Warm::Even(by)), true) = (study.warm, steady) {
        load.warm = Some((vec![by; m.mesh.nodes.len()], study.stuff.grows * 1e-6));
    }
    match study.kind {
        Kind::Heat => out.skins.push(skin),
        Kind::Harmonic | Kind::Transient | Kind::Random => {
            let problem = m.problem(material, nurbix_fea::Bulk::default());
            shaken::work(study, &problem, (skin, &nodes), &mut out, told)?;
        }
        Kind::Static | Kind::Shape => still(study, m, load, (skin, &nodes), &mut out, told)?,
        Kind::Modes => {
            let count = study.count.clamp(1, 40);
            let found = nurbix_fea::modes(&m.mesh, material, &m.fixed, &m.slides, count, 1e-3)?;
            if found.rigid > 0 {
                out.notes.push(format!(
                    "{} ways it can move as a whole are left out",
                    found.rigid
                ));
            }
            out.figure("mass", format!("{} kg", short(found.mass * 1000.0)));
            for mode in &found.modes {
                out.modes.push((mode.frequency, mode.mass_fraction));
                skin.moves.push(move_of(&mode.shape));
            }
            out.skins.push(skin);
        }
        Kind::Buckling => {
            let found =
                nurbix_fea::buckling(&m.problem(material, load), study.count.clamp(1, 40), 1e-6)?;
            for mode in &found.modes {
                out.modes.push((mode.factor, [0.0; 3]));
                skin.moves.push(move_of(&mode.shape));
            }
            buckled(&mut out, study);
            out.skins.push(skin);
        }
    }
    Ok(out)
}

/// A body under loads that stay as they are.
pub(super) fn still(
    study: &Study,
    m: Meshed,
    load: nurbix_fea::Bulk,
    (mut skin, nodes): (Skin, &[u32]),
    out: &mut Outcome,
    told: &dyn Fn(f64) -> bool,
) -> Result<(), String> {
    let material = study.stuff.material();
    let move_of = |v: &[Vec3]| -> Vec<Vec3> { nodes.iter().map(|n| v[*n as usize]).collect() };
    let problem = m.problem(material, load);
    let solution = if study.yields {
        yielding(study, &problem, out, &mut skin, nodes, told)?
    } else {
        let s = nurbix_fea::solve(&problem, 1e-8)?;
        skin.moves.push(move_of(&s.displacement));
        s
    };
    skin.fields.push((
        Measure::Moved,
        move_of(&solution.displacement)
            .iter()
            .map(|v| v.length())
            .collect(),
    ));
    let s: Vec<[f64; 6]> = nodes.iter().map(|n| solution.stress[*n as usize]).collect();
    stresses(&mut skin, &s, study);
    largest(
        out,
        study,
        solution.max_von_mises,
        solution.max_displacement,
    );
    if solution.floats > 0 {
        out.notes.push(BALANCES.into());
    }
    supports(out, &m, &solution);
    out.skins.push(skin);
    lives(out, study, &[s])?;
    let (fixed, loads) = (problem.fixed, problem.loads);
    out.export = Some(Arc::new(Export {
        mesh: m.mesh,
        material,
        fixed,
        loads,
        solution,
    }));
    Ok(())
}

const BALANCES: &str =
    "nothing holds it against moving as a whole some way, but what acts on it balances that way";

/// What is to say of the loads something buckles at.
pub(super) fn buckled(out: &mut Outcome, study: &Study) {
    match out.modes.first() {
        None => out
            .notes
            .push("these loads pull it straight: it does not buckle".into()),
        Some((f, _)) => {
            if *f < 1.0 {
                out.notes.push("it buckles below these loads".into());
            } else if *f < 3.0 {
                out.notes.push(
                    "real parts are never quite straight: loads this near to buckling are too much"
                        .into(),
                );
            }
            let _ = study;
        }
    }
}

/// The force of every support on the body, nodes two of them hold counted with the first.
fn supports(out: &mut Outcome, m: &Meshed, s: &Solution) {
    if s.holds.is_empty() {
        return;
    }
    let mut seen = vec![false; s.holds.len()];
    for (k, on) in &m.held {
        let mut sum = Vec3::ZERO;
        for n in on {
            if !std::mem::replace(&mut seen[*n as usize], true) {
                sum += s.holds[*n as usize];
            }
        }
        out.reactions.push((*k, sum));
    }
}

/// The body loaded beyond its strength and unloaded again.
fn yielding(
    study: &Study,
    problem: &Problem,
    out: &mut Outcome,
    skin: &mut Skin,
    nodes: &[u32],
    told: &dyn Fn(f64) -> bool,
) -> Result<Solution, String> {
    let stuff = &study.stuff;
    let hard = Hardening::bilinear(
        stuff.young,
        stuff.yields,
        stuff.hardens,
        stuff.breaks.max(1.05 * stuff.yields),
    );
    let p = nurbix_fea::plastic(problem, &hard, &|t| told(0.2 + 0.8 * t))?;
    let pick =
        |v: &[f64], by: f64| -> Vec<f64> { nodes.iter().map(|n| v[*n as usize] * by).collect() };
    skin.fields
        .push((Measure::Yielded, pick(&p.plastic, 100.0)));
    skin.fields
        .push((Measure::Left, pick(&p.after.von_mises, 1.0)));
    for s in [&p.loaded, &p.after] {
        skin.moves
            .push(nodes.iter().map(|n| s.displacement[*n as usize]).collect());
    }
    if p.max_plastic > 0.0 {
        out.figure("yields from", format!("{}% of the loads", share(p.first)));
        out.figure(
            "largest plastic strain",
            format!(
                "{} %",
                short(p.plastic.iter().copied().fold(0.0, f64::max) * 100.0)
            ),
        );
        out.figure(
            "stays bent by",
            format!("{} mm", short(p.after.max_displacement)),
        );
    } else {
        out.notes.push("nothing yields under these loads".into());
    }
    if p.reached < 1.0 {
        out.figure(
            "gives way at",
            format!("{}% of the loads", share(p.reached)),
        );
        out.notes.push(format!(
            "it gives way: only {}% of the loads could be put on, and that is what is shown",
            share(p.reached)
        ));
    }
    out.path = p.path;
    Ok(p.loaded)
}

fn share(v: f64) -> String {
    short(v * 100.0)
}

/// Bodies glued together or pressing on each other.
fn several(
    study: &Study,
    bodies: &[Body],
    cache: &BuiltCache,
    h: f64,
    told: &dyn Fn(f64) -> bool,
) -> Result<Outcome, String> {
    let ids = touching(study, bodies, cache, 0.1 * h);
    let names = |id: &u64| bodies.iter().any(|b| b.id == *id);
    for a in &study.acts {
        if let On::Face(f) = a.on {
            if !ids.contains(&f.body) || !names(&f.body) {
                return Err(
                    "something is put on a body that does not touch the one studied".into(),
                );
            }
        }
    }
    if ids.len() < 2 {
        return Err("no visible body touches this one".into());
    }
    let sets: Vec<Set> = (ids.iter())
        .map(|id| set(study, bodies, cache, *id))
        .collect::<Result<_, String>>()?;
    let made: Vec<Meshed> = (sets.iter())
        .map(|own| mesh(own, size_of(study, &own.part), study.size > 0.0))
        .collect::<Result<_, String>>()?;
    let h = made.iter().map(|m| m.h).fold(h, f64::max);
    let material = study.stuff.material();
    let all: Vec<nurbix_fea::Body> = (ids.iter().zip(&made))
        .map(|(id, m)| {
            let mut own = bulk(study, body(bodies, *id)?);
            // (all of them turn about the axis of the one studied)
            own.spin = bulk(study, body(bodies, study.body)?).spin;
            if let Some(Warm::Even(by)) = study.warm {
                own.warm = Some((vec![by; m.mesh.nodes.len()], study.stuff.grows * 1e-6));
            }
            Ok(m.body(material, own))
        })
        .collect::<Result<_, String>>()?;
    let mut out = Outcome::default();
    if matches!(study.warm, Some(Warm::Flow(_))) {
        return Err("heat is followed through one body only".into());
    }
    if study.yields {
        return Err("yielding is followed in one body only".into());
    }
    let nodes: usize = made.iter().map(|m| m.mesh.nodes.len()).sum();
    let elems: usize = made.iter().map(|m| m.mesh.elems.len()).sum();
    let counted = format!(
        "{} bodies, {nodes} nodes, {elems} elements of {} mm",
        ids.len(),
        short(h)
    );
    out.figure("mesh", counted);
    if made.iter().any(|m| m.rough) {
        out.notes.push(ROUGH.into());
    }
    let (parts, moved, most) = if study.join == Join::Touching {
        let placed = super::bolts::place(&sets, &made)?;
        let joint = nurbix_fea::contact::Joint {
            friction: study.friction.max(0.0),
            bolts: placed.iter().map(|p| p.bolt.clone()).collect(),
            told: Some(&|t| told(0.1 + 0.9 * t)),
        };
        let stiff = nurbix_fea::contact::PENALTY;
        let c = nurbix_fea::contact::solve_joint(&all, &joint, h, 1e-8, stiff)?;
        for (m, s) in made.iter().zip(&c.parts) {
            supports(&mut out, m, s);
        }
        if study.friction > 0.0 {
            let used = format!("{}%", short((1000.0 * c.friction_used).round() / 10.0));
            out.figure("friction used", used);
            out.figure("slid along each other", format!("{} mm", short(c.slid)));
        }
        for (p, f) in placed.iter().zip(&c.bolts) {
            out.bolts.push(super::bolts::Told {
                act: p.act,
                tight: p.bolt.preload,
                loaded: *f,
                used: f / p.screw.bears(),
                screwed: p.screwed,
            });
        }
        if out.bolts.iter().any(|b| b.used > 1.0) {
            out.notes
                .push("a bolt is pulled beyond what it yields at".into());
        }
        if c.pressing == 0 {
            out.notes
                .push("nothing presses any more: the joint is open".into());
        }
        out.figure("contact force", format!("{} N", short(c.force)));
        out.figure(
            "largest contact pressure",
            format!("{} MPa", short(c.max_pressure)),
        );
        if c.overlap > 0.0 {
            let by = short(c.overlap);
            out.notes.push(format!(
                "the bodies overlap by up to {by} mm: taken as a press fit"
            ));
        }
        (c.parts, c.max_displacement, c.max_von_mises)
    } else {
        let s = nurbix_fea::solve_assembly(&all, 0.1 * h, 1e-8)?;
        out.figure("glued", format!("at {} nodes", s.ties));
        (s.parts, s.max_displacement, s.max_von_mises)
    };
    let mut kept = Vec::new();
    for ((id, m), s) in ids.iter().zip(&made).zip(&parts) {
        let (mut skin, nodes) = m.skin(*id);
        skin.moves
            .push(nodes.iter().map(|n| s.displacement[*n as usize]).collect());
        skin.fields.push((
            Measure::Moved,
            skin.moves[0].iter().map(|v| v.length()).collect(),
        ));
        let own: Vec<[f64; 6]> = nodes.iter().map(|n| s.stress[*n as usize]).collect();
        stresses(&mut skin, &own, study);
        out.skins.push(skin);
        kept.push(own);
    }
    largest(&mut out, study, most, moved);
    lives(&mut out, study, &kept)?;
    Ok(out)
}

/// The force of a pin parted into what presses across the axis of a cylinder and what pulls
/// along it, which no pressure on the wall can bear: that is spread over it.
pub(super) fn leaned(on: &Surface, v: Vec3) -> Result<(Vec3, Vec3), String> {
    let Surface::Cylinder { frame, .. } = on else {
        return Ok((v, Vec3::ZERO));
    };
    let along = frame.z * v.dot(frame.z);
    let across = v - along;
    if across.length() <= 1e-6 * v.length() {
        return Err("a bearing load goes across the axis of its face".into());
    }
    match along.length() > 1e-6 * v.length() {
        true => Ok((across, along)),
        false => Ok((v, Vec3::ZERO)),
    }
}
