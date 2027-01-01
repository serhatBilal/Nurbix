//! Thin parts by shells: a solid whose walls all have one thickness (sheet metal, a hollowed
//! box, a tube) by the middle of its walls, or a surface given a thickness.

use super::*;
use nurbix_fea::bvh::Bvh;
use nurbix_fea::shell::{along, shell_buckling, shell_modes, solve_shell, ShellMesh, ShellProblem};
use nurbix_fea::skin::{even, weld, Skin as Tris};
use std::collections::{HashMap, HashSet};
use std::sync::Arc;

/// The middle of a thin part's walls in triangles.
pub struct Middle {
    pub mesh: ShellMesh,
    pub wall: f64,
    /// The part's face on the top of every triangle, and on its bottom.
    top: Vec<u32>,
    bottom: Vec<u32>,
    /// The border's edges: which face of the part closes the wall there, and the way out.
    border: Vec<([u32; 2], u32, Vec3)>,
}

const NONE: u32 = u32::MAX;

/// How tightly each face is bent: the least radius in it, by its triangles.
fn radii(s: &Tris) -> HashMap<u32, f64> {
    let corner = |t: u32| s.tris[t as usize].map(|n| s.nodes[n as usize]);
    let mut all: HashMap<u32, Vec<f64>> = HashMap::new();
    for ((a, b), on) in s.edges() {
        let [t, o] = on[..] else { continue };
        if s.face[t as usize] != s.face[o as usize] {
            continue;
        }
        let normal = |t: u32| {
            let [a, b, c] = corner(t);
            (b - a).cross(c - a)
        };
        let (m, n) = (normal(t), normal(o));
        let turn = m.cross(n).length().atan2(m.dot(n));
        let long = (s.nodes[a as usize] - s.nodes[b as usize]).length();
        if turn > 0.02 && long > 0.0 {
            let far = 0.5 * (m.length() + n.length()) / long;
            all.entry(s.face[t as usize]).or_default().push(far / turn);
        }
    }
    (all.into_iter())
        .map(|(f, mut r)| {
            r.sort_by(f64::total_cmp);
            (f, r[r.len() / 10])
        })
        .collect()
}

/// The triangles of the faces of `part` in `of`.
fn triangles(part: &Part, defl: f64) -> Result<Tris, String> {
    let params = nurbix_brep::TessParams {
        deflection: defl,
        max_angle: 0.15,
        refine: true,
    };
    let (mesh, tags, rep) = nurbix_brep::tessellate_part_tagged(part, &params);
    if rep.failed_faces > 0 {
        return Err("some of the body's faces could not be put in triangles".into());
    }
    Ok(weld(&mesh.vertices, &mesh.triangles, &tags, 1e-3 * defl))
}

fn only(s: &Tris, of: &HashSet<u32>) -> Tris {
    let own = s.tris.iter().zip(&s.face).filter(|t| of.contains(t.1));
    let (tris, face) = own.map(|(t, f)| (*t, *f)).unzip();
    Tris {
        nodes: s.nodes.clone(),
        tris,
        face,
        ..Tris::default()
    }
}

fn corners(s: &Tris) -> Vec<[Vec3; 3]> {
    s.tris
        .iter()
        .map(|t| t.map(|n| s.nodes[n as usize]))
        .collect()
}

/// The wall of a solid, and the faces on its two sides.
fn walls(part: &Part, s: &Tris) -> Result<(f64, [HashSet<u32>; 2]), String> {
    let no = || "this body has no walls of one thickness: work it out as a solid".to_string();
    let all = corners(s);
    let bvh = Bvh::new(all.clone());
    let (lo, hi) = part.bounds().ok_or_else(no)?;
    let far = (hi - lo).length();
    // from every triangle straight in: how far it is to the other side, and that side looks
    // the other way
    let through: Vec<Option<f64>> = (all.iter())
        .map(|[a, b, c]| {
            let n = (*b - *a).cross(*c - *a);
            let n = n / n.length().max(1e-300);
            let mid = (*a + *b + *c) / 3.0;
            let near = (bvh.crossings(mid, mid - n * far).into_iter())
                .map(|t| t * far)
                .filter(|d| *d > 1e-6 * far)
                .fold(f64::MAX, f64::min);
            let (_, t) = bvh.nearest(mid - n * near).filter(|_| near < f64::MAX)?;
            let [p, q, r] = all[t as usize];
            let o = (q - p).cross(r - p);
            (o.dot(n) < -0.97 * o.length()).then_some(near)
        })
        .collect();
    let area = |k: usize| {
        let [a, b, c] = all[k];
        0.5 * (b - a).cross(c - a).length()
    };
    let mut by: Vec<(f64, f64)> = through
        .iter()
        .enumerate()
        .filter_map(|(k, d)| Some(((*d)?, area(k))))
        .collect();
    by.sort_by(|a, b| a.0.total_cmp(&b.0));
    let whole: f64 = (0..all.len()).map(area).sum();
    // the wall: where the most of the area is
    let mut best = (0.0, 0.0);
    for k in 0..by.len() {
        let near = by[k..].iter().take_while(|d| d.0 <= 1.01 * by[k].0);
        let (sum, own) = near.fold((0.0, 0.0), |a, d| (a.0 + d.0 * d.1, a.1 + d.1));
        if own > best.1 {
            best = (sum / own, own);
        }
    }
    let wall = best.0;
    if best.1 < 0.6 * whole {
        return Err(no());
    }
    let mut on: HashMap<u32, [f64; 2]> = HashMap::new();
    for (k, d) in through.iter().enumerate() {
        let o = on.entry(s.face[k]).or_default();
        o[1] += area(k);
        if d.is_some_and(|d| (d - wall).abs() <= 0.03 * wall) {
            o[0] += area(k);
        }
    }
    let skin: HashSet<u32> = on
        .iter()
        .filter(|o| o.1[0] > 0.5 * o.1[1])
        .map(|o| *o.0)
        .collect();
    // what hangs together over the part's edges
    let mut beside: HashMap<*const nurbix_brep::Edge, Vec<u32>> = HashMap::new();
    for (k, f) in part.faces.iter().enumerate() {
        for c in f.loops.iter().flat_map(|l| &l.coedges) {
            beside
                .entry(Arc::as_ptr(&c.edge))
                .or_default()
                .push(k as u32);
        }
    }
    let mut left = skin.clone();
    let mut sides: Vec<HashSet<u32>> = Vec::new();
    while let Some(start) = left.iter().min().copied() {
        left.remove(&start);
        let (mut own, mut next) = (HashSet::from([start]), vec![start]);
        while let Some(f) = next.pop() {
            for c in part.faces[f as usize].loops.iter().flat_map(|l| &l.coedges) {
                for o in &beside[&Arc::as_ptr(&c.edge)] {
                    if left.remove(o) {
                        own.insert(*o);
                        next.push(*o);
                    }
                }
            }
        }
        sides.push(own);
    }
    let of = |s: &HashSet<u32>| s.iter().map(|f| on[f][1]).sum::<f64>();
    sides.sort_by(|a, b| of(b).total_cmp(&of(a)));
    let Ok([a, b]) = <[HashSet<u32>; 2]>::try_from(sides) else {
        return Err(no());
    };
    let volume = (all.iter())
        .map(|[a, b, c]| a.dot(b.cross(*c)) / 6.0)
        .sum::<f64>();
    if (volume - 0.5 * wall * (of(&a) + of(&b))).abs() > 0.05 * volume {
        return Err(no());
    }
    Ok((wall, [a, b]))
}

pub fn middle(part: &Part, h: f64, thick: f64) -> Result<Middle, String> {
    let diag = part
        .bounds()
        .map_or(1.0, |(lo, hi)| (hi - lo).length())
        .max(1e-9);
    let s = triangles(part, (0.02 * h).min(diag * 5e-4))?;
    let open = part.is_sheet();
    let (wall, sides) = if open {
        if thick <= 0.0 {
            return Err("a surface needs the thickness of its wall".into());
        }
        (thick, [s.face.iter().copied().collect(), HashSet::new()])
    } else {
        walls(part, &s)?
    };
    let r = radii(&s);
    let outer = only(&s, &sides[0]);
    let fine = even(&outer, &|f| {
        h.min(0.45 * r.get(&f).copied().unwrap_or(f64::MAX))
            .max(0.15 * h)
    });
    let mut mesh = ShellMesh {
        nodes: fine.nodes.clone(),
        thick: vec![wall; fine.tris.len()],
        tris: fine.tris.clone(),
    };
    let border = fine.border();
    if !open {
        inwards(&mut mesh, 0.5 * wall);
    }
    let bottom = if open {
        fine.face.clone()
    } else {
        behind(&mesh, &fine.face, &only(&s, &sides[1]))
    };
    // the faces that close the wall at its border
    let shut: HashSet<u32> = (s.face.iter().copied())
        .filter(|f| !sides.iter().any(|o| o.contains(f)))
        .collect();
    let shut = only(&s, &shut);
    let bvh = (!shut.tris.is_empty()).then(|| Bvh::new(corners(&shut)));
    let border = (border.into_iter())
        .map(|(e, t)| {
            let [a, b] = e.map(|n| mesh.nodes[n as usize]);
            let own = mesh.tris[t as usize].map(|n| mesh.nodes[n as usize]);
            let n = (own[1] - own[0]).cross(own[2] - own[0]);
            let out = (b - a).cross(n);
            let face = bvh.as_ref().and_then(|v| v.nearest((a + b) * 0.5));
            let face = face.filter(|(p, _)| ((a + b) * 0.5 - *p).length() < wall);
            let face = face.map_or(NONE, |n| shut.face[n.1 as usize]);
            (e, face, out / out.length().max(1e-300))
        })
        .collect();
    Ok(Middle {
        mesh,
        wall,
        top: fine.face,
        bottom,
        border,
    })
}

/// The face of the wall's other side behind each triangle. Beside an inner corner the nearest
/// may be a face standing square to the triangle: there it is that of the triangles next to it
/// on the same face.
fn behind(mesh: &ShellMesh, top: &[u32], inner: &Tris) -> Vec<u32> {
    let way = |[a, b, c]: [Vec3; 3]| {
        let n = (b - a).cross(c - a);
        n / n.length().max(1e-300)
    };
    let all = corners(inner);
    let bvh = Bvh::new(all.clone());
    let found = |t: &[u32; 3]| {
        let own = t.map(|n| mesh.nodes[n as usize]);
        let at = bvh.nearest((own[0] + own[1] + own[2]) / 3.0)?.1 as usize;
        Some((inner.face[at], way(own).dot(way(all[at])) < -0.5))
    };
    let mut out: Vec<(u32, bool)> = mesh
        .tris
        .iter()
        .map(|t| found(t).unwrap_or((NONE, false)))
        .collect();
    let mut on: HashMap<[u32; 2], Vec<u32>> = HashMap::new();
    for (k, t) in mesh.tris.iter().enumerate() {
        for i in 0..3 {
            let (a, b) = (t[i], t[(i + 1) % 3]);
            on.entry([a.min(b), a.max(b)]).or_default().push(k as u32);
        }
    }
    let mut next: Vec<u32> = (0..out.len() as u32)
        .filter(|k| out[*k as usize].1)
        .collect();
    while let Some(k) = next.pop() {
        let t = mesh.tris[k as usize];
        for i in 0..3 {
            let (a, b) = (t[i], t[(i + 1) % 3]);
            for o in &on[&[a.min(b), a.max(b)]] {
                if !out[*o as usize].1 && top[*o as usize] == top[k as usize] {
                    out[*o as usize] = (out[k as usize].0, true);
                    next.push(*o);
                }
            }
        }
    }
    out.into_iter().map(|o| o.0).collect()
}

/// Every node moved in by `by`, square to all the faces about it.
fn inwards(m: &mut ShellMesh, by: f64) {
    // the ways the faces about each node look, those nearly the same taken together
    let mut ways: Vec<Vec<Vec3>> = vec![Vec::new(); m.nodes.len()];
    for t in &m.tris {
        let c = t.map(|n| m.nodes[n as usize]);
        let n = (c[1] - c[0]).cross(c[2] - c[0]);
        let n = n / n.length().max(1e-300);
        for k in 0..3 {
            let (u, v) = (c[(k + 1) % 3] - c[k], c[(k + 2) % 3] - c[k]);
            let w = u.cross(v).length().atan2(u.dot(v));
            let own = &mut ways[t[k] as usize];
            match own.iter_mut().find(|o| o.dot(n) > 0.88 * o.length()) {
                Some(o) => *o += n * w,
                None => own.push(n * w),
            }
        }
    }
    for (p, own) in m.nodes.iter_mut().zip(ways) {
        // d · n = −by for each: one after another square to those before
        let mut d = Vec3::ZERO;
        let mut taken: Vec<Vec3> = Vec::new();
        let mut own: Vec<Vec3> = own;
        own.sort_by(|a, b| b.length().total_cmp(&a.length()));
        for n in own {
            let n = n / n.length().max(1e-300);
            let rest = taken.iter().fold(n, |r, t| r - *t * r.dot(*t));
            let l = rest.length();
            if l > 0.2 {
                let e = rest / l;
                d += e * ((-by - d.dot(n)) / l);
                taken.push(e);
            }
        }
        *p += d;
    }
}

pub fn work(study: &Study, bodies: &[Body], cache: &BuiltCache) -> Result<Outcome, String> {
    if study.join != Join::Alone || study.yields {
        return Err(
            "a thin wall is worked out alone and does not yield: take it as a solid for that"
                .into(),
        );
    }
    if study.kind == Kind::Heat || matches!(study.warm, Some(Warm::Flow(_))) {
        return Err("heat is followed through solids only".into());
    }
    let own = body(bodies, study.body)?;
    let set = set(study, bodies, cache, study.body)?;
    let h = size_of(study, &set.part);
    let m = middle(&set.part, h, study.thick)?;
    let mut p = ShellProblem {
        mesh: &m.mesh,
        material: study.stuff.material(),
        fixed: Vec::new(),
        stiff: Vec::new(),
        slides: Vec::new(),
        turns: Vec::new(),
        loads: Vec::new(),
        edges: Vec::new(),
        bulk: bulk(study, own),
    };
    if let Some(Warm::Even(by)) = study.warm {
        p.bulk.warm = Some((vec![by; m.mesh.nodes.len()], study.stuff.grows * 1e-6));
    }
    let mut held: Vec<(usize, Vec<u32>)> = Vec::new();
    for &(k, face, what) in &set.acts {
        put(&mut p, &m, &set.part, (k, face, what), &mut held)?;
    }
    let xf = own.world_xform();
    for (k, a) in study.acts.iter().enumerate() {
        match a.on {
            On::Edge(at) => edge(
                &mut p,
                &m,
                &set.part,
                xf.point(v3(at)),
                (k, a.what),
                &mut held,
            )?,
            On::Joint(_) => return Err("a joint is held on a frame of beams only".into()),
            On::Face(_) => {}
        }
    }
    let mut out = Outcome::default();
    let counted = format!(
        "{} nodes, {} triangles of {} mm",
        m.mesh.nodes.len(),
        m.mesh.tris.len(),
        short(h)
    );
    out.figure("mesh", counted);
    out.figure("wall", format!("{} mm", short(m.wall)));
    let mut skin = skin(&m, study.body);
    // (the skin's corners: three for each triangle on the top, then on the bottom)
    let spread = |u: &[Vec3], turn: Option<&[Vec3]>| -> Vec<Vec3> {
        let side = |by: f64| {
            let (skin, m) = (&skin, &m);
            m.mesh.tris.iter().enumerate().flat_map(move |(t, c)| {
                (0..3).map(move |k| {
                    let n = c[k] as usize;
                    let from = if by > 0.0 { 0 } else { 3 * m.mesh.tris.len() };
                    let arm = skin.at[from + 3 * t + k] - m.mesh.nodes[n];
                    u[n] + turn.map_or(Vec3::ZERO, |r| r[n].cross(arm))
                })
            })
        };
        side(1.0).chain(side(-1.0)).collect()
    };
    match study.kind {
        Kind::Modes | Kind::Buckling => {
            let count = study.count.clamp(1, 40);
            let found = match study.kind {
                Kind::Modes => shell_modes(&p, count)?,
                _ => shell_buckling(&p, count)?,
            };
            let moves: Vec<Vec<Vec3>> = found.iter().map(|f| spread(&f.shape, None)).collect();
            skin.moves = moves;
            out.modes = found.iter().map(|f| (f.value, [0.0; 3])).collect();
            if study.kind == Kind::Buckling {
                solid::buckled(&mut out, study);
            }
            out.skins.push(skin);
        }
        _ => {
            let s = solve_shell(&p)?;
            let moves = spread(&s.displacement, Some(&s.turn));
            skin.fields
                .push((Measure::Moved, moves.iter().map(|v| v.length()).collect()));
            skin.moves.push(moves);
            let side = |k: usize| {
                s.stress
                    .iter()
                    .flat_map(move |t| t.iter().map(move |c| c[k]))
            };
            let all: Vec<[f64; 6]> = side(0).chain(side(1)).collect();
            stresses(&mut skin, &all, study);
            largest(&mut out, study, s.max_von_mises, s.max_displacement);
            let mut seen = vec![false; s.holds.len()];
            for (k, on) in &held {
                let mut sum = Vec3::ZERO;
                for n in on {
                    if !std::mem::replace(&mut seen[*n as usize], true) {
                        sum += s.holds[*n as usize];
                    }
                }
                out.reactions.push((*k, sum));
            }
            out.skins.push(skin);
            lives(&mut out, study, &[all])?;
        }
    }
    Ok(out)
}

/// A condition on a face of the part, put on the middle of its wall.
fn put(
    p: &mut ShellProblem,
    m: &Middle,
    part: &Part,
    (k, face, what): (usize, usize, What),
    held: &mut Vec<(usize, Vec<u32>)>,
) -> Result<(), String> {
    let f = face as u32;
    let on = |side: &[u32]| -> Vec<u32> {
        (0..side.len() as u32)
            .filter(|t| side[*t as usize] == f)
            .collect()
    };
    let (top, bottom) = (on(&m.top), on(&m.bottom));
    let is_top = !top.is_empty();
    let tris = if is_top { top } else { bottom };
    let rim: Vec<([u32; 2], Vec3)> = (m.border.iter())
        .filter(|b| b.1 == f)
        .map(|b| (b.0, b.2))
        .collect();
    if tris.is_empty() && rim.is_empty() {
        return Err("a face something was put on got no elements: make them smaller".into());
    }
    let surface = &part.faces[face].surface;
    let axis = axis_of(part, face);
    let flat = matches!(surface, Surface::Plane(_));
    let mut nodes: Vec<u32> = match tris.is_empty() {
        true => rim.iter().flat_map(|e| e.0).collect(),
        false => tris.iter().flat_map(|t| m.mesh.tris[*t as usize]).collect(),
    };
    nodes.sort_unstable();
    nodes.dedup();
    let ways = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]].map(v3);
    if what.holds() {
        held.push((k, nodes.clone()));
    }
    let load = match what {
        What::Fixed => {
            p.fixed.extend(&nodes);
            p.stiff.extend(&nodes);
            return Ok(());
        }
        What::Slides { end } => {
            for &n in &nodes {
                let (u, v) = surface.inverse(m.mesh.nodes[n as usize], None);
                let normal = surface.normal(u, v);
                p.slides.push((n, normal));
                if flat {
                    // (a flat face that stays on its plane does not tilt)
                    let tilts = ways.map(|w| w - normal * w.dot(normal));
                    p.turns
                        .extend(tilts.iter().filter(|w| w.length() > 0.5).map(|w| (n, *w)));
                } else if let (true, Some((_, z))) = (end, axis) {
                    p.slides.push((n, z));
                }
            }
            return Ok(());
        }
        What::Held(along) => {
            for (w, _) in ways.iter().zip(along).filter(|w| w.1) {
                p.slides.extend(nodes.iter().map(|n| (*n, *w)));
            }
            return Ok(());
        }
        What::Force(v) => Load::Force(v3(v)),
        What::Pressure(v) => Load::Pressure(v),
        What::Torque(v) => {
            let (at, axis) = axis.ok_or("a torque needs a round or a flat face")?;
            let moment = v * 1000.0;
            Load::Torque { at, axis, moment }
        }
        What::Bearing(v) => {
            if flat || axis.is_none() {
                return Err("a bearing load needs a round face".into());
            }
            let (across, along) = super::solid::leaned(surface, v3(v))?;
            if along != Vec3::ZERO {
                let pull = What::Force([along.x, along.y, along.z]);
                put(p, m, part, (k, face, pull), held)?;
            }
            Load::Bearing(across)
        }
        _ => return Ok(()),
    };
    if tris.is_empty() {
        let long: f64 = (rim.iter())
            .map(|(e, _)| (m.mesh.nodes[e[0] as usize] - m.mesh.nodes[e[1] as usize]).length())
            .sum();
        p.edges.extend(along(&m.mesh, &rim, long * m.wall, &load)?);
    } else {
        p.loads.push((tris, is_top, load));
    }
    Ok(())
}

/// A condition on a border edge of a surface, the one whose middle is nearest `at`.
fn edge(
    p: &mut ShellProblem,
    m: &Middle,
    part: &Part,
    at: Vec3,
    (k, what): (usize, What),
    held: &mut Vec<(usize, Vec<u32>)>,
) -> Result<(), String> {
    let ends = |e: &[u32; 2]| e.map(|n| m.mesh.nodes[n as usize]);
    let gone = "the edge something was put on is gone";
    let far = |e: &Arc<nurbix_brep::Edge>| (middle_of(e) - at).length();
    let edge = part
        .edges()
        .into_iter()
        .min_by(|a, b| far(a).total_cmp(&far(b)))
        .ok_or(gone)?;
    let line = edge.polyline(0.02 * m.wall);
    let away = |q: Vec3| {
        let one = |w: &[Vec3]| {
            let way = w[1] - w[0];
            let t = ((q - w[0]).dot(way) / way.dot(way).max(1e-300)).clamp(0.0, 1.0);
            (w[0] + way * t - q).length()
        };
        line.windows(2).map(one).fold(f64::MAX, f64::min)
    };
    let rim: Vec<([u32; 2], Vec3)> = (m.border.iter())
        .filter(|(e, _, _)| {
            let [a, b] = ends(e);
            away((a + b) * 0.5) < 0.15 * (b - a).length()
        })
        .map(|b| (b.0, b.2))
        .collect();
    if rim.is_empty() {
        return Err("only a border edge of a surface can be held or loaded".into());
    }
    let mut nodes: Vec<u32> = rim.iter().flat_map(|e| e.0).collect();
    nodes.sort_unstable();
    nodes.dedup();
    if what.holds() {
        held.push((k, nodes.clone()));
    }
    let long: f64 = rim
        .iter()
        .map(|(e, _)| (ends(e)[0] - ends(e)[1]).length())
        .sum();
    match what {
        What::Fixed => {
            p.fixed.extend(&nodes);
            p.stiff.extend(&nodes);
        }
        What::Slides { .. } => {
            for (e, out) in &rim {
                p.slides.extend(e.iter().map(|n| (*n, *out)));
            }
        }
        What::Held(along) => {
            let ways = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]].map(v3);
            for (w, _) in ways.iter().zip(along).filter(|w| w.1) {
                p.slides.extend(nodes.iter().map(|n| (*n, *w)));
            }
        }
        What::Force(v) => p
            .edges
            .extend(along(&m.mesh, &rim, 0.0, &Load::Force(v3(v)))?),
        What::Pressure(v) => {
            p.edges
                .extend(along(&m.mesh, &rim, long * m.wall, &Load::Pressure(v))?)
        }
        _ => return Err("an edge takes a support, a force or a pressure".into()),
    }
    Ok(())
}

pub fn middle_of(e: &nurbix_brep::Edge) -> Vec3 {
    let (a, b) = e.range();
    e.curve.point(0.5 * (a + b))
}

/// Both sides of the wall, each triangle with corners of its own, and its closed border.
fn skin(m: &Middle, body: u64) -> Skin {
    let mesh = &m.mesh;
    let mut out = Skin {
        body,
        ..Skin::default()
    };
    // (moved out as the nodes were moved in: the outside as it was)
    let mut sides = [mesh.clone(), mesh.clone()];
    inwards(&mut sides[0], -0.5 * m.wall);
    inwards(&mut sides[1], 0.5 * m.wall);
    for side in &sides {
        out.at.extend(
            mesh.tris
                .iter()
                .flat_map(|t| t.map(|n| side.nodes[n as usize])),
        );
    }
    let count = mesh.tris.len() as u32;
    let mut corner = HashMap::new();
    for t in 0..count {
        let own = mesh.tris[t as usize];
        let (a, b) = (3 * t, 3 * (t + count));
        out.tris.extend([[a, a + 1, a + 2], [b, b + 2, b + 1]]);
        for k in 0..3 {
            let (i, j) = (own[k], own[(k + 1) % 3]);
            corner.insert([i, j], [a + k as u32, a + (k as u32 + 1) % 3]);
            if i < j || !corner.contains_key(&[j, i]) {
                let e = [k as u32, (k as u32 + 1) % 3];
                out.lines.extend([e.map(|k| a + k), e.map(|k| b + k)]);
            }
        }
    }
    for (e, _, _) in &m.border {
        if let Some([a, b]) = corner.get(e) {
            let [c, d] = [a + 3 * count, b + 3 * count];
            out.tris.extend([[*a, c, d], [*a, d, *b]]);
            out.lines.push([*a, c]);
        }
    }
    out
}
