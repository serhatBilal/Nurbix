//! Frames of members and weldments as beams: every member a beam with its section, stiffly
//! joined (or pinned) where they meet.

use super::*;
use crate::derived::{Make, Source};
use crate::frames::Frames;
use crate::model::Geometry;
use crate::sketch::SketchOp;
use nurbix_brep::profile::{Loop2, Profile, Seg2};
use nurbix_brep::structure;
use nurbix_fea::frame::{
    axes, frame_buckling, frame_modes, solve_frame, Beam, Frame, Section, Station,
};
use std::sync::{Arc, Mutex};

/// A member, or a stretch of one from joint to joint.
#[derive(Clone, Copy, Debug)]
pub struct Stretch {
    pub ends: [usize; 2],
    /// Which of the lines it is on.
    pub line: usize,
    pub section: usize,
    /// The way its section's second axis points.
    pub up: Vec3,
}

/// A frame as beams.
#[derive(Clone, Debug)]
pub struct Members {
    /// Its joints, then the steps of its bends.
    pub joints: Vec<Vec3>,
    pub meets: usize,
    pub beams: Vec<Stretch>,
    pub sections: Vec<Section>,
    /// The line every face of the body belongs to, where that is known.
    faces: Vec<usize>,
}

/// The outlines of a section by points, arcs in steps of `step` radians.
fn outlines(p: &Profile, step: f64) -> Vec<Vec<[f64; 2]>> {
    let ring = |(l, way): (&Loop2, f64)| -> Vec<[f64; 2]> {
        let mut out = Vec::new();
        for s in &l.segs {
            match *s {
                Seg2::Line { a, .. } => out.push(a),
                Seg2::Arc { center, r, a0, a1 } => {
                    let n = ((a1 - a0).abs() / step).ceil().max(2.0);
                    // (as much inside it as its arc has)
                    let by = (a1 - a0).abs() / n;
                    let wide = match (a1 - a0).abs() > 6.0 {
                        true => r * (by / by.sin()).sqrt(),
                        false => r,
                    };
                    out.extend((0..n as usize).map(|k| {
                        let a = a0 + (a1 - a0) * k as f64 / n;
                        [center[0] + wide * a.cos(), center[1] + wide * a.sin()]
                    }));
                }
            }
        }
        if (l.signed_area() > 0.0) != (way > 0.0) {
            out.reverse();
        }
        out
    };
    let holes = p.holes.iter().map(|h| (h, -1.0));
    (std::iter::once((&p.outer, 1.0)).chain(holes))
        .map(ring)
        .collect()
}

/// A section with all a beam needs to know of it, its outlines in few points.
fn section(p: &Profile) -> Option<Section> {
    let mut s = nurbix_fea::section::section(&outlines(p, 0.1))?;
    let (sin, cos) = s.lean.sin_cos();
    let own = |p: &[f64; 2]| {
        let (x, y) = (p[0] - s.centre[0], p[1] - s.centre[1]);
        [x * cos + y * sin, y * cos - x * sin]
    };
    s.rings = (outlines(p, 0.4).iter())
        .map(|r| r.iter().map(own).collect())
        .collect();
    Some(s)
}

/// The section `k` times as large.
fn scaled(s: &Section, k: f64) -> Section {
    Section {
        area: s.area * k * k,
        bend: s.bend.map(|v| v * k.powi(4)),
        shear: s.shear.map(|v| v * k * k),
        twist: [s.twist[0] * k.powi(4), s.twist[1] / k.powi(3)],
        rings: (s.rings.iter())
            .map(|r| r.iter().map(|p| p.map(|v| v * k)).collect())
            .collect(),
        centre: s.centre.map(|v| v * k),
        lean: s.lean,
    }
}

type Known = (Vec<Source>, Frames, Result<Arc<Members>, String>);
static LAST: Mutex<Vec<Known>> = Mutex::new(Vec::new());

/// The members of a frame along lines, where it is drawn; the last few are remembered.
fn of_frame(f: &Frames, from: &[Source]) -> Result<Arc<Members>, String> {
    let last = || LAST.lock().unwrap_or_else(|e| e.into_inner());
    if let Some(k) = last().iter().find(|k| k.0 == from && k.1 == *f) {
        return k.2.clone();
    }
    let make = || {
        let r = f.ready(from)?;
        let made = structure::beams(&r.bars, &r.groups, &r.how).map_err(|e| e.to_string())?;
        let of = |g| structure::outline(g).and_then(|p| section(&p));
        let sections: Option<Vec<Section>> = r.groups.iter().map(of).collect();
        let solids = f.made(from)?;
        let faces = solids.members.iter();
        Ok(Arc::new(Members {
            joints: made.joints,
            meets: made.meets,
            beams: (made.beams.iter())
                .map(|b| Stretch {
                    ends: b.ends,
                    line: b.bar,
                    section: b.group,
                    up: b.up,
                })
                .collect(),
            sections: sections.ok_or("a section cannot be worked out as a beam")?,
            faces: faces
                .flat_map(|m| std::iter::repeat_n(m.bar, m.part.faces.len()))
                .collect(),
        }))
    };
    // (with the store open: two threads may both make it, neither waits)
    let out: Result<Arc<Members>, String> = make();
    let mut last = last();
    if last.len() >= 4 {
        drop(last.remove(0));
    }
    last.push((from.to_vec(), f.clone(), out.clone()));
    out
}

/// The members of a weldment drawn in a sketch.
fn of_sketch(data: &crate::sketch::SketchData, k: usize) -> Result<Members, String> {
    let lines = crate::sketch::weldment_lines(data)?;
    let (_, profile) = crate::sketch::SECTIONS.get(k).ok_or("unknown section")?;
    let size = lines
        .iter()
        .map(|l| (l[1] - l[0]).length())
        .fold(0.0, f64::max);
    let mut joints: Vec<Vec3> = Vec::new();
    for p in lines.iter().flatten() {
        if !joints.iter().any(|j| (*j - *p).length() < 1e-6 * size) {
            joints.push(*p);
        }
    }
    let up = data.plane.frame().z;
    let mut beams = Vec::new();
    for (k, [a, b]) in lines.iter().enumerate() {
        // a member another one ends on goes from joint to joint
        let way = *b - *a;
        let mut on: Vec<(f64, usize)> = (joints.iter().enumerate())
            .filter_map(|(j, p)| {
                let t = (*p - *a).dot(way) / way.dot(way);
                let off = (*a + way * t - *p).length();
                (off < 1e-6 * size && t > -1e-9 && t < 1.0 + 1e-9).then_some((t, j))
            })
            .collect();
        on.sort_by(|a, b| a.0.total_cmp(&b.0));
        beams.extend(on.windows(2).map(|w| Stretch {
            ends: [w[0].1, w[1].1],
            line: k,
            section: 0,
            up,
        }));
    }
    Ok(Members {
        meets: joints.len(),
        joints,
        beams,
        sections: vec![section(&profile.profile()).ok_or("unknown section")?],
        faces: Vec::new(),
    })
}

/// The members of the frame `b` is, in the world.
pub fn members(b: &Body) -> Result<Members, String> {
    let mut m = match &b.geom {
        Geometry::Linked {
            from,
            make: Make::Frame(f),
        } => (*of_frame(f, from)?).clone(),
        Geometry::Sketch {
            data,
            op: SketchOp::Weldment { section },
        } => of_sketch(data, *section)?,
        _ => return Err("only a frame of members as it was made is taken as beams".into()),
    };
    let xf = b.world_xform();
    m.joints.iter_mut().for_each(|p| *p = xf.point(*p));
    m.beams.iter_mut().for_each(|b| b.up = xf.dir(b.up));
    if (xf.s - 1.0).abs() > 1e-12 {
        m.sections = m.sections.iter().map(|s| scaled(s, xf.s)).collect();
    }
    Ok(m)
}

/// What a face of the frame stands for: the joint at a member's end, or a member.
enum Spot {
    Joint(usize),
    Member(usize),
}

fn spot(m: &Members, part: &Part, face: usize) -> Result<Spot, String> {
    let f = &part.faces[face];
    let at = nurbix_brep::naming::face_middle(f);
    let near = |s: &Stretch| {
        let [a, b] = s.ends.map(|j| m.joints[j]);
        let t = ((at - a).dot(b - a) / (b - a).dot(b - a)).clamp(0.0, 1.0);
        ((a + (b - a) * t - at).length(), t)
    };
    // (the member it belongs to, where that is known)
    let own = (m.faces.len() == part.faces.len()).then(|| m.faces[face]);
    let on = |k: &usize| own.is_none_or(|l| m.beams[*k].line == l);
    let k = (0..m.beams.len())
        .filter(on)
        .min_by(|a, b| near(&m.beams[*a]).0.total_cmp(&near(&m.beams[*b]).0));
    let k = k.ok_or("there are no members")?;
    let [a, b] = m.beams[k].ends;
    let way = m.joints[b] - m.joints[a];
    if let Surface::Plane(fr) = &f.surface {
        if fr.z.dot(way).abs() > 0.99 * way.length() {
            return Ok(Spot::Joint(if near(&m.beams[k]).1 < 0.5 { a } else { b }));
        }
    }
    Ok(Spot::Member(m.beams[k].line))
}

pub fn work(study: &Study, bodies: &[Body], cache: &BuiltCache) -> Result<Outcome, String> {
    if study.kind == Kind::Heat || study.join != Join::Alone || study.yields || study.warm.is_some()
    {
        return Err("a frame of beams is worked out alone, cold, and does not yield: take it as a solid for that".into());
    }
    if study.spin.is_some() {
        return Err("a frame of beams does not turn".into());
    }
    let b = body(bodies, study.body)?;
    let m = members(b)?;
    let xf = b.world_xform();
    let local = cache.get(b.id).and_then(|c| c.part.clone());
    let mut ends = vec![0; m.joints.len()];
    m.beams
        .iter()
        .flat_map(|b| b.ends)
        .for_each(|j| ends[j] += 1);
    let mut f = Frame {
        nodes: m.joints.clone(),
        beams: (m.beams.iter())
            .map(|b| Beam {
                ends: b.ends,
                section: b.section,
                up: b.up,
                pins: [study.pinned; 2],
            })
            .collect(),
        sections: m.sections.clone(),
        young: study.stuff.young,
        poisson: study.stuff.poisson,
        density: study.stuff.density,
        gravity: v3(study.gravity) * 1000.0,
        ..Frame::default()
    };
    // (inside a member cut in two where another ends, nothing is pinned)
    if study.pinned {
        for i in 0..m.beams.len() {
            for j in 0..m.beams.len() {
                let (a, b) = (m.beams[i], m.beams[j]);
                if i != j && a.line == b.line && a.ends[1] == b.ends[0] {
                    f.beams[i].pins[1] = false;
                    f.beams[j].pins[0] = false;
                }
            }
        }
    }
    let long = |k: usize| (m.joints[m.beams[k].ends[1]] - m.joints[m.beams[k].ends[0]]).length();
    let mut held: Vec<(usize, usize)> = Vec::new();
    for (k, a) in study.acts.iter().enumerate() {
        let on = match a.on {
            On::Joint(at) => {
                let at = xf.point(v3(at));
                let far = |j: &usize| (m.joints[*j] - at).length();
                let j = (0..m.meets).min_by(|a, b| far(a).total_cmp(&far(b)));
                Spot::Joint(j.ok_or("there are no members")?)
            }
            On::Face(p) => {
                let own = local
                    .as_ref()
                    .ok_or("the body has no faces of its own to hold (a mesh)")?;
                let face = p
                    .resolve(own)
                    .ok_or("a face something was put on is gone")?;
                spot(&m, &own.transformed(&xf), face)?
            }
            On::Edge(_) => return Err("an edge is held on a thin wall only".into()),
        };
        match (on, a.what) {
            (Spot::Joint(j), What::Fixed) => {
                held.push((k, j));
                f.held.push((j, [true; 6]));
            }
            // (a joint that may turn)
            (Spot::Joint(j), What::Slides { .. }) => {
                held.push((k, j));
                f.held.push((j, [true, true, true, false, false, false]));
            }
            (Spot::Joint(j), What::Held([x, y, z])) => {
                held.push((k, j));
                f.held.push((j, [x, y, z, false, false, false]));
            }
            (Spot::Joint(j), What::Force(v)) => f.loads.push((j, v3(v), Vec3::ZERO)),
            (Spot::Member(line), What::Force(v)) => {
                let own: Vec<usize> = (0..m.beams.len())
                    .filter(|k| m.beams[*k].line == line)
                    .collect();
                let all: f64 = own.iter().map(|k| long(*k)).sum();
                f.spread.extend(own.iter().map(|k| (*k, v3(v) / all)));
            }
            (Spot::Member(_), w) if w.holds() => {
                return Err(
                    "a frame of beams is held at its joints: hold the end of a member, or a joint"
                        .into(),
                )
            }
            _ => {
                return Err(
                    "a frame of beams takes forces only, on joints and along members".into(),
                )
            }
        }
    }
    // how long every member is, its stretches together
    let mut lines = std::collections::BTreeMap::new();
    for (k, b) in m.beams.iter().enumerate() {
        *lines.entry(b.line).or_insert(0.0) += long(k);
    }
    let mut out = Outcome::default();
    let counted = format!("{} joints, {} members", m.meets, lines.len());
    out.figure("frame", counted);
    match study.kind {
        Kind::Modes | Kind::Buckling => {
            let count = study.count.clamp(1, 40);
            let found = match study.kind {
                Kind::Modes => frame_modes(&f, count)?,
                _ => frame_buckling(&f, count)?,
            };
            let mut skin = Skin {
                body: study.body,
                ..Skin::default()
            };
            for mode in &found {
                let mut own = Skin::default();
                let mut moved = Vec::new();
                for (k, shape) in mode.shape.iter().enumerate() {
                    let long = long(k) / (shape.len() - 1) as f64;
                    let from = m.joints[m.beams[k].ends[0]];
                    let way = axes(&f, &f.beams[k])?.0[0];
                    let at = |i: usize, s: &[Vec3; 2]| Station {
                        at: from + way * (long * i as f64),
                        moved: s[0],
                        turned: s[1],
                        ..Station::default()
                    };
                    let on: Vec<Station> =
                        shape.iter().enumerate().map(|(i, s)| at(i, s)).collect();
                    member(&mut own, &mut moved, &f, k, &on)?;
                }
                out.modes.push((mode.value, [0.0; 3]));
                skin.moves.push(moved);
                (skin.at, skin.tris, skin.lines) = (own.at, own.tris, own.lines);
            }
            if study.kind == Kind::Buckling {
                solid::buckled(&mut out, study);
            }
            out.skins.push(skin);
        }
        _ => {
            let s = solve_frame(&f)?;
            let mut skin = Skin {
                body: study.body,
                ..Skin::default()
            };
            let mut moved = Vec::new();
            let mut all: Vec<[f64; 2]> = Vec::new();
            for (k, on) in s.beams.iter().enumerate() {
                all.extend(member(&mut skin, &mut moved, &f, k, on)?);
            }
            let most = |i: usize| {
                let all = s.beams.iter().flatten().map(|s| s.inside[i].abs());
                all.fold(0.0, f64::max)
            };
            let bend = s
                .beams
                .iter()
                .flatten()
                .map(|s| s.inside[4].hypot(s.inside[5]));
            out.figure("largest axial force", format!("{} N", short(most(0))));
            out.figure(
                "largest bending moment",
                format!("{} N·m", short(bend.fold(0.0, f64::max) / 1000.0)),
            );
            skin.fields
                .push((Measure::Moved, moved.iter().map(|v| v.length()).collect()));
            skin.moves.push(moved);
            // the stress along the member, and enough shear with it to make its von Mises
            let six: Vec<[f64; 6]> = (all.iter())
                .map(|[n, v]| {
                    [
                        *n,
                        0.0,
                        0.0,
                        ((v * v - n * n) / 3.0).max(0.0).sqrt(),
                        0.0,
                        0.0,
                    ]
                })
                .collect();
            stresses(&mut skin, &six, study);
            largest(&mut out, study, s.max_stress, s.max_displacement);
            let mut seen = std::collections::HashSet::new();
            for (k, j) in held {
                let own = s
                    .reactions
                    .iter()
                    .find(|r| r.0 == j)
                    .filter(|_| seen.insert(j));
                out.reactions.push((k, own.map_or(Vec3::ZERO, |r| r.1)));
            }
            out.skins.push(skin);
            lives(&mut out, study, &[six])?;
        }
    }
    let reach = |s: &Section| {
        let far = s.rings.iter().flatten().map(|p| p[0].hypot(p[1]));
        far.fold(0.0, f64::max)
    };
    let reach: Vec<f64> = m.sections.iter().map(reach).collect();
    if (m.beams.iter()).any(|b| lines[&b.line] < 8.0 * reach[b.section]) {
        out.notes.push(
            "a member is short for its section: work the body out as a solid to be sure of it"
                .into(),
        );
    }
    if ends.iter().any(|n| *n > 1) {
        out.notes.push("welds and the corners inside joints are not looked at: beams end at their joints' middles".into());
    }
    Ok(out)
}

/// A member's outside from station to station, how it moves, and the stress on it.
fn member(
    skin: &mut Skin,
    moved: &mut Vec<Vec3>,
    f: &Frame,
    k: usize,
    on: &[Station],
) -> Result<Vec<[f64; 2]>, String> {
    let beam = &f.beams[k];
    let s = &f.sections[beam.section];
    let (axes, _) = axes(f, beam)?;
    let line = s.line();
    let mut out = Vec::new();
    for ring in &s.rings {
        let n = ring.len();
        // (flat sides: each with corners of its own)
        for i in 0..n {
            let (p, q) = (ring[i], ring[(i + 1) % n]);
            let from = skin.at.len() as u32;
            for (j, st) in on.iter().enumerate() {
                for c in [p, q] {
                    let arm = axes[1] * (c[0] - line[0]) + axes[2] * (c[1] - line[1]);
                    skin.at.push(st.at + arm);
                    moved.push(st.moved + st.turned.cross(arm));
                    out.push(s.stress_at(&st.inside, c));
                }
                if j > 0 {
                    let a = from + 2 * j as u32;
                    skin.tris.extend([[a - 2, a - 1, a + 1], [a - 2, a + 1, a]]);
                }
                if j > 0 && (n < 20 || i % 4 == 0) {
                    skin.lines
                        .push([from + 2 * j as u32 - 2, from + 2 * j as u32]);
                }
                skin.lines
                    .push([from + 2 * j as u32, from + 2 * j as u32 + 1]);
            }
        }
    }
    Ok(out)
}
