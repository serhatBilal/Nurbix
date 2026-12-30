//! Weldments as frames of beams: every member a beam with its section, stiffly joined (or
//! pinned) where they meet.

use super::*;
use crate::model::Geometry;
use crate::sketch::SketchOp;
use nurbix_brep::weldment::Section as Profile;
use nurbix_fea::frame::{
    axes, frame_buckling, frame_modes, solve_frame, Beam, Frame, Section, Station,
};

/// The frame of a weldment: its joints in the world, and its members.
pub struct Members {
    pub joints: Vec<Vec3>,
    /// (from, to, and which of the sketch's lines it is on)
    pub beams: Vec<([usize; 2], usize)>,
    pub section: Section,
    pub up: Vec3,
}

/// A weldment's section by its measures.
pub fn section(p: &Profile) -> Option<Section> {
    use std::f64::consts::PI;
    let ring = |l: &nurbix_brep::profile::Loop2| -> Vec<[f64; 2]> {
        l.segs.iter().map(|s| s.start()).collect()
    };
    let of = |twist: [f64; 2], shear: [f64; 2]| {
        let own = p.profile();
        let mut rings = vec![ring(&own.outer)];
        rings.extend(own.holes.iter().map(ring));
        Section::of(&rings, twist, shear)
    };
    match *p {
        Profile::RectTube { w, h, t } => {
            // (a thin closed wall: the flow round it, by Bredt)
            let mid = (w - t) * (h - t);
            let round = 2.0 * (w + h - 2.0 * t);
            of(
                [4.0 * mid * mid * t / round, 1.0 / (2.0 * mid * t)],
                [1.7 * w * t, 1.7 * h * t],
            )
        }
        Profile::RoundTube { d, t } => {
            let i = d - 2.0 * t;
            let polar = PI / 32.0 * (d.powi(4) - i.powi(4));
            // (its circle as a ring of the same area)
            let ring = |d: f64, way: f64| -> Vec<[f64; 2]> {
                let n = 48;
                let step = 2.0 * PI / n as f64;
                let r = 0.5 * d * (step / step.sin()).sqrt();
                (0..n)
                    .map(|k| way * k as f64 * step)
                    .map(|a| [r * a.cos(), r * a.sin()])
                    .collect()
            };
            let area = PI / 4.0 * (d * d - i * i);
            let mut s = Section::of(
                &[ring(d, 1.0), ring(i, -1.0)],
                [polar, 0.5 * d / polar],
                [0.5 * area; 2],
            )?;
            s.bend = [0.5 * polar; 2];
            s.lean = 0.0;
            Some(s)
        }
        Profile::Angle { a, b, t } => {
            let twist = (a + b - t) * t.powi(3) / 3.0;
            of([twist, t / twist], [a * t / 1.2, b * t / 1.2])
        }
        Profile::IBeam { h, b, tw, tf } => {
            let twist = (2.0 * b * tf.powi(3) + (h - 2.0 * tf) * tw.powi(3)) / 3.0;
            of([twist, tf.max(tw) / twist], [2.0 * b * tf / 1.2, h * tw])
        }
        Profile::Flat { w, t } => {
            let (long, thin) = (w.max(t), w.min(t));
            let twist = long * thin.powi(3) / 3.0 * (1.0 - 0.63 * thin / long);
            of([twist, thin / twist], [w * t / 1.2; 2])
        }
    }
}

/// The members of the weldment `b` is.
pub fn members(b: &Body) -> Result<Members, String> {
    let Geometry::Sketch {
        data,
        op: SketchOp::Weldment { section: k },
    } = &b.geom
    else {
        return Err("only a weldment as it was sketched is taken as beams".into());
    };
    let xf = b.world_xform();
    let lines: Vec<[Vec3; 2]> = (crate::sketch::weldment_lines(data)?.into_iter())
        .map(|l| l.map(|p| xf.point(p)))
        .collect();
    let (_, profile) = crate::sketch::SECTIONS.get(*k).ok_or("unknown section")?;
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
        beams.extend(on.windows(2).map(|w| ([w[0].1, w[1].1], k)));
    }
    Ok(Members {
        joints,
        beams,
        section: section(profile).ok_or("unknown section")?,
        up: xf.dir(data.plane.frame().z),
    })
}

/// What a face of the weldment stands for: the joint at a member's end, or a member.
enum Spot {
    Joint(usize),
    Member(usize),
}

fn spot(m: &Members, part: &Part, face: usize) -> Result<Spot, String> {
    let f = &part.faces[face];
    let at = nurbix_brep::naming::face_middle(f);
    let near = |(e, _): &([usize; 2], usize)| {
        let [a, b] = e.map(|j| m.joints[j]);
        let t = ((at - a).dot(b - a) / (b - a).dot(b - a)).clamp(0.0, 1.0);
        ((a + (b - a) * t - at).length(), t)
    };
    let k = (0..m.beams.len()).min_by(|a, b| near(&m.beams[*a]).0.total_cmp(&near(&m.beams[*b]).0));
    let k = k.ok_or("there are no members")?;
    let [a, b] = m.beams[k].0;
    let way = m.joints[b] - m.joints[a];
    if let Surface::Plane(fr) = &f.surface {
        if fr.z.dot(way).abs() > 0.99 * way.length() {
            return Ok(Spot::Joint(if near(&m.beams[k]).1 < 0.5 { a } else { b }));
        }
    }
    Ok(Spot::Member(m.beams[k].1))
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
    m.beams.iter().flat_map(|b| b.0).for_each(|j| ends[j] += 1);
    let mut f = Frame {
        nodes: m.joints.clone(),
        beams: (m.beams.iter())
            .map(|(e, _)| Beam {
                ends: *e,
                section: 0,
                up: m.up,
                pins: [study.pinned; 2],
            })
            .collect(),
        sections: vec![m.section.clone()],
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
                if i != j && m.beams[i].1 == m.beams[j].1 && m.beams[i].0[1] == m.beams[j].0[0] {
                    f.beams[i].pins[1] = false;
                    f.beams[j].pins[0] = false;
                }
            }
        }
    }
    let long = |k: usize| (m.joints[m.beams[k].0[1]] - m.joints[m.beams[k].0[0]]).length();
    let mut held: Vec<(usize, usize)> = Vec::new();
    for (k, a) in study.acts.iter().enumerate() {
        let on = match a.on {
            On::Joint(at) => {
                let at = xf.point(v3(at));
                let far = |j: &usize| (m.joints[*j] - at).length();
                let j = (0..m.joints.len()).min_by(|a, b| far(a).total_cmp(&far(b)));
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
                    .filter(|k| m.beams[*k].1 == line)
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
    let mut out = Outcome::default();
    let counted = format!("{} joints, {} members", m.joints.len(), f.beams.len());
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
                    let from = m.joints[m.beams[k].0[0]];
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
    let reach = m
        .section
        .rings
        .iter()
        .flatten()
        .map(|p| p[0].hypot(p[1]))
        .fold(0.0, f64::max);
    if (0..f.beams.len()).any(|k| long(k) < 8.0 * reach) {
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
