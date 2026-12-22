//! Rounds, chamfers and shells of solids thrown together by a random number generator, checked
//! by what must hold whatever the solid: the result is closed; a round or a chamfer takes off
//! (or, in a hollow edge, fills in) the volume its section has along the edge; a thin
//! wall's volume is near the area times its thickness.
//!
//! `NURBIX_STRESS=rounds:0..300` or `shells:0..300[:scale]` surveys a range and prints what
//! is wrong and what was refused.

use nurbix_brep::primitives::{box_part, cone_part, cylinder_part, sphere_part};
use nurbix_brep::{boolean, fillet_edge, mass_props, shell_body, Part, Xform};
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;
use rayon::prelude::*;
use std::collections::BTreeMap;
use std::time::Instant;

/// SplitMix64: the same solids on every machine.
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }
    fn below(&mut self, n: u64) -> u64 {
        self.next() % n
    }
    fn pick(&mut self, lo: u64, hi: u64) -> f64 {
        (lo + self.below(hi - lo + 1)) as f64
    }
}

/// A block or a round stock with a boss, a hole or a pocket or two: what parts are made of.
fn solid(seed: u64, scale: f64) -> Option<(Part, String)> {
    let mut r = Rng(seed.wrapping_mul(7919) + 17);
    let (a, b, c) = (r.pick(30, 60), r.pick(30, 60), r.pick(10, 30));
    let (mut part, mut name) = if r.below(3) == 0 {
        (
            cylinder_part(a / 2.0, c),
            format!("cylinder {} {c}", a / 2.0),
        )
    } else {
        (
            box_part(a, b, c).transformed(&Xform::translation(Vec3::new(-a / 2.0, -b / 2.0, 0.0))),
            format!("box {a} {b} {c}"),
        )
    };
    let least = a.min(b);
    for _ in 0..1 + r.below(2) {
        let d = r.pick(6, (least * 0.4) as u64);
        let room = (least / 2.0 - d / 2.0 - 3.0).max(0.0) as u64;
        let (x, y) = (
            r.pick(0, room) - room as f64 / 2.0,
            r.pick(0, room) - room as f64 / 2.0,
        );
        let deep = r.pick(3, c as u64 - 3);
        let put = |p: Part, z: f64| p.transformed(&Xform::translation(Vec3::new(x, y, z)));
        let (tool, op, what) = match r.below(6) {
            0 => (
                put(cylinder_part(d / 2.0, c + 10.0), -5.0),
                BoolOp::Subtract,
                "hole",
            ),
            1 => (
                put(cylinder_part(d / 2.0, c), c - deep),
                BoolOp::Subtract,
                "blind hole",
            ),
            2 => (
                put(cylinder_part(d / 2.0, deep + 2.0), c - 2.0),
                BoolOp::Union,
                "boss",
            ),
            3 => (
                put(box_part(d, d + 2.0, c), c - deep),
                BoolOp::Subtract,
                "pocket",
            ),
            4 => (
                put(cone_part(d / 2.0, deep + 2.0), c - 2.0),
                BoolOp::Union,
                "cone",
            ),
            _ => (put(sphere_part(d / 2.0), c), BoolOp::Subtract, "dimple"),
        };
        part = boolean(&part, &tool, op).ok()?;
        name += &format!(", {what} {d} at {x} {y} deep {deep}");
    }
    if scale != 1.0 {
        part = part.transformed(&Xform {
            s: scale,
            ..Xform::IDENTITY
        });
    }
    Some((part, name))
}

/// The volume and area of a closed solid; what is wrong with it otherwise.
fn measure(p: &Part) -> Result<(f64, f64), String> {
    let (mesh, tags, rep) =
        nurbix_brep::tessellate_part_healed(p, &nurbix_brep::TessParams::for_part(p));
    if rep.failed_faces > 0 {
        return Err(format!("{} faces cannot be shown", rep.failed_faces));
    }
    let mut welded = mesh.clone();
    welded.weld(1e-6 * p.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length()));
    if !welded.is_watertight() {
        return Err("not closed".into());
    }
    let m = mass_props(p, &mesh, &tags);
    Ok((m.volume, m.area))
}

#[derive(Default)]
struct Found {
    done: usize,
    refused: BTreeMap<String, Vec<String>>,
    wrong: Vec<String>,
    times: Vec<(f64, String)>,
}

/// What a round (radius `size`) or a chamfer (`size` wide) of an edge should add to the volume:
/// the corner's section at each place along the edge, by the angle between the faces there.
/// With it, how far off curved faces and the edge's ends may put that.
fn expected(part: &Part, edge: usize, size: f64, chamfer: bool) -> Option<(f64, f64)> {
    let edges = part.edges();
    let e = &edges[edge];
    let users: Vec<(&nurbix_brep::Face, bool)> = part
        .faces
        .iter()
        .flat_map(|f| f.loops.iter().map(move |l| (f, l)))
        .flat_map(|(f, l)| l.coedges.iter().map(move |c| (f, c)))
        .filter(|(_, c)| std::sync::Arc::ptr_eq(&c.edge, e))
        .map(|(f, c)| (f, c.forward))
        .collect();
    let [(f1, fw1), (f2, fw2)] = users[..] else {
        return None;
    };
    let unit = |v: Vec3| v * (1.0 / v.length().max(1e-300));
    let normal = |f: &nurbix_brep::Face, p: Vec3| {
        let (u, v) = f.surface.inverse(p, None);
        f.surface.normal(u, v) * if f.same_sense { 1.0 } else { -1.0 }
    };
    let pts = e.polyline(1e-3 * size);
    let (mut volume, mut most) = (0.0, 0.0f64);
    for w in pts.windows(2) {
        let (p, t) = ((w[0] + w[1]) * 0.5, unit(w[1] - w[0]));
        let (n1, n2) = (normal(f1, p), normal(f2, p));
        let into = |n: Vec3, fw: bool| unit(n.cross(if fw { t } else { t * -1.0 }));
        let (d1, d2) = (into(n1, fw1), into(n2, fw2));
        let angle = d1.dot(d2).clamp(-1.0, 1.0).acos();
        let section = if chamfer {
            0.5 * angle.sin()
        } else {
            1.0 / (0.5 * angle).tan() - 0.5 * (std::f64::consts::PI - angle)
        };
        let convex = d1.dot(n2) < 0.0;
        let ds = (w[1] - w[0]).length();
        volume += if convex { -1.0 } else { 1.0 } * section * size * size * ds;
        // how far along the faces the section reaches
        most = most.max(if chamfer {
            1.0
        } else {
            1.0 / (0.5 * angle).tan()
        });
    }
    let reach = most * size;
    // (the curved features here have radii from 3 up; a cone narrows to its tip)
    let bend = pts
        .windows(3)
        .map(|w| {
            let (a, b) = (w[1] - w[0], w[2] - w[1]);
            unit(a).cross(unit(b)).length() / (0.5 * (a.length() + b.length()))
        })
        .fold(0.0, f64::max);
    let loose = (0.05 + 0.8 * reach * bend) * volume.abs() + 1.5 * reach * reach * size;
    Some((volume, loose))
}

fn rounds(seed: u64, scale: f64) -> Found {
    let mut f = Found::default();
    let Some((part, name)) = solid(seed, scale) else {
        return f;
    };
    let whole = match measure(&part) {
        Ok(m) => m.0,
        Err(e) => {
            f.wrong.push(format!("{seed} ({name}) itself: {e}"));
            return f;
        }
    };
    let edges = part.edges();
    let mut r = Rng(seed);
    for _ in 0..3 {
        let e = r.below(edges.len() as u64) as usize;
        let size = scale * [0.5, 1.0, 2.0][r.below(3) as usize];
        let mut change = [0.0; 2];
        for (k, chamfer) in [false, true].into_iter().enumerate() {
            let what = format!(
                "{seed} ({name}) {} {size} of edge {e}",
                if chamfer { "chamfer" } else { "round" }
            );
            let t = Instant::now();
            let made = fillet_edge(&part, e, size, chamfer);
            f.times.push((t.elapsed().as_secs_f64(), what.clone()));
            match made {
                Err(why) => f.refused.entry(why.to_string()).or_default().push(what),
                Ok(p) => {
                    f.done += 1;
                    match measure(&p) {
                        Err(why) => f.wrong.push(format!("{what}: {why}")),
                        Ok((v, _)) => {
                            change[k] = v - whole;
                            let Some((want, loose)) = expected(&part, e, size, chamfer) else {
                                continue;
                            };
                            // (what goes to the mesh keeps its borders to 1 in 50,000)
                            if (change[k] - want).abs() > loose + 2e-5 * whole {
                                f.wrong.push(format!(
                                    "{what}: the volume changes by {:.4}, not {want:.4} (give or take {loose:.4})",
                                    change[k]
                                ));
                            }
                        }
                    }
                }
            }
        }
        // both or neither fill the edge in
        if change[0] * change[1] < 0.0 {
            f.wrong.push(format!(
                "{seed} ({name}) edge {e} size {size}: the round changes {:.4}, the chamfer {:.4}",
                change[0], change[1]
            ));
        }
    }
    f
}

fn shells(seed: u64, scale: f64) -> Found {
    let mut f = Found::default();
    let Some((part, name)) = solid(seed, scale) else {
        return f;
    };
    let Ok((whole, area)) = measure(&part) else {
        f.wrong.push(format!("{seed} ({name}) itself"));
        return f;
    };
    let mut r = Rng(seed);
    let t = scale * [0.5, 1.0][r.below(2) as usize];
    let face = r.below(part.faces.len() as u64) as usize;
    let flat = matches!(part.faces[face].surface, nurbix_brep::Surface::Plane { .. });
    for open in [vec![], if flat { vec![face] } else { vec![] }] {
        let what = format!("{seed} ({name}) shell {t} open {open:?}");
        let clock = Instant::now();
        let made = shell_body(&part, t, &open);
        f.times.push((clock.elapsed().as_secs_f64(), what.clone()));
        match made {
            Err(why) => f.refused.entry(why.to_string()).or_default().push(what),
            Ok(p) => {
                f.done += 1;
                match measure(&p) {
                    Err(why) => f.wrong.push(format!("{what}: {why}")),
                    Ok((v, _)) => {
                        // the open face has no wall
                        let gone = open.first().map_or(0.0, |&k| {
                            let one = Part {
                                faces: vec![part.faces[k].clone()],
                                ..Part::default()
                            };
                            nurbix_brep::tessellate_part(
                                &one,
                                &nurbix_brep::TessParams::for_part(&part),
                            )
                            .0
                            .surface_area()
                        });
                        let wall = (area - gone) * t;
                        if v >= whole || (v / wall - 1.0).abs() > 0.25 {
                            f.wrong.push(format!(
                                "{what}: volume {v:.3} of {whole:.3}, walls about {wall:.3}"
                            ));
                        }
                    }
                }
            }
        }
        if !flat {
            break;
        }
    }
    f
}

type Check = fn(u64, f64) -> Found;

fn all(check: Check, range: std::ops::Range<u64>, scale: f64) -> Vec<(Found, f64, u64)> {
    range
        .into_par_iter()
        .map(|s| {
            let t = Instant::now();
            (check(s, scale), t.elapsed().as_secs_f64(), s)
        })
        .collect()
}

#[test]
#[ignore = "a survey: NURBIX_STRESS=rounds:0..300"]
fn survey() {
    let spec = std::env::var("NURBIX_STRESS").unwrap_or("rounds:0..100".into());
    let p: Vec<&str> = spec.split(':').collect();
    let check: Check = if p[0] == "shells" { shells } else { rounds };
    let (from, to) = p[1].split_once("..").unwrap();
    let scale = p.get(2).map_or(1.0, |s| s.parse().unwrap());
    let t = Instant::now();
    let mut found = all(check, from.parse().unwrap()..to.parse().unwrap(), scale);
    let mut refused: BTreeMap<String, Vec<String>> = BTreeMap::new();
    let (mut done, mut wrong) = (0, 0);
    for (f, _, _) in &found {
        done += f.done;
        for (why, what) in &f.refused {
            refused.entry(why.clone()).or_default().extend(what.clone());
        }
        for w in &f.wrong {
            wrong += 1;
            println!("BAD {w}");
        }
    }
    for (why, what) in &refused {
        println!(
            "REFUSED {} {why}: e.g. {}",
            what.len(),
            what[..what.len().min(3)].join(" | ")
        );
    }
    let mut times: Vec<&(f64, String)> = found.iter().flat_map(|f| &f.0.times).collect();
    times.sort_by(|a, b| b.0.total_cmp(&a.0));
    for (secs, what) in times.iter().take(6) {
        println!("SLOW {secs:.2} s {what}");
    }
    found.sort_by(|a, b| b.1.total_cmp(&a.1));
    let slow: Vec<String> = found
        .iter()
        .take(4)
        .map(|x| format!("{} {:.1}s", x.2, x.1))
        .collect();
    println!(
        "{spec}: {wrong} wrong, {done} made, {} refused; slowest {}; {:.1} s in all",
        refused.values().map(Vec::len).sum::<usize>(),
        slow.join(", "),
        t.elapsed().as_secs_f64()
    );
}

fn hold(check: Check, seeds: std::ops::Range<u64>) {
    let found = all(check, seeds, 1.0);
    let wrong: Vec<&String> = found.iter().flat_map(|f| &f.0.wrong).collect();
    assert!(wrong.is_empty(), "{wrong:#?}");
    assert!(found.iter().map(|f| f.0.done).sum::<usize>() > found.len());
}

#[test]
fn rounds_and_chamfers_keep_their_bounds() {
    hold(rounds, 12..20);
}

#[test]
fn shells_have_walls_of_their_thickness() {
    hold(shells, 8..18);
}

/// An open face with hollow edges: the floor of a blind hole running into a boss, the side of
/// a pocket (its upper edge not hollow), the side of a pocket beside a cone. The walls are the
/// faces moved in, exactly.
#[test]
fn a_shell_opens_through_the_floor_or_a_side_of_a_pocket() {
    for (seed, open) in [(18, 8), (43, 7), (22, 5)] {
        let (part, name) = solid(seed, 1.0).unwrap();
        let out = nurbix_brep::shell_planar(&part, 0.5, &[open]).expect(&name);
        let (v, _) = measure(&out).expect(&name);
        let (closed, _) = measure(&shell_body(&part, 0.5, &[]).unwrap()).unwrap();
        assert!(v < closed && v > 0.9 * closed, "{name}: {v} of {closed}");
    }
}

/// The arc a hole leaves of a boss's rim, its two ends on one edge of the hole; and a hole's
/// rim all the way round: rounded and chamfered on exact surfaces.
#[test]
fn arcs_and_whole_rims_are_rounded_and_chamfered_exactly() {
    let boss = boolean(
        &box_part(40.0, 40.0, 10.0),
        &cylinder_part(8.0, 12.0).transformed(&Xform::translation(Vec3::new(20.0, 20.0, 8.0))),
        BoolOp::Union,
    )
    .unwrap();
    let hole = cylinder_part(5.0, 40.0);
    let cut = |x: f64| {
        let tool = hole.transformed(&Xform::translation(Vec3::new(x, 20.0, -5.0)));
        boolean(&boss, &tool, BoolOp::Subtract).unwrap()
    };
    for (part, radius) in [(cut(28.0), 8.0), (cut(20.0), 5.0)] {
        let rim = |e: &std::sync::Arc<nurbix_brep::Edge>| {
            matches!(&e.curve, nurbix_brep::Curve::Circle { frame, radius: r }
                if (r - radius).abs() < 1e-9 && (frame.o.z - 20.0).abs() < 1e-9)
        };
        let edge = part.edges().iter().position(rim).expect("the rim");
        let (whole, _) = measure(&part).unwrap();
        for chamfer in [false, true] {
            let out = fillet_edge(&part, edge, 1.0, chamfer).unwrap();
            assert_eq!(out.faces.len(), part.faces.len() + 1);
            assert!(out.faces.iter().any(|f| match f.surface {
                nurbix_brep::Surface::Torus { minor, .. } => !chamfer && minor == 1.0,
                nurbix_brep::Surface::Cone { .. } => chamfer,
                _ => false,
            }));
            let (v, _) = measure(&out).unwrap();
            let (want, loose) = expected(&part, edge, 1.0, chamfer).unwrap();
            assert!((v - whole - want).abs() < loose, "{} for {want}", v - whole);
        }
    }
}
