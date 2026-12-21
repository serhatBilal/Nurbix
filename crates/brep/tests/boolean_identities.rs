//! Booleans of solids thrown together by a random number generator, checked by what must hold
//! whatever the solids: `A∪B + A∩B = A + B` and `A−B + A∩B = A` in volume, and every result a
//! closed solid. Half of the pairs lie anyhow; the other half on a lattice, turned by right
//! angles, so that faces fall into each other's planes, axes coincide and round faces touch:
//! what real parts are full of.
//!
//! `NURBIX_STRESS=lattice:0..2000` surveys a range of pairs of a kind (`any`, `lattice`), or
//! names a scale and a distance from the origin with it (`any:0..500:0.01:10000`): the
//! failures are printed, with what went to the mesh.

use nurbix_brep::primitives::{box_part, cone_part, cylinder_part, sphere_part, torus_part};
use nurbix_brep::{
    boolean, mass_props, tessellate_part_healed, BoolError, Part, TessParams, Xform,
};
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;
use rayon::prelude::*;
use std::cell::RefCell;
use std::collections::HashMap;
use std::time::Instant;

/// SplitMix64: the same pairs on every machine.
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
    fn range(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * (self.next() >> 11) as f64 / (1u64 << 53) as f64
    }
}

#[derive(Clone, Copy, PartialEq)]
enum Kind {
    Any,
    Lattice,
}

/// A solid, where it lies, and what it is.
fn solid(r: &mut Rng, kind: Kind) -> (Part, String) {
    let mut size = |lo: f64, hi: f64| match kind {
        Kind::Any => r.range(lo, hi),
        Kind::Lattice => 5.0 * (lo / 5.0 + r.below(((hi - lo) / 5.0) as u64 + 1) as f64).round(),
    };
    let (a, b, c) = (size(10.0, 40.0), size(10.0, 40.0), size(10.0, 40.0));
    let (part, name) = match r.below(5) {
        0 => (box_part(a, b, c), format!("box {a} {b} {c}")),
        1 => (
            cylinder_part(a / 2.0, b),
            format!("cylinder {} {b}", a / 2.0),
        ),
        2 => (cone_part(a / 2.0, b), format!("cone {} {b}", a / 2.0)),
        3 => (sphere_part(a / 2.0), format!("sphere {}", a / 2.0)),
        _ => (
            torus_part(a / 2.0 + 5.0, 5.0),
            format!("torus {} 5", a / 2.0 + 5.0),
        ),
    };
    let x = match kind {
        Kind::Any => {
            let axis = Vec3::new(r.range(-1.0, 1.0), r.range(-1.0, 1.0), r.range(-1.0, 1.0));
            let axis = axis * (1.0 / axis.length().max(1e-9));
            let to = Vec3::new(
                r.range(-15.0, 15.0),
                r.range(-15.0, 15.0),
                r.range(-15.0, 15.0),
            );
            Xform::rotation_about(axis, r.range(0.0, 6.0)).then(&Xform::translation(to))
        }
        Kind::Lattice => {
            let axis = [
                Vec3::new(1.0, 0.0, 0.0),
                Vec3::new(0.0, 1.0, 0.0),
                Vec3::new(0.0, 0.0, 1.0),
            ][r.below(3) as usize];
            let mut step = || 5.0 * (r.below(7) as f64 - 3.0);
            let to = Vec3::new(step(), step(), step());
            let turn = r.below(4) as f64 * std::f64::consts::FRAC_PI_2;
            Xform::rotation_about(axis, turn).then(&Xform::translation(to))
        }
    };
    let t = x.t;
    let name = format!("{name} at {:.3} {:.3} {:.3}", t.x, t.y, t.z);
    (part.transformed(&x), name)
}

/// The volume, and whether it is a closed solid: every edge of its triangles run as often one
/// way as the other (more than once each way where solids touch along an edge).
fn measure(p: &Part) -> (f64, bool) {
    let (mut mesh, tags, report) = tessellate_part_healed(p, &TessParams::for_part(p));
    let v = mass_props(p, &mesh, &tags).volume;
    let size = p.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
    mesh.weld(1e-7 * size);
    let mut runs: HashMap<(u32, u32), i32> = HashMap::new();
    for t in &mesh.triangles {
        for k in 0..3 {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            if a != b {
                *runs.entry((a.min(b), a.max(b))).or_insert(0) += if a < b { 1 } else { -1 };
            }
        }
    }
    (
        v,
        report.failed_faces == 0 && runs.values().all(|n| *n == 0),
    )
}

thread_local! {
    /// Why the last boolean on this thread went to the mesh, if it did.
    static WHY: RefCell<String> = const { RefCell::new(String::new()) };
}

/// What is wrong with the pair of `seed`, if anything; and the longest an operation took.
fn check(seed: u64, kind: Kind, scale: f64, away: f64) -> (Option<String>, f64, Vec<String>) {
    let mut r = Rng(seed.wrapping_mul(0x5851_f42d_4c95_7f2d) ^ kind as u64);
    let ((a, na), (b, nb)) = (solid(&mut r, kind), solid(&mut r, kind));
    let to = Xform {
        s: scale,
        t: Vec3::new(away, -0.7 * away, 0.4 * away),
        ..Xform::IDENTITY
    };
    let (a, b) = (a.transformed(&to), b.transformed(&to));
    let k = scale.powi(3);
    let (va, vb) = (measure(&a).0 / k, measure(&b).0 / k);
    let mut slow = 0.0f64;
    let mut wrong = Vec::new();
    let mut by_mesh: Vec<String> = Vec::new();
    let mut run = |name: &str, x: &Part, y: &Part, op| {
        let t = Instant::now();
        WHY.with(|w| w.borrow_mut().clear());
        let r = std::panic::catch_unwind(|| boolean(x, y, op));
        slow = slow.max(t.elapsed().as_secs_f64());
        let why = WHY.with(|w| w.borrow().clone());
        if !why.is_empty() {
            by_mesh.push(format!("{name}: {why}"));
        }
        match r {
            Err(_) => wrong.push(format!("{name} panics")),
            Ok(Err(BoolError::EmptyResult)) => return Some(0.0),
            Ok(Err(e)) => wrong.push(format!("{name}: {e}")),
            Ok(Ok(p)) => {
                let (v, closed) = measure(&p);
                if !closed {
                    wrong.push(format!("{name} is open"));
                }
                return Some(v / k);
            }
        }
        None
    };
    let union = run("A+B", &a, &b, BoolOp::Union);
    let common = run("A*B", &a, &b, BoolOp::Intersect);
    let ab = run("A-B", &a, &b, BoolOp::Subtract);
    let ba = run("B-A", &b, &a, BoolOp::Subtract);
    let tol = 1e-4 * (va + vb);
    let mut same = |what: &str, x: f64, y: f64| {
        if (x - y).abs() > tol {
            wrong.push(format!("{what} off by {:.3}", x - y));
        }
    };
    if let Some(c) = common {
        if let Some(u) = union {
            same("A+B", u + c, va + vb);
        }
        if let Some(d) = ab {
            same("A-B", d + c, va);
        }
        if let Some(d) = ba {
            same("B-A", d + c, vb);
        }
    }
    let wrong = (!wrong.is_empty()).then(|| {
        let mesh = if by_mesh.is_empty() {
            String::new()
        } else {
            format!(" [mesh: {}]", by_mesh.join(", "))
        };
        format!("{seed}: {na} | {nb}: {}{mesh}", wrong.join("; "))
    });
    (wrong, slow, by_mesh)
}

#[test]
fn volumes_of_unions_cuts_and_intersections_agree() {
    let bad: Vec<String> = [Kind::Any, Kind::Lattice]
        .into_iter()
        .flat_map(|k| (0..60).map(move |s| (s, k)))
        .par_bridge()
        .filter_map(|(s, k)| check(s, k, 1.0, 0.0).0)
        .collect();
    assert!(bad.is_empty(), "{}", bad.join("\n"));
}

/// The same pairs a thousand times larger, a thousand times smaller and far from the origin.
#[test]
fn size_and_place_make_no_difference() {
    let bad: Vec<String> = [(1000.0, 0.0), (0.001, 0.0), (1.0, 1e5)]
        .into_iter()
        .flat_map(|to| [Kind::Any, Kind::Lattice].map(|k| (to, k)))
        .flat_map(|(to, k)| (5..13).map(move |s| (s, k, to)))
        .par_bridge()
        .filter_map(|(s, k, (scale, away))| check(s, k, scale, away).0)
        .collect();
    assert!(bad.is_empty(), "{}", bad.join("\n"));
}

/// Solids flush with one another, touching from outside, tangent at a point their cut runs
/// through twice: pairs that once gave a wrong volume or none.
#[test]
fn touching_and_tangent_pairs_agree() {
    let bad: Vec<String> = [201, 229, 266, 413, 520, 672, 908]
        .into_par_iter()
        .filter_map(|s| check(s, Kind::Lattice, 1.0, 0.0).0)
        .collect();
    assert!(bad.is_empty(), "{}", bad.join("\n"));
}

#[test]
#[ignore = "a survey: NURBIX_STRESS=lattice:0..2000"]
fn survey() {
    let spec = std::env::var("NURBIX_STRESS").unwrap_or("lattice:0..500".into());
    let f: Vec<&str> = spec.split(':').collect();
    let kind = if f[0] == "any" {
        Kind::Any
    } else {
        Kind::Lattice
    };
    let (from, to) = f[1].split_once("..").unwrap();
    let num = |i: usize, d: f64| f.get(i).map_or(d, |s| s.parse().unwrap());
    let (scale, away) = (num(2, 1.0), num(3, 0.0));
    let range = from.parse::<u64>().unwrap()..to.parse::<u64>().unwrap();
    let n = range.end - range.start;
    let t = Instant::now();
    nurbix_brep::on_mesh_fallback(|_, _, _, why| WHY.with(|w| *w.borrow_mut() = why.to_string()));
    let mut reasons: HashMap<String, (usize, Vec<u64>)> = HashMap::new();
    let mut all: Vec<(Option<String>, f64, u64)> = Vec::new();
    let each: Vec<_> = range
        .into_par_iter()
        .map(|s| (check(s, kind, scale, away), s))
        .collect();
    for ((wrong, slow, by_mesh), s) in each {
        for m in by_mesh {
            let why = m.split_once(": ").map_or("", |x| x.1);
            let r: &mut (usize, Vec<u64>) = reasons.entry(why.to_string()).or_default();
            r.0 += 1;
            if !r.1.contains(&s) {
                r.1.push(s);
            }
        }
        all.push((wrong, slow, s));
    }
    let mut reasons: Vec<_> = reasons.into_iter().collect();
    reasons.sort_by_key(|r| std::cmp::Reverse(r.1 .0));
    for (why, (n, seeds)) in &reasons {
        println!("MESH {n} {why}: {seeds:?}");
    }
    let bad: Vec<&String> = all.iter().filter_map(|x| x.0.as_ref()).collect();
    for b in &bad {
        println!("BAD {b}");
    }
    let count = bad.len();
    all.sort_by(|a, b| b.1.total_cmp(&a.1));
    let slow: Vec<String> = all
        .iter()
        .take(5)
        .map(|x| format!("{} {:.2}s", x.2, x.1))
        .collect();
    println!(
        "{spec}: {count} of {n} pairs wrong; slowest {}; {:.1} s in all",
        slow.join(", "),
        t.elapsed().as_secs_f64()
    );
}

/// Cuts whose volumes have a formula, at three sizes: a cylinder flattened along a chord (the
/// chord's straight edge runs across the arc of the same end face), a sphere cut through its
/// poles, a torus with one patch taken off.
#[test]
fn cut_round_solids_have_the_volumes_the_formulas_say() {
    use std::f64::consts::PI;
    for s in [0.01, 1.0, 1000.0] {
        let to = |p: Part, x: f64, y: f64, z: f64| {
            p.transformed(&Xform {
                s,
                t: Vec3::new(x, y, z) * s,
                ..Xform::IDENTITY
            })
        };
        let near = |what: &str, p: &Part, wanted: f64| {
            let (v, closed) = measure(p);
            let v = v / (s * s * s);
            assert!(closed, "{what} at scale {s} is open");
            assert!(
                (v - wanted).abs() < 2e-5 * wanted,
                "{what} at scale {s}: {v}, not {wanted}"
            );
        };
        // the chord 6 from the axis of a radius of 10
        let cylinder = to(cylinder_part(10.0, 20.0), 0.0, 0.0, 0.0);
        let slab = to(box_part(20.0, 40.0, 40.0), 6.0, -20.0, -10.0);
        let segment = 100.0 * 0.6f64.acos() - 6.0 * 8.0;
        let flat = boolean(&cylinder, &slab, BoolOp::Subtract).unwrap();
        near("a flattened cylinder", &flat, 20.0 * (100.0 * PI - segment));
        let cap = boolean(&cylinder, &slab, BoolOp::Intersect).unwrap();
        near("the piece cut off", &cap, 20.0 * segment);

        let sphere = to(sphere_part(10.0), 0.0, 0.0, 0.0);
        let half = to(box_part(40.0, 40.0, 40.0), 0.0, -20.0, -20.0);
        let ball = 4.0 / 3.0 * PI * 1000.0;
        let cut = boolean(&sphere, &half, BoolOp::Subtract).unwrap();
        near("half a sphere", &cut, 0.5 * ball);

        let torus = to(torus_part(20.0, 5.0), 0.0, 0.0, 0.0);
        let corner = to(box_part(10.0, 4.0, 10.0), 22.0, -2.0, 1.0);
        let whole = 2.0 * PI * PI * 20.0 * 25.0;
        let less = boolean(&torus, &corner, BoolOp::Subtract).unwrap();
        let taken = boolean(&torus, &corner, BoolOp::Intersect).unwrap();
        let taken = measure(&taken).0 / (s * s * s);
        assert!(taken > 10.0);
        near("a torus less a patch", &less, whole - taken);
    }
}
