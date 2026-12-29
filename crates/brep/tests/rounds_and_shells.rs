//! Rounds, chamfers and shells of solids thrown together by a random number generator, checked
//! by what must hold whatever the solid: the result is closed; a round or a chamfer takes off
//! (or, in a hollow edge, fills in) the volume its section has along the edge; a thin
//! wall's volume is near the area times its thickness, and what lies nearer to a kept face than
//! that is wall and the rest is not.
//!
//! `NURBIX_STRESS=rounds:0..300` surveys a range of solids and prints what is wrong and what was
//! refused (each one with `NURBIX_STRESS_ALL`); `rerounds:` the same once an edge is rounded,
//! with whole chains; `several:` several edges in one step; `every:` all of them; `smooth:` and
//! `smooths:` rounds of one edge and of several whose curvature runs on from the faces;
//! `shells:`, `rounded:` and `chained:` shells, the last two of solids with rounded edges,
//! `chained:` along whole chains.
//! `shells:5,72` takes these two, `shells:0..300:25.4` solids so many times as large.

use nurbix_brep::primitives::{box_part, cone_part, cylinder_part, cylinder_part_in, sphere_part};
use nurbix_brep::profile::{extrude_local, Loop2, Profile, Seg2};
use nurbix_brep::{
    boolean, chamfer_edges, fillet_chain, fillet_edge, fillet_edges, mass_props, sharp_edges_of,
    shell_body, shell_is_uneven, Edge, Face, Frame, Part, Surface, Xform,
};
use nurbix_mesh::csg::BoolOp;
use nurbix_mesh::tree::Tree;
use nurbix_mesh::TriMesh;
use nurbix_nurbs::Vec3;
use rayon::prelude::*;
use std::collections::BTreeMap;
use std::f64::consts::PI;
use std::sync::Arc;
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

/// What a solid is thrown together of: bodies, in turn added (`true`) or taken away.
type Bodies = Vec<(Body, bool)>;

#[derive(Clone, Copy)]
enum Body {
    /// From its lowest corner to its highest.
    Block([f64; 3], [f64; 3]),
    /// Radius, axis, and from where to where it goes up.
    Rod(f64, [f64; 2], [f64; 2]),
    /// Radius of the base, axis, height of the base and height over it.
    Cone(f64, [f64; 2], f64, f64),
    /// Radius and middle.
    Ball(f64, [f64; 3]),
}

/// How far a body's flat faces are moved outward, by axis and end; `round` its curved one.
#[derive(Clone, Copy)]
struct Moves {
    flat: [[f64; 2]; 3],
    round: f64,
}

impl Body {
    /// Its flat faces: axis, end (0 low, 1 high) and place along the axis.
    fn flats(&self) -> Vec<(usize, usize, f64)> {
        match *self {
            Body::Block(a, b) => (0..3).flat_map(|k| [(k, 0, a[k]), (k, 1, b[k])]).collect(),
            Body::Rod(_, _, z) => vec![(2, 0, z[0]), (2, 1, z[1])],
            Body::Cone(_, _, z, _) => vec![(2, 0, z)],
            Body::Ball(..) => Vec::new(),
        }
    }

    /// Where the upright line at `x`, `y` runs through the body with its faces moved.
    fn upright(&self, m: &Moves, x: f64, y: f64) -> Option<(f64, f64)> {
        let off = |at: [f64; 2]| (x - at[0]).hypot(y - at[1]);
        let [low, high] = m.flat[2];
        let (lo, hi) = match *self {
            Body::Block(a, b) => {
                let within = |v: f64, k: usize| v > a[k] - m.flat[k][0] && v < b[k] + m.flat[k][1];
                (within(x, 0) && within(y, 1)).then_some((a[2] - low, b[2] + high))?
            }
            Body::Rod(r, at, z) => (off(at) < r + m.round).then_some((z[0] - low, z[1] + high))?,
            Body::Cone(r, at, z, h) => {
                let side = r + m.round * (1.0 + (r / h) * (r / h)).sqrt();
                (z - low, z + h * (side - off(at)) / r)
            }
            Body::Ball(r, at) => {
                let h2 = (r + m.round).powi(2) - off([at[0], at[1]]).powi(2);
                let h = (h2 > 0.0).then(|| h2.sqrt())?;
                (at[2] - h, at[2] + h)
            }
        };
        (lo < hi).then_some((lo, hi))
    }

    /// Its outline from above with its faces moved: a box, or a circle's radius and middle.
    fn outline(&self, m: &Moves) -> Result<(f64, [f64; 2]), [[f64; 2]; 2]> {
        match *self {
            Body::Block(a, b) => Err([0, 1].map(|k| [a[k] - m.flat[k][0], b[k] + m.flat[k][1]])),
            Body::Rod(r, at, _) => Ok((r + m.round, at)),
            Body::Cone(r, at, _, h) => {
                let side = m.round * (1.0 + (r / h) * (r / h)).sqrt();
                Ok((r + side + m.flat[2][0] * r / h, at))
            }
            Body::Ball(r, at) => Ok((r + m.round, [at[0], at[1]])),
        }
    }
}

/// The volume of the cavity walls `t` thick leave in a solid of these bodies: each moved by the
/// wall, inward if it is added and outward if it is taken away, and put together in turn. (A
/// corner between two walls is filled out sharp.) An open face, given by its body, axis and
/// end, stays where it is: the walls beside it end on its plane. Summed along upright lines, set
/// between the outlines of the bodies as seen from above.
fn cavity(bodies: &Bodies, t: f64, open: Option<(usize, usize, usize)>) -> f64 {
    let moved: Vec<(Body, bool, Moves)> = (bodies.iter().enumerate())
        .map(|(k, (body, added))| {
            let m = if *added { -t } else { t };
            let mut moves = Moves {
                flat: [[m; 2]; 3],
                round: m,
            };
            if let Some((_, axis, end)) = open.filter(|o| o.0 == k) {
                moves.flat[axis][end] = 0.0;
            }
            (*body, *added, moves)
        })
        .collect();
    // the middles of `n` steps between each two of the places, with the step's width
    let steps = |mut at: Vec<f64>, n: usize| -> Vec<(f64, f64)> {
        at.sort_by(f64::total_cmp);
        let mut out = Vec::new();
        for w in at.windows(2).filter(|w| w[1] - w[0] > 1e-9) {
            let d = (w[1] - w[0]) / n as f64;
            out.extend((0..n).map(|k| (w[0] + (k as f64 + 0.5) * d, d)));
        }
        out
    };
    let across: Vec<f64> = (moved.iter())
        .flat_map(|(b, _, m)| match b.outline(m) {
            Err(block) => block[0],
            Ok((r, at)) => [at[0] - r, at[0] + r],
        })
        .collect();
    let mut sum = 0.0;
    for (x, dx) in steps(across, 60) {
        let along = moved.iter().filter_map(|(b, _, m)| match b.outline(m) {
            Err(block) => Some(block[1]),
            Ok((r, at)) => {
                let h2 = r * r - (x - at[0]) * (x - at[0]);
                (h2 > 0.0).then(|| [at[1] - h2.sqrt(), at[1] + h2.sqrt()])
            }
        });
        for (y, dy) in steps(along.flatten().collect(), 40) {
            let mut inside: Vec<(f64, f64)> = Vec::new();
            for (body, added, m) in &moved {
                let Some((lo, hi)) = body.upright(m, x, y) else {
                    continue;
                };
                let parts = inside.iter();
                let parts = parts.flat_map(|&(a, b)| [(a, b.min(lo)), (a.max(hi), b)]);
                let mut left: Vec<(f64, f64)> = parts.filter(|p| p.0 < p.1).collect();
                left.extend(added.then_some((lo, hi)));
                inside = left;
            }
            sum += inside.iter().map(|p| p.1 - p.0).sum::<f64>() * dx * dy;
        }
    }
    sum
}

/// Which body's which flat face a flat face of the solid is: the last one in its plane that
/// looks its way and has a point of it. (At the solid's scale.)
fn made_by(bodies: &Bodies, part: &Part, face: usize, scale: f64) -> Option<(usize, usize, usize)> {
    let one = Part {
        faces: vec![part.faces[face].clone()],
        ..Part::default()
    };
    let params = nurbix_brep::TessParams::for_part(part);
    let mesh = nurbix_brep::tessellate_part(&one, &params).0;
    let area = |t: &usize| {
        let [a, b, c] = mesh.triangle_vertices(*t);
        (b - a).cross(c - a).length()
    };
    let big = (0..mesh.triangles.len()).max_by(|a, b| area(a).total_cmp(&area(b)))?;
    let [a, b, c] = mesh.triangle_vertices(big);
    let (p, n) = ((a + b + c) * (1.0 / 3.0 / scale), (b - a).cross(c - a));
    let (p, n) = ([p.x, p.y, p.z], [n.x, n.y, n.z]);
    let still = Moves {
        flat: [[1e-6; 2]; 3],
        round: 1e-6,
    };
    let mut found = None;
    for (k, (body, added)) in bodies.iter().enumerate() {
        for (axis, end, at) in body.flats() {
            let out = if (end == 1) == *added { 1.0 } else { -1.0 };
            let level = n[axis].abs() > 0.9 * (n[0].hypot(n[1]).hypot(n[2]));
            let on = level && n[axis] * out > 0.0 && (p[axis] - at).abs() < 1e-6;
            let within = body.upright(&still, p[0], p[1]);
            if on && within.is_some_and(|(lo, hi)| p[2] > lo && p[2] < hi) {
                found = Some((k, axis, end));
            }
        }
    }
    found
}

/// A block or a round stock with a boss, a hole or a pocket or two: what parts are made of.
fn solid(seed: u64, scale: f64) -> Option<(Part, String)> {
    thrown(seed, scale).map(|(part, name, _)| (part, name))
}

/// [`solid`], with the bodies it is made of (at scale 1).
fn thrown(seed: u64, scale: f64) -> Option<(Part, String, Bodies)> {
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
    let stock = match name.starts_with("box") {
        true => Body::Block([-a / 2.0, -b / 2.0, 0.0], [a / 2.0, b / 2.0, c]),
        false => Body::Rod(a / 2.0, [0.0, 0.0], [0.0, c]),
    };
    let mut bodies = vec![(stock, true)];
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
        let (r, at) = (d / 2.0, [x, y]);
        bodies.push(match what {
            "hole" => (Body::Rod(r, at, [-5.0, c + 5.0]), false),
            "blind hole" => (Body::Rod(r, at, [c - deep, 2.0 * c - deep]), false),
            "boss" => (Body::Rod(r, at, [c - 2.0, c + deep]), true),
            "pocket" => {
                let far = [x + d, y + d + 2.0, 2.0 * c - deep];
                (Body::Block([x, y, c - deep], far), false)
            }
            "cone" => (Body::Cone(r, at, c - 2.0, deep + 2.0), true),
            _ => (Body::Ball(r, [x, y, c]), false),
        });
        part = boolean(&part, &tool, op).ok()?;
        name += &format!(", {what} {d} at {x} {y} deep {deep}");
    }
    if scale != 1.0 {
        part = part.transformed(&Xform {
            s: scale,
            ..Xform::IDENTITY
        });
    }
    Some((part, name, bodies))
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

/// How far an edge of `p` lies off a face it borders, at most: by its curve and the face's
/// surface, not by triangles.
fn off_its_faces(p: &Part) -> f64 {
    let mut worst: f64 = 0.0;
    for f in &p.faces {
        if matches!(f.surface, Surface::Mesh(_)) {
            continue;
        }
        for c in f.loops.iter().flat_map(|l| &l.coedges) {
            let (a, b) = c.edge.range();
            for k in 0..=24 {
                let q = c.edge.curve.point(a + (b - a) * k as f64 / 24.0);
                let (u, v) = f.surface.inverse(q, None);
                worst = worst.max((f.surface.point(u, v) - q).length());
            }
        }
    }
    worst
}

/// Places in `part` that `shell` (its shell with walls `t` thick, without the faces `open`) has
/// on the wrong side: what lies nearer than `t` to a kept face is wall, and what lies farther
/// off is not, but in a hollow corner, where walls meet in an edge and not in a round. By the
/// meshes alone, at a few thousand places under the faces.
fn misplaced(part: &Part, shell: &Part, t: f64, open: &[usize], seed: u64) -> Vec<String> {
    let mut fine = nurbix_brep::TessParams::for_part(part);
    fine.deflection = fine.deflection.min(0.01 * t);
    let mesh = |p: &Part| nurbix_brep::tessellate_part(p, &fine).0;
    let only = |opened: bool| {
        let faces = part.faces.iter().enumerate();
        let faces = faces.filter(|(k, _)| open.contains(k) == opened);
        mesh(&Part {
            faces: faces.map(|(_, f)| f.clone()).collect(),
            ..Part::default()
        })
    };
    let (skin, kept, lid) = (mesh(part), only(false), only(true));
    let (whole, wall) = (Tree::new(&skin), Tree::new(&mesh(shell)));
    let (near, opening) = (Tree::new(&kept), Tree::new(&lid));
    let normal = |m: &TriMesh, k: usize| {
        let [a, b, c] = m.triangle_vertices(k);
        let n = (b - a).cross(c - a);
        n * (1.0 / n.length().max(1e-300))
    };
    let mut areas = Vec::with_capacity(skin.triangles.len());
    let mut sum = 0.0;
    for k in 0..skin.triangles.len() {
        let [a, b, c] = skin.triangle_vertices(k);
        sum += (b - a).cross(c - a).length();
        areas.push(sum);
    }
    let mut r = Rng(seed ^ 0x5e11);
    let mut unit = || (r.next() >> 11) as f64 / (1u64 << 53) as f64;
    let mut out = Vec::new();
    for _ in 0..3000 {
        let at = unit() * sum;
        let k = areas.partition_point(|a| *a < at).min(areas.len() - 1);
        let [a, b, c] = skin.triangle_vertices(k);
        let (mut u, mut v) = (unit(), unit());
        if u + v > 1.0 {
            (u, v) = (1.0 - u, 1.0 - v);
        }
        let p = a + (b - a) * u + (c - a) * v - normal(&skin, k) * (2.5 * t * unit());
        let around = near.near(p, 2.0 * t, f64::MAX);
        let (d, k, q) = around[0];
        // (the solid's own mesh is a little off its faces)
        if d < 0.05 * t || (d - t).abs() < 0.05 * t || !whole.inside(p) {
            continue;
        }
        let below = (p - q).dot(normal(&kept, k)) < -0.97 * d;
        let is_wall = wall.inside(p);
        // (past the rim of an opening the walls end square)
        let above = opening.near(p, 0.0, f64::MAX).first().copied();
        // (and the wall of what rises from an opened face ends at that one's plane)
        let past = above.is_some_and(|(off, k, o)| {
            let n = normal(&lid, k);
            off < d + 0.02 * t || (p - o).dot(n) < 0.0 && (q - o).dot(n) > 0.0
        });
        if d < t && !is_wall && (open.is_empty() || below && !past) {
            out.push(format!("{p:?} is {d:.3} below a face and no wall"));
        }
        // whether no face near by rises in front of another
        let bulges = || {
            let near = &around[..around.len().min(60)];
            near.iter().all(|x| {
                let (n, o) = (normal(&kept, x.1), x.2);
                let of = |y: &(f64, usize, Vec3)| kept.triangle_vertices(y.1);
                (near.iter().flat_map(of)).all(|v| (v - o).dot(n) < 0.02 * t)
            })
        };
        let under =
            above.is_some_and(|(d, k, q)| d < 2.0 * t && (p - q).dot(normal(&lid, k)) < -0.97 * d);
        // (a face that comes to an opening at a slant, a bevel's: its wall runs on along it up to
        // the opening's plane, past where the face itself, and so the nearest place, ends)
        let runs_on = || {
            let lid = above.map_or(Vec3::ZERO, |(_, k, _)| normal(&lid, k));
            let ends = around.iter().take_while(|x| x.0 < d + 1e-6 * t);
            let mut ends = ends.map(|x| (normal(&kept, x.1), x.2));
            ends.any(|(n, q)| n.dot(lid) < 0.95 && (q - p).dot(n) < 1.03 * t)
        };
        if d > t && is_wall && (below || under && !runs_on()) && bulges() {
            out.push(format!("{p:?} is {d:.3} below a face and still wall"));
        }
    }
    out
}

#[derive(Default)]
struct Found {
    done: usize,
    refused: BTreeMap<String, Vec<String>>,
    /// Shells with faces left as triangles.
    meshed: Vec<String>,
    /// Shells told to have a wall that is off somewhere.
    uneven: Vec<String>,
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
    // (along a straight edge between cylinders, the section's own sides are curved)
    let curved = |f: &Face| match f.surface {
        Surface::Cylinder { radius, .. } => 1.0 / radius,
        Surface::Torus { minor, .. } => 1.0 / minor,
        _ => 0.0,
    };
    let bend = bend.max(curved(f1)).max(curved(f2));
    // Where another edge goes on from its end almost the same way (a hole's rim out of a wider
    // one's), the cut runs out along that one, tapering off as the two part.
    let length: f64 = pts.windows(2).map(|w| (w[1] - w[0]).length()).sum();
    let n = pts.len();
    let outward = [
        (pts[0], pts[0] - pts[1]),
        (pts[n - 1], pts[n - 1] - pts[n - 2]),
    ];
    let runs_out: f64 = outward
        .into_iter()
        .map(|(end, way)| {
            let on = |o: &std::sync::Arc<nurbix_brep::Edge>| -> f64 {
                let mut line = o.polyline(1e-3 * size);
                if (line[line.len() - 1] - end).length() < 1e-6 {
                    line.reverse();
                }
                if (line[0] - end).length() > 1e-6 || std::sync::Arc::ptr_eq(o, e) {
                    return 0.0;
                }
                let turn = unit(line[1] - line[0])
                    .dot(unit(way))
                    .clamp(-1.0, 1.0)
                    .acos();
                if turn < 0.5 {
                    reach / turn.max(0.05).tan()
                } else {
                    0.0
                }
            };
            edges.iter().map(on).fold(0.0, f64::max)
        })
        .sum();
    let loose = (0.05 + 0.8 * reach * bend) * volume.abs()
        + 1.5 * reach * reach * size
        + 0.5 * volume.abs() / length.max(1e-300) * runs_out;
    Some((volume, loose))
}

/// What an edge is: its curve, the faces beside it, whether it is hollow (or smooth: a seam,
/// or two pieces of one surface), its length against `size`, and how many edges meet at its ends.
fn kind(part: &Part, edge: usize, size: f64) -> String {
    use nurbix_brep::{Curve, Surface};
    let edges = part.edges();
    let e = &edges[edge];
    let curve = match &e.curve {
        Curve::Line { .. } => "line",
        Curve::Circle { .. } => "circle",
        Curve::Ellipse { .. } => "ellipse",
        _ => "curve",
    };
    let mut beside = Vec::new();
    for f in &part.faces {
        for c in f.loops.iter().flat_map(|l| &l.coedges) {
            if std::sync::Arc::ptr_eq(&c.edge, e) {
                beside.push((f, c.forward));
            }
        }
    }
    let name = |s: &Surface| match s {
        Surface::Plane(_) => "plane",
        Surface::Cylinder { .. } => "cylinder",
        Surface::Cone { .. } => "cone",
        Surface::Sphere { .. } => "sphere",
        _ => "other",
    };
    let [(f1, w1), (f2, _)] = beside[..] else {
        return format!("{curve} of {} faces", beside.len());
    };
    let pts = e.polyline(1e-3 * size);
    let normal = |f: &nurbix_brep::Face, p: Vec3| {
        let (u, v) = f.surface.inverse(p, None);
        f.surface.normal(u, v) * if f.same_sense { 1.0 } else { -1.0 }
    };
    let k = pts.len() / 2;
    let (a, b) = (pts[k - 1], pts[k]);
    let mid = (a + b) * 0.5;
    let (n1, n2) = (normal(f1, mid), normal(f2, mid));
    if std::ptr::eq(f1, f2) || n1.dot(n2) > 1.0 - 1e-6 {
        return "smooth".into();
    }
    let t = if w1 { b - a } else { a - b };
    let hollow = n1.cross(t).dot(n2) > 0.0;
    let mut two = [name(&f1.surface), name(&f2.surface)];
    two.sort_unstable();
    let length: f64 = pts.windows(2).map(|w| (w[1] - w[0]).length()).sum();
    let at = |p: Vec3| {
        let near = |q: Vec3| (q - p).length() < 1e-6;
        edges
            .iter()
            .filter(|e| near(e.start) || near(e.end))
            .count()
    };
    let ends = match (e.end - e.start).length() < 1e-9 {
        true => "closed".into(),
        false => format!("ends {} {}", at(e.start), at(e.end)),
    };
    let hollow = if hollow { "hollow" } else { "sharp" };
    let long = if length < 3.0 * size { "short " } else { "" };
    format!("{long}{hollow} {curve} {}/{} {ends}", two[0], two[1])
}

/// The ball of radius `size` that rolls along `edge`, at the edge's point `q` (going along `t`
/// there): whether it touches both of the edge's faces themselves, and nothing holds it off.
/// Near an end that runs out on a face narrower than the round it touches one of them only, or
/// where that face would go on: the round has its section there too, as anywhere.
fn held(part: &Part, solid: &Tree, edge: &Edge, size: f64, q: Vec3, t: Vec3) -> bool {
    let beside = |f: &&Face| {
        let mut rims = f.loops.iter().flat_map(|l| &l.coedges);
        rims.any(|c| std::ptr::eq(&*c.edge, edge))
    };
    let [f, g] = part.faces.iter().filter(beside).collect::<Vec<_>>()[..] else {
        return true;
    };
    let foot = |f: &Face, p: Vec3| {
        let (u, v) = f.surface.inverse(p, None);
        let n = f.surface.normal(u, v) * if f.same_sense { 1.0 } else { -1.0 };
        (f.surface.point(u, v), n)
    };
    [-1.0, 1.0].into_iter().any(|side| {
        // (from the edge's point: the place in its plane as far from both faces, inside or out)
        let mut c = q;
        for _ in 0..30 {
            let ((a, n), (b, m)) = (foot(f, c), foot(g, c));
            let det = n.cross(m).dot(t);
            if det.abs() < 1e-6 {
                return false;
            }
            let (x, y, z) = (
                side * size - (c - a).dot(n),
                side * size - (c - b).dot(m),
                (q - c).dot(t),
            );
            c += (m.cross(t) * x + t.cross(n) * y + n.cross(m) * z) / det;
        }
        let free = |p: Vec3| solid.near(p, 0.0, f64::MAX)[0].0;
        let feet = [foot(f, c).0, foot(g, c).0];
        solid.inside(c) == (side < 0.0)
            && free(c) > 0.97 * size
            && feet.iter().all(|p| free(*p) < 0.02 * size)
    })
}

/// Places by the edge `edge` of `part` that `round`, the same with that edge rounded by `size`,
/// has changed though a ball of that radius reaches them: such a ball inside the solid holds what
/// it touches, and one outside keeps what it touches free. By the meshes alone, but where `known`
/// says that a place is changed rightly.
fn overdone(
    part: &Part,
    round: &Part,
    edge: &Edge,
    size: f64,
    seed: u64,
    known: &dyn Fn(Vec3) -> bool,
) -> Vec<String> {
    let mut fine = nurbix_brep::TessParams::for_part(part);
    fine.deflection = fine.deflection.min(0.01 * size);
    let mesh = |p: &Part| nurbix_brep::tessellate_part(p, &fine).0;
    let (old, new) = (mesh(part), mesh(round));
    let (old, new) = (Tree::new(&old), Tree::new(&new));
    let mut r = Rng(seed ^ 0xba11);
    let mut unit = || (r.next() >> 11) as f64 / (1u64 << 53) as f64;
    let ball = |unit: &mut dyn FnMut() -> f64| loop {
        let v = Vec3::new(unit(), unit(), unit()) * 2.0 - Vec3::new(1.0, 1.0, 1.0);
        if v.length() < 1.0 && v.length() > 1e-3 {
            return v;
        }
    };
    let (a, b) = edge.range();
    // (past the edge's ends a round stops at the faces there, whatever is behind them)
    let line = edge.polyline(0.01 * size);
    let closed = (edge.start - edge.end).length() < 1e-9;
    let beside = |c: Vec3| {
        let ends = [line[0], line[line.len() - 1]];
        let near = line.windows(2).map(|w| {
            let d = w[1] - w[0];
            let t = ((c - w[0]).dot(d) / d.dot(d).max(1e-300)).clamp(0.0, 1.0);
            let q = w[0] + d * t;
            ((c - q).length(), q)
        });
        let (_, q) = near.min_by(|a, b| a.0.total_cmp(&b.0)).unwrap();
        closed || ends.iter().all(|e| (q - *e).length() > 0.02 * size)
    };
    let mut out = Vec::new();
    for _ in 0..1500 {
        let p = edge
            .curve
            .point(a + (b - a) * (1.2 * unit() - 0.1).clamp(0.0, 1.0));
        let p = p + ball(&mut unit) * (1.5 * size);
        let inside = old.inside(p);
        // (right at a face the meshes tell nothing)
        let far = |t: &Tree| t.near(p, 0.0, f64::MAX)[0].0 > 0.03 * size;
        if inside == new.inside(p) || !far(&old) || !far(&new) {
            continue;
        }
        // a ball round `p` as clear of the solid's faces as can be
        let room = |c: Vec3| {
            let (d, _, q) = old.near(c, 0.0, f64::MAX)[0];
            (d, c - q)
        };
        let fits = (0..12).any(|_| {
            let mut c = p + ball(&mut unit) * (0.9 * size);
            if old.inside(c) != inside {
                return false;
            }
            for k in 0..40 {
                let (d, away) = room(c);
                if d > 0.985 * size {
                    return old.inside(c) == inside && beside(c);
                }
                c += away * (0.3 * size / (1.0 + 0.1 * k as f64) / d.max(1e-9));
                let off = c - p;
                if off.length() > 0.95 * size {
                    c = p + off * (0.95 * size / off.length());
                }
            }
            false
        });
        let along = || {
            let near = line.windows(2).map(|w| {
                let d = w[1] - w[0];
                let t = ((p - w[0]).dot(d) / d.dot(d).max(1e-300)).clamp(0.0, 1.0);
                let q = w[0] + d * t;
                ((p - q).length(), q, d / d.length().max(1e-300))
            });
            let (_, q, t) = near.min_by(|a, b| a.0.total_cmp(&b.0)).unwrap();
            held(part, &old, edge, size, q, t)
        };
        if fits && along() && !known(p) {
            let what = if inside { "cut away" } else { "filled in" };
            out.push(format!("{p:?} is {what}, and a ball reaches it"));
        }
    }
    out
}

/// Several edges of a solid rounded and chamfered in one step: all sharp ones of a face, or a few
/// picked anywhere. What each takes when it is made alone is taken, and nothing else is.
fn several(seed: u64, scale: f64) -> Found {
    let Some((part, name)) = solid(seed, scale) else {
        return Found::default();
    };
    let mut f = Found::default();
    let mut r = Rng(seed ^ 0x5e7e);
    let count = part.edges().len();
    for turn in 0..3 {
        let size = scale * [0.5, 1.0, 2.0][r.below(3) as usize];
        let picks = match turn {
            0 => sharp_edges_of(&part, r.below(part.faces.len() as u64) as usize),
            _ => (0..2 + r.below(4))
                .map(|_| r.below(count as u64) as usize)
                .collect(),
        };
        for chamfer in [false, true] {
            f.several(&part, &name, seed, &picks, size, chamfer);
        }
    }
    f
}

impl Found {
    fn several(
        &mut self,
        part: &Part,
        name: &str,
        seed: u64,
        picks: &[usize],
        size: f64,
        chamfer: bool,
    ) {
        let edges = part.edges();
        let kind = if chamfer { "chamfer" } else { "round" };
        let what = format!("{seed} ({name}) {kind} {size} of edges {picks:?}");
        if std::env::var_os("NURBIX_FILLET_TRACE").is_some() {
            eprintln!("TRY {what}");
        }
        let one = |e: usize| fillet_chain(part, e, size, chamfer);
        // (smooth edges have nothing to round and are passed over)
        let sharp: Vec<usize> = (0..part.faces.len())
            .flat_map(|k| sharp_edges_of(part, k))
            .collect();
        let picks: Vec<usize> = picks
            .iter()
            .copied()
            .filter(|e| sharp.contains(e))
            .collect();
        let alone: Vec<Part> = picks.iter().filter_map(|e| one(*e).ok()).collect();
        let t = Instant::now();
        let made = match chamfer {
            true => chamfer_edges(part, &picks, size),
            false => fillet_edges(part, &picks, size),
        };
        self.times.push((t.elapsed().as_secs_f64(), what.clone()));
        let made = match made {
            Ok(p) => p,
            Err(why) => {
                // (each can be made, all together not)
                let each = alone.len() == picks.len();
                let why = format!("{}{why}", if each { "each alone can: " } else { "" });
                if std::env::var_os("NURBIX_FILLET_TRACE").is_some() {
                    eprintln!("NO {why}");
                }
                self.refused.entry(why).or_default().push(what);
                return;
            }
        };
        self.done += 1;
        if let Err(why) = measure(&made) {
            self.wrong.push(format!("{what}: {why}"));
            return;
        }
        if alone.len() < picks.len() || picks.is_empty() {
            return;
        }
        let whole = measure(part).map_or(0.0, |m| m.0);
        let more: Vec<bool> = (alone.iter())
            .map(|p| measure(p).map_or(0.0, |m| m.0) > whole)
            .collect();
        // (fills and cuts take from each other where they meet)
        let one_kind = more.iter().all(|m| *m == more[0]);
        let mut fine = nurbix_brep::TessParams::for_part(part);
        fine.deflection = fine.deflection.min(0.01 * size);
        let tree = |p: &Part| Tree::new(&nurbix_brep::tessellate_part(p, &fine).0);
        let (old, new) = (tree(part), tree(&made));
        let alone: Vec<Tree> = alone.iter().map(tree).collect();
        // (where the rims of a pocket meet, what is taken lies in a mitre beyond both)
        let mitred = |p: Vec3| {
            let out = |e: &Edge| {
                // (the way the edge itself ends, not the way from its other end: it may be bent)
                let (a, b) = e.range();
                let ends = [(a, -1.0), (b, 1.0)];
                let mut out = ends.into_iter().map(|(t, to)| {
                    let d = e.curve.tangent(t) * to;
                    (e.curve.point(t), d / d.length())
                });
                out.find(|(v, d)| (p - *v).dot(*d) > 0.0 && (p - *v).length() < 3.0 * size)
            };
            let over = picks.iter().filter_map(|&e| out(&edges[e]));
            let over: Vec<(Vec3, Vec3)> = over.collect();
            (over.iter().enumerate()).any(|(i, (v, _))| {
                let mut others = over[..i].iter();
                others.any(|(w, _)| (*v - *w).length() < 1e-6)
            })
        };
        let mut r = Rng(seed ^ 0xa11);
        let mut any = || (r.next() >> 11) as f64 / (1u64 << 53) as f64;
        let mut off = Vec::new();
        for e in picks.iter().map(|e| &edges[*e]) {
            let (a, b) = e.range();
            for _ in 0..800 {
                let v = Vec3::new(any(), any(), any()) * 2.0 - Vec3::new(1.0, 1.0, 1.0);
                let p = e.curve.point(a + (b - a) * any()) + v * (1.3 * size);
                let far = |t: &Tree| t.near(p, 0.0, f64::MAX)[0].0 > 0.03 * size;
                if !far(&old) || !far(&new) || !alone.iter().all(far) {
                    continue;
                }
                let was = old.inside(p);
                let taken = alone.iter().any(|t| t.inside(p) != was);
                let is = new.inside(p) != was;
                if taken && !is && one_kind {
                    off.push(format!("{p:?} is left, which one of them alone takes"));
                }
                if is && !taken && chamfer && one_kind && !mitred(p) {
                    off.push(format!("{p:?} is taken, which none of them alone takes"));
                }
            }
        }
        if !chamfer {
            // (what the round of another edge alone takes or fills in is right there too: a ball
            // on a rim leans over it, and reaches further into a hollow corner at the rim's end)
            for (k, &e) in picks.iter().enumerate() {
                let known = |p: Vec3| {
                    let mut others = alone.iter().enumerate().filter(|(j, _)| *j != k);
                    others.any(|(_, t)| t.inside(p) != old.inside(p))
                };
                off.extend(overdone(part, &made, &edges[e], size, seed, &known));
            }
        }
        if let Some(first) = off.first() {
            if std::env::var_os("NURBIX_FILLET_TRACE").is_some() {
                off.iter().take(30).for_each(|x| eprintln!("  {x}"));
            }
            self.wrong
                .push(format!("{what}: {} places, {first}", off.len()));
        }
    }
}

/// [`rounds`] of the solid once one of its edges is rounded, each edge with those it runs on
/// smoothly in.
fn rerounds(seed: u64, scale: f64) -> Found {
    let Some((part, name)) = solid(seed, scale) else {
        return Found::default();
    };
    let mut r = Rng(seed ^ 0x5eed);
    for _ in 0..12 {
        let e = r.below(part.edges().len() as u64) as usize;
        let size = scale * [1.0, 2.0, 3.0][r.below(3) as usize];
        if let Ok(p) = fillet_edge(&part, e, size, false) {
            if measure(&p).is_ok() {
                let name = format!("{name}, round {size} of edge {e}");
                return tries(seed, scale, &p, &name, true);
            }
        }
    }
    Found::default()
}

/// Every edge of a solid rounded at once.
fn every(seed: u64, scale: f64) -> Found {
    let mut f = Found::default();
    if let Some((part, name)) = solid(seed, scale) {
        let all: Vec<usize> = (0..part.edges().len()).collect();
        for size in [0.5, 1.0, 2.0] {
            f.several(&part, &name, seed, &all, scale * size, false);
        }
    }
    f
}

/// Rounds made anew with the faces' curvature running on into them: closed, a little nearer to
/// the edge than the ball's round, and of the faces' curvature where they meet them.
fn smooth(seed: u64, scale: f64) -> Found {
    let mut f = Found::default();
    let Some((part, name)) = solid(seed, scale) else {
        return f;
    };
    let whole = match measure(&part) {
        Ok(m) => m.0,
        Err(_) => return f,
    };
    let mut r = Rng(seed);
    for _ in 0..4 {
        let e = r.below(part.edges().len() as u64) as usize;
        let size = scale * [0.5, 1.0, 2.0][r.below(3) as usize];
        let what = format!(
            "{seed} ({name}) round {size} of edge {e} [{}]",
            kind(&part, e, size)
        );
        let Ok(ball) = fillet_chain(&part, e, size, false) else {
            continue;
        };
        if std::env::var_os("NURBIX_FILLET_TRACE").is_some() {
            eprintln!("TRY {what}");
        }
        let t = Instant::now();
        let made = nurbix_brep::smooth_rounds(&part, &ball, size);
        f.times.push((t.elapsed().as_secs_f64(), what.clone()));
        match made {
            Err(why) => {
                if std::env::var_os("NURBIX_FILLET_TRACE").is_some() {
                    eprintln!("NO {why}");
                }
                f.refused.entry(why.to_string()).or_default().push(what);
            }
            Ok(p) => {
                f.done += 1;
                f.wrong.extend(
                    unsmooth(&part, &ball, &p, whole, size).map(|w| format!("{what}: {w}")),
                );
            }
        }
    }
    f
}

/// Several edges of a solid rounded in one step, the faces' curvature running on into them.
fn smooths(seed: u64, scale: f64) -> Found {
    let mut f = Found::default();
    let Some((part, name)) = solid(seed, scale) else {
        return f;
    };
    let mut r = Rng(seed ^ 0x5e7e);
    let count = part.edges().len() as u64;
    for turn in 0..4 {
        let size = scale * [0.5, 1.0, 2.0][r.below(3) as usize];
        let picks: Vec<usize> = match turn {
            0 => sharp_edges_of(&part, r.below(part.faces.len() as u64) as usize),
            1 => (0..count as usize).collect(),
            _ => (0..2 + r.below(4))
                .map(|_| r.below(count) as usize)
                .collect(),
        };
        let what = format!("{seed} ({name}) round {size} of edges {picks:?}");
        let Ok(ball) = fillet_edges(&part, &picks, size) else {
            continue;
        };
        // (what is wrong with the ball's rounds is told by `several`)
        if measure(&ball).is_err() {
            continue;
        }
        let t = Instant::now();
        let made = nurbix_brep::smooth_rounds(&part, &ball, size);
        f.times.push((t.elapsed().as_secs_f64(), what.clone()));
        match made {
            Err(why) => f.refused.entry(why.to_string()).or_default().push(what),
            Ok(p) => {
                f.done += 1;
                // (some edges are filled and some cut: the volume tells nothing)
                let wrong = unsmooth(&part, &ball, &p, f64::NAN, size);
                f.wrong.extend(wrong.map(|w| format!("{what}: {w}")));
            }
        }
    }
    f
}

/// What is wrong with `made`, the ball's round `ball` of an edge of `part` (of volume `whole`)
/// with its curvature running on.
fn unsmooth(part: &Part, ball: &Part, made: &Part, whole: f64, size: f64) -> Option<String> {
    let v = match measure(made) {
        Err(why) => return Some(why),
        Ok((v, _)) => v,
    };
    let round = measure(ball).ok()?.0;
    // (between square faces the section takes 0.77 of what the arc does, and less than all and
    // more than half of it at any angle)
    let left = (v - whole) / (round - whole);
    let slack = 2e-5 * whole / (round - whole).abs();
    if left > 1.0 + slack || left < 0.5 - slack {
        return Some(format!(
            "changes the volume by {left:.3} of what the ball does"
        ));
    }
    let new = |f: &Face| {
        !part
            .faces
            .iter()
            .any(|g| format!("{:?}", g.surface) == format!("{:?}", f.surface))
    };
    let news: Vec<bool> = made.faces.iter().map(new).collect();
    let edges = made.edges();
    let beside = |i: usize| {
        let on = |f: &Face| {
            (f.loops.iter().flat_map(|l| &l.coedges)).any(|c| Arc::ptr_eq(&c.edge, &edges[i]))
        };
        (0..made.faces.len())
            .filter(|&f| on(&made.faces[f]) && news[f])
            .count()
    };
    for (i, j) in nurbix_brep::continuity::joins(made, 5.0) {
        let r = j.report;
        // (a border between the strip and a face of the part; the curvatures against the ball's)
        let bent = r.curvature * size;
        if beside(i) == 1
            && (r.gap > 1e-3 * size || r.angle_deg > 0.1 || bent > 0.02 && r.curvature > 0.02)
        {
            return Some(format!(
                "edge {i}: gap {:.1e}, {:.3} degrees, curvature {:.3} apart at {:?}",
                r.gap, r.angle_deg, r.curvature, j.worst[2]
            ));
        }
    }
    None
}

fn rounds(seed: u64, scale: f64) -> Found {
    match solid(seed, scale) {
        Some((part, name)) => tries(seed, scale, &part, &name, false),
        None => Found::default(),
    }
}

/// Writes out an edge and its faces.
fn tell(part: &Part, e: &Arc<Edge>) {
    eprintln!("  edge {:?} .. {:?} on {:?}", e.start, e.end, e.curve);
    for f in &part.faces {
        let mut rims = f.loops.iter().flat_map(|l| &l.coedges);
        if rims.any(|c| Arc::ptr_eq(&c.edge, e)) {
            eprintln!("    face {:?}", f.surface);
            for c in f.loops.iter().flat_map(|l| &l.coedges) {
                let kind = std::mem::discriminant(&c.edge.curve);
                eprintln!("      {kind:?} {:?} .. {:?}", c.edge.start, c.edge.end);
            }
        }
    }
}

/// Where the chamfer of `chain` in `made` takes off or fills in what it should not, or leaves
/// what it should take: a place by the edge belongs to it when, in the section square to the
/// edge there, it lies between the edge and the line through the two points of the faces that
/// are `size` away from it.
fn misbevelled(part: &Part, made: &Part, chain: &[&Edge], size: f64, seed: u64) -> Vec<String> {
    let mut fine = nurbix_brep::TessParams::for_part(part);
    fine.deflection = fine.deflection.min(0.01 * size);
    let mesh = |p: &Part| nurbix_brep::tessellate_part(p, &fine).0;
    let (old, new) = (mesh(part), mesh(made));
    let (old, new) = (Tree::new(&old), Tree::new(&new));
    let unit = |v: Vec3| v * (1.0 / v.length().max(1e-300));
    struct Link<'a> {
        line: Vec<Vec3>,
        faces: Vec<(&'a Face, bool)>,
    }
    let links: Vec<Link> = chain
        .iter()
        .map(|e| {
            let uses = part.faces.iter().flat_map(|f| {
                let all = f.loops.iter().flat_map(|l| &l.coedges);
                all.filter(|c| std::ptr::eq(&*c.edge, *e))
                    .map(move |c| (f, c.forward))
            });
            Link {
                line: e.polyline(1e-3 * size),
                faces: uses.collect(),
            }
        })
        .collect();
    let foot = |l: &Link, p: Vec3| {
        let near = l.line.windows(2).enumerate().map(|(i, w)| {
            let d = w[1] - w[0];
            let t = ((p - w[0]).dot(d) / d.dot(d).max(1e-300)).clamp(0.0, 1.0);
            let q = w[0] + d * t;
            ((p - q).length(), i, q, unit(d))
        });
        near.min_by(|a, b| a.0.total_cmp(&b.0)).unwrap()
    };
    // how deep in the chamfer's section a place is (below 0: outside), whether it is a cut, and
    // whether the section's two points lie on the solid itself (not under a wall beside a face
    // narrower than the chamfer, which stays standing)
    let depth = |l: &Link, p: Vec3| -> Option<(f64, bool, bool)> {
        let (_, _, e, t) = foot(l, p);
        let p = p - t * (p - e).dot(t);
        let [(f1, w1), (f2, w2)] = l.faces[..] else {
            return None;
        };
        let side = |f: &Face, with: bool| {
            let (u, v) = f.surface.inverse(e, None);
            let n = f.surface.normal(u, v) * if f.same_sense { 1.0 } else { -1.0 };
            let into = unit(n.cross(if with { t } else { t * -1.0 }));
            let mut x = e + into * size;
            for _ in 0..60 {
                let (u, v) = f.surface.inverse(x, None);
                let d = f.surface.point(u, v) - e;
                x = e + unit(d - t * d.dot(t)) * size;
            }
            (x, n, into)
        };
        let ((a, _, d1), (b, n2, _)) = (side(f1, w1), side(f2, w2));
        let along = unit(b - a);
        let up = (e - a) - along * (e - a).dot(along);
        // (a flat edge has no section to speak of)
        if up.length() < 0.05 * size {
            return None;
        }
        let q = p - a;
        let across = q.dot(along);
        let deep = q
            .dot(unit(up))
            .min(across + 0.05 * size)
            .min((b - a).length() - across + 0.05 * size);
        let bare = |x: Vec3| old.near(x, 0.0, f64::MAX)[0].0 < 0.02 * size;
        Some((deep, d1.dot(n2) < 0.0, bare(a) && bare(b)))
    };
    // the chain's open ends, and whether the two faces run into each other there, or another
    // edge goes off along the chain's own (the chamfer may taper off to such an end)
    let all = part.edges();
    let tapers = |l: &Link, v: Vec3| {
        let normal = |f: &Face| {
            let (a, b) = f.surface.inverse(v, None);
            f.surface.normal(a, b) * if f.same_sense { 1.0 } else { -1.0 }
        };
        let fades = l.faces.len() == 2 && normal(l.faces[0].0).dot(normal(l.faces[1].0)) > 0.998;
        let from = |line: &[Vec3]| {
            let n = line.len();
            match (line[0] - v).length() < (line[n - 1] - v).length() {
                true => unit(line[1] - line[0]),
                false => unit(line[n - 2] - line[n - 1]),
            }
        };
        let near = |x: Vec3| (x - v).length() < 1e-6;
        let others = (all.iter()).filter(|o| near(o.start) || near(o.end));
        let along = |o: &Arc<Edge>| from(&o.polyline(1e-3 * size)).dot(from(&l.line));
        fades || others.filter(|o| along(o).abs() > 0.998).count() > 1
    };
    let ends = |l: &Link| [l.line[0], l.line[l.line.len() - 1]];
    let open: Vec<(Vec3, bool)> = links
        .iter()
        .flat_map(|l| ends(l).map(|v| (l, v)))
        .filter(|(_, v)| {
            let at = |l: &Link| {
                (ends(l).iter())
                    .filter(|x| (**x - *v).length() < 1e-6)
                    .count()
            };
            links.iter().map(at).sum::<usize>() == 1
        })
        .map(|(l, v)| (v, tapers(l, v)))
        .collect();
    let steps = links.iter().flat_map(|l| l.line.windows(2));
    let whole: f64 = steps.map(|w| (w[1] - w[0]).length()).sum();
    let mut r = Rng(seed ^ 0xbe7e1);
    let mut any = || (r.next() >> 11) as f64 / (1u64 << 53) as f64;
    let mut out = Vec::new();
    for l in &links {
        for _ in 0..1500 {
            let i = ((any() * l.line.len() as f64) as usize).min(l.line.len() - 1);
            let off = Vec3::new(any(), any(), any()) * 2.0 - Vec3::new(1.0, 1.0, 1.0);
            let p = l.line[i] + off * (1.3 * size);
            let far = |t: &Tree| t.near(p, 0.0, f64::MAX)[0].0 > 0.03 * size;
            if !far(&old) || !far(&new) {
                continue;
            }
            let (was, is) = (old.inside(p), new.inside(p));
            // (in the sections of the edges near it)
            let away: Vec<f64> = links.iter().map(|l| foot(l, p).0).collect();
            let near: Vec<usize> = (0..links.len()).filter(|&i| away[i] < 4.0 * size).collect();
            let known: Option<Vec<(f64, bool, bool)>> =
                near.iter().map(|&i| depth(&links[i], p)).collect();
            let Some(known) = known else {
                continue;
            };
            if was != is {
                if !known
                    .iter()
                    .any(|(d, cut, _)| *cut == was && *d > -0.05 * size)
                {
                    let what = if was { "cut away" } else { "filled in" };
                    out.push(format!("{p:?} is {what}, outside the chamfer"));
                }
                continue;
            }
            // (at the chain's ends the chamfer may taper off, or stop at a slanted face)
            let nearest = (0..near.len()).min_by(|a, b| away[near[*a]].total_cmp(&away[near[*b]]));
            let Some(i) = nearest else {
                continue;
            };
            let (at, (d, cut, bare)) = (near[i], known[i]);
            let e = foot(&links[at], p).2;
            let ends = |tapers: bool| match tapers {
                true => (8.0 * size).max(0.06 * whole),
                false => 2.0 * size,
            };
            let clear = (open.iter()).all(|(v, tapers)| (e - *v).length() > ends(*tapers));
            // (between the two faces, not in a wall across a narrow gap)
            let between = links[at].faces.iter().all(|(f, _)| {
                let (u, v) = f.surface.inverse(p, None);
                let n = f.surface.normal(u, v) * if f.same_sense { 1.0 } else { -1.0 };
                ((p - f.surface.point(u, v)).dot(n) < 0.0) == cut
            });
            let clear = clear && between && bare;
            if clear && was == cut && d > 0.05 * size && (p - e).length() < 0.95 * size {
                let what = if was { "left" } else { "left open" };
                out.push(format!("{p:?} is {what}, inside the chamfer"));
            }
        }
    }
    out
}

/// Three edges of `part` rounded and chamfered, each by itself or (`chain`) with those it runs
/// on smoothly in.
fn tries(seed: u64, scale: f64, part: &Part, name: &str, chain: bool) -> Found {
    let mut f = Found::default();
    let whole = match measure(part) {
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
        let along = match chain {
            true => nurbix_brep::tangent_chain(part, e),
            false => vec![e],
        };
        let mut change = [0.0; 2];
        for (k, chamfer) in [false, true].into_iter().enumerate() {
            let what = format!(
                "{seed} ({name}) {} {size} of edge {e} [{}{}]",
                if chamfer { "chamfer" } else { "round" },
                kind(part, e, size),
                if along.len() > 1 {
                    format!(" chain {}", along.len())
                } else {
                    String::new()
                }
            );
            if std::env::var_os("NURBIX_FILLET_TRACE").is_some() {
                eprintln!("TRY {what}");
            }
            let t = Instant::now();
            let made = match chain {
                true => fillet_chain(part, e, size, chamfer),
                false => fillet_edge(part, e, size, chamfer),
            };
            f.times.push((t.elapsed().as_secs_f64(), what.clone()));
            match made {
                Err(why) => {
                    if std::env::var_os("NURBIX_FILLET_TRACE").is_some() {
                        eprintln!("NO {why}");
                    }
                    f.refused.entry(why.to_string()).or_default().push(what);
                }
                Ok(p) => {
                    f.done += 1;
                    match measure(&p) {
                        Err(why) => f.wrong.push(format!("{what}: {why}")),
                        Ok((v, _)) => {
                            change[k] = v - whole;
                            let off = match chamfer {
                                true => {
                                    let picked: Vec<&Edge> =
                                        along.iter().map(|e| &*edges[*e]).collect();
                                    misbevelled(part, &p, &picked, size, seed)
                                }
                                false => (along.iter())
                                    .flat_map(|e| {
                                        overdone(part, &p, &edges[*e], size, seed, &|_| false)
                                    })
                                    .collect(),
                            };
                            if let Some(first) = off.first() {
                                if std::env::var_os("NURBIX_FILLET_TRACE").is_some() {
                                    along.iter().for_each(|e| tell(part, &edges[*e]));
                                    off.iter().for_each(|x| eprintln!("  {x}"));
                                }
                                f.wrong
                                    .push(format!("{what}: {} places, {first}", off.len()));
                            }
                            let of = |e: &usize| expected(part, *e, size, chamfer);
                            let Some(all) = along.iter().map(of).collect::<Option<Vec<_>>>() else {
                                continue;
                            };
                            let want: f64 = all.iter().map(|x| x.0).sum();
                            let loose: f64 = all.iter().map(|x| x.1).sum();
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
        // both or neither fill the edge in (by more than the meshes measured are off)
        let seen = change.iter().all(|c| c.abs() > 1e-5 * whole);
        if seen && change[0] * change[1] < 0.0 {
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
    let Some((part, name, bodies)) = thrown(seed, scale) else {
        return f;
    };
    let Ok((whole, area)) = measure(&part) else {
        f.wrong.push(format!("{seed} ({name}) itself"));
        return f;
    };
    let mut r = Rng(seed);
    let t = scale * [0.5, 1.0][r.below(2) as usize];
    let face = r.below(part.faces.len() as u64) as usize;
    let flat = matches!(part.faces[face].surface, Surface::Plane { .. });
    for open in [vec![], if flat { vec![face] } else { vec![] }] {
        let what = format!("{seed} ({name}) shell {t} open {open:?}");
        let clock = Instant::now();
        let made = shell_body(&part, t, &open);
        f.times.push((clock.elapsed().as_secs_f64(), what.clone()));
        match made {
            Err(why) => f.refused.entry(why.to_string()).or_default().push(what),
            Ok(p) => {
                f.done += 1;
                let meshed = |x: &Face| matches!(x.surface, Surface::Mesh(_));
                if p.faces.iter().any(meshed) {
                    f.meshed.push(what.clone());
                }
                match measure(&p) {
                    Err(why) => f.wrong.push(format!("{what}: {why}")),
                    Ok((v, _)) => {
                        // (triangles are only about right)
                        let rough = p.faces.iter().any(meshed);
                        let off = match rough {
                            true => Vec::new(),
                            false => misplaced(&part, &p, t, &open, seed),
                        };
                        if let Some(first) = off.first() {
                            f.wrong
                                .push(format!("{what}: {} places, {first}", off.len()));
                        }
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
                        let from = |k: usize| made_by(&bodies, &part, k, scale);
                        let gone = open.first().map(|k| from(*k));
                        // (a face cut in two, the other half of which has its wall)
                        let half = open.first().is_some_and(|k| {
                            let mut flat = (0..part.faces.len()).filter(|f| f != k);
                            flat.any(|f| from(f) == from(*k))
                        });
                        if gone == Some(None) {
                            f.wrong.push(format!("{what}: whose face is open?"));
                        } else if !half && !p.faces.iter().any(meshed) {
                            let gone = gone.flatten();
                            let want = cavity(&bodies, t / scale, gone) * scale.powi(3);
                            if (whole - v - want).abs() > 1e-3 * want {
                                let got = whole - v;
                                f.wrong
                                    .push(format!("{what}: a cavity of {got:.3}, not {want:.3}"));
                            }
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

/// Shells of the solid once two of its edges are rounded, closed and with an open face: closed
/// solids with walls of about the right volume.
fn rounded(seed: u64, scale: f64) -> Found {
    shells_once_rounded(seed, scale, false)
}

/// The same with each edge rounded together with those that run on smoothly from it, as the
/// program does.
fn chained(seed: u64, scale: f64) -> Found {
    shells_once_rounded(seed, scale, true)
}

fn shells_once_rounded(seed: u64, scale: f64, chains: bool) -> Found {
    let mut f = Found::default();
    let Some((mut part, mut name)) = solid(seed, scale) else {
        return f;
    };
    let mut r = Rng(seed);
    let mut left = 2;
    for _ in 0..12 {
        let e = r.below(part.edges().len() as u64) as usize;
        let size = scale * [1.0, 2.0, 3.0][r.below(3) as usize];
        if left == 0 {
            break;
        }
        let torus = |p: &Part| {
            let ring = |f: &&Face| matches!(f.surface, Surface::Torus { .. });
            p.faces.iter().filter(ring).count()
        };
        // (one round edge at least, if any will do)
        let made = if chains {
            fillet_chain(&part, e, size, false)
        } else {
            fillet_edge(&part, e, size, false)
        };
        if let Ok(p) = made {
            if measure(&p).is_ok() && (left == 1 || torus(&p) > torus(&part)) {
                name += &format!(", round {size} of edge {e}");
                (part, left) = (p, left - 1);
            }
        }
    }
    let off = off_its_faces(&part);
    if off > 2e-5 * part.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length()) {
        f.wrong
            .push(format!("{seed} ({name}): an edge {off:.5} off its face"));
    }
    let t = scale * [0.5, 1.0][r.below(2) as usize];
    let flat = |k: &usize| matches!(part.faces[*k].surface, Surface::Plane { .. });
    let flat: Vec<usize> = (0..part.faces.len()).filter(flat).collect();
    let face = flat[r.below(flat.len() as u64) as usize];
    shell_it(&mut f, &part, &format!("{seed} ({name})"), t, face, seed);
    f
}

/// `part` hollowed to walls of `t`, closed and with `face` open, looked at in `f`.
fn shell_it(f: &mut Found, part: &Part, name: &str, t: f64, face: usize, seed: u64) {
    let Ok((whole, area)) = measure(part) else {
        return;
    };
    for open in [vec![], vec![face]] {
        let what = format!("{name} shell {t} open {open:?}");
        let clock = Instant::now();
        let made = shell_body(part, t, &open);
        f.times.push((clock.elapsed().as_secs_f64(), what.clone()));
        match made {
            Err(why) => f.refused.entry(why.to_string()).or_default().push(what),
            Ok(p) => {
                f.done += 1;
                if shell_is_uneven(part, t, &open) {
                    f.uneven.push(what.clone());
                }
                if p.faces
                    .iter()
                    .any(|x| matches!(x.surface, Surface::Mesh(_)))
                {
                    f.meshed.push(what.clone());
                }
                match measure(&p) {
                    Err(why) => f.wrong.push(format!("{what}: {why}")),
                    Ok((v, _)) if open.is_empty() && (v / (area * t) - 1.0).abs() > 0.25 => {
                        f.wrong.push(format!("{what}: volume {v:.3} of {whole:.3}"));
                    }
                    Ok(_) => {
                        let off = misplaced(part, &p, t, &open, seed);
                        if let Some(first) = off.first() {
                            f.wrong
                                .push(format!("{what}: {} places, {first}", off.len()));
                        }
                    }
                }
            }
        }
    }
}

type Check = fn(u64, f64) -> Found;

fn all(check: Check, seeds: Vec<u64>, scale: f64) -> Vec<(Found, f64, u64)> {
    seeds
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
    let check: Check = match p[0] {
        "shells" => shells,
        "rounded" => rounded,
        "chained" => chained,
        "rerounds" => rerounds,
        "several" => several,
        "smooth" => smooth,
        "every" => every,
        "smooths" => smooths,
        _ => rounds,
    };
    let seeds: Vec<u64> = match p[1].split_once("..") {
        Some((from, to)) => (from.parse().unwrap()..to.parse().unwrap()).collect(),
        None => p[1].split(',').map(|s| s.parse().unwrap()).collect(),
    };
    let scale = p.get(2).map_or(1.0, |s| s.parse().unwrap());
    let t = Instant::now();
    let mut found = all(check, seeds, scale);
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
    if std::env::var("NURBIX_STRESS_ALL").is_ok() {
        for (why, what) in &refused {
            what.iter().for_each(|w| println!("NO {why}: {w}"));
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
    for what in found.iter().flat_map(|f| &f.0.meshed) {
        println!("TRIANGLES {what}");
    }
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
    let found = all(check, seeds.collect(), 1.0);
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
                Surface::Torus { minor, .. } => !chamfer && minor == 1.0,
                Surface::Cone { .. } => chamfer,
                _ => false,
            }));
            let (v, _) = measure(&out).unwrap();
            let (want, loose) = expected(&part, edge, 1.0, chamfer).unwrap();
            assert!((v - whole - want).abs() < loose, "{} for {want}", v - whole);
        }
    }
}

/// Chamfers at borders that end where another feature begins, or that run along a curve: a
/// boss's rim cut by a hole, a dimple's edge in a wall, two holes crossing.
#[test]
fn chamfers_of_curved_edges_and_at_corners_are_made() {
    for (seed, edge, size) in [
        (33, 16, 2.0),
        (23, 10, 0.5),
        (9, 10, 1.0),
        (2, 10, 2.0),
        (35, 26, 1.0),
        (62, 19, 1.0),
        (118, 19, 1.0),
        (70, 6, 1.0),
        (187, 6, 1.0),
    ] {
        let (part, name) = solid(seed, 1.0).unwrap();
        let what = format!("{seed} ({name}) edge {edge}: {}", kind(&part, edge, size));
        let volume = measure(&part).unwrap().0;
        let change = [false, true].map(|chamfer| {
            let made = fillet_edge(&part, edge, size, chamfer);
            let made = made.unwrap_or_else(|e| panic!("{what}: {e}"));
            let change = measure(&made).expect(&what).0 - volume;
            if let Some((want, loose)) = expected(&part, edge, size, chamfer) {
                let off = (change - want).abs();
                assert!(off <= loose + 2e-5 * volume, "{what}: {change}, not {want}");
            }
            change
        });
        // Between hollow walls that meet at a narrow angle: the sections worked out by hand.
        let known = match seed {
            62 => Some([-2.0897, -6.783]),
            70 => Some([-1.7926, -2.6213]),
            // (the space no ball of the radius gets into, and the one beyond the chamfer's line in
            // each section, counted at random points to 0.4 %)
            187 => Some([-3.7485, -2.854]),
            _ => None,
        };
        if let Some(known) = known {
            for (got, want) in change.iter().zip(known) {
                assert!((got / want - 1.0).abs() < 0.01, "{what}: {got}, not {want}");
            }
            continue;
        }
        // both fill the edge in or both take it off, by as much as the angle there has them do:
        // the sections are tan(t / 2) - t / 2 and sin(t) / 2 of the size squared, `t` the turn
        // from one face to the other (of flat faces; hollow and round ones
        // have it up to twice as much either way)
        let e = &part.edges()[edge];
        let (ta, tb) = e.range();
        let m = e.curve.point(0.5 * (ta + tb));
        let normals: Vec<Vec3> = part
            .faces
            .iter()
            .filter(|f| {
                let mut all = f.loops.iter().flat_map(|l| &l.coedges);
                all.any(|ce| std::sync::Arc::ptr_eq(&ce.edge, e))
            })
            .map(|f| {
                let (u, v) = f.surface.inverse(m, None);
                f.surface.normal(u, v) * if f.same_sense { 1.0 } else { -1.0 }
            })
            .collect();
        let turn = normals[0].dot(normals[1]).clamp(-1.0, 1.0).acos();
        let want = 0.5 * turn.sin() / ((0.5 * turn).tan() - 0.5 * turn);
        let share = change[1] / change[0];
        assert!(
            (0.5..2.0).contains(&(share / want)),
            "{what}: {change:?}, {share} for {want}"
        );
    }
}

/// Shells of solids whose features overlap by less than a wall, so that the cavity has other
/// faces meeting than the solid: exact, and as large as the cavity put together by hand.
#[test]
fn shells_of_overlapping_features_are_exact() {
    let at =
        |p: Part, x: f64, y: f64, z: f64| p.transformed(&Xform::translation(Vec3::new(x, y, z)));
    let volume = |p: &Part| measure(p).unwrap().0;
    let check = |part: &Part, cavity: &Part| {
        let out = shell_body(part, 1.0, &[]).unwrap();
        let mesh = |f: &Face| matches!(f.surface, Surface::Mesh(_));
        assert!(!out.faces.iter().any(mesh), "left as triangles");
        let (got, want) = (volume(&out), volume(part) - volume(cavity));
        assert!(
            (got - want).abs() < 1e-4 * volume(part),
            "{got}, not {want}"
        );
    };
    // two bosses into each other
    let two = |w: f64, base: f64, thin: f64| {
        let block = at(
            box_part(37.0 - 2.0 * w, 45.0 - 2.0 * w, 19.0 - 2.0 * w),
            w - 18.5,
            w - 22.5,
            w,
        );
        let a = at(cylinder_part(4.0 - thin, 23.0 - w - base), -5.5, -0.5, base);
        let b = at(cylinder_part(6.0 - thin, 22.0 - w - base), -1.5, -1.5, base);
        let first = boolean(&block, &a, BoolOp::Union).unwrap();
        boolean(&first, &b, BoolOp::Union).unwrap()
    };
    check(&two(0.0, 17.0, 0.0), &two(1.0, 15.0, 1.0));
    // a dimple into a pocket
    let holed = |w: f64| {
        let block = at(
            box_part(33.0 - 2.0 * w, 55.0 - 2.0 * w, 24.0 - 2.0 * w),
            w - 16.5,
            w - 27.5,
            w,
        );
        let ball = at(sphere_part(6.5 + w), 3.5, -3.5, 24.0);
        let pocket = at(
            box_part(12.0 + 2.0 * w, 14.0 + 2.0 * w, 24.0),
            -2.5 - w,
            3.5 - w,
            14.0 - w,
        );
        let first = boolean(&block, &ball, BoolOp::Subtract).unwrap();
        boolean(&first, &pocket, BoolOp::Subtract).unwrap()
    };
    check(&holed(0.0), &holed(1.0));
}

/// Two solids that no step may leave open: a boss over a blind hole, the hole tangent to it
/// from inside (a union), and a shell with a face a sliver wide (closed as it is, and to stay
/// so when it is mended for showing).
#[test]
fn touching_walls_stay_closed() {
    let (part, name) = solid(461, 1.0).unwrap();
    let (v, _) = measure(&part).expect(&name);
    let round = std::f64::consts::PI * (25.0 * 10.0 - 9.0 * 5.0);
    let want = 33.0 * 50.0 * 28.0 + round;
    assert!((v - want).abs() < 1e-6 * want, "{name}: {v}, not {want}");
    let (part, name) = solid(485, 1.0).unwrap();
    measure(&shell_body(&part, 1.0, &[1]).unwrap()).expect(&name);
}

/// Shells of solids with a cone or a ball cut by another feature, or run into one: exact, and
/// as large as the moved faces make them. The cavity is (the block and what stands on it) less
/// the hollow, each moved by the wall, and its volume the sum of its chords along y.
#[test]
fn shells_of_cut_cones_and_balls_are_exact() {
    type Chord = Option<(f64, f64)>;
    let round = |r2: f64, x: f64, y: f64| -> Chord {
        let h = r2 - x * x;
        (h > 0.0).then(|| (y - h.sqrt(), y + h.sqrt()))
    };
    let common = |a: Chord, b: Chord| -> Chord {
        let ((a, b), (c, d)) = a.zip(b)?;
        (a.max(c) < b.min(d)).then(|| (a.max(c), b.min(d)))
    };
    let long = |a: Chord| a.map_or(0.0, |(a, b)| b - a);
    let both = |a: Chord, b: Chord| long(a) + long(b) - long(common(a, b));
    let sum = |t: f64, w: [f64; 3], top: f64, chords: &dyn Fn(f64, f64) -> [Chord; 2]| {
        let [a, b, c] = w;
        let (nx, nz) = (1200, 1000);
        let dx = (a - 2.0 * t) / nx as f64;
        // (the block's top between two steps)
        let part = |from: f64, to: f64| {
            let dz = (to - from) / nz as f64;
            let mut v = 0.0;
            for i in 0..nx {
                for k in 0..nz {
                    let x = t - a / 2.0 + (i as f64 + 0.5) * dx;
                    let z = from + (k as f64 + 0.5) * dz;
                    let block = (z < c - t).then_some((t - b / 2.0, b / 2.0 - t));
                    let [on, cut] = chords(x, z);
                    v += both(block, on) - both(common(block, cut), common(on, cut));
                }
            }
            v * dx * dz
        };
        part(t, c - t) + part(c - t, top)
    };
    // the half width of a cone of radius `r` and height `h`, moved in, `z` over its base
    let cone = |r: f64, h: f64, t: f64, z: f64| {
        let w = r * (1.0 - z / h) - t * (1.0 + (r / h) * (r / h)).sqrt();
        w.max(0.0) * w.max(0.0)
    };
    // a hole through the side of a cone; a pocket up through one, under its tip; a boss with
    // a dimple beside it that runs into its wall
    let t = 0.5;
    let holed = |x: f64, z: f64| {
        let on = (z > 22.0)
            .then(|| round(cone(4.5, 8.0, t, z - 22.0), x - 0.5, 4.5))
            .flatten();
        [on, round((3.5 + t) * (3.5 + t), x + 1.0, 1.0)]
    };
    let pocketed = |x: f64, z: f64| {
        let on = (z > 25.0)
            .then(|| round(cone(6.5, 19.0, t, z - 25.0), x, 4.0))
            .flatten();
        let inside = x > -0.5 - t && x < 5.5 + t && z > 5.0 - t && z < 32.0 + t;
        [on, inside.then_some((0.5 - t, 8.5 + t))]
    };
    let dimpled = |x: f64, z: f64| {
        let on = (z > 12.0 && z < 18.0)
            .then(|| round(4.5 * 4.5, x - 1.5, 3.5))
            .flatten();
        let ball = 5.5 * 5.5 - (z - 14.0) * (z - 14.0);
        [on, round(ball, x - 2.0, -4.0)]
    };
    let cases: [(u64, f64, f64); 3] = [
        (108, t, sum(t, [41.0, 34.0, 24.0], 30.0, &holed)),
        (72, t, sum(t, [35.0, 46.0, 27.0], 44.0, &pocketed)),
        (156, 1.0, sum(1.0, [55.0, 39.0, 14.0], 19.0, &dimpled)),
    ];
    for (seed, t, cavity) in cases {
        let (part, name) = solid(seed, 1.0).unwrap();
        let out = shell_body(&part, t, &[]).expect(&name);
        let mesh = |f: &Face| matches!(f.surface, Surface::Mesh(_));
        assert!(!out.faces.iter().any(mesh), "{name}: left as triangles");
        let whole = measure(&part).unwrap().0;
        let got = whole - measure(&out).unwrap().0;
        assert!(
            (got - cavity).abs() < 1e-4 * cavity,
            "{name}: a cavity of {got}, not {cavity}"
        );
    }
}

/// Shells of solids with round walls that cross at a small angle, pass within a tenth of a
/// millimetre of each other, or reach into each other by less than the walls are thick: exact,
/// and as large as the moved faces make them. All of these solids stand upright: the cavity's
/// volume is its section's area in each layer (each feature moved by the wall, added and taken
/// away in turn), summed in chords along y.
#[test]
fn shells_with_walls_close_together_are_exact() {
    /// A feature's outline, moved, seen from above: its chord along y at a given x.
    enum Outline {
        Round { r: f64, x: f64, y: f64 },
        Box { x: [f64; 2], y: [f64; 2] },
    }
    use Outline::{Box, Round};
    impl Outline {
        fn chord(&self, at: f64) -> Option<(f64, f64)> {
            match *self {
                Round { r, x, y } => {
                    let h = r * r - (at - x) * (at - x);
                    (h > 0.0).then(|| (y - h.sqrt(), y + h.sqrt()))
                }
                Box { x, y } => (at > x[0] && at < x[1]).then_some((y[0], y[1])),
            }
        }
    }
    // (an outline, from where to where it goes up, and whether it is added)
    type Feature = (Outline, [f64; 2], bool);
    let block = |a: f64, b: f64| Box {
        x: [-a, a],
        y: [-b, b],
    };
    let round = |r: f64, x: f64, y: f64| Round { r, x, y };
    let volume = |features: &[Feature]| -> f64 {
        let mut levels: Vec<f64> = features.iter().flat_map(|f| f.1).collect();
        levels.sort_by(f64::total_cmp);
        let mut whole = 0.0;
        for w in levels.windows(2) {
            let (n, z) = (40_000, 0.5 * (w[0] + w[1]));
            let here: Vec<&Feature> = (features.iter())
                .filter(|(_, [lo, hi], _)| z > *lo && z < *hi)
                .collect();
            let dx = 60.0 / n as f64;
            let mut area = 0.0;
            for i in 0..n {
                let x = -30.0 + (i as f64 + 0.5) * dx;
                let chords: Vec<(f64, f64, bool)> = (here.iter())
                    .filter_map(|f| f.0.chord(x).map(|(a, b)| (a, b, f.2)))
                    .collect();
                let mut ends: Vec<f64> = chords.iter().flat_map(|c| [c.0, c.1]).collect();
                ends.sort_by(f64::total_cmp);
                for e in ends.windows(2) {
                    let y = 0.5 * (e[0] + e[1]);
                    // (the last feature there has the say)
                    let last = chords.iter().rev().find(|c| y > c.0 && y < c.1);
                    if last.is_some_and(|c| c.2) {
                        area += e[1] - e[0];
                    }
                }
            }
            whole += area * dx * (w[1] - w[0]);
        }
        whole
    };
    let cases: [(u64, f64, Vec<Feature>); 7] = [
        // a boss with a hole beside its axis: the two moved walls cross at a small angle
        (
            93,
            1.0,
            vec![
                (block(25.5, 18.0), [1.0, 21.0], true),
                (round(6.5, 3.0, 0.0), [21.0, 36.0], true),
                (round(8.0, 2.5, 4.5), [12.0, 36.0], false),
            ],
        ),
        (
            125,
            0.5,
            vec![
                (round(25.5, 0.0, 0.0), [0.5, 16.5], true),
                (round(5.5, 5.0, -8.0), [5.5, 23.5], false),
                (round(2.5, 6.0, -4.0), [15.5, 21.5], true),
            ],
        ),
        // a boss in a pocket's corner
        (
            212,
            1.0,
            vec![
                (block(22.5, 17.5), [1.0, 14.0], true),
                (
                    Box {
                        x: [-2.5, 12.5],
                        y: [2.5, 17.5],
                    },
                    [6.0, 23.0],
                    false,
                ),
                (round(3.5, -2.5, 1.5), [14.0, 19.0], true),
            ],
        ),
        // a boss that reaches a little out of the hole it stands in: its inside is a chamber of
        // its own (twice), and two bosses run together that part once they are moved
        (
            205,
            0.5,
            vec![
                (block(14.5, 16.0), [0.5, 14.5], true),
                (round(6.5, 2.0, 3.0), [-5.0, 25.0], false),
                (round(5.0, 2.0, 2.0), [13.5, 18.5], true),
            ],
        ),
        (
            216,
            0.5,
            vec![
                (round(22.5, 0.0, 0.0), [0.5, 16.5], true),
                (round(6.5, -1.0, 2.0), [-5.0, 25.0], false),
                (round(3.5, 0.0, 4.0), [15.5, 25.5], true),
            ],
        ),
        (
            269,
            1.0,
            vec![
                (block(28.0, 21.5), [1.0, 16.0], true),
                (round(3.0, 2.5, 4.5), [16.0, 27.0], true),
                (round(7.0, -3.5, -4.5), [16.0, 21.0], true),
            ],
        ),
        (
            288,
            1.0,
            vec![
                (block(27.5, 17.0), [1.0, 16.0], true),
                (round(2.5, 1.5, 1.5), [16.0, 23.0], true),
                (round(7.5, -4.0, 0.0), [3.0, 22.0], false),
            ],
        ),
    ];
    for (seed, t, features) in cases {
        let (part, name) = solid(seed, 1.0).unwrap();
        let out = shell_body(&part, t, &[]).expect(&name);
        let mesh = |f: &Face| matches!(f.surface, Surface::Mesh(_));
        assert!(!out.faces.iter().any(mesh), "{name}: left as triangles");
        let whole = measure(&part).unwrap().0;
        let (got, cavity) = (whole - measure(&out).unwrap().0, volume(&features));
        assert!(
            (got - cavity).abs() < 1e-4 * cavity,
            "{name}: a cavity of {got}, not {cavity}"
        );
    }
}

/// Shells that were refused, left as triangles or had walls that ran through each other: cones
/// and balls cut by pockets and holes or run into bosses, corners cut away that come back as the
/// walls are moved, walls that end on an opening, half a floor opened, a cone's tip on another
/// face. Each has the cavity its moved bodies leave (see [`cavity`]), worked out on its own.
#[test]
fn shells_of_hard_solids_are_exact() {
    let seeds = [
        5, 46, 137, 187, 239, 240, 276, 282, 289, 294, 322, 330, 348, 435, 470, 495, 545, 554, 580,
        590, 648, 694, 704, 715, 749, 893, 982, 986, 1011, 1026, 1062, 1157, 1360, 1398, 1569,
        1637, 1708, 1997, 2138,
    ];
    let found: Vec<Found> = seeds.into_par_iter().map(|s| shells(s, 1.0)).collect();
    for (f, seed) in found.iter().zip(seeds) {
        assert!(
            f.done > 0 && f.refused.is_empty(),
            "{seed}: {:?}",
            f.refused
        );
        assert!(f.wrong.is_empty(), "{:?}", f.wrong);
        assert!(f.meshed.is_empty(), "left as triangles: {:?}", f.meshed);
    }
}

/// Two edges of each rounded, then hollowed, closed and with a face open: pockets, cones and
/// balls beside the rounds, rounds beside the opening, rounds smaller than the wall, openings
/// that go on smoothly in a round and end at a corner of it with another wall or a step, rounds
/// between two curved faces (22, 227, 270).
#[test]
fn shells_of_rounded_solids_are_exact() {
    let seeds = [
        2, 7, 9, 11, 22, 30, 37, 45, 48, 50, 61, 68, 76, 81, 85, 90, 93, 101, 107, 109, 110, 111,
        112, 117, 118, 120, 125, 132, 141, 149, 176, 227, 259, 269, 270, 275, 300, 306, 318, 320,
        332, 355,
    ];
    let found: Vec<Found> = seeds.into_par_iter().map(|s| rounded(s, 1.0)).collect();
    for (f, seed) in found.iter().zip(seeds) {
        assert_eq!(f.done, 2, "{seed}: {:?}", f.refused);
        assert!(f.wrong.is_empty(), "{:?}", f.wrong);
        assert!(f.meshed.is_empty(), "left as triangles: {:?}", f.meshed);
        assert!(f.uneven.is_empty(), "told to be off: {:?}", f.uneven);
    }
}

/// The same with whole chains rounded: two holes or dimples that run into each other with their
/// ridge and their rims rounded, so that many faces go on smoothly in each other at one corner
/// (120, 234), a boss with a round rim on a higher one's side (221), a round as large as the wall
/// beside a cone (12), a foot round that stops beside a cone (134), a dimple's rim round between
/// a cone and the dimple (302), a cone that breaks into a shallow pocket beside a round (330), a web
/// exactly twice as thick as the wall (448).
#[test]
fn shells_of_solids_with_rounded_chains_are_exact() {
    let seeds = [12, 120, 134, 221, 234, 302, 330, 448];
    let found: Vec<Found> = seeds.into_par_iter().map(|s| chained(s, 1.0)).collect();
    for (f, seed) in found.iter().zip(seeds) {
        assert_eq!(f.done, 2, "{seed}: {:?}", f.refused);
        assert!(f.wrong.is_empty(), "{:?}", f.wrong);
        assert!(f.meshed.is_empty(), "left as triangles: {:?}", f.meshed);
        assert!(f.uneven.is_empty(), "told to be off: {:?}", f.uneven);
    }
}

/// A plate with three pairs of holes that run into each other, their ridges and rims rounded:
/// tori and cylinders where the holes are upright, a dozen free-form rounds where they lean,
/// hollowed exactly too.
#[test]
fn a_shell_of_a_plate_with_many_rounds_is_exact() {
    let at =
        |p: Part, x: f64, y: f64, z: f64| p.transformed(&Xform::translation(Vec3::new(x, y, z)));
    let pairs = [15.0, 45.0, 75.0];
    [0.0, 0.1].into_par_iter().for_each(|lean| {
        let hole = |r: f64| {
            let across = Vec3::new(1.0, 0.0, 0.0);
            cylinder_part(r, 10.0).transformed(&Xform::rotation_about(across, lean))
        };
        let mut part = box_part(90.0, 30.0, 15.0);
        for x in pairs {
            for hole in [
                at(hole(6.0), x - 3.0, 15.0, 9.0),
                at(hole(5.0), x + 4.0, 16.0, 11.0),
            ] {
                part = boolean(&part, &hole, BoolOp::Subtract).unwrap();
            }
        }
        let beside = |p: Vec3, x: f64| (p.x - x).abs() < 12.0;
        for x in pairs {
            // (the ridge of the two that lies at the smaller y)
            let edges = part.edges();
            let stands =
                |e: &Edge| beside((e.start + e.end) * 0.5, x) && (e.start.z - e.end.z).abs() > 3.0;
            let ridges = (0..edges.len()).filter(|&i| {
                stands(&edges[i]) && ((edges[i].start.x + edges[i].end.x) * 0.5 - x).abs() < 6.0
            });
            let ridge = ridges
                .min_by(|&i, &j| edges[i].start.y.total_cmp(&edges[j].start.y))
                .unwrap();
            part = fillet_edge(&part, ridge, 1.0, false).unwrap();
        }
        for x in pairs {
            let rim = edge_at(&part, |p| (p.z - 15.0).abs() < 1e-9 && beside(p, x));
            part = fillet_chain(&part, rim, 0.8, false).unwrap();
        }
        let count = |kind: fn(&Surface) -> bool| {
            let of = |f: &&Face| kind(&f.surface);
            part.faces.iter().filter(of).count()
        };
        let free = count(|s| matches!(s, Surface::Nurbs(_)));
        let tori = count(|s| matches!(s, Surface::Torus { .. }));
        assert_eq!((free, tori), if lean > 0.0 { (9, 0) } else { (0, 9) });
        let out = shell_body(&part, 1.0, &[]).unwrap();
        let mesh = |f: &Face| matches!(f.surface, Surface::Mesh(_));
        assert!(!out.faces.iter().any(mesh), "left as triangles");
        let off = misplaced(&part, &out, 1.0, &[], 1);
        assert!(off.is_empty(), "{off:?}");
        assert!(!shell_is_uneven(&part, 1.0, &[]));
    });
}

/// Hollowed with rounded inner corners where sharp ones leave no single answer: pipes along the
/// inner corners' edges that touch the walls, end in balls and run into each other.
#[test]
fn shells_with_rounded_inner_corners_are_exact() {
    let seeds = [121, 122, 156, 185, 254, 258, 263, 276];
    let found: Vec<Found> = seeds.into_par_iter().map(|s| rounded(s, 1.0)).collect();
    for (f, seed) in found.iter().zip(seeds) {
        assert_eq!(f.done, 2, "{seed}: {:?}", f.refused);
        assert!(f.wrong.is_empty(), "{:?}", f.wrong);
        assert!(f.meshed.is_empty(), "left as triangles: {:?}", f.meshed);
        assert!(f.uneven.is_empty(), "told to be off: {:?}", f.uneven);
    }
    // a boss beside a cone, its foot rounded and then the cone's, which runs into that round
    let (mut part, name) = solid(169, 1.0).unwrap();
    for (edge, size) in [(9, 1.0), (8, 3.0)] {
        part = fillet_edge(&part, edge, size, false).unwrap();
    }
    for face in [0, 2] {
        let mut f = Found::default();
        shell_it(&mut f, &part, &name, 1.0, face, 169);
        assert_eq!(f.done, 2, "{:?}", f.refused);
        assert!(f.wrong.is_empty(), "{:?}", f.wrong);
        assert!(f.meshed.is_empty(), "left as triangles: {:?}", f.meshed);
    }
}

/// Where the walls' inner side can only be told out of a grid, the corners its faces meet in are
/// put where they do meet: a flat face drawn through a corner half a cell off it leans over the
/// whole wall (349, a pocket beside a blind hole; 156). A shell whose faces share a triangle's
/// three points is closed as it is shown (213).
#[test]
fn walls_told_out_of_a_grid_end_in_the_right_corners() {
    let seeds = [156, 213, 349];
    let found: Vec<Found> = seeds.into_par_iter().map(|s| chained(s, 1.0)).collect();
    for (f, seed) in found.iter().zip(seeds) {
        assert_eq!(f.done, 2, "{seed}: {:?}", f.refused);
        assert!(f.wrong.is_empty(), "{:?}", f.wrong);
        assert!(f.uneven.is_empty(), "told to be off: {:?}", f.uneven);
    }
}

/// A round's borders lie on the faces they part: where it runs over a notch in the rim, whose
/// border then touches it (156: the cut across the round stopped short and the rim was left in
/// straight bits, a tenth of a millimetre off), and where its end crosses a wall at a slant
/// (375: points were left on the chord, a few thousandths off).
#[test]
fn the_borders_of_rounds_lie_on_their_faces() {
    for (seed, edge, size) in [(156, 15, 3.0), (375, 17, 1.0)] {
        let (part, name) = solid(seed, 1.0).unwrap();
        let out = fillet_chain(&part, edge, size, false).unwrap();
        assert!(measure(&out).is_ok(), "{name}");
        let off = off_its_faces(&out);
        assert!(off < 3e-4, "{name}: {off}");
        let bits = |e: &&std::sync::Arc<Edge>| matches!(e.curve, nurbix_brep::Curve::Polyline(_));
        assert_eq!(out.edges().iter().filter(bits).count(), 0, "{name}");
    }
}

/// Where no exact shell can be made the walls of the other one are measured: one that is off is
/// told to be.
#[test]
fn a_shell_whose_wall_is_off_is_told() {
    let found: Vec<Found> = [69, 134, 349]
        .into_par_iter()
        .map(|s| rounded(s, 1.0))
        .collect();
    for f in &found {
        assert!(
            f.wrong.len() <= f.uneven.len(),
            "{:?} told {:?}",
            f.wrong,
            f.uneven
        );
    }
}

/// A plate with thirty blind holes, its shell closed and open below: as large as the plate and
/// the holes moved by the wall say.
#[test]
fn a_shell_of_a_plate_with_many_holes_is_exact() {
    let mut holes = Part::default();
    for k in 0..30 {
        let at = Vec3::new(
            10.0 + 20.0 * (k % 5) as f64,
            10.0 + 16.0 * (k / 5) as f64,
            5.0,
        );
        let hole = cylinder_part(4.0, 10.0).transformed(&Xform::translation(at));
        holes.faces.extend(hole.faces);
    }
    let plate = box_part(100.0, 100.0, 12.0);
    let plate = boolean(&plate, &holes, BoolOp::Subtract).unwrap();
    let below = |f: &Face| matches!(&f.surface, Surface::Plane(p) if p.z.z.abs() > 0.5 && p.o.z.abs() < 1e-9);
    let below = plate.faces.iter().position(below).unwrap();
    let pi = std::f64::consts::PI;
    let whole = 100.0 * 100.0 * 12.0 - 30.0 * pi * 16.0 * 7.0;
    let holes = 30.0 * pi * 25.0 * 7.0;
    for (open, high) in [(vec![], 10.0), (vec![below], 11.0)] {
        let out = shell_body(&plate, 1.0, &open).unwrap();
        let (v, _) = measure(&out).unwrap();
        let want = whole - (98.0 * 98.0 * high - holes);
        assert!((v - want).abs() < 1e-6 * whole, "{open:?}: {v}, not {want}");
    }
}

/// The top or the floor of `p`, at the height `z`.
fn flat_at(p: &Part, z: f64) -> usize {
    let level = |f: &Face| matches!(&f.surface, Surface::Plane(q) if q.z.z.abs() > 0.5 && (q.o.z - z).abs() < 1e-9);
    p.faces.iter().position(level).unwrap()
}

/// The edge of `p` all of which lies where `at` holds.
fn edge_at(p: &Part, at: impl Fn(Vec3) -> bool) -> usize {
    let on = |e: &Arc<Edge>| {
        let (a, b) = e.range();
        [0.0, 0.3, 0.7, 1.0]
            .iter()
            .all(|x| at(e.curve.point(a + (b - a) * x)))
    };
    p.edges().iter().position(on).unwrap()
}

/// The shell of `part` with walls 2 thick: no triangles, every place on its right side, and a
/// cavity of the volume `want`.
fn hollowed(what: &str, part: &Part, open: &[usize], want: f64) {
    let t = 2.0;
    let out = shell_body(part, t, open).unwrap_or_else(|e| panic!("{what}: {e}"));
    let meshed = |f: &Face| matches!(f.surface, Surface::Mesh(_));
    assert!(!out.faces.iter().any(meshed), "{what}: left as triangles");
    let got = measure(part).unwrap().0 - measure(&out).unwrap().0;
    assert!(
        (got - want).abs() < 1e-5 * want,
        "{what}: {got}, not {want}"
    );
    let off = misplaced(part, &out, t, open, 1);
    assert!(off.is_empty(), "{what}: {off:?}");
    // (the check itself: walls a tenth thicker or thinner would be seen)
    for wrong in [0.9 * t, 1.1 * t] {
        let off = misplaced(part, &out, wrong, open, 1);
        assert!(!off.is_empty(), "{what}: {wrong} thick just as well?");
    }
}

/// What rounding a rim by `r` takes off a cylinder of radius `big`.
fn off_a_rim(big: f64, r: f64) -> f64 {
    2.0 * PI * ((big - r) * (1.0 - PI / 4.0) * r * r + r * r * r / 6.0)
}

/// A can rounded at its top rim, closed and open at the top, for rounds larger than the wall,
/// as large and smaller: of these nothing is left inside, and the wall goes straight up.
#[test]
fn a_can_with_a_round_rim_is_hollowed_exactly() {
    let sizes = [5.0, 3.0, 2.5, 2.0, 1.5, 1.0, 0.5];
    sizes.into_par_iter().for_each(|r| {
        let can = cylinder_part(20.0, 20.0);
        let rim = edge_at(&can, |p| (p.z - 20.0).abs() < 1e-9);
        let can = fillet_edge(&can, rim, r, false).unwrap();
        let closed = PI * 18.0 * 18.0 * 16.0 - off_a_rim(18.0, f64::max(r - 2.0, 0.0));
        let mouth = f64::min(20.0 - r, 18.0);
        hollowed(&format!("can {r}"), &can, &[], closed);
        let open = [flat_at(&can, 20.0)];
        let want = closed + PI * mouth * mouth * 2.0;
        hollowed(&format!("can {r}, open"), &can, &open, want);
    });
}

/// A box with every edge rounded, closed, open at the top and open below.
#[test]
fn a_box_round_all_over_is_hollowed_exactly() {
    [5.0, 3.0, 2.0, 1.0].into_par_iter().for_each(|r: f64| {
        let b = box_part(40.0, 30.0, 20.0);
        let all: Vec<usize> = (0..b.edges().len()).collect();
        let b = fillet_edges(&b, &all, r).unwrap();
        let q = f64::max(r - 2.0, 0.0);
        let long = 4.0 * (36.0 + 26.0 + 16.0 - 6.0 * q);
        let corners = 8.0 * q * q * q * (1.0 - PI / 6.0);
        let closed = 36.0 * 26.0 * 16.0 - long * (1.0 - PI / 4.0) * q * q - corners;
        hollowed(&format!("box {r}"), &b, &[], closed);
        let m = f64::max(r, 2.0);
        let mouth = (40.0 - 2.0 * m) * (30.0 - 2.0 * m);
        for z in [20.0, 0.0] {
            let open = [flat_at(&b, z)];
            hollowed(
                &format!("box {r}, open at {z}"),
                &b,
                &open,
                closed + mouth * 2.0,
            );
        }
    });
}

/// A box with its standing edges rounded by 5, then round the top by less, open there: the
/// mouth has round corners, and rings meet the rounds along the sides.
#[test]
fn a_box_with_round_corners_and_a_round_rim_is_hollowed_exactly() {
    [0.0, 1.0, 2.0, 3.0].into_par_iter().for_each(|q: f64| {
        let mut b = box_part(40.0, 30.0, 20.0);
        for (x, y) in [(0.0, 0.0), (40.0, 0.0), (0.0, 30.0), (40.0, 30.0)] {
            let e = edge_at(&b, |p| (p.x - x).hypot(p.y - y) < 1e-9);
            b = fillet_edge(&b, e, 5.0, false).unwrap();
        }
        if q > 0.0 {
            let e = edge_at(&b, |p| (p.z - 20.0).abs() < 1e-9);
            b = fillet_edges(&b, &[e], q).unwrap();
        }
        // (inside: corners rounded by 3, the rim by what is left of `q`)
        let i = f64::max(q - 2.0, 0.0);
        let straight = 2.0 * (30.0 + 20.0) * (1.0 - PI / 4.0) * i * i;
        let foot = 36.0 * 26.0 - (4.0 - PI) * 9.0;
        let closed = foot * 16.0 - straight - off_a_rim(3.0, i);
        hollowed(&format!("box, rim {q}"), &b, &[], closed);
        let m = f64::max(q, 2.0);
        let mouth = (40.0 - 2.0 * m) * (30.0 - 2.0 * m) - (4.0 - PI) * (5.0 - m).powi(2);
        let open = [flat_at(&b, 20.0)];
        hollowed(
            &format!("box, rim {q}, open"),
            &b,
            &open,
            closed + mouth * 2.0,
        );
    });
}

/// A box (or a pocket of that shape in a plate) with its standing edges rounded, then its rim
/// (the pocket's floor) by as much: balls in the corners, or cones' tips for a chamfer. And by
/// more: past the corners' faces, which end in a point, the sides' meet in mitres.
#[test]
fn a_rim_is_rounded_by_as_much_as_its_corners() {
    let r = 3.0;
    let corners = [(0.0, 0.0), (40.0, 0.0), (0.0, 30.0), (40.0, 30.0)];
    let standing = |p: &Part, few: usize| {
        let mut p = p.clone();
        for (x, y) in &corners[..few] {
            let e = edge_at(&p, |p| (p.x - x).hypot(p.y - y) < 1e-9);
            p = fillet_edge(&p, e, r, false).unwrap();
        }
        p
    };
    let alone = rayon::ThreadPoolBuilder::new().num_threads(2);
    let alone = alone.build().unwrap();
    let block = box_part(40.0, 30.0, 20.0);
    let plate =
        box_part(60.0, 50.0, 25.0).transformed(&Xform::translation(Vec3::new(-10.0, -10.0, -10.0)));
    let tool = box_part(40.0, 30.0, 20.0);
    let pocket = boolean(&plate, &tool, BoolOp::Subtract).unwrap();
    for (what, body, at, sign) in [("box", block, 20.0, -1.0), ("pocket", pocket, 0.0, 1.0)] {
        for few in [1, 2, 4] {
            let body = standing(&body, few);
            let on = |p: Vec3| {
                let inside = p.x > -1e-9 && p.x < 40.0 + 1e-9 && p.y > -1e-9 && p.y < 30.0 + 1e-9;
                (p.z - at).abs() < 1e-9 && inside
            };
            // (one of the straight sides from the rounded corner)
            let e = edge_at(&body, |p| on(p) && p.y.abs() < 1e-9);
            let whole = measure(&body).unwrap().0;
            // what goes of a sharp edge's length, and of a corner
            let long = match few {
                1 => 40.0 + 30.0 - 2.0 * r,
                2 => 40.0 + 2.0 * 30.0 - 4.0 * r,
                _ => 2.0 * (40.0 + 30.0) - 8.0 * r,
            };
            let ends = f64::from(few as u8);
            for chamfer in [false, true] {
                let what = format!("{what} {few} {chamfer}");
                let out = nurbix_brep::fillet_chain(&body, e, r, chamfer);
                let out = out.unwrap_or_else(|e| panic!("{what}: {e}"));
                let (v, _) = measure(&out).unwrap();
                let (edge, corner) = match chamfer {
                    false => (1.0 - PI / 4.0, PI / 4.0 - PI / 6.0),
                    true => (0.5, PI / 4.0 - PI / 12.0),
                };
                let want = sign * (edge * r * r * long + ends * corner * r * r * r);
                let got = v - whole;
                assert!(
                    (got - want).abs() < 1e-3 * want.abs(),
                    "{what}: {got}, not {want}"
                );
                let tips = |f: &&Face| match f.surface {
                    Surface::Sphere { .. } => !chamfer,
                    Surface::Cone { .. } => chamfer,
                    _ => false,
                };
                assert_eq!(out.faces.iter().filter(tips).count(), few, "{what}");
                // (on threads of its own: among the other tests' it would wait for their work)
                let (more, took) = alone.install(|| {
                    let clock = Instant::now();
                    let more = nurbix_brep::fillet_chain(&body, e, 1.2 * r, chamfer);
                    (more, clock.elapsed().as_secs_f64())
                });
                // (a build without optimisation on a busy machine takes some ten times as long)
                let limit = if cfg!(debug_assertions) { 30.0 } else { 2.0 };
                assert!(took < limit, "{what}: slow past the corners");
                // past what the corners have, the sides' faces meet in mitres above them: what
                // goes of the outline when it is moved in by `l`
                let more = more.unwrap_or_else(|e| panic!("{what}, more: {e}"));
                let size = 1.2 * r;
                let strip = |l: f64| {
                    let corner = match l < r {
                        true => PI / 4.0 * (r * r - (r - l) * (r - l)),
                        false => 2.0 * r * l - l * l - (1.0 - PI / 4.0) * r * r,
                    };
                    long * l + ends * corner
                };
                let n = 20000;
                let slices = (0..n).map(|i| {
                    let up = (i as f64 + 0.5) / n as f64;
                    strip(match chamfer {
                        true => size * up,
                        false => size * (1.0 - (1.0 - up * up).sqrt()),
                    })
                });
                let want = sign * slices.sum::<f64>() * size / n as f64;
                let got = measure(&more).unwrap().0 - whole;
                assert!(
                    (got - want).abs() < 1e-3 * want.abs(),
                    "{what}, more: {got}, not {want}"
                );
            }
        }
    }
}

/// Solids of the surveys whose rounds came out wrong once, though closed: a fill hanging over a
/// hole beside it, a cut going on into a boss, a ball rolled on planes where there was a dimple
/// or an earlier round, an arc's contact circle crossing another feature's border, a fill that
/// ended in a ledge where the edge runs on round a corner.
#[test]
fn rounds_beside_other_features_change_nothing_else() {
    let first: [u64; 13] = [5, 23, 93, 115, 117, 122, 186, 206, 208, 213, 221, 269, 291];
    let then: [u64; 13] = [5, 25, 35, 77, 102, 115, 125, 156, 160, 227, 237, 471, 802];
    let (a, b) = rayon::join(
        || all(rounds, first.to_vec(), 1.0),
        || all(rerounds, then.to_vec(), 1.0),
    );
    let wrong: Vec<&String> = a.iter().chain(&b).flat_map(|f| &f.0.wrong).collect();
    assert!(wrong.is_empty(), "{wrong:#?}");
}

/// The rim of a block with a hollow or bulging top and round corners: a line, an arc or a curve
/// of the top after the other, chamfered in one piece, as wide everywhere.
#[test]
fn a_rim_between_curved_faces_is_chamfered_in_one_piece() {
    let turned = Xform::rotation_about(Vec3::new(1.0, 0.0, 0.0), PI / 2.0);
    let block = box_part(30.0, 20.0, 16.0);
    let upright =
        |p: &Part, x: f64, y: f64| edge_at(p, move |q| (q.x - x).abs() + (q.y - y).abs() < 1e-9);
    let mut round = fillet_edge(&block, upright(&block, 30.0, 0.0), 4.0, false).unwrap();
    round = fillet_edge(&round, upright(&round, 30.0, 20.0), 3.0, false).unwrap();
    for bulging in [true, false] {
        let (z, op) = match bulging {
            true => (-28.0, BoolOp::Intersect),
            false => (50.0, BoolOp::Subtract),
        };
        let at = Vec3::new(15.0, 30.0, z);
        let roller = cylinder_part(40.0, 40.0).transformed(&turned);
        let roller = roller.transformed(&Xform::translation(at));
        let part = boolean(&round, &roller, op).unwrap();
        let whole = measure(&part).unwrap().0;
        let side = edge_at(&part, |q| (q.x - 30.0).abs() < 1e-9 && q.z > 5.0);
        let chain = nurbix_brep::tangent_chain(&part, side);
        assert_eq!(chain.len(), 5, "bulging {bulging}");
        for size in [0.5, 1.5] {
            let what = format!("bulging {bulging}, {size}");
            let made = nurbix_brep::fillet_chain(&part, side, size, true).expect(&what);
            assert!(measure(&made).unwrap().0 < whole, "{what}");
            let edges = part.edges();
            let along: Vec<&Edge> = chain.iter().map(|&i| &*edges[i]).collect();
            let off = misbevelled(&part, &made, &along, size, 11);
            assert!(off.is_empty(), "{what}: {off:?}");
            // (a strip for each edge, the faces of the solid otherwise the same)
            assert_eq!(made.faces.len(), part.faces.len() + 5, "{what}");
        }
    }
}

/// An imported part's faces may lie a little off their own edges, as those of a pocket of a
/// real one do (0.014 mm): its edges are rounded and chamfered all the same.
#[test]
fn edges_a_little_off_their_faces_are_rounded() {
    let at = |x, y, z| Xform::translation(Vec3::new(x, y, z));
    let pocket = box_part(12.0, 10.0, 9.0).transformed(&at(9.0, 5.0, 4.0));
    let sound = boolean(&box_part(30.0, 20.0, 10.0), &pocket, BoolOp::Subtract).unwrap();
    let whole = measure(&sound).unwrap().0;
    let mut part = sound.clone();
    for f in &mut part.faces {
        if let Surface::Plane(fr) = &mut f.surface {
            let inner = (fr.o.x - 15.0).abs() < 7.0 && fr.z.z.abs() < 0.5;
            if inner {
                fr.o += fr.z * 0.014;
            }
        }
    }
    for size in [0.4, 1.0] {
        for chamfer in [false, true] {
            for (x, y, z) in [(15.0, 5.0, 10.0), (9.0, 10.0, 4.0), (21.0, 15.0, 7.0)] {
                let near = |q: Vec3| (q - Vec3::new(x, y, z)).length() < 7.0;
                let mid = Vec3::new(x, y, z);
                let edge = (part.edges().iter())
                    .position(|e| ((e.start + e.end) * 0.5 - mid).length() < 0.1 && near(e.start))
                    .unwrap();
                let what = format!("{size} {chamfer} at {mid:?}");
                let out = fillet_edge(&part, edge, size, chamfer).expect(&what);
                let same = fillet_edge(&sound, edge, size, chamfer).expect(&what);
                let want = measure(&same).unwrap().0 - whole;
                let got = measure(&out).unwrap().0 - whole;
                assert!(
                    (got - want).abs() < 0.1 * want.abs() + 0.05,
                    "{what}: {got}, not {want}"
                );
            }
        }
    }
}

/// The volume a round of radius `r` fills in along a wall's foot, or takes off along a rim, of
/// radius `at` (`side` 1: outside the wall, -1: inside the rim), all round.
fn along_a_circle(at: f64, r: f64, side: f64) -> f64 {
    let area = (1.0 - PI / 4.0) * r * r;
    let out = r * (10.0 - 3.0 * PI) / (12.0 - 3.0 * PI);
    2.0 * PI * area * (at + side * out)
}

/// A boss on a plate, a millimetre from a pocket: its foot is rounded by less, but by more a
/// fill would hang over the pocket. The same with a hole's rim a millimetre from the boss: a
/// round by more would go on into the boss.
#[test]
fn a_round_stops_short_of_the_feature_beside_it() {
    let at = |x, y, z| Xform::translation(Vec3::new(x, y, z));
    let plate = box_part(60.0, 40.0, 10.0);
    let boss = cylinder_part(5.0, 12.0).transformed(&at(20.0, 20.0, 8.0));
    let hole = cylinder_part(6.0, 30.0).transformed(&at(32.0, 20.0, -5.0));
    let part = boolean(&plate, &boss, BoolOp::Union).unwrap();
    let part = boolean(&part, &hole, BoolOp::Subtract).unwrap();
    let whole = measure(&part).unwrap().0;
    let circle = |x: f64, rad: f64| {
        edge_at(&part, move |p| {
            (p.z - 10.0).abs() < 1e-9 && ((p.x - x).hypot(p.y - 20.0) - rad).abs() < 1e-9
        })
    };
    for (what, edge, rad, sign) in [
        ("foot", circle(20.0, 5.0), 5.0, 1.0),
        ("rim", circle(32.0, 6.0), 6.0, -1.0),
    ] {
        for r in [0.5, 0.9] {
            let out = nurbix_brep::fillet_chain(&part, edge, r, false).unwrap();
            let got = measure(&out).unwrap().0 - whole;
            let want = sign * along_a_circle(rad, r, 1.0);
            assert!(
                (got - want).abs() < 1e-3 * want.abs(),
                "{what} {r}: {got}, not {want}"
            );
        }
        for r in [1.2, 2.0, 4.0] {
            for chamfer in [false, true] {
                let out = nurbix_brep::fillet_chain(&part, edge, r, chamfer);
                assert!(out.is_err(), "{what} {r} {chamfer}: over the next feature");
            }
        }
    }
}

/// The rim of a boss whose side a ball has cut up to 0.977 under it: a larger round's contact
/// circle runs into the cut's border (which follows the boss only to some 1e-5).
#[test]
fn a_rim_over_a_cut_in_its_wall_is_not_rounded_across_it() {
    let at = |x, y, z| Xform::translation(Vec3::new(x, y, z));
    let block = box_part(55.0, 39.0, 14.0).transformed(&at(-27.5, -19.5, 0.0));
    let boss = cylinder_part(5.5, 7.0).transformed(&at(1.5, 3.5, 12.0));
    let ball = sphere_part(4.5).transformed(&at(2.0, -4.0, 14.0));
    let part = boolean(&block, &boss, BoolOp::Union).unwrap();
    let part = boolean(&part, &ball, BoolOp::Subtract).unwrap();
    let whole = measure(&part).unwrap().0;
    let rim = edge_at(&part, |p| (p.z - 19.0).abs() < 1e-9);
    for r in [0.5, 0.9, 0.95] {
        let out = fillet_edge(&part, rim, r, false).unwrap();
        let (got, want) = (
            measure(&out).unwrap().0 - whole,
            -along_a_circle(5.5, r, -1.0),
        );
        assert!(
            (got - want).abs() < 2e-3 * want.abs(),
            "{r}: {got}, not {want}"
        );
    }
    for r in [0.99, 1.0, 1.1, 1.5, 2.0] {
        if let Ok(out) = fillet_edge(&part, rim, r, false) {
            let off = overdone(&part, &out, &part.edges()[rim], r, 7, &|_| false);
            assert!(measure(&out).is_ok() && off.is_empty(), "{r}: {off:?}");
        }
    }
}

/// The round at the foot of a boss that stands beside a pocket ends at the pocket's walls: it
/// neither hangs over it nor stops short, all round.
#[test]
fn a_boss_foot_is_rounded_as_far_as_the_pocket_beside_it() {
    let at =
        |p: Part, x: f64, y: f64, z: f64| p.transformed(&Xform::translation(Vec3::new(x, y, z)));
    let plate = at(box_part(40.0, 40.0, 10.0), -20.0, -20.0, 0.0);
    let boss = at(cylinder_part(7.0, 9.0), 0.0, 0.0, 9.0);
    // (its corner 9.82 from the boss's axis, the round's rim 10)
    let pocket = at(box_part(8.0, 10.0, 8.0), 9.5, -12.5, 6.0);
    let part = boolean(&plate, &boss, BoolOp::Union).unwrap();
    let part = boolean(&part, &pocket, BoolOp::Subtract).unwrap();
    let foot = |e: &Arc<Edge>| {
        let (a, b) = e.range();
        let m = e.curve.point(0.5 * (a + b));
        (m.z - 10.0).abs() < 1e-9 && (m.x.hypot(m.y) - 7.0).abs() < 1e-9
    };
    let edge = part.edges().iter().position(foot).unwrap();
    let out = fillet_edge(&part, edge, 3.0, false).unwrap();
    let mesh = |f: &Face| matches!(f.surface, Surface::Mesh(_));
    assert!(!out.faces.iter().any(mesh));
    for e in out.edges() {
        let over = |p: &Vec3| {
            p.x > 9.5 + 1e-6 && p.x < 17.5 - 1e-6 && p.y < -2.5 - 1e-6 && p.y > -12.5 + 1e-6
        };
        let hangs = |p: &Vec3| p.z > 9.9 && over(p);
        assert!(!e.polyline(1e-3).iter().any(hangs), "hangs over the pocket");
    }
    let got = measure(&out).unwrap().0 - measure(&part).unwrap().0;
    // the round's height over the plate, summed where there is no pocket below
    let (rings, turns) = (600, 1440);
    let mut want = 0.0;
    for i in 0..rings {
        let r = 7.0 + 3.0 * (i as f64 + 0.5) / rings as f64;
        let height = 3.0 - (9.0 - (10.0 - r).powi(2)).sqrt();
        for k in 0..turns {
            let a = 2.0 * PI * (k as f64 + 0.5) / turns as f64;
            let (x, y) = (r * a.cos(), r * a.sin());
            if !(x > 9.5 && y < -2.5) {
                want += height * r * (3.0 / rings as f64) * (2.0 * PI / turns as f64);
            }
        }
    }
    assert!((got - want).abs() < 2e-3 * want, "{got} for {want}");
}

/// A round along an arc that ends at a wall that stops short of it ends in that wall's plane:
/// no step is cut beside the wall. (Before: one a tenth of the radius deep.)
#[test]
fn a_round_that_ends_at_a_short_wall_leaves_no_step() {
    for (seed, edge, size) in [(275, 10, 3.0), (275, 10, 2.0)] {
        let (part, name) = solid(seed, 1.0).unwrap();
        let made = fillet_edge(&part, edge, size, false).expect(&name);
        measure(&made).expect(&name);
        let flat = |f: &Face| match &f.surface {
            Surface::Plane(fr) => Some(*fr),
            _ => None,
        };
        let new = (made.faces.iter().filter_map(flat)).filter(|a| {
            let on = |b: nurbix_brep::Frame| {
                a.z.cross(b.z).length() < 1e-6 && (a.o - b.o).dot(b.z).abs() < 1e-6
            };
            !part.faces.iter().filter_map(flat).any(on)
        });
        assert_eq!(new.count(), 0, "{name}: a face beside the round");
        let ring = |f: &Face| matches!(f.surface, Surface::Torus { .. });
        assert!(made.faces.iter().any(ring), "{name}: no true torus");
    }
}

/// A round between curved faces has its radius all along, not only where its sections were
/// taken.
#[test]
fn a_round_between_curved_faces_keeps_its_radius_all_along() {
    let (part, name) = solid(32, 1.0).unwrap();
    let size = 0.5;
    let made = fillet_edge(&part, 7, size, false).expect(&name);
    let strip = made.faces.iter().find_map(|f| match &f.surface {
        Surface::Nurbs(s) => Some(s.inner()),
        _ => None,
    });
    let strip = strip.expect("a strip");
    let ((u0, u1), (v0, v1)) = (strip.domain_u(), strip.domain_v());
    // (the ends lie past the edge's own)
    for k in 60..=340 {
        let v = v0 + (v1 - v0) * k as f64 / 400.0;
        let at = |x: f64| strip.point_at(u0 + (u1 - u0) * x, v);
        let (a, b, c) = (at(0.0), at(0.5), at(1.0));
        let (x, y, z) = ((b - a).length(), (c - b).length(), (c - a).length());
        let radius = x * y * z / (2.0 * (b - a).cross(c - a).length());
        assert!(
            (radius / size - 1.0).abs() < 1e-3,
            "{name}: {radius} at {k}"
        );
    }
}

/// A block 20 high and 30 deep whose post at the origin has the angle `turn` more or less than a
/// right one: `front` lies on y = 0, the other wall is turned.
fn slanted_block(turn: f64) -> Part {
    let block =
        box_part(80.0, 30.0, 20.0).transformed(&Xform::translation(Vec3::new(-40.0, 0.0, 0.0)));
    let beyond = box_part(100.0, 200.0, 40.0)
        .transformed(&Xform::translation(Vec3::new(-100.0, -100.0, -10.0)))
        .transformed(&Xform::rotation_about(Vec3::new(0.0, 0.0, 1.0), -turn));
    boolean(&block, &beyond, BoolOp::Subtract).unwrap()
}

/// Edges of one corner rounded or bevelled one after another meet as if they had been made in
/// the other order: what the first has cut an edge short by, the second goes on through. No lip
/// is left over it, no ledge cut beside it and no face too many made. The same in hollow corners.
#[test]
fn edges_made_one_after_another_meet_in_any_order() {
    let near = |a: f64, b: f64| (a - b).abs() < 1e-6;
    let front = |v: Vec3| near(v.y, 0.0) && near(v.z, 20.0);
    let foot = |v: Vec3| near(v.y, 0.0) && near(v.z, 0.0);
    let post = |v: Vec3| near(v.x, 0.0) && near(v.y, 0.0);
    let mut cases = Vec::new();
    for turn in [0.0, 0.5, -0.5] {
        for r in [2.0, 3.0, 4.0] {
            for size in [1.0, 2.0, 3.0, 4.0] {
                for k in 0..4 {
                    cases.push((turn, r, size, k & 1 > 0, k & 2 > 0));
                }
            }
        }
    }
    cases
        .into_par_iter()
        .for_each(|(turn, r, size, chamfer, hollow)| {
            let mut block = slanted_block(turn);
            if hollow {
                // (what is solid there is open here)
                let around = box_part(120.0, 120.0, 60.0);
                let around =
                    around.transformed(&Xform::translation(Vec3::new(-60.0, -40.0, -20.0)));
                block = boolean(&around, &block, BoolOp::Subtract).unwrap();
            }
            let left = |v: Vec3| near(v.x * turn.cos(), v.y * turn.sin()) && near(v.z, 20.0);
            let on = |p: &Part, at: &dyn Fn(Vec3) -> bool, size: f64, chamfer: bool| {
                fillet_edge(p, edge_at(p, at), size, chamfer)
            };
            let other = on(&block, &post, size, chamfer).unwrap();
            // the post after the front, after front and foot, and after front and left
            let ways: [&[&dyn Fn(Vec3) -> bool]; 3] =
                [&[&front], &[&front, &foot], &[&front, &left]];
            for (k, way) in ways.into_iter().enumerate() {
                let what = format!(
                "hollow {hollow}, turn {turn}, round {r}, then {size} chamfer {chamfer}, way {k}"
            );
                let first = way
                    .iter()
                    .fold(block.clone(), |p, at| on(&p, at, r, false).expect(&what));
                let got = on(&first, &post, size, chamfer).expect(&what);
                let want = way
                    .iter()
                    .fold(other.clone(), |p, at| on(&p, at, r, false).expect(&what));
                let (got_v, want_v) = (
                    measure(&got).expect(&what).0,
                    measure(&want).expect(&what).0,
                );
                assert!(
                    (got_v - want_v).abs() < 1e-3,
                    "{what}: {got_v}, not {want_v}"
                );
                assert_eq!(got.faces.len(), first.faces.len() + 1, "{what}");
                assert_eq!(want.faces.len(), got.faces.len(), "{what}");
            }
        });
}

/// The rims of a pocket with straight walls (and the foot of a boss) meet in mitres in its
/// corners, whatever the angle there and the order the edges are taken in: beyond both walls
/// that is taken off which both edges' rounds take off. Rims of different sizes too.
#[test]
fn rims_of_a_pocket_meet_in_mitres_in_any_order() {
    let polygon = |corners: &[(f64, f64)], from: f64, height: f64| {
        let n = corners.len();
        let line = |k: usize| Seg2::Line {
            a: corners[k].into(),
            b: corners[(k + 1) % n].into(),
        };
        let outline = Loop2 {
            segs: (0..n).map(line).collect(),
        };
        let outline = Profile {
            outer: outline,
            holes: Vec::new(),
        };
        let up = Xform::translation(Vec3::new(0.0, 0.0, from));
        extrude_local(&outline, height).unwrap().transformed(&up)
    };
    let outlines: [&[(f64, f64)]; 3] = [
        &[(0.0, 0.0), (16.0, 0.0), (16.0, 12.0), (0.0, 12.0)],
        &[(0.0, 0.0), (20.0, 0.0), (4.0, 15.0)],
        &[
            (3.0, 0.0),
            (14.0, -2.0),
            (20.0, 7.0),
            (11.0, 16.0),
            (0.0, 11.0),
        ],
    ];
    let plate = || box_part(60.0, 60.0, 10.0);
    let plate = plate().transformed(&Xform::translation(Vec3::new(-20.0, -20.0, 0.0)));
    let mut cases = Vec::new();
    for outline in outlines {
        for boss in [false, true] {
            for chamfer in [false, true] {
                cases.push((outline, boss, chamfer));
            }
        }
    }
    cases.into_par_iter().for_each(|(outline, boss, chamfer)| {
        let n = outline.len();
        let what = format!("{n} corners, boss {boss}, chamfer {chamfer}");
        let (op, from) = match boss {
            true => (BoolOp::Union, 9.0),
            false => (BoolOp::Subtract, 4.0),
        };
        let part = boolean(&plate, &polygon(outline, from, 8.0), op).unwrap();
        let rim = |p: &Part, k: usize| {
            let at = |k: usize| Vec3::new(outline[k % n].0, outline[k % n].1, 10.0);
            let (a, d) = (at(k), at(k + 1) - at(k));
            edge_at(p, |v| {
                (v - a).cross(d).length() < 1e-6 * d.length() && (v.z - 10.0).abs() < 1e-6
            })
        };
        let volume = |p: &Part| measure(p).expect(&what).0;
        let whole = volume(&part);
        let one = |p: &Part, k: usize, size: f64| {
            let made = fillet_edge(p, rim(p, k), size, chamfer);
            made.unwrap_or_else(|e| panic!("{what}, edge {k}: {e}"))
        };
        // all of one size: the section all along, and in each corner its moment
        let size = 1.5;
        let (section, moment) = match chamfer {
            true => (0.5, 1.0 / 6.0),
            false => (1.0 - PI / 4.0, 5.0 / 6.0 - PI / 4.0),
        };
        let side = |k: usize| {
            let (a, b) = (outline[k % n], outline[(k + 1) % n]);
            Vec3::new(b.0 - a.0, b.1 - a.1, 0.0)
        };
        let length: f64 = (0..n).map(|k| side(k).length()).sum();
        let corners = (0..n).map(|k| {
            let (a, b) = (side(k) * -1.0, side(k + 1));
            let angle = (a.dot(b) / (a.length() * b.length())).acos();
            2.0 / (0.5 * angle).tan()
        });
        let want = section * size * size * length + moment * size.powi(3) * corners.sum::<f64>();
        let orders: [Vec<usize>; 3] = [
            (0..n).collect(),
            (0..n).rev().collect(),
            (0..n).step_by(2).chain((1..n).step_by(2)).collect(),
        ];
        for order in &orders {
            let made = order.iter().fold(part.clone(), |p, &k| one(&p, k, size));
            let got = (volume(&made) - whole).abs();
            assert!(
                (got - want).abs() < 1e-3,
                "{what}, {order:?}: {got}, not {want}"
            );
            assert_eq!(made.faces.len(), part.faces.len() + n, "{what}, {order:?}");
        }
        // in one step
        let rims: Vec<usize> = (0..n).map(|k| rim(&part, k)).collect();
        let made = match chamfer {
            true => chamfer_edges(&part, &rims, size),
            false => fillet_edges(&part, &rims, size),
        };
        let got = (volume(&made.expect(&what)) - whole).abs();
        assert!((got - want).abs() < 1e-3, "{what}: {got}, not {want}");
        // of different sizes
        let size = |k: usize| [1.0, 2.0, 1.5, 0.7, 1.8][k];
        let made = |order: &[usize]| {
            volume(&(order.iter()).fold(part.clone(), |p, &k| one(&p, k, size(k))))
        };
        let first = made(&orders[0]);
        for order in &orders[1..] {
            let got = made(order);
            assert!(
                (got - first).abs() < 1e-3,
                "{what}, {order:?}: {got}, not {first}"
            );
        }
    });
}

/// Several edges of a solid rounded and chamfered in one step: all sharp ones of a face, or some
/// picked anywhere.
#[test]
fn several_edges_are_rounded_in_one_step() {
    let seeds = [0, 3, 9, 23, 41, 43, 322];
    let found: Vec<Found> = seeds.into_par_iter().map(|s| several(s, 1.0)).collect();
    for (f, seed) in found.iter().zip(seeds) {
        assert!(f.done > 3, "{seed}: {:?}", f.refused);
        assert!(f.wrong.is_empty(), "{:?}", f.wrong);
    }
}

/// Rounds in one step that run over each other are what each of them takes alone, or refused:
/// these left a gap between them, or took what no ball reaches.
#[test]
fn rounds_that_run_over_each_other_are_right_or_refused() {
    let seeds = [7, 125, 357];
    let found: Vec<Found> = seeds.into_par_iter().map(|s| several(s, 1.0)).collect();
    for (f, seed) in found.iter().zip(seeds) {
        assert!(f.done > 0, "{seed}: {:?}", f.refused);
        assert!(f.wrong.is_empty(), "{:?}", f.wrong);
    }
}

/// Every edge of a plate with inner corners bevelled in one step: the upright edge in an inner
/// corner is filled first, and the bevel along the rim goes on round what fills it, up to a size
/// that leaves hardly anything of a side between two corners.
#[test]
fn every_edge_of_a_plate_with_inner_corners_is_bevelled_in_one_step() {
    let tall = 7.0;
    let plate = |c: &[[f64; 2]]| {
        let segs = (0..c.len()).map(|i| Seg2::Line {
            a: c[i],
            b: c[(i + 1) % c.len()],
        });
        let outer = Loop2 {
            segs: segs.collect(),
        };
        let holes = vec![];
        extrude_local(&Profile { outer, holes }, tall).unwrap()
    };
    let (a, b) = (3.0, 10.0);
    let l = [
        [0.0, 0.0],
        [20.0, 0.0],
        [20.0, 8.0],
        [8.0, 8.0],
        [8.0, 18.0],
        [0.0, 18.0],
    ];
    let cross = [
        [-a, -b],
        [a, -b],
        [a, -a],
        [b, -a],
        [b, a],
        [a, a],
        [a, b],
        [-a, b],
        [-a, a],
        [-b, a],
        [-b, -a],
        [-a, -a],
    ];
    // (area, length of the outline, outer corners, inner corners)
    let l = (plate(&l), [240.0, 76.0, 5.0, 1.0]);
    let cross = (plate(&cross), [204.0, 80.0, 8.0, 4.0]);
    let every = |p: &Part| (0..p.edges().len()).collect::<Vec<usize>>();
    for (part, [area, round, outer, inner]) in [&l, &cross] {
        for s in [0.3, 1.0, 2.0, 2.2] {
            let out = chamfer_edges(part, &every(part), s).unwrap();
            // (the outline with its inner corners filled, moved in by the bevel's depth, less
            // what is left of the outer corners' triangles)
            let filled = area + inner * s * s / 2.0;
            let around = round - inner * s * (2.0 - 2.0f64.sqrt());
            let corners = outer - 2.0 * inner * (PI / 8.0).tan();
            let rim = filled * s - around * s * s / 2.0 + corners * s.powi(3) / 3.0
                - outer * s.powi(3) / 12.0;
            let want = (tall - 2.0 * s) * (filled - outer * s * s / 2.0) + 2.0 * rim;
            let got = fine_volume(&out, 1e-3);
            assert!((got - want).abs() < 1e-6 * want, "{s}: {got} for {want}");
        }
    }
    // a little more, and nothing of a side is left between the bevels of its corners: refused, not
    // left with steps where they end
    assert!(chamfer_edges(&cross.0, &every(&cross.0), 2.4).is_err());
}

/// Every edge of a plate whose outline has arcs that run into corners bevelled in one step: the
/// rims whole, in mitres, and the upright edges right through them, the same at the top as at the
/// foot.
#[test]
fn every_edge_of_a_plate_with_arcs_and_corners_is_bevelled_in_one_step() {
    let tall = 7.0;
    let line = |a: [f64; 2], b: [f64; 2]| Seg2::Line { a, b };
    let arc = |center: [f64; 2], r: f64, a0: f64, a1: f64| Seg2::Arc { center, r, a0, a1 };
    let d = vec![
        line([0.0, 8.0], [0.0, -8.0]),
        arc([0.0, 0.0], 8.0, -0.5 * PI, 0.5 * PI),
    ];
    let (r, w) = (6.0f64, 2.0f64);
    let (t, x) = ((w / r).asin(), (r * r - w * w).sqrt());
    let keyhole = vec![
        arc([0.0, 0.0], r, t, 2.0 * PI - t),
        line([x, -w], [13.0, -w]),
        line([13.0, -w], [13.0, w]),
        line([13.0, w], [x, w]),
    ];
    for (segs, sizes) in [(d, vec![0.3, 1.0, 2.0]), (keyhole, vec![0.3, 1.0, 1.4])] {
        let outer = Loop2 { segs };
        let holes = vec![];
        let part = extrude_local(&Profile { outer, holes }, tall).unwrap();
        let edges = part.edges();
        let low = |i: &usize| edges[*i].start.z.max(edges[*i].end.z) < 1e-9;
        let upright = |i: &usize| (edges[*i].start.z - edges[*i].end.z).abs() > 1e-9;
        let every = 0..edges.len();
        let but_foot = every.clone().filter(|i| !low(i)).collect::<Vec<_>>();
        let uprights = every.clone().filter(upright).collect::<Vec<_>>();
        for s in sizes {
            let taken = |picks: &[usize]| {
                let out = chamfer_edges(&part, picks, s).unwrap();
                let points = |e: &&Arc<Edge>| matches!(e.curve, nurbix_brep::Curve::Polyline(_));
                assert_eq!(out.edges().iter().filter(points).count(), 0, "{s}");
                fine_volume(&part, 2e-4) - fine_volume(&out, 2e-4)
            };
            let all = taken(&every.clone().collect::<Vec<_>>());
            let twice = 2.0 * taken(&but_foot) - taken(&uprights);
            assert!((all - twice).abs() < 0.01, "{s}: {all} and {twice}");
        }
    }
}

/// Every edge of a plate whose outline has arcs and corners rounded in one step: a D, a lens, a
/// plate with three round corners and a sharp one, up to a ball as round as those corners. The
/// solid is the plate shrunk by the ball and grown by it again, which tells its volume exactly;
/// its faces are planes, cylinders, tori and balls.
#[test]
fn every_edge_of_a_plate_with_arcs_and_corners_is_rounded_in_one_step() {
    let (tall, turn) = (7.0, 0.5 * PI);
    let line = |a: [f64; 2], b: [f64; 2]| Seg2::Line { a, b };
    let arc = |center: [f64; 2], r: f64, a0: f64, a1: f64| Seg2::Arc { center, r, a0, a1 };
    // the piece of a disc of radius `r` beyond a line `d` from its centre: area and outline
    let beyond = |r: f64, d: f64| {
        let (half, chord) = ((d / r).acos(), (r * r - d * d).sqrt());
        (r * r * half - d * chord, 2.0 * r * half, 2.0 * chord)
    };
    // the outlines, and the area and the length of each moved in by the ball's radius
    type Moved = Box<dyn Fn(f64) -> (f64, f64) + Sync>;
    let d = vec![
        line([0.0, 8.0], [0.0, -8.0]),
        arc([0.0, 0.0], 8.0, -turn, turn),
    ];
    let d_moved = move |s: f64| {
        let (area, round, chord) = beyond(8.0 - s, s);
        (area, round + chord)
    };
    let at = (7.0f64 / 12.0).acos();
    let lens = vec![
        arc([-7.0, 0.0], 12.0, -at, at),
        arc([7.0, 0.0], 12.0, PI - at, PI + at),
    ];
    let lens_moved = move |s: f64| {
        let (area, round, _) = beyond(12.0 - s, 7.0);
        (2.0 * area, 2.0 * round)
    };
    let (w, h) = (20.0, 14.0);
    let plate = vec![
        line([0.0, 0.0], [w - 2.0, 0.0]),
        arc([w - 2.0, 2.0], 2.0, -turn, 0.0),
        line([w, 2.0], [w, h - 2.0]),
        arc([w - 2.0, h - 2.0], 2.0, 0.0, turn),
        line([w - 2.0, h], [2.0, h]),
        arc([2.0, h - 2.0], 2.0, turn, PI),
        line([0.0, h - 2.0], [0.0, 0.0]),
    ];
    let plate_moved = move |s: f64| {
        let (a, b, r) = (w - 2.0 * s, h - 2.0 * s, 2.0 - s);
        let (cut, less) = (3.0 * (1.0 - PI / 4.0) * r * r, 3.0 * (2.0 - turn) * r);
        (a * b - cut, 2.0 * (a + b) - less)
    };
    let all: [(&str, Vec<Seg2>, Moved); 3] = [
        ("D", d, Box::new(d_moved)),
        ("lens", lens, Box::new(lens_moved)),
        ("plate", plate, Box::new(plate_moved)),
    ];
    all.into_par_iter().for_each(|(name, segs, moved)| {
        let count = segs.len();
        let outer = Loop2 { segs: segs.clone() };
        let holes = Vec::new();
        let part = extrude_local(&Profile { outer, holes }, tall).unwrap();
        for s in [0.4, 1.3, 2.0] {
            let every: Vec<usize> = (0..part.edges().len()).collect();
            let out = fillet_edges(&part, &every, s).unwrap();
            let (area, round) = moved(s);
            let inner = tall - 2.0 * s;
            let skin = (2.0 * area + round * inner) * s;
            let bends = (PI * inner + turn * round) * s * s;
            let want = area * inner + skin + bends + 4.0 / 3.0 * PI * s * s * s;
            let got = fine_volume(&out, 1e-4);
            // (the mesh of the rounds lies within by about two thirds of its deflection)
            assert!((got - want).abs() < 0.04, "{name} {s}: {got} for {want}");
            let plain = |f: &Face| {
                let s = &f.surface;
                matches!(s, Surface::Plane(_) | Surface::Cylinder { .. })
                    || matches!(s, Surface::Torus { .. } | Surface::Sphere { .. })
            };
            assert!(out.faces.iter().all(plain), "{name} {s}");
            // the plate's own faces, a round for every edge that is sharp and one along each
            // piece of the outline, a ball in every sharp corner
            let sharp = if *name == "plate" { 1 } else { 2 };
            assert_eq!(out.faces.len(), 2 + 3 * count + 3 * sharp, "{name} {s}");
        }
    });
}

/// The volume of a solid of planes and rounds, from a mesh that lies this close to them.
fn fine_volume(p: &Part, deflection: f64) -> f64 {
    let mut fine = nurbix_brep::TessParams::for_part(p);
    fine.deflection = deflection;
    let (mut m, rep) = nurbix_brep::tessellate_part(p, &fine);
    m.weld(1e-6);
    assert!(rep.failed_faces == 0 && m.is_watertight());
    m.signed_volume()
}

/// Every edge of a pocket (or a boss) with corners inwards and outwards: its uprights, its rim and
/// its floor meet in balls and quarter rings.
#[test]
fn every_edge_of_a_pocket_with_an_inner_corner_is_rounded_in_one_step() {
    use nurbix_brep::profile::{Loop2, Profile, Seg2};
    use std::f64::consts::PI;
    let corners = [
        [0.0, 0.0],
        [20.0, 0.0],
        [20.0, 8.0],
        [8.0, 8.0],
        [8.0, 18.0],
        [0.0, 18.0],
    ];
    let segs = (0..6).map(|i| Seg2::Line {
        a: corners[i],
        b: corners[(i + 1) % 6],
    });
    let outer = Loop2 {
        segs: segs.collect(),
    };
    let holes = Vec::new();
    let (tall, area) = (6.0, 20.0 * 8.0 + 8.0 * 10.0);
    let shape = extrude_local(&Profile { outer, holes }, tall).unwrap();
    let block = box_part(36.0, 34.0, 20.0);
    let block = block.transformed(&Xform::translation(Vec3::new(-8.0, -8.0, -20.0)));
    let sunk = shape.transformed(&Xform::translation(Vec3::new(0.0, 0.0, -tall)));
    let own = |p: &Part, low: f64| {
        let edges = p.edges();
        let on = |v: Vec3| {
            let inside = v.x > -1e-6 && v.x < 20.0 + 1e-6 && v.y > -1e-6 && v.y < 18.0 + 1e-6;
            inside && v.z > low - 1e-6 && v.z < low + tall + 1e-6
        };
        let all = (0..edges.len()).filter(|&i| on(edges[i].start) && on(edges[i].end));
        all.collect::<Vec<usize>>()
    };
    let solids = [
        (boolean(&block, &sunk, BoolOp::Subtract).unwrap(), -tall),
        (boolean(&block, &shape, BoolOp::Union).unwrap(), 0.0),
    ];
    solids.par_iter().for_each(|(part, low)| {
        let edges = own(part, *low);
        assert_eq!(edges.len(), 18);
        for s in [0.5, 1.5, 2.5] {
            let out = fillet_edges(part, &edges, s).unwrap();
            // five corners lose what the sixth gains; what the rim takes the foot gives, but
            // for the bends
            let ground = area - 4.0 * (1.0 - PI / 4.0) * s * s;
            let bends = 2.0 * PI * (5.0 / 3.0 - PI / 2.0) * s * s * s;
            let own = (ground * tall + bends) * if *low < 0.0 { -1.0 } else { 1.0 };
            let want = 36.0 * 34.0 * 20.0 + own;
            let got = fine_volume(&out, 1e-4);
            assert!((got - want).abs() < 0.04, "{low} {s}: {got} for {want}");
            let free = |f: &&Face| matches!(f.surface, Surface::Nurbs(_));
            assert_eq!(out.faces.iter().filter(free).count(), 0, "{low} {s}");
            // its floor or top, walls, uprights, rounds of both outlines and what turns them
            assert_eq!(out.faces.len(), 6 + 1 + 6 + 6 + 12 + 12, "{low} {s}");
        }
    });
}

/// Edges shorter than the ball can follow, and small faces it cannot touch, are swallowed: the box
/// is rounded as if the narrow bevel and the small cut off its corners were not there.
#[test]
fn a_ball_too_big_for_a_narrow_bevel_rounds_over_it() {
    use std::f64::consts::PI;
    let sides = [24.0, 18.0, 14.0];
    let block = box_part(sides[0], sides[1], sides[2]);
    let near = |a: f64, b: f64| (a - b).abs() < 1e-6;
    let edge = edge_at(&block, |v| near(v.y, 0.0) && near(v.z, sides[2]));
    let bevelled = fillet_edge(&block, edge, 0.6, true).unwrap();
    // (a slanted slab over the corner far from the bevel)
    let slab = box_part(40.0, 40.0, 10.0);
    let axis = Vec3::new(-1.0, 1.0, 0.0) / 2.0f64.sqrt();
    let lean = Xform::rotation_about(axis, 2.0f64.sqrt().atan());
    let n = Vec3::new(1.0, 1.0, 1.0) / 3.0f64.sqrt();
    let lean = slab
        .transformed(&Xform::translation(Vec3::new(-20.0, -20.0, 0.0)))
        .transformed(&lean);
    let up = lean.faces.iter().any(|f| match &f.surface {
        Surface::Plane(at) => (at.z / at.z.length() - n).length() < 1e-9,
        _ => false,
    });
    assert!(up);
    let at = Vec3::new(sides[0], sides[1], sides[2]) - n * 0.9;
    let cut = lean.transformed(&Xform::translation(at));
    let both = boolean(&bevelled, &cut, BoolOp::Subtract).unwrap();
    for (part, edges) in [(&bevelled, 15), (&both, 18)] {
        assert_eq!(part.edges().len(), edges);
        let every: Vec<usize> = (0..edges).collect();
        let r = 2.0;
        let out = fillet_edges(part, &every, r).unwrap();
        let [a, b, c] = sides.map(|s| s - 2.0 * r);
        let skin = 2.0 * (a * b + b * c + c * a) * r;
        let want = a * b * c + skin + PI * r * r * (a + b + c) + 4.0 / 3.0 * PI * r * r * r;
        let got = fine_volume(&out, 1e-4);
        assert!((got - want).abs() < 0.06, "{got} for {want}");
        assert_eq!(out.faces.len(), 6 + 12 + 8);
    }
}

/// An edge that goes on smoothly where the solid grows out (up the round at the foot of a block)
/// is rounded up to there: its round ends flat, and nothing beside it is cut.
#[test]
fn an_edge_that_ends_at_a_foot_round_ends_flat() {
    let near = |a: f64, b: f64| (a - b).abs() < 1e-6;
    let block =
        box_part(20.0, 15.0, 20.0).transformed(&Xform::translation(Vec3::new(8.0, 8.0, 5.0)));
    let part = boolean(&box_part(40.0, 30.0, 10.0), &block, BoolOp::Union).unwrap();
    for (r, size) in [(2.0, 1.0), (2.0, 3.0), (3.0, 3.0)] {
        let foot = edge_at(&part, |v| near(v.y, 8.0) && near(v.z, 10.0));
        let first = fillet_edge(&part, foot, r, false).unwrap();
        let post = edge_at(&first, |v| near(v.x, 8.0) && near(v.y, 8.0));
        for (chamfer, area) in [
            (true, 0.5 * size * size),
            (false, (1.0 - PI / 4.0) * size * size),
        ] {
            let made = fillet_edge(&first, post, size, chamfer).unwrap();
            let got = measure(&first).unwrap().0 - measure(&made).unwrap().0;
            let want = area * (15.0 - r);
            assert!((got - want).abs() < 1e-3, "{r}, {size}: {got}, not {want}");
            assert_eq!(made.faces.len(), first.faces.len() + 2);
        }
    }
}

/// A block 16 wide with a bore along x and a thin hole, `slant` from square to the bore's wall,
/// that runs from the bore out through the top.
fn slanted_hole(slant: f64, bore: f64, hole: f64) -> Part {
    let block = box_part(16.0, 16.0, 16.0);
    let along = |o: Vec3, axis: Vec3| Frame::new(o, axis, Vec3::new(0.0, 1.0, 0.0));
    let bored = along(Vec3::new(-1.0, 8.0, 8.0), Vec3::new(1.0, 0.0, 0.0));
    let bored = cylinder_part_in(bored, bore, 18.0);
    let axis = Vec3::new(slant.sin(), 0.0, slant.cos());
    let thin = along(Vec3::new(4.0, 8.0, 8.0), axis);
    let thin = cylinder_part_in(thin, hole, 9.0 / slant.cos());
    let part = boolean(&block, &bored, BoolOp::Subtract).unwrap();
    boolean(&part, &thin, BoolOp::Subtract).unwrap()
}

/// The rim of a thin slanted hole in a bore: at its sharp end the ball goes round a bend that is
/// tighter the more the hole slants. Up to the size where the way of the ball's middle bends as
/// tightly as the ball itself the round is exact; beyond, it would fold back over itself, and is
/// refused as too large.
#[test]
fn a_slanted_rim_is_rounded_until_the_round_folds() {
    let bore = 2.6;
    for (deg, hole) in [
        (20, 0.28),
        (30, 0.28),
        (40, 0.5),
        (50, 0.28),
        (50, 0.5),
        (60, 0.5),
    ] {
        let slant = f64::from(deg).to_radians();
        // how tightly the way of the middle bends at the sharp end: it lies on the cylinders
        // the ball's radius outside the hole and outside the bore
        let bend = |r: f64| {
            let across = 1.0 / ((hole + r) * slant.cos()) + slant.tan() / (bore + r);
            1.0 / across.hypot(1.0 / (bore + r))
        };
        let (mut fits, mut folds) = (0.0, 10.0);
        for _ in 0..50 {
            let r = 0.5 * (fits + folds);
            *if bend(r) > r { &mut fits } else { &mut folds } = r;
        }
        let part = slanted_hole(slant, bore, hole);
        let on_the_bore = |p: Vec3| ((p.y - 8.0).hypot(p.z - 8.0) - bore).abs() < 1e-4;
        let rim = edge_at(&part, |p| {
            on_the_bore(p) && p.z > 8.0 && p.x > 0.1 && p.x < 15.9
        });
        for part_of in [0.3, 0.7, 0.95] {
            let what = format!("{deg} degrees, hole {hole}, {part_of} of {fits:.3}");
            let out = fillet_chain(&part, rim, part_of * fits, false);
            let out = out.unwrap_or_else(|e| panic!("{what}: {e}"));
            assert!(measure(&out).is_ok(), "{what}");
            let off = off_its_faces(&out);
            assert!(off < 1e-5, "{what}: {off}");
        }
        for part_of in [1.05, 1.5] {
            let out = fillet_chain(&part, rim, part_of * fits, false);
            let refused = matches!(out, Err(nurbix_brep::FilletError::BadSize));
            assert!(
                refused,
                "{deg} degrees, hole {hole}, {part_of} of {fits:.3}"
            );
        }
    }
}
/// The wall of a thin slanted hole closes at the settings booleans see their solids with too: a
/// chord most of the way round it once ran beside the rim and doubled an edge of it.
#[test]
fn thin_slanted_holes_are_closed_without_refinement() {
    for (bore, deg) in [(2.0, 20), (2.0, 30), (2.0, 40), (2.6, 30), (4.0, 30)] {
        for hole in [0.15, 0.28] {
            let part = slanted_hole(f64::from(deg).to_radians(), bore, hole);
            let size = part.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
            let coarse = nurbix_brep::TessParams {
                deflection: size * 4e-4,
                max_angle: 0.15,
                refine: false,
            };
            let (mut mesh, told) = nurbix_brep::tessellate_part(&part, &coarse);
            mesh.weld(size * 5e-7);
            assert_eq!(told.failed_faces, 0);
            assert!(mesh.is_watertight(), "{deg} degrees, {hole} in {bore}");
        }
    }
}

/// A plate 40 by 30 by 20 whose upright corners are rounded by 3, and its top rim by 6 (or
/// bevelled): in the corners the rim's faces end in a point, and above it the round's (or the
/// bevel's) long pieces meet in mitres. Closed as booleans see it, and hollowed exactly, closed
/// and open.
#[test]
fn a_plate_whose_rim_is_wider_than_its_corners_is_hollowed_exactly() {
    let (w, h, high, r, size, t) = (40.0, 30.0, 20.0, 3.0, 6.0, 2.0);
    let plate = box_part(w, h, high);
    let edges = plate.edges();
    let up: Vec<usize> = (0..edges.len())
        .filter(|&i| (edges[i].end.z - edges[i].start.z).abs() > 1.0)
        .collect();
    let plate = fillet_edges(&plate, &up, r).unwrap();
    let rim = edge_at(&plate, |p| (p.z - high).abs() < 1e-9);
    // the outline's area, moved in by `l`
    let area = |l: f64| {
        (w - 2.0 * l) * (h - 2.0 * l) - 4.0 * f64::max(r - l, 0.0).powi(2) * (1.0 - PI / 4.0)
    };
    let sum = |deep: f64, of: &dyn Fn(f64) -> f64| -> f64 {
        let n = 20000;
        let slices = (0..n).map(|i| of(deep * (i as f64 + 0.5) / n as f64));
        slices.sum::<f64>() * deep / n as f64
    };
    for bevel in [false, true] {
        let part = fillet_chain(&plate, rim, size, bevel).unwrap();
        let scale = part.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
        let coarse = nurbix_brep::TessParams {
            deflection: scale * 4e-4,
            max_angle: 0.15,
            refine: false,
        };
        let (mut mesh, told) = nurbix_brep::tessellate_part(&part, &coarse);
        mesh.weld(scale * 5e-7);
        assert!(mesh.is_watertight() && told.failed_faces == 0, "{bevel}");
        // the wall's inner side `d` below its top, and in the way out of an open one
        let small = size - t;
        let slope = size + t * 2f64.sqrt();
        let inside = |d: f64| match bevel {
            true => area(f64::max(slope - t - d, t)),
            false => area(size - (small * small - (small - d) * (small - d)).sqrt()),
        };
        let deep = if bevel { slope - 2.0 * t } else { small };
        let closed = sum(deep, &inside) + area(t) * (high - 2.0 * t - deep);
        let what = format!("bevel {bevel}");
        hollowed(&what, &part, &[], closed);
        let mouth = match bevel {
            true => sum(t, &|d| area(slope - d)),
            false => area(size) * t,
        };
        let open = [flat_at(&part, high)];
        hollowed(&format!("{what}, open"), &part, &open, closed + mouth);
    }
}

/// A round that runs from mitre to mitre along a plate's side is closed at the settings booleans
/// see it with, and is no bevel there: chords cut its ends off in ears, which the round across
/// the mitre had too.
#[test]
fn rounds_from_mitre_to_mitre_are_round_without_refinement() {
    let plate = box_part(20.0, 14.0, 6.0);
    let edges = plate.edges();
    let rim: Vec<usize> = (0..edges.len())
        .filter(|&i| edges[i].start.z > 5.9 && edges[i].end.z > 5.9)
        .collect();
    for size in [0.4, 1.0, 2.5] {
        let part = fillet_edges(&plate, &rim, size).unwrap();
        let scale = part.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
        for (off, max_angle) in [(1e-3, 0.2), (4e-4, 0.15), (1e-4, 0.1)] {
            let coarse = nurbix_brep::TessParams {
                deflection: scale * off,
                max_angle,
                refine: false,
            };
            let (mut mesh, told) = nurbix_brep::tessellate_part(&part, &coarse);
            let volume = mesh.signed_volume();
            mesh.weld(scale * 5e-7);
            let what = format!("round {size} at {off}");
            assert!(mesh.is_watertight() && told.failed_faces == 0, "{what}");
            let exact = measure(&part).unwrap().0;
            let skin = 4.0 * off * scale * 68.0 * 1.6 * size;
            assert!((volume - exact).abs() < skin, "{what}: {volume}, {exact}");
        }
    }
}
