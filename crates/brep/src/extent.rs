//! The box round a part: round its edges, and where a face bulges out past those (a dome, a
//! ring, the tip of a cone, a free-form skin) round that too.

use crate::geom::{Frame, NurbsPatch, Surface};
use crate::tess::{face_outline, outline_contains, outline_holds, well_placed};
use crate::topo::{Edge, Face, Part};
use nurbix_nurbs::Vec3;
use std::sync::{Arc, Weak};

type Bounds = (Vec3, Vec3);

const AXES: [Vec3; 6] = [
    Vec3::new(1.0, 0.0, 0.0),
    Vec3::new(-1.0, 0.0, 0.0),
    Vec3::new(0.0, 1.0, 0.0),
    Vec3::new(0.0, -1.0, 0.0),
    Vec3::new(0.0, 0.0, 1.0),
    Vec3::new(0.0, 0.0, -1.0),
];

fn with(b: Option<Bounds>, p: Vec3) -> Option<Bounds> {
    let (lo, hi) = b.unwrap_or((p, p));
    Some((
        Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z)),
        Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z)),
    ))
}

/// How far `p` lies out of the box the way of `d`, one of [`AXES`].
fn past(b: Option<Bounds>, d: Vec3, p: Vec3) -> f64 {
    let Some((lo, hi)) = b else {
        return f64::MAX;
    };
    let end = if d.x + d.y + d.z > 0.0 { hi } else { lo };
    (p - end).dot(d)
}

/// The box round `part`; `None` where it has neither edges nor faces with an extent.
pub(crate) fn of(part: &Part) -> Option<Bounds> {
    let mut all: Option<Bounds> = None;
    for e in part.edges() {
        let (lo, hi) = e.extent();
        all = with(with(all, lo), hi);
    }
    for f in &part.faces {
        all = with_face(all, f);
    }
    all
}

/// The box `all`, that takes the face's edges in, wide enough for the face.
fn with_face(all: Option<Bounds>, f: &Face) -> Option<Bounds> {
    match &f.surface {
        // (nothing of these lies further out than their borders)
        Surface::Plane(_) | Surface::Cylinder { .. } | Surface::Extrusion { .. } => all,
        Surface::Mesh(m) => m.points.iter().fold(all, |all, p| with(all, *p)),
        Surface::Cone {
            frame,
            radius,
            semi_angle,
        } => {
            let tip = frame.o - frame.z * (radius / semi_angle.tan());
            with_points(all, f, &[tip])
        }
        Surface::Sphere { frame, radius } => {
            let ends = AXES.map(|d| frame.o + d * *radius);
            with_points(all, f, &ends)
        }
        Surface::Torus {
            frame,
            major,
            minor,
        } => {
            let ends = AXES.map(|d| ring_end(frame, *major, *minor, d));
            with_points(all, f, &ends)
        }
        Surface::Nurbs(n) => with_free(all, f, Some((n, 0.0))),
        Surface::Offset { base, d } => match &**base {
            Surface::Nurbs(n) => with_free(all, f, Some((n, *d))),
            _ => with_free(all, f, None),
        },
        Surface::Revolution { .. } | Surface::Screw { .. } => with_free(all, f, None),
    }
}

/// The point of a ring that lies furthest the way of `d`.
fn ring_end(frame: &Frame, major: f64, minor: f64, d: Vec3) -> Vec3 {
    let flat = d - frame.z * d.dot(frame.z);
    // (lying flat a whole circle of it does)
    let out = match flat.length() {
        l if l > 1e-9 => flat * (1.0 / l),
        _ => frame.x,
    };
    frame.o + out * major + d * minor
}

/// The box with those of the points of the face's surface taken in that lie on the face.
fn with_points(all: Option<Bounds>, f: &Face, points: &[Vec3]) -> Option<Bounds> {
    let size = all.map_or(0.0, |(lo, hi)| (hi - lo).length());
    let tiny = 1e-9 * size;
    let out: Vec<Vec3> = (points.iter().copied())
        .filter(|p| p.x.is_finite() && AXES.iter().any(|d| past(all, *d, *p) > tiny))
        .collect();
    if out.is_empty() {
        return all;
    }
    if f.loops.is_empty() {
        return out.into_iter().fold(all, with);
    }
    let placed = well_placed(f).unwrap_or_else(|| f.clone());
    let fine = 1e-4 * f64::max(size, 1e-6);
    let Some(outline) = face_outline(&placed, fine) else {
        return all;
    };
    // (at a pole or a tip the outline ends: told close by)
    let on = |p: &Vec3| {
        let little = 1e-6 * f64::max(size, 1e-6);
        AXES.iter().any(|d| {
            let (u, v) = placed.surface.inverse(*p + *d * little, None);
            outline_contains(&placed, &outline, placed.surface.point(u, v))
        })
    };
    out.into_iter().filter(on).fold(all, with)
}

/// The box of a face on a free-form surface, kept with that: the face's edges (known by where
/// they are, which nothing else can be as long as they are named here), how far off the surface
/// it lies, and the box.
pub(crate) struct FaceBox {
    edges: Vec<Weak<Edge>>,
    off: f64,
    bounds: Option<Bounds>,
}

impl FaceBox {
    fn is_of(&self, f: &Face, off: f64) -> bool {
        let mut own = self.edges.iter().map(Weak::as_ptr);
        let mut same = f.loops.iter().flat_map(|l| &l.coedges);
        self.off == off
            && own.all(|e| same.next().is_some_and(|c| Arc::as_ptr(&c.edge) == e))
            && same.next().is_none()
    }
}

/// The box with a face on a free-form surface taken in, one `off` the patch where there is one.
fn with_free(all: Option<Bounds>, f: &Face, on: Option<(&NurbsPatch, f64)>) -> Option<Bounds> {
    let Some((patch, off)) = on else {
        return with_both(all, face_box(f));
    };
    let (lo, hi) = patch.hull();
    let more = Vec3::new(1.0, 1.0, 1.0) * off.abs();
    let (lo, hi) = (lo - more, hi + more);
    let tiny = 1e-9 * all.map_or(0.0, |(lo, hi)| (hi - lo).length());
    if (AXES.iter()).all(|d| past(all, *d, lo).max(past(all, *d, hi)) <= tiny) {
        return all;
    }
    let known = |boxes: &[FaceBox]| boxes.iter().find(|b| b.is_of(f, off)).map(|b| b.bounds);
    let kept = patch.boxes.lock().ok().and_then(|b| known(&b));
    let own = kept.unwrap_or_else(|| {
        let bounds = face_box(f);
        if let Ok(mut boxes) = patch.boxes.lock() {
            // (a surface with more faces than this on it is asked again)
            if boxes.len() >= 32 {
                boxes.clear();
            }
            let edges = f.loops.iter().flat_map(|l| &l.coedges);
            let edges = edges.map(|c| Arc::downgrade(&c.edge)).collect();
            boxes.push(FaceBox { edges, off, bounds });
        }
        bounds
    });
    with_both(all, own)
}

fn with_both(all: Option<Bounds>, own: Option<Bounds>) -> Option<Bounds> {
    match own {
        Some((lo, hi)) => with(with(all, lo), hi),
        None => all,
    }
}

/// The furthest points of a face each way, looked for on a grid over it, and from the furthest
/// of that on to where it goes no further.
fn face_box(f: &Face) -> Option<Bounds> {
    const N: usize = 24;
    let mut all: Option<Bounds> = None;
    for e in f.loops.iter().flat_map(|l| &l.coedges) {
        let (lo, hi) = e.edge.extent();
        all = with(with(all, lo), hi);
    }
    let size = all.map_or(1.0, |(lo, hi)| (hi - lo).length());
    let outline = face_outline(f, 1e-3 * f64::max(size, 1e-6))?;
    let ends = |k: usize| {
        let all = outline.iter().flatten().map(|q| q[k]);
        all.fold((f64::MAX, f64::MIN), |(a, b), x| (a.min(x), b.max(x)))
    };
    let ((u0, u1), (v0, v1)) = (ends(0), ends(1));
    if u1 <= u0 || v1 <= v0 {
        return all;
    }
    let at = |(u, v): (f64, f64)| f.surface.point(u, v);
    let grid: Vec<((f64, f64), Vec3)> = (0..N * N)
        .map(|k| ((k % N) as f64 + 0.5, (k / N) as f64 + 0.5))
        .map(|(i, j)| (i / N as f64, j / N as f64))
        .map(|(i, j)| (u0 + (u1 - u0) * i, v0 + (v1 - v0) * j))
        .filter(|(u, v)| outline_holds(&outline, *u, *v))
        .map(|q| (q, at(q)))
        .collect();
    let step = [(u1 - u0) / N as f64, (v1 - v0) / N as f64];
    for d in AXES {
        let far = |x: &&((f64, f64), Vec3)| x.1.dot(d);
        let Some(&(mut q, mut p)) = grid.iter().max_by(|a, b| far(a).total_cmp(&far(b))) else {
            continue;
        };
        // (no more than about as wide as the grid is there can be further)
        let wide = [(step[0], 0.0), (0.0, step[1])].map(|(a, b)| {
            let r = ((q.0 + a).min(u1), (q.1 + b).min(v1));
            (at(r) - p).length()
        });
        if past(all, d, p) + wide[0] + wide[1] <= 1e-9 * size {
            continue;
        }
        let mut part = 0.5;
        while part > 1e-5 {
            let round = [
                (1, 0),
                (-1, 0),
                (0, 1),
                (0, -1),
                (1, 1),
                (-1, -1),
                (1, -1),
                (-1, 1),
            ];
            let next = round
                .map(|(i, j)| {
                    (
                        q.0 + i as f64 * part * step[0],
                        q.1 + j as f64 * part * step[1],
                    )
                })
                .into_iter()
                .filter(|(u, v)| outline_holds(&outline, *u, *v))
                .map(|r| (r, at(r)))
                .max_by(|a, b| a.1.dot(d).total_cmp(&b.1.dot(d)));
            match next.filter(|n| n.1.dot(d) > p.dot(d)) {
                Some(n) => (q, p) = n,
                None => part *= 0.5,
            }
        }
        all = with(all, p);
    }
    all
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::boolean::boolean;
    use crate::primitives::{box_part, cone_part, sphere_part, torus_part};
    use crate::xform::Xform;
    use nurbix_mesh::csg::BoolOp;

    fn boxed(p: &Part, lo: [f64; 3], hi: [f64; 3]) {
        let (a, b) = p.bounds().unwrap();
        let off = [a.x - lo[0], a.y - lo[1], a.z - lo[2]];
        let off = off
            .into_iter()
            .chain([b.x - hi[0], b.y - hi[1], b.z - hi[2]]);
        let most = off.fold(0.0, |m: f64, x| m.max(x.abs()));
        assert!(most < 1e-6, "{a:?} .. {b:?} is no {lo:?} .. {hi:?}");
    }

    #[test]
    fn what_bulges_out_past_its_edges_is_in_the_box() {
        boxed(&cone_part(5.0, 10.0), [-5.0, -5.0, 0.0], [5.0, 5.0, 10.0]);
        boxed(&sphere_part(4.0), [-4.0; 3], [4.0; 3]);
        boxed(&torus_part(5.0, 2.0), [-7.0, -7.0, -2.0], [7.0, 7.0, 2.0]);
        // a ball cut off by a block: no more of it than is left
        let block = box_part(20.0, 20.0, 20.0);
        let to = Vec3::new(-10.0, -10.0, 1.0);
        let block = block.transformed(&Xform::translation(to));
        let low = boolean(&sphere_part(4.0), &block, BoolOp::Subtract).unwrap();
        boxed(&low, [-4.0; 3], [4.0, 4.0, 1.0]);
        let r = 15f64.sqrt();
        let high = boolean(&sphere_part(4.0), &block, BoolOp::Intersect).unwrap();
        boxed(&high, [-r, -r, 1.0], [r, r, 4.0]);
        // and leaning over: as far as the ring's own shadow
        let lean = Xform::rotation_about(Vec3::new(0.0, 1.0, 0.0), 0.6);
        let ring = torus_part(5.0, 2.0).transformed(&lean);
        let (x, z) = (5.0 * 0.6f64.cos() + 2.0, 5.0 * 0.6f64.sin() + 2.0);
        boxed(&ring, [-x, -7.0, -z], [x, 7.0, z]);
        // half a turn of an arc is as wide as the arc, not as its chords
        let slot = crate::profile::Profile::slot(12.0, 4.0);
        let slot = crate::profile::extrude_local(&slot, 3.0).unwrap();
        let (lo, hi) = slot.bounds().unwrap();
        assert!((hi.y - lo.y - 4.0).abs() < 1e-9 && (hi.z - lo.z - 3.0).abs() < 1e-9);
        // a free-form face pulled up into a hill, and the same where a hole takes its top off
        let flat = box_part(20.0, 20.0, 5.0);
        let top = flat.faces.iter().position(|f| {
            matches!(&f.surface, Surface::Plane(fr) if fr.z.z * if f.same_sense { 1.0 } else { -1.0 } > 0.5)
        });
        let (top, shaping) = (top.unwrap(), crate::sculpt::Shaping::default());
        let net = crate::sculpt::net(&flat, top, &shaping).unwrap();
        let mid = net.nearest(Vec3::new(9.0, 11.0, 5.0)).unwrap();
        let moves = vec![(
            [mid / net.size().1, mid % net.size().1],
            Vec3::new(0.0, 0.0, 8.0),
        )];
        let shaping = crate::sculpt::Shaping { moves, ..shaping };
        let hill = crate::sculpt::sculpt(&flat, top, &shaping).unwrap();
        let drill = crate::primitives::cylinder_part(2.0, 30.0);
        let drill = drill.transformed(&Xform::translation(Vec3::new(9.0, 11.0, 0.0)));
        let holed = boolean(&hill, &drill, BoolOp::Subtract).unwrap();
        for part in [hill, holed] {
            let fine = crate::TessParams {
                deflection: 1e-4,
                max_angle: 0.05,
                refine: true,
            };
            let top = crate::tessellate_part(&part, &fine).0.bounds().unwrap().1.z;
            let (_, hi) = part.bounds().unwrap();
            assert!(top > 5.5 && (hi.z - top).abs() < 2e-3, "{} for {top}", hi.z);
        }
    }
}
