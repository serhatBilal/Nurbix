//! The curves between the surfaces a mesh was sorted into: the exact line, circle or ellipse
//! where two of them meet in one, else a spline along both through the mesh's corners.

use super::fit::{across, circle_through, eigen, mean, unit, Kind};
use crate::geom::{Curve, Frame, Surface};
use crate::ssi::curve_through;
use nurbix_nurbs::Vec3;
use std::sync::Arc;

/// A surface of the solid being made: what it is, and as the solid's faces have it.
pub(super) struct Side<'a> {
    pub(super) kind: &'a Kind,
    pub(super) surface: &'a Surface,
}

/// The circle about `axis` through `o` that `points` run along (all within `tol` of it), turned
/// their way.
fn circle_about(o: Vec3, axis: Vec3, points: &[Vec3], tol: f64) -> Option<Curve> {
    let along = points.iter().map(|p| (*p - o).dot(axis)).sum::<f64>() / points.len() as f64;
    let c = o + axis * along;
    let r = points.iter().map(|p| (*p - c).length()).sum::<f64>() / points.len() as f64;
    let off = |p: &Vec3| {
        let z = (*p - c).dot(axis);
        ((*p - c - axis * z).length() - r).hypot(z)
    };
    if r <= 10.0 * tol || points.iter().any(|p| off(p) > tol) {
        return None;
    }
    let turn: f64 = (points.windows(2))
        .map(|w| {
            let (a, b) = (w[0] - c, w[1] - c);
            a.cross(b).dot(axis).atan2(a.dot(b))
        })
        .sum();
    let z = if turn >= 0.0 { axis } else { -axis };
    Some(Curve::Circle {
        frame: Frame::new(c, z, points[0] - c),
        radius: r,
    })
}

/// The circle or ellipse in which the plane through `o` square to `n` cuts the cylinder
/// (`at`, `axis`, `r`), turned the way of `points`.
fn slanted(o: Vec3, n: Vec3, cylinder: (Vec3, Vec3, f64), points: &[Vec3]) -> Option<Curve> {
    let (at, axis, r) = cylinder;
    let cos = n.dot(axis);
    if cos.abs() < 1e-3 {
        return None;
    }
    let c = at + axis * ((o - at).dot(n) / cos);
    let down = axis - n * cos;
    let turn: f64 = (points.windows(2))
        .map(|w| {
            let (a, b) = (w[0] - c, w[1] - c);
            a.cross(b).dot(n).atan2(a.dot(b))
        })
        .sum();
    let z = if turn >= 0.0 { n } else { -n };
    (down.length() > 1e-7).then(|| Curve::Ellipse {
        frame: Frame::new(c, z, down),
        a: r / cos.abs(),
        b: r,
    })
}

/// The circle best through `points`, wherever it lies.
fn any_circle(points: &[Vec3], tol: f64) -> Option<Curve> {
    let m = mean(points);
    let mut a = [[0.0; 3]; 3];
    for p in points {
        let d = *p - m;
        let d = [d.x, d.y, d.z];
        for i in 0..3 {
            for j in 0..3 {
                a[i][j] += d[i] * d[j];
            }
        }
    }
    let n = eigen(a).0[0];
    let n = unit(Vec3::new(n[0], n[1], n[2]));
    let (e1, e2) = across(n);
    let flat: Vec<[f64; 2]> = (points.iter())
        .map(|p| [(*p - m).dot(e1), (*p - m).dot(e2)])
        .collect();
    let (c, _) = circle_through(&flat)?;
    circle_about(m + e1 * c[0] + e2 * c[1], n, points, tol)
}

/// The curve between the surfaces `a` and `b` that runs through `points` in order (corners of
/// the mesh, on both within `tol`; a ring where the first is the last), and its ends. A ring no
/// other border begins on (`alone`) may begin beside its first point.
pub(super) fn border(
    points: &[Vec3],
    a: Side,
    b: Side,
    alone: bool,
    tol: f64,
    size: f64,
) -> (Curve, Vec3, Vec3) {
    let (first, last) = (points[0], points[points.len() - 1]);
    let ring = points.len() > 3 && (first - last).length() <= 1e-12 * size;
    let off = |p: Vec3| a.kind.off(p).abs().max(b.kind.off(p).abs());
    // the points follow each other along it, and between them it stays on both surfaces and
    // does not stray
    let runs = |c: &Curve, slack: f64| {
        let ts: Vec<f64> = points.iter().map(|p| c.inverse(*p)).collect();
        let near = (points.iter().zip(&ts)).all(|(p, t)| (c.point(*t) - *p).length() <= slack);
        near && ts.windows(2).zip(points.windows(2)).all(|(w, p)| {
            let by = match c.period() {
                Some(round) => (w[1] - w[0] + 0.5 * round).rem_euclid(round) - 0.5 * round,
                None => w[1] - w[0],
            };
            let (mid, long) = ((p[0] + p[1]) * 0.5, (p[1] - p[0]).length());
            by > 0.0
                && [0.25, 0.5, 0.75].iter().all(|f| {
                    let q = c.point(w[0] + f * by);
                    off(q) <= slack && (q - mid).length() <= 0.75 * long + slack
                })
        })
    };
    let close = 4.0 * tol;
    if !ring {
        let line = Curve::Line {
            o: first,
            dir: last - first,
        };
        if (last - first).length() > 0.0 && runs(&line, close) {
            return (line, first, last);
        }
    }
    let begun = |c: Curve| {
        if ring && alone {
            let on = c.point(c.inverse(first));
            return (c, on, on);
        }
        (c, first, last)
    };
    let plane = |k: &Kind| match k {
        Kind::Plane { n, o } => Some((*o, *n)),
        _ => None,
    };
    let mut ways: Vec<Curve> = Vec::new();
    // both turning about one axis (a plane about any axis square to it, a ball about any
    // through its centre)
    let axes = [a.kind.axis(), b.kind.axis()];
    if let Some((o, axis)) = axes[0].or(axes[1]) {
        ways.extend(circle_about(o, axis, points, close));
    }
    for (p, c) in [(a.kind, b.kind), (b.kind, a.kind)] {
        if let (Some((o, n)), Kind::Cylinder { o: at, axis, r }) = (plane(p), c) {
            ways.extend(slanted(o, n, (*at, *axis, *r), points));
        }
    }
    if points.len() > 3 {
        ways.extend(any_circle(points, close));
    }
    if let Some(c) = ways.into_iter().find(|c| runs(c, close)) {
        return begun(c);
    }
    // a spline: with points between the mesh's, where the surfaces cross or touch
    let between = 7usize.div_ceil(points.len() - 1);
    let mut all = Vec::with_capacity((between + 1) * points.len());
    for w in points.windows(2) {
        all.push(w[0]);
        let long = (w[1] - w[0]).length();
        for k in 1..=between {
            let p = w[0] + (w[1] - w[0]) * (k as f64 / (between + 1) as f64);
            let q = corner(p, &[a.kind, b.kind], 0.3 * long);
            if off(q) <= tol && q != p {
                all.push(q);
            }
        }
    }
    all.push(last);
    if all.len() > points.len() {
        let (curve, _) = curve_through(&all, ring, a.surface, b.surface, tol, size);
        let whole = match &curve {
            Curve::Nurbs(c) => {
                let (s, e) = c.domain();
                (c.point_at(s) - first).length() <= close
                    && (c.point_at(e) - last).length() <= close
            }
            _ => false,
        };
        if whole && runs(&curve, 10.0 * tol) {
            return (curve, first, last);
        }
    }
    (Curve::Polyline(Arc::new(points.to_vec())), first, last)
}

/// The place near `p` on all of `kinds` (which it is within `most` of): the corners of a file
/// are rounded, those of the solid need not be.
pub(super) fn corner(p: Vec3, kinds: &[&Kind], most: f64) -> Vec3 {
    let mut q = p;
    for _ in 0..12 {
        let mut a = [[0.0; 3]; 3];
        let mut b = Vec3::ZERO;
        let mut worst = 0.0f64;
        for k in kinds {
            let (n, off) = (k.normal(q), k.off(q));
            let row = [n.x, n.y, n.z];
            for i in 0..3 {
                for j in 0..3 {
                    a[i][j] += row[i] * row[j];
                }
            }
            b += n * off;
            worst = worst.max(off.abs());
        }
        if worst < 1e-13 {
            break;
        }
        // (directions none of them holds, or two hold but for a hair, are left)
        let (ways, held) = eigen(a);
        for (w, h) in ways.iter().zip(held) {
            if h > 1e-5 {
                let w = Vec3::new(w[0], w[1], w[2]);
                q = q - w * (w.dot(b) / h);
            }
        }
    }
    if (q - p).length() <= most {
        q
    } else {
        p
    }
}

/// The surface of a whole ball or ring without a border, as a face of its own.
pub(super) fn whole(kind: &Kind) -> Option<crate::topo::Part> {
    let world = Frame::world();
    let to = |o: Vec3, axis: Vec3| {
        crate::xform::Xform::from_frames(&world, &Frame::new(o, axis, across(axis).0))
    };
    match *kind {
        Kind::Sphere { c, r } => {
            let up = Vec3::new(0.0, 0.0, 1.0);
            Some(crate::primitives::sphere_part(r).transformed(&to(c, up)))
        }
        Kind::Torus {
            c,
            axis,
            major,
            minor,
        } if major > minor => {
            Some(crate::primitives::torus_part(major, minor).transformed(&to(c, axis)))
        }
        _ => None,
    }
}

/// How much a triangle's surface bulges over it: the volume between the triangle `p` (its
/// corners on `kind`, `n` its normal, `area` its area) and the surface, to add to the mesh's.
pub(super) fn bulge(kind: &Kind, mid: Vec3, n: Vec3, area: f64) -> f64 {
    let out = kind.normal(mid).dot(n).signum();
    -0.75 * kind.off(mid) * out * area
}
