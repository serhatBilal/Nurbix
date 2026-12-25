//! A strip of rolling balls (or a chamfer's) with its true sections: each the ball's own arc, a
//! rational quadratic, or a chamfer's line, skinned along the travel. The strip's two sides are
//! the borders of that surface, so its edges with the faces lie on it exactly, and on the faces
//! as near as the sections are close.

use super::direct_free::arc;
use super::free::circumcentre;
use crate::geom::{Curve, Surface};
use crate::topo::Edge;
use nurbix_nurbs::{NurbsCurve, NurbsSurface, Vec3, Vec4};
use std::sync::Arc;

/// The curve of one section, given by its points from one face to the other.
pub(super) fn section(row: &[Vec3], chamfer: bool, tol: f64) -> Option<NurbsCurve> {
    let last = row.len() - 1;
    if chamfer {
        let ends = [row[0], row[last]];
        return NurbsCurve::new_bspline(1, vec![0.0, 0.0, 1.0, 1.0], &ends).ok();
    }
    let c = circumcentre(row[0], row[last / 2], row[last])?;
    let r = (row[0] - c).length();
    let on = row.iter().all(|p| ((*p - c).length() - r).abs() <= tol);
    on.then(|| arc(c, row[0], row[last])).flatten()
}

/// How far the round goes on from its section `a` to the next one `b` where it goes on least,
/// against the ball's middle: 1 on a straight way, 0 where the way bends as tightly as the ball
/// itself. Below that the round folds back over itself: what the ball leaves behind on the inside
/// of the bend runs against its travel. `None` where that cannot be told.
pub(super) fn advance(a: &[Vec3], b: &[Vec3]) -> Option<f64> {
    let middle = |r: &[Vec3]| circumcentre(r[0], r[r.len() / 2], r[r.len() - 1]);
    let (c, d) = (middle(a)?, middle(b)?);
    let on = d - c;
    let far = on.length();
    if a.len() != b.len() || far <= 1e-6 * (a[0] - c).length() {
        return None;
    }
    let each = a.iter().zip(b).map(|(p, q)| (*q - *p).dot(on));
    Some(each.fold(f64::MAX, f64::min) / (far * far))
}

pub(super) struct Strip {
    pub surface: Surface,
    /// Its borders on the two faces.
    sides: [Curve; 2],
    /// How far from it a section may lie that is still on it.
    tol: f64,
    /// Whether it swings between its sections (closer ones may cure that).
    pub(super) swings: bool,
}

impl Strip {
    /// The strip through `rows` (in the travel's order).
    pub(super) fn through<'a>(
        rows: impl Iterator<Item = &'a Vec<Vec3>>,
        chamfer: bool,
        tol: f64,
    ) -> Option<Strip> {
        let rows: Vec<&Vec<Vec3>> = rows.collect();
        // (a section shrunk to a point: with the weights of the next one that is not)
        let point = |r: &[Vec3]| r.iter().all(|p| (*p - r[0]).length() <= 1e-3 * tol);
        let mut sections: Vec<Option<NurbsCurve>> = Vec::with_capacity(rows.len());
        for r in &rows {
            sections.push(if point(r) {
                None
            } else {
                Some(section(r, chamfer, tol)?)
            });
        }
        let known: Vec<usize> = (0..rows.len()).filter(|&i| sections[i].is_some()).collect();
        let sections: Vec<NurbsCurve> = (0..rows.len())
            .map(|i| {
                let near = *known.iter().min_by_key(|&&k| k.abs_diff(i))?;
                let c = sections[near].as_ref()?;
                if near == i {
                    return Some(c.clone());
                }
                let ctrl = c.control_points().iter();
                let ctrl = ctrl.map(|q| Vec4::from_point(rows[i][0], q.w)).collect();
                NurbsCurve::from_homogeneous(c.degree(), c.knots().to_vec(), ctrl).ok()
            })
            .collect::<Option<_>>()?;
        let surface = nurbix_nurbs::construct::skin(&sections, 3).ok()?;
        let side = |s: &NurbsSurface, i: usize| -> Option<Curve> {
            let nv = s.net_size().1;
            let ctrl: Vec<Vec4> = s.control_points()[i * nv..(i + 1) * nv].to_vec();
            let c = NurbsCurve::from_homogeneous(s.degrees().1, s.knots_v().to_vec(), ctrl).ok()?;
            Some(Curve::Nurbs(Arc::new(c)))
        };
        let last = surface.net_size().0 - 1;
        let sides = [side(&surface, 0)?, side(&surface, last)?];
        // (sections close to each other beside some far apart: a small leap among those makes it
        // swing between these)
        let swings = |c: &Curve, tip: &dyn Fn(&[Vec3]) -> Vec3| {
            let long = |p: &[Vec3]| p.windows(2).map(|w| (w[1] - w[0]).length()).sum::<f64>();
            let n = 8 * rows.len();
            let on: Vec<Vec3> = (0..=n).map(|i| c.point(i as f64 / n as f64)).collect();
            let through: Vec<Vec3> = rows.iter().map(|r| tip(r)).collect();
            long(&on) > 1.1 * long(&through) + tol
        };
        let swings = swings(&sides[0], &|r| r[0]) || swings(&sides[1], &|r| r[r.len() - 1]);
        Some(Strip {
            surface: Surface::nurbs(surface),
            sides,
            tol,
            swings,
        })
    }

    /// Whether the section `row` lies on the strip.
    pub(super) fn holds(&self, row: &[Vec3]) -> bool {
        let last = row.len() - 1;
        let at = [
            self.sides[0].inverse(row[0]),
            self.sides[1].inverse(row[last]),
        ];
        let on = |c: &Curve, t: f64, p: Vec3| (c.point(t) - p).length() <= self.tol;
        on(&self.sides[0], at[0], row[0]) && on(&self.sides[1], at[1], row[last]) && {
            // (looked for from between its ends: where the ball goes round a tight bend the
            // strip comes near itself, and the nearest place at large may be another)
            let (u, v) = (self.surface).inverse(row[last / 2], Some((0.5, 0.5 * (at[0] + at[1]))));
            (self.surface.point(u, v) - row[last / 2]).length() <= self.tol
        }
    }

    /// Its border on one of the faces (0 or 1) from `a` to `b`, which lie on it to within
    /// `loose`.
    pub(super) fn side(&self, which: usize, a: Vec3, b: Vec3, loose: f64) -> Option<Arc<Edge>> {
        let c = &self.sides[which];
        let (sa, sb) = (c.inverse(a), c.inverse(b));
        let off = |s: f64, p: Vec3| (c.point(s) - p).length();
        (sa < sb && off(sa, a) <= loose && off(sb, b) <= loose)
            .then(|| Arc::new(Edge::spanning(c.clone(), a, b, sa, sb)))
    }
}
