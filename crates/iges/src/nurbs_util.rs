//! Edges and B-Rep curves as NURBS curves, for IGES (the curve operations themselves live in
//! `nurbix_nurbs::ops`).

use nurbix_brep::{Curve, Edge};
pub use nurbix_nurbs::ops::{compatible_pair as compatible, join, normalize, reversed, sub_curve};
use nurbix_nurbs::NurbsCurve;
#[cfg(test)]
use nurbix_nurbs::Vec3;

/// `curve` over `[lo, hi]` (rising) as one NURBS curve.
pub fn curve_nurbs(curve: &Curve, lo: f64, hi: f64) -> Option<NurbsCurve> {
    curve.nurbs_between(lo, hi)
}

/// The edge as one NURBS curve from its start to its end.
pub fn edge_nurbs(e: &Edge) -> Option<NurbsCurve> {
    e.to_nurbs()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: Vec3, b: Vec3) -> bool {
        (a - b).length() < 1e-9
    }

    #[test]
    fn edges_as_nurbs() {
        let frame = nurbix_brep::Frame::world();
        let e = Edge::new(
            Curve::Circle { frame, radius: 1.0 },
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            false,
        );
        let c = edge_nurbs(&e).unwrap();
        assert!(close(c.point_at(c.domain().0), e.start));
        assert!(close(c.point_at(c.domain().1), e.end));
        let m = c.point_at(0.5 * (c.domain().0 + c.domain().1));
        assert!(close(m, Vec3::new(0.5f64.sqrt(), 0.5f64.sqrt(), 0.0)));
        let el = Edge::new(
            Curve::Ellipse {
                frame,
                a: 3.0,
                b: 1.0,
            },
            Vec3::new(3.0, 0.0, 0.0),
            Vec3::new(3.0, 0.0, 0.0),
            true,
        );
        let c = edge_nurbs(&el).unwrap();
        let q = c.point_at(0.25);
        assert!(((q.x / 3.0).powi(2) + q.y.powi(2) - 1.0).abs() < 1e-9);
    }
}
