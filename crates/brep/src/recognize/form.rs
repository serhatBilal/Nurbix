//! What a surface or an edge given in free form really is. Files carry holes as B-spline
//! patches, edges as B-spline arcs, and a turned part's outline can be any curve: whoever asks
//! for an axis, a diameter or a length is to get it all the same.

use super::fit::{
    across, circle_through, eigen, mean, refined, simple_starts, torus_starts, unit, Facet, Kind,
};
use crate::geom::{Curve, Frame, Surface};
use crate::topo::Edge;
use nurbix_nurbs::Vec3;
use std::borrow::Cow;
use std::f64::consts::TAU;

/// What a surface is, however it is given.
#[derive(Clone, Debug)]
pub enum Form {
    /// A plane, a cylinder, a cone, a sphere or a torus; whether its normal points the other
    /// way than that of the surface as it is given.
    Plain(Surface, bool),
    /// Turned about the z axis of the frame, its outline some other curve.
    Turned(Frame),
    /// Straight along the direction (of length 1), its section some other curve.
    Straight(Vec3),
    Free,
}

/// What an edge is when it is a straight line or an arc of a circle, however it is given.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum EdgeForm {
    Line,
    /// About `axis` (length 1), the direction (length 1) from the centre to the arc's middle
    /// and how far round it goes.
    Arc {
        centre: Vec3,
        axis: Vec3,
        radius: f64,
        mid: Vec3,
        sweep: f64,
    },
}

/// How far a surface may be off what it is taken for, in parts of its size.
const OFF: f64 = 1e-5;
/// And in parts of how far it bulges: a narrow strip of a surface lies near a great many others.
const OF_BULGE: f64 = 1e-4;
/// How far its normals may lean over (radians).
const LEAN: f64 = 1e-5;

impl Surface {
    /// What it is, however it is given.
    pub fn form(&self) -> Form {
        match self {
            Surface::Plane(_)
            | Surface::Cylinder { .. }
            | Surface::Cone { .. }
            | Surface::Sphere { .. }
            | Surface::Torus { .. } => Form::Plain(self.clone(), false),
            Surface::Nurbs(n) => n.form.get_or_init(|| look(self)).clone(),
            Surface::Revolution {
                curve,
                origin,
                axis,
            } => {
                let made = if simple(curve) {
                    look(self)
                } else {
                    Form::Free
                };
                match made {
                    Form::Free | Form::Straight(_) => {
                        let z = unit(*axis);
                        Form::Turned(Frame::new(*origin, z, across(z).0))
                    }
                    made => made,
                }
            }
            Surface::Extrusion { curve, dir } => {
                let made = if simple(curve) {
                    look(self)
                } else {
                    Form::Free
                };
                match made {
                    Form::Free | Form::Turned(_) => Form::Straight(unit(*dir)),
                    made => made,
                }
            }
            Surface::Offset { base, .. } => match base.form() {
                Form::Plain(..) => look(self),
                form => form,
            },
            Surface::Screw { .. } | Surface::Mesh(_) => Form::Free,
        }
    }

    /// The plane, cylinder, cone, sphere or torus it is, and whether that one's normal points
    /// the other way.
    pub fn plain(&self) -> Option<(Cow<'_, Surface>, bool)> {
        if let Surface::Nurbs(n) = self {
            return match n.form.get_or_init(|| look(self)) {
                Form::Plain(s, turned) => Some((Cow::Borrowed(s), *turned)),
                _ => None,
            };
        }
        match self.form() {
            Form::Plain(..)
                if matches!(
                    self,
                    Surface::Plane(_)
                        | Surface::Cylinder { .. }
                        | Surface::Cone { .. }
                        | Surface::Sphere { .. }
                        | Surface::Torus { .. }
                ) =>
            {
                Some((Cow::Borrowed(self), false))
            }
            Form::Plain(s, turned) => Some((Cow::Owned(s), turned)),
            _ => None,
        }
    }

    /// The axis it is turned about, when there is one: a cylinder's, a cone's, a torus's or that
    /// of any other outline.
    pub fn axis(&self) -> Option<Frame> {
        match self.form() {
            Form::Turned(f) => Some(f),
            Form::Plain(
                Surface::Cylinder { frame, .. }
                | Surface::Cone { frame, .. }
                | Surface::Torus { frame, .. },
                _,
            ) => Some(frame),
            _ => None,
        }
    }
}

/// Whether a surface swept along `c` could be a plain one.
fn simple(c: &Curve) -> bool {
    match c {
        Curve::Nurbs(n) => {
            let (a, b) = n.domain();
            edge_form(c, a, b).is_some()
        }
        Curve::Polyline(p) => p.len() == 2,
        _ => true,
    }
}

/// Places over the surface's parameters, inside its borders.
fn places(s: &Surface) -> Option<[Vec<f64>; 2]> {
    let over = |(a, b): (f64, f64), n: usize| -> Vec<f64> {
        let n = n.clamp(9, 33);
        // (not at even shares: a wave through all of them would not be seen)
        let at = |i: usize| (i as f64 + 0.5 + 0.17 * (2.4 * i as f64).sin()) / n as f64;
        (0..n).map(|i| a + (b - a) * at(i)).collect()
    };
    let along = |c: &Curve| match c {
        Curve::Line { .. } => over((0.0, 1.0), 9),
        Curve::Circle { .. } | Curve::Ellipse { .. } => over((0.0, TAU), 16),
        Curve::Nurbs(n) => over(n.domain(), 2 * n.control_points().len()),
        Curve::Polyline(p) => over((0.0, p.len() as f64 - 1.0), 2 * p.len()),
    };
    Some(match s {
        Surface::Nurbs(n) => {
            let (m, k) = n.net_size();
            [over(n.domain_u(), 2 * m), over(n.domain_v(), 2 * k)]
        }
        Surface::Revolution { curve, .. } => [over((0.0, TAU), 12), along(curve)],
        Surface::Extrusion { curve, .. } => {
            let on = along(curve);
            let p = |i: usize| curve.point(on[i]);
            let wide = (1..on.len()).map(|i| (p(i) - p(0)).length());
            {
                let far = wide.fold(1e-9, f64::max);
                [on, over((0.0, far), 9)]
            }
        }
        Surface::Offset { base, .. } => places(base)?,
        _ => return None,
    })
}

fn look(s: &Surface) -> Form {
    let Some([us, vs]) = places(s) else {
        return Form::Free;
    };
    let mut on: Vec<Facet> = Vec::with_capacity(us.len() * vs.len());
    for u in &us {
        for v in &vs {
            let (mid, n) = (s.point(*u, *v), s.normal(*u, *v));
            if n.length() > 0.5 && n.length().is_finite() {
                on.push(Facet {
                    mid,
                    n: unit(n),
                    area: 1.0,
                });
            }
        }
    }
    if on.len() < 30 {
        return Form::Free;
    }
    told(&on)
}

/// What the surface with the points and normals `on` is.
fn told(on: &[Facet]) -> Form {
    let points: Vec<Vec3> = on.iter().map(|f| f.mid).collect();
    let m = mean(&points);
    let size = 2.0 * points.iter().map(|p| (*p - m).length()).fold(0.0, f64::max);
    if !(size.is_finite() && size > 0.0) {
        return Form::Free;
    }
    let worst = |k: &Kind| points.iter().map(|p| k.off(*p).abs()).fold(0.0, f64::max);
    let plain = |k: Kind| -> Form {
        let along: f64 = on.iter().map(|f| f.n.dot(k.normal(f.mid))).sum();
        let (x, pole) = match k.axis() {
            Some((_, axis)) => (across(axis).0, axis),
            None => match k {
                Kind::Plane { n, .. } => (across(n).0, n),
                _ => (Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 1.0)),
            },
        };
        Form::Plain(k.surface(x, pole), along < 0.0)
    };
    // flat
    let mut spread = [[0.0; 3]; 3];
    let mut lean = [[0.0; 3]; 3];
    for f in on {
        let d = (f.mid - m) * (1.0 / size);
        let (d, n) = ([d.x, d.y, d.z], [f.n.x, f.n.y, f.n.z]);
        for i in 0..3 {
            for j in 0..3 {
                spread[i][j] += d[i] * d[j];
                lean[i][j] += n[i] * n[j];
            }
        }
    }
    let vec = |v: [f64; 3]| Vec3::new(v[0], v[1], v[2]);
    let flat = Kind::Plane {
        n: unit(vec(eigen(spread).0[0])),
        o: m,
    };
    let bulge = worst(&flat);
    if bulge <= OFF * size {
        return plain(flat);
    }
    // round: of those near enough the simplest
    let tol = (OFF * size).min(OF_BULGE * bulge);
    // (a fit needs no more than some of them)
    let step = (on.len() / 90).max(1);
    let some: Vec<Facet> = on.iter().step_by(step).copied().collect();
    let few: Vec<Vec3> = some.iter().map(|f| f.mid).collect();
    let near = |starts: Vec<Kind>| {
        let mut fits: Vec<Kind> = (starts.into_iter())
            .filter_map(|k| refined(k, &few, tol))
            .filter(|k| {
                let square = |f: &Facet| f.n.dot(k.normal(f.mid)).abs() > 1.0 - 1e-6;
                worst(k) <= tol && on.iter().all(square)
            })
            .collect();
        fits.sort_by_key(|k| k.freedom());
        fits.into_iter().next()
    };
    let found = near(simple_starts(&some, &few)).or_else(|| near(torus_starts(&some, &few)));
    if let Some(k) = found {
        return plain(k);
    }
    // about an axis: the line every normal meets (as in `torus_starts`)
    let count = on.len() as f64;
    let mut a = [[0.0; 6]; 6];
    for f in on {
        let arm = ((f.mid - m) * (2.0 / size)).cross(f.n);
        let row = [arm.x, arm.y, arm.z, f.n.x, f.n.y, f.n.z];
        for i in 0..6 {
            for j in 0..6 {
                a[i][j] += row[i] * row[j];
            }
        }
    }
    let (ways, how) = eigen(a);
    let (d, t) = (
        Vec3::new(ways[0][0], ways[0][1], ways[0][2]),
        Vec3::new(ways[0][3], ways[0][4], ways[0][5]) * (0.5 * size),
    );
    let l = d.length();
    if how[1] > 1e-7 * count && l > 1e-3 {
        let (d, t) = (d * (1.0 / l), t * (1.0 / l));
        let q = m + d.cross(t);
        let about = |f: &Facet| {
            let rel = f.mid - q;
            let round = d.cross(rel);
            let r = round.length();
            r <= 1e-6 * size || (f.n.dot(round) / r).abs() <= LEAN
        };
        if d.dot(t).abs() <= OFF * size && on.iter().all(about) {
            return Form::Turned(Frame::new(q, d, across(d).0));
        }
    }
    // straight one way: the direction square to every normal
    let (ways, how) = eigen(lean);
    let d = unit(vec(ways[0]));
    if how[1] > 1e-7 * count && on.iter().all(|f| f.n.dot(d).abs() <= LEAN) {
        return Form::Straight(d);
    }
    Form::Free
}

impl Edge {
    /// What it is when it is a straight line or an arc, however it is given.
    pub fn form(&self) -> Option<EdgeForm> {
        let (a, b) = self.range();
        edge_form(&self.curve, a, b)
    }
}

fn edge_form(c: &Curve, a: f64, b: f64) -> Option<EdgeForm> {
    match c {
        Curve::Line { .. } => return Some(EdgeForm::Line),
        Curve::Circle { frame, radius } => {
            return Some(EdgeForm::Arc {
                centre: frame.o,
                axis: unit(frame.z),
                radius: *radius,
                mid: unit(c.point(0.5 * (a + b)) - frame.o),
                sweep: (b - a).abs(),
            })
        }
        Curve::Nurbs(_) => {}
        _ => return None,
    }
    let n = match c {
        Curve::Nurbs(n) => (4 * n.control_points().len()).clamp(16, 96),
        _ => 16,
    };
    let at = |i: usize| c.point(a + (b - a) * i as f64 / n as f64);
    let (p, q) = (at(0), at(n));
    // a circle through three places apart, or a line
    let (s, t) = if (q - p).length() > 1e-3 * (at(n / 2) - p).length() {
        (at(n / 2), q)
    } else {
        (at(n / 3), at(2 * n / 3))
    };
    let far = (s - p).length().max((t - p).length()).max((t - s).length());
    if !(far.is_finite() && far > 0.0) {
        return None;
    }
    let square = (s - p).cross(t - p);
    if square.length() <= 4.0 * OFF * far * far {
        let d = q - p;
        let l = d.length();
        let straight = |x: Vec3| (x - p).cross(d).length() <= OFF * l * l;
        return (l > 0.0 && (1..n).all(|i| straight(at(i)))).then_some(EdgeForm::Line);
    }
    let axis = unit(square);
    let (ex, ey) = across(axis);
    let flat = |x: Vec3| [(x - p).dot(ex), (x - p).dot(ey)];
    let ([x, y], _) = circle_through(&[flat(p), flat(s), flat(t)])?;
    let mut centre = p + ex * x + ey * y;
    // (better from all of them)
    let all: Vec<Vec3> = (0..=n).map(at).collect();
    let flats: Vec<[f64; 2]> = all.iter().map(|x| flat(*x)).collect();
    let mut radius = (p - centre).length();
    if let Some(([x, y], r)) = circle_through(&flats) {
        centre = p + ex * x + ey * y;
        radius = r;
    }
    let chord = (q - p).length();
    let mut sweep = 0.0;
    let mut turns = vec![0.0];
    for w in all.windows(2) {
        let (g, h) = (w[0] - centre, w[1] - centre);
        sweep += g.cross(h).dot(axis).atan2(g.dot(h));
        turns.push(sweep);
    }
    // how far it bulges over its chord
    let bulge = if sweep.abs() < std::f64::consts::PI {
        radius * (1.0 - (0.5 * sweep).cos())
    } else {
        radius
    };
    let tol = (OFF * radius.min(far.max(chord))).min(OF_BULGE * bulge);
    let on = |x: &Vec3| {
        let rel = *x - centre;
        rel.dot(axis).abs() <= tol && (rel.length() - radius).abs() <= tol
    };
    // (one that turns back on itself is none)
    let forth = turns.windows(2).all(|w| (w[1] - w[0]) * sweep > 0.0);
    if !(all.iter().all(on) && forth && sweep.abs() < TAU + 1e-6) {
        return None;
    }
    let start = unit(p - centre);
    let half = 0.5 * sweep;
    let mid = start * half.cos() + axis.cross(start) * half.sin();
    Some(EdgeForm::Arc {
        centre,
        axis,
        radius,
        mid,
        sweep: sweep.abs().min(TAU),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use nurbix_nurbs::{primitives, NurbsCurve, NurbsSurface};

    fn v(x: f64, y: f64, z: f64) -> Vec3 {
        Vec3::new(x, y, z)
    }

    fn tilted() -> (Vec3, Vec3) {
        (v(3.0, -2.0, 5.0), unit(v(1.0, 2.0, 3.0)))
    }

    /// `curve`, given as (distance from the axis, height), turned about a leaning axis.
    fn turned(outline: &[[f64; 2]], degree: usize, sweep: f64) -> Surface {
        let (o, z) = tilted();
        let x = across(z).0;
        let pts: Vec<Vec3> = outline.iter().map(|p| o + x * p[0] + z * p[1]).collect();
        let n = pts.len();
        let mut knots = vec![0.0; degree + 1];
        knots.extend((1..n - degree).map(|i| i as f64));
        knots.extend(vec![(n - degree) as f64; degree + 1]);
        let c = NurbsCurve::new_bspline(degree, knots, &pts).unwrap();
        Surface::nurbs(primitives::make_revolved_surface(&c, o, z, sweep).unwrap())
    }

    fn on_axis(f: &Frame) -> bool {
        let (o, z) = tilted();
        f.z.cross(z).length() < 1e-9 && (f.o - o).cross(z).length() < 1e-9
    }

    #[test]
    fn plain_surfaces_are_known_in_free_form() {
        let s = turned(&[[4.0, 0.0], [4.0, 10.0]], 1, 2.0);
        assert!(
            matches!(s.form(), Form::Plain(Surface::Cylinder { frame, radius }, _)
                if on_axis(&frame) && (radius - 4.0).abs() < 1e-9),
            "{:?}",
            s.form()
        );
        let s = turned(&[[4.0, 0.0], [7.0, 10.0]], 1, TAU);
        assert!(
            matches!(s.form(), Form::Plain(Surface::Cone { frame, semi_angle, .. }, _)
                if on_axis(&frame) && (semi_angle.abs() - 0.3f64.atan()).abs() < 1e-9),
            "{:?}",
            s.form()
        );
        // its normal the way of the plain one's, or told to be turned
        for s in [s, turned(&[[4.0, 10.0], [4.0, 0.0]], 1, 1.0)] {
            let (plain, turned) = s.plain().unwrap();
            let p = s.point(0.3, 0.4);
            let (u, w) = plain.inverse(p, None);
            assert!((plain.point(u, w) - p).length() < 1e-9);
            let along = plain.normal(u, w).dot(s.normal(0.3, 0.4));
            assert!((along.abs() - 1.0).abs() < 1e-9 && (along < 0.0) == turned);
        }
        // a flat one
        let flat = NurbsSurface::new(
            1,
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            2,
            2,
            &[
                v(0.0, 0.0, 1.0),
                v(0.0, 9.0, 1.0),
                v(8.0, 0.0, 1.0),
                v(8.0, 7.0, 1.0),
            ],
            &[1.0; 4],
        )
        .unwrap();
        assert!(matches!(
            Surface::nurbs(flat).form(),
            Form::Plain(Surface::Plane(f), _) if f.z.z.abs() > 1.0 - 1e-12
        ));
    }

    #[test]
    fn turned_and_drawn_ones_are_told_from_the_free() {
        let vase = [
            [4.0, 0.0],
            [9.0, 5.0],
            [2.0, 12.0],
            [6.0, 20.0],
            [5.0, 26.0],
        ];
        for sweep in [TAU, 1.0] {
            let s = turned(&vase, 3, sweep);
            assert!(
                matches!(s.form(), Form::Turned(f) if on_axis(&f)),
                "{:?}",
                s.form()
            );
        }
        let wave: Vec<Vec3> = (0..8)
            .map(|i| v(5.0 * i as f64, 3.0 * (1.3 * i as f64).sin(), 1.0))
            .collect();
        let knots = vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 5.0, 5.0, 5.0];
        let c = NurbsCurve::new_bspline(3, knots, &wave).unwrap();
        let wall = primitives::make_extrusion(&c, v(2.0, 0.0, 12.0)).unwrap();
        let way = unit(v(2.0, 0.0, 12.0));
        assert!(matches!(
            Surface::nurbs(wall.clone()).form(),
            Form::Straight(d) if d.cross(way).length() < 1e-9
        ));
        // one point of it pulled out by a hundredth: neither
        let bent = |s: &NurbsSurface, k: usize, by: Vec3| {
            let mut net = s.control_points().to_vec();
            net[k].x += by.x * net[k].w;
            net[k].y += by.y * net[k].w;
            net[k].z += by.z * net[k].w;
            NurbsSurface::from_homogeneous(
                s.degrees(),
                (s.knots_u().to_vec(), s.knots_v().to_vec()),
                s.net_size(),
                net,
            )
            .unwrap()
        };
        let s = Surface::nurbs(bent(&wall, 6, v(0.0, 0.01, 0.0)));
        assert!(matches!(s.form(), Form::Free), "{:?}", s.form());
        let Surface::Nurbs(pipe) = turned(&[[4.0, 0.0], [4.0, 5.0], [4.0, 10.0]], 2, TAU) else {
            panic!()
        };
        let s = Surface::nurbs(bent(&pipe, 4, v(0.01, 0.0, 0.0)));
        assert!(matches!(s.form(), Form::Free), "{:?}", s.form());
    }

    #[test]
    fn a_narrow_strip_of_a_free_surface_is_no_cylinder() {
        // a strip 1 wide along a gentle curve that is no arc
        let c = NurbsCurve::new_bspline(
            3,
            vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            &[
                v(0.0, 0.0, 0.0),
                v(0.4, 0.0, 0.0),
                v(0.8, 0.06, 0.0),
                v(1.0, 0.16, 0.0),
            ],
        )
        .unwrap();
        let strip = primitives::make_extrusion(&c, v(0.0, 0.0, 200.0)).unwrap();
        let s = Surface::nurbs(strip);
        assert!(matches!(s.form(), Form::Straight(_)), "{:?}", s.form());
    }

    #[test]
    fn edges_are_known_too() {
        use crate::geom::Curve;
        use std::sync::Arc;
        let circle = Curve::Circle {
            frame: Frame::new(v(1.0, 2.0, 3.0), v(0.0, 0.0, 1.0), v(1.0, 0.0, 0.0)),
            radius: 5.0,
        };
        for (a, b) in [(0.0, TAU), (0.5, 1.2), (0.3, 5.0)] {
            let c = Curve::Nurbs(Arc::new(circle.nurbs_between(a, b).unwrap()));
            let Curve::Nurbs(n) = &c else { panic!() };
            let (s, t) = n.domain();
            let Some(EdgeForm::Arc {
                centre,
                axis,
                radius,
                mid,
                sweep,
            }) = edge_form(&c, s, t)
            else {
                panic!("{a} to {b}")
            };
            assert!((centre - v(1.0, 2.0, 3.0)).length() < 1e-9 && (radius - 5.0).abs() < 1e-9);
            assert!(axis.z.abs() > 1.0 - 1e-12 && (sweep - (b - a)).abs() < 1e-9);
            let h = 0.5 * (a + b);
            assert!((mid - v(h.cos(), h.sin(), 0.0)).length() < 1e-9);
        }
        // an ellipse that is nearly a circle is none, a straight spline is a line
        let ellipse = Curve::Ellipse {
            frame: Frame::new(Vec3::ZERO, v(0.0, 0.0, 1.0), v(1.0, 0.0, 0.0)),
            a: 5.0,
            b: 4.995,
        };
        let c = Curve::Nurbs(Arc::new(ellipse.nurbs_between(0.0, TAU).unwrap()));
        let Curve::Nurbs(n) = &c else { panic!() };
        let (s, t) = n.domain();
        assert_eq!(edge_form(&c, s, t), None);
        let pts = [v(0.0, 0.0, 0.0), v(1.0, 1.0, 2.0), v(4.0, 4.0, 8.0)];
        let l = NurbsCurve::new_bspline(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], &pts).unwrap();
        let l = Curve::Nurbs(Arc::new(l));
        assert_eq!(edge_form(&l, 0.0, 1.0), Some(EdgeForm::Line));
    }
}
