//! Some curves of a sketch moved, turned and scaled together, their constraints with them.

use crate::{ArcId, Circle, Constraint, EllipseId, Geo, Line, Pt, Sketch, SplineId};
use std::collections::HashSet;

/// A map that keeps shapes: `scale` times as large and turned by `angle` (radians) about
/// `about`, then moved by `shift`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Similar {
    pub about: [f64; 2],
    pub scale: f64,
    pub angle: f64,
    pub shift: [f64; 2],
}

impl Similar {
    pub fn at(&self, p: [f64; 2]) -> [f64; 2] {
        let (s, c) = self.angle.sin_cos();
        let d = [p[0] - self.about[0], p[1] - self.about[1]];
        [
            self.about[0] + self.scale * (c * d[0] - s * d[1]) + self.shift[0],
            self.about[1] + self.scale * (s * d[0] + c * d[1]) + self.shift[1],
        ]
    }
}

/// What is moved: points by themselves, and curves with theirs.
#[derive(Clone, Debug, Default)]
pub struct Moving {
    pub points: Vec<Pt>,
    pub lines: Vec<Line>,
    pub circles: Vec<Circle>,
    pub arcs: Vec<ArcId>,
    pub splines: Vec<SplineId>,
    pub ellipses: Vec<EllipseId>,
}

impl Sketch {
    /// Every point of what is moved.
    fn all_of(&self, what: &Moving) -> HashSet<Pt> {
        let mut all: HashSet<Pt> = what.points.iter().copied().collect();
        for l in &what.lines {
            let (a, b) = self.line_points(*l);
            all.extend([a, b]);
        }
        for a in &what.arcs {
            let (c, p, q) = self.arc_points(*a);
            all.extend([c, p, q]);
        }
        all.extend(what.circles.iter().map(|c| self.center(*c)));
        for s in &what.splines {
            all.extend(self.spline_points(*s));
        }
        for e in &what.ellipses {
            let (c, m, _) = self.ellipse(*e);
            all.extend([c, m]);
        }
        all
    }

    /// The middle of the box round what is moved, by its points and the reach of its circles.
    pub fn middle_of(&self, what: &Moving) -> Option<[f64; 2]> {
        let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
        let mut grow = |p: [f64; 2], r: f64| {
            for k in 0..2 {
                lo[k] = lo[k].min(p[k] - r);
                hi[k] = hi[k].max(p[k] + r);
            }
        };
        for p in self.all_of(what) {
            grow(self.point(p), 0.0);
        }
        for c in &what.circles {
            grow(self.point(self.center(*c)), self.radius(*c));
        }
        lo[0]
            .is_finite()
            .then(|| [(lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0])
    }

    /// `what` moved by `by`. What is asked of it alone goes along: its dimensions are scaled
    /// (an expression that drove one is let go of), places it is fixed to are moved. Lines
    /// held level or upright are let go of when they are turned out of it. How many
    /// constraints went.
    pub fn move_by(&mut self, what: &Moving, by: &Similar) -> usize {
        use Constraint as K;
        let all = self.all_of(what);
        let pt = |p: &Pt| all.contains(p);
        let line = |l: &Line| {
            let (a, b) = self.line_points(*l);
            pt(&a) && pt(&b)
        };
        let circle = |c: &Circle| what.circles.contains(c);
        let arc = |a: &ArcId| {
            let (c, p, q) = self.arc_points(*a);
            pt(&c) && pt(&p) && pt(&q)
        };
        let turned = by.angle.rem_euclid(std::f64::consts::PI);
        let level = turned.min(std::f64::consts::PI - turned) < 1e-9;
        let whole = by.angle.rem_euclid(std::f64::consts::TAU);
        let back = level && (whole - std::f64::consts::PI).abs() < 1e-6;
        let across = (turned - std::f64::consts::FRAC_PI_2).abs() < 1e-9;
        let k = by.scale;
        // each constraint as it is after the move, or none
        let after: Vec<Option<K>> = (self.constraints().iter())
            .map(|c| {
                Some(match c {
                    K::Distance(a, b, d) if pt(a) && pt(b) => K::Distance(*a, *b, d * k),
                    K::Radius(c, r) if circle(c) => K::Radius(*c, r * k),
                    K::ArcRadius(a, r) if arc(a) => K::ArcRadius(*a, r * k),
                    K::ArcLength(a, l) if arc(a) => K::ArcLength(*a, l * k),
                    K::PointLineDistance(p, l, d) if pt(p) && line(l) => {
                        K::PointLineDistance(*p, *l, d * k)
                    }
                    K::Fixed(p, at) if pt(p) => K::Fixed(*p, by.at(*at)),
                    K::Horizontal(a, b) if pt(a) && pt(b) && !level => {
                        return across.then_some(K::Vertical(*a, *b))
                    }
                    K::Vertical(a, b) if pt(a) && pt(b) && !level => {
                        return across.then_some(K::Horizontal(*a, *b))
                    }
                    K::HorizontalDistance(a, b, d) if pt(a) && pt(b) => {
                        if !level {
                            return None;
                        }
                        K::HorizontalDistance(*a, *b, if back { -d * k } else { d * k })
                    }
                    K::VerticalDistance(a, b, d) if pt(a) && pt(b) => {
                        if !level {
                            return None;
                        }
                        K::VerticalDistance(*a, *b, if back { -d * k } else { d * k })
                    }
                    other => *other,
                })
            })
            .collect();
        for p in &all {
            let at = by.at(self.point(*p));
            self.set_point(*p, at);
        }
        for c in &what.circles {
            let r = self.circles[c.0].1;
            self.x[r] *= k;
        }
        for e in &what.ellipses {
            let b = self.ellipses[e.0].2;
            self.x[b] *= k;
        }
        let mut gone = 0;
        for (i, c) in after.into_iter().enumerate().rev() {
            match c {
                Some(c) if c == self.constraints()[i] => {}
                Some(c) => {
                    self.set_constraint(i, c);
                    if self.is_dimension(i) {
                        self.set_expr(i, None);
                    }
                }
                None => {
                    self.remove_constraint(i);
                    gone += 1;
                }
            }
        }
        gone
    }
}

impl Sketch {
    /// The points and curves of `d` added to this sketch, sharing no point with it; what is
    /// asked of them in `d` is left. The curves they became.
    pub fn add_drawing(&mut self, d: &Sketch) -> Moving {
        let pts: Vec<Pt> = (0..d.num_points())
            .map(|i| {
                let p = d.point(Pt(i));
                self.add_point(p[0], p[1])
            })
            .collect();
        let on = |p: Pt| pts[p.0];
        let mut new = Moving::default();
        for i in 0..d.num_lines() {
            let (a, b) = d.line_points(Line(i));
            let l = self.add_line(on(a), on(b));
            self.set_construction(Geo::Line(l), d.is_construction(Geo::Line(Line(i))));
            new.lines.push(l);
        }
        for i in 0..d.num_circles() {
            let c = self.add_circle(on(d.center(Circle(i))), d.radius(Circle(i)));
            self.set_construction(Geo::Circle(c), d.is_construction(Geo::Circle(Circle(i))));
            new.circles.push(c);
        }
        for i in 0..d.num_arcs() {
            let (c, p, q) = d.arc_points(ArcId(i));
            let a = self.add_arc(on(c), on(p), on(q));
            self.set_construction(Geo::Arc(a), d.is_construction(Geo::Arc(ArcId(i))));
            new.arcs.push(a);
        }
        for i in 0..d.num_splines() {
            let s = self.add_spline(
                d.spline_points(SplineId(i))
                    .iter()
                    .map(|p| on(*p))
                    .collect(),
            );
            self.set_construction(Geo::Spline(s), d.is_construction(Geo::Spline(SplineId(i))));
            new.splines.push(s);
        }
        for i in 0..d.num_ellipses() {
            let (c, m, minor) = d.ellipse(EllipseId(i));
            let e = self.add_ellipse(on(c), on(m), minor);
            self.set_construction(
                Geo::Ellipse(e),
                d.is_construction(Geo::Ellipse(EllipseId(i))),
            );
            new.ellipses.push(e);
        }
        new
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A plate 20 by 10 with its sides level and upright, dimensioned, and a hole.
    fn plate() -> (Sketch, Moving) {
        let mut sk = Sketch::new();
        let p = [[0.0, 0.0], [20.0, 0.0], [20.0, 10.0], [0.0, 10.0]];
        let p = p.map(|p| sk.add_point(p[0], p[1]));
        let l = [0, 1, 2, 3].map(|k| sk.add_line(p[k], p[(k + 1) % 4]));
        let o = sk.add_point(5.0, 5.0);
        let c = sk.add_circle(o, 2.0);
        for k in [
            Constraint::Fixed(p[0], [0.0, 0.0]),
            Constraint::Horizontal(p[0], p[1]),
            Constraint::Horizontal(p[2], p[3]),
            Constraint::Vertical(p[1], p[2]),
            Constraint::Vertical(p[3], p[0]),
            Constraint::Distance(p[0], p[1], 20.0),
            Constraint::Distance(p[1], p[2], 10.0),
            Constraint::Radius(c, 2.0),
            Constraint::HorizontalDistance(p[0], o, 5.0),
            Constraint::VerticalDistance(p[0], o, 5.0),
        ] {
            sk.add_constraint(k);
        }
        assert!(sk.solve().is_solved());
        let what = Moving {
            lines: l.to_vec(),
            circles: vec![c],
            ..Moving::default()
        };
        (sk, what)
    }

    fn moved(about: [f64; 2], scale: f64, degrees: f64, shift: [f64; 2]) -> (Sketch, usize) {
        let (mut sk, what) = plate();
        let by = Similar {
            about,
            scale,
            angle: degrees.to_radians(),
            shift,
        };
        let want: Vec<[f64; 2]> = (0..5).map(|i| by.at(sk.point(Pt(i)))).collect();
        let gone = sk.move_by(&what, &by);
        // it stands where it was moved to, and stays there when it is solved
        assert!(sk.solve().is_solved());
        for (i, w) in want.iter().enumerate() {
            let p = sk.point(Pt(i));
            assert!((p[0] - w[0]).hypot(p[1] - w[1]) < 1e-7, "{i}: {p:?} {w:?}");
        }
        assert!((sk.radius(Circle(0)) - 2.0 * scale).abs() < 1e-9);
        (sk, gone)
    }

    #[test]
    fn a_dimensioned_plate_moves_turns_and_grows_whole() {
        assert_eq!(moved([0.0, 0.0], 1.0, 0.0, [7.0, -3.0]).1, 0);
        assert_eq!(moved([10.0, 5.0], 2.5, 0.0, [0.0, 0.0]).1, 0);
        assert_eq!(moved([10.0, 5.0], 0.5, 180.0, [1.0, 0.0]).1, 0);
        // the distances to the hole across and up are of no use once it is turned
        assert_eq!(moved([10.0, 5.0], 1.0, 90.0, [0.0, 0.0]).1, 2);
        assert_eq!(moved([0.0, 0.0], 1.5, 30.0, [4.0, 4.0]).1, 6);
    }

    #[test]
    fn a_part_of_it_moved_leaves_the_rest_to_the_solver() {
        let (mut sk, _) = plate();
        let hole = Moving {
            circles: vec![Circle(0)],
            ..Moving::default()
        };
        assert_eq!(sk.middle_of(&hole), Some([5.0, 5.0]));
        let by = Similar {
            about: [5.0, 5.0],
            scale: 1.5,
            angle: 0.0,
            shift: [0.0, 0.0],
        };
        assert_eq!(sk.move_by(&hole, &by), 0);
        assert!(sk.solve().is_solved());
        assert!((sk.radius(Circle(0)) - 3.0).abs() < 1e-9);
        assert_eq!(sk.point(Pt(2)), [20.0, 10.0]);
    }
}
