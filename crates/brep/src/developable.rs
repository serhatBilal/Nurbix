//! Surfaces of straight lines whose normal does not turn along a line: what a flat sheet can be
//! rolled to without being stretched, however its curves run (an oblique cone, the patches of a
//! sheet between two outlines). Told from their NURBS form, and laid flat again.

use nurbix_nurbs::{NurbsCurve, NurbsSurface, Vec3};

fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.length().max(1e-300))
}

/// How far the normals at the two ends of a line may lean apart (radians).
const LEAN: f64 = 1e-4;
/// Between how many lines what is asked for is looked up.
const LINES: usize = 64;

pub(crate) struct Developable {
    /// The curves its lines run between, over the same parameters.
    rails: [NurbsCurve; 2],
    /// 1 where `along the rails × the line` looks away from the axis it is bent about, else -1.
    sign: f64,
    /// Lines all along it, those at its knots among them.
    lines: Vec<Line>,
    size: f64,
}

/// One of the straight lines.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Line {
    pub u: f64,
    /// Its ends, and its direction (length 1).
    pub ends: [Vec3; 2],
    pub along: Vec3,
    /// The normal, away from the axis.
    pub normal: Vec3,
}

impl Line {
    /// The direction over the surface square to the line.
    pub fn over(&self) -> Vec3 {
        self.normal.cross(self.along)
    }

    pub fn long(&self) -> f64 {
        (self.ends[1] - self.ends[0]).length()
    }
}

/// What changes with the parameter at a line: its ends, its direction, its normal.
struct Change {
    ends: [Vec3; 2],
    along: Vec3,
    normal: Vec3,
}

/// Five places on `[0, 1]` and their weights (Gauss).
const GAUSS: [(f64, f64); 5] = [
    (0.046_910_077_030_668_004, 0.118_463_442_528_094_54),
    (0.230_765_344_947_158_45, 0.239_314_335_249_683_23),
    (0.5, 0.284_444_444_444_444_44),
    (0.769_234_655_052_841_5, 0.239_314_335_249_683_23),
    (0.953_089_922_969_332, 0.118_463_442_528_094_54),
];

impl Developable {
    /// The surface as one that can be laid flat, when it is bent and can.
    pub fn of(s: &NurbsSurface) -> Option<Developable> {
        let ((p, q), (nu, nv)) = (s.degrees(), s.net_size());
        let c = s.control_points();
        let row = |k: usize| -> Option<NurbsCurve> {
            let (degree, knots, points) = match (p, nu, q, nv) {
                (_, _, 1, 2) => (p, s.knots_u(), (0..nu).map(|i| c[i * nv + k]).collect()),
                (1, 2, _, _) => (q, s.knots_v(), (0..nv).map(|j| c[k * nv + j]).collect()),
                _ => return None,
            };
            NurbsCurve::from_homogeneous(degree, knots.to_vec(), points).ok()
        };
        Developable::between([row(0)?, row(1)?])
    }

    /// The surface of the lines between two curves over the same parameters, when it is bent
    /// and can be laid flat.
    pub fn between(rails: [NurbsCurve; 2]) -> Option<Developable> {
        let mut made = Developable {
            rails,
            sign: 1.0,
            lines: Vec::new(),
            size: 0.0,
        };
        let (from, to) = made.rails[0].domain();
        let mut at: Vec<f64> = (0..=LINES)
            .map(|i| from + (to - from) * i as f64 / LINES as f64)
            .chain(made.rails[0].knots().iter().copied())
            .filter(|u| *u >= from && *u <= to)
            .collect();
        at.sort_by(f64::total_cmp);
        at.dedup_by(|a, b| (*a - *b).abs() < 1e-9 * (to - from));
        let mut size = 0.0;
        for r in &made.rails {
            let first = made.rails[0].point_at(from);
            let far = (r.control_points().iter()).map(|q| (q.project() - first).length());
            size = far.fold(size, f64::max);
        }
        made.size = size;
        let small = 1e-9 * size;
        // the normal keeps along every line, and turns one way only
        let mut ways = [0.0; 2];
        for w in at.windows(2) {
            for (share, _) in GAUSS {
                let u = w[0] + (w[1] - w[0]) * share;
                let [a, b] = made.rails.each_ref().map(|r| r.derivs_at(u, 1));
                let line = b[0] - a[0];
                if line.length() < 1e3 * small {
                    return None;
                }
                let d = unit(line);
                let [m, n] = [a[1].cross(d), b[1].cross(d)];
                let step = small / (to - from);
                if m.length() <= step && n.length() <= step {
                    return None;
                }
                if m.length() > step && n.length() > step {
                    let [m, n] = [unit(m), unit(n)];
                    if m.dot(n) < 0.0 || m.cross(n).length() > LEAN {
                        return None;
                    }
                }
                let (line, change) = made.change(u);
                let way = change.normal.dot(line.over()) * (w[1] - w[0]);
                ways[(way < 0.0) as usize] += way.abs();
            }
        }
        let [more, less] = [ways[0].max(ways[1]), ways[0].min(ways[1])];
        if more < 1e-6 || less > 1e-3 * more {
            return None;
        }
        // (`change` measures along the rails' way: the normal turns that way where it looks
        // away from the axis)
        made.sign = if made.ahead(0.5 * (from + to), ways[0] > ways[1]) {
            1.0
        } else {
            -1.0
        };
        made.lines = at.iter().map(|u| made.line(*u)).collect();
        Some(made)
    }

    /// Whether the normal turns with the rails (the sign still 1) when it turns towards `over`.
    fn ahead(&self, u: f64, over: bool) -> bool {
        let (line, change) = self.change(u);
        let rails = (change.ends[0] + change.ends[1]).dot(line.over());
        (rails > 0.0) == over
    }

    pub fn domain(&self) -> (f64, f64) {
        self.rails[0].domain()
    }

    pub fn line(&self, u: f64) -> Line {
        let [a, b] = self.rails.each_ref().map(|r| r.derivs_at(u, 1));
        let along = unit(b[0] - a[0]);
        Line {
            u,
            ends: [a[0], b[0]],
            along,
            normal: unit((a[1] + b[1]).cross(along)) * self.sign,
        }
    }

    fn change(&self, u: f64) -> (Line, Change) {
        let [a, b] = self.rails.each_ref().map(|r| r.two_derivs_at(u));
        let [line, slope] = [b[0] - a[0], b[1] - a[1]];
        let along = unit(line);
        let turn = (slope - along * along.dot(slope)) * (1.0 / line.length());
        let rail = a[1] + b[1];
        let m = rail.cross(along);
        let normal = unit(m);
        let dm = (a[2] + b[2]).cross(along) + rail.cross(turn);
        let dn = (dm - normal * normal.dot(dm)) * (1.0 / m.length().max(1e-300));
        (
            Line {
                u,
                ends: [a[0], b[0]],
                along,
                normal: normal * self.sign,
            },
            Change {
                ends: [a[1], b[1]],
                along: turn,
                normal: dn * self.sign,
            },
        )
    }

    fn over_span(&self, from: f64, to: f64, what: impl Fn(&Line, &Change) -> f64) -> f64 {
        let sum: f64 = (GAUSS.iter())
            .map(|(x, w)| {
                let (l, c) = self.change(from + (to - from) * x);
                w * what(&l, &c)
            })
            .sum();
        sum * (to - from)
    }

    /// What `what` comes to between two lines.
    fn total(&self, from: f64, to: f64, what: impl Fn(&Line, &Change) -> f64) -> f64 {
        let mut at = vec![from];
        at.extend(
            self.lines
                .iter()
                .map(|l| l.u)
                .filter(|u| *u > from && *u < to),
        );
        at.push(to);
        let spans = at.windows(2);
        spans.map(|w| self.over_span(w[0], w[1], &what)).sum()
    }

    /// How far it is bent between two lines (radians).
    pub fn bent(&self, from: f64, to: f64) -> f64 {
        self.total(from, to, |l, c| c.normal.dot(l.over())).abs()
    }

    /// The line up to which it is bent the share `s` of what it is between two others.
    pub fn share(&self, from: f64, to: f64, s: f64) -> f64 {
        let want = s * self.bent(from, to);
        let (mut a, mut b) = (from, to);
        for _ in 0..50 {
            let m = 0.5 * (a + b);
            if self.bent(from, m) < want {
                a = m;
            } else {
                b = m;
            }
        }
        0.5 * (a + b)
    }

    /// How far it is over the surface between two lines, measured at the share `s` of the way
    /// from the first rail to the second, on the layer `lift` above it.
    pub fn across(&self, from: f64, to: f64, s: f64, lift: f64) -> f64 {
        let at = |l: &Line, c: &Change| {
            (c.ends[0] * (1.0 - s) + c.ends[1] * s + c.normal * lift).dot(l.over())
        };
        self.total(from, to, at).abs()
    }

    /// The radius it is bent with on average between two lines, at the share `s` of the way.
    pub fn radius(&self, from: f64, to: f64, s: f64) -> f64 {
        self.across(from, to, s, 0.0) / self.bent(from, to).max(1e-300)
    }

    /// The line through (or below, or above) `p`; of several the one nearest to `near`.
    pub fn at(&self, p: Vec3, near: Option<f64>) -> f64 {
        let side = |u: f64| {
            let l = self.line(u);
            (p - l.ends[0]).dot(l.over())
        };
        if let Some(u) = near {
            if side(u).abs() < 1e-11 * self.size {
                return u;
            }
        }
        // how far off the line `p` is
        let off = |l: &Line| {
            let r = p - l.ends[0];
            (r - l.along * r.dot(l.along).clamp(0.0, l.long())).length()
        };
        let mut best: Option<(f64, f64)> = None;
        let mut take = |u: f64, d: f64| {
            let better = match best {
                None => true,
                Some((v, e)) if (d - e).abs() < 1e-7 * self.size => {
                    near.is_some_and(|n| (u - n).abs() < (v - n).abs())
                }
                Some((_, e)) => d < e,
            };
            if better {
                best = Some((u, d));
            }
        };
        let sides: Vec<f64> = (self.lines.iter())
            .map(|l| (p - l.ends[0]).dot(l.over()))
            .collect();
        for l in [self.lines.first(), self.lines.last()]
            .into_iter()
            .flatten()
        {
            take(l.u, off(l));
        }
        for (w, f) in self.lines.windows(2).zip(sides.windows(2)) {
            if (f[0] > 0.0) == (f[1] > 0.0) {
                continue;
            }
            let ([mut a, mut b], [mut fa, mut fb]) = ([w[0].u, w[1].u], [f[0], f[1]]);
            let mut u = 0.5 * (a + b);
            for i in 0..80 {
                // (the secant, and now and then the middle)
                u = match i % 3 {
                    2 => 0.5 * (a + b),
                    _ => (a * fb - b * fa) / (fb - fa),
                };
                let f = side(u);
                if f.abs() < 1e-14 * self.size || b - a < 1e-15 * (1.0 + a.abs()) {
                    break;
                }
                if (f > 0.0) == (fa > 0.0) {
                    (a, fa) = (u, f);
                } else {
                    (b, fb) = (u, f);
                }
            }
            take(u, off(&self.line(u)));
        }
        best.map_or(self.domain().0, |b| b.0)
    }

    /// The foot of `p` on the surface and the line it lies on.
    pub fn foot(&self, p: Vec3) -> (Vec3, Line) {
        let l = self.line(self.at(p, None));
        (l.ends[0] + l.along * (p - l.ends[0]).dot(l.along), l)
    }
}

/// A developable surface laid flat, the layer `lift` above it keeping its length.
pub(crate) struct Laid {
    pub of: std::sync::Arc<Developable>,
    lift: f64,
    /// At each of its lines: where its first end lies, and the direction of the line.
    at: Vec<([f64; 2], f64)>,
}

impl Laid {
    pub fn new(of: std::sync::Arc<Developable>, lift: f64) -> Laid {
        let mut laid = Laid {
            of,
            lift,
            at: vec![([0.0; 2], 0.0)],
        };
        for i in 1..laid.of.lines.len() {
            let next = laid.from(i - 1, laid.of.lines[i].u);
            laid.at.push(next);
        }
        laid
    }

    /// How far it goes across between two lines, at the share `s` of the way along them.
    pub fn across(&self, (from, to): (f64, f64), s: f64) -> f64 {
        self.of.across(from, to, s, self.lift)
    }

    /// The place of line `u`, gone on to from line `i`.
    fn from(&self, i: usize, u: f64) -> ([f64; 2], f64) {
        let (([mut x, mut y], turn), a) = (self.at[i], self.of.lines[i].u);
        let turns = |l: &Line, c: &Change| c.along.dot(l.over());
        for (share, w) in GAUSS {
            let v = a + (u - a) * share;
            let here = turn + self.of.over_span(a, v, turns);
            let (l, c) = self.of.change(v);
            let step = (c.ends[0] + c.normal * self.lift) * (w * (u - a));
            let (along, over) = (step.dot(l.along), step.dot(l.over()));
            let (sin, cos) = here.sin_cos();
            x += along * cos - over * sin;
            y += along * sin + over * cos;
        }
        ([x, y], turn + self.of.over_span(a, u, turns))
    }

    /// Where line `u` lies: its first end, and the direction it runs in.
    pub fn line(&self, u: f64) -> ([f64; 2], f64) {
        let lines = &self.of.lines;
        let i = lines
            .partition_point(|l| l.u <= u)
            .clamp(1, lines.len() - 1)
            - 1;
        self.from(i, u)
    }

    /// Where the point of the surface on line `u` at (or above) `p` lies.
    pub fn point(&self, p: Vec3, u: f64) -> [f64; 2] {
        let l = self.of.line(u);
        let ([x, y], turn) = self.line(u);
        let s = (p - l.ends[0]).dot(l.along);
        [x + s * turn.cos(), y + s * turn.sin()]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use nurbix_nurbs::primitives::make_arc;
    use std::f64::consts::FRAC_PI_2;
    use std::sync::Arc;

    fn between(a: (Vec3, f64), b: (Vec3, f64)) -> NurbsSurface {
        let [x, y] = [Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0)];
        let arc = |(c, r): (Vec3, f64)| make_arc(c, x, y, r, 0.0, FRAC_PI_2).unwrap();
        let (a, b) = (arc(a), arc(b));
        let net: Vec<_> = (a.control_points().iter())
            .zip(b.control_points())
            .flat_map(|(p, q)| [*p, *q])
            .collect();
        let knots = (a.knots().to_vec(), vec![0.0, 0.0, 1.0, 1.0]);
        let size = (a.control_points().len(), 2);
        NurbsSurface::from_homogeneous((2, 1), knots, size, net).unwrap()
    }

    /// A quarter of a right cone laid flat is a sector, whichever layer keeps its length.
    #[test]
    fn a_cone_is_a_sector() {
        let s = between((Vec3::ZERO, 30.0), (Vec3::new(0.0, 0.0, 40.0), 60.0));
        let d = Arc::new(Developable::of(&s).unwrap());
        assert!((d.bent(0.0, 1.0) - FRAC_PI_2 * 0.8).abs() < 1e-9);
        assert!(d.line(0.3).normal.x > 0.0, "away from the axis");
        for lift in [0.0, 0.7] {
            let laid = Laid::new(d.clone(), lift);
            // the slant is 50 and widens by 30: the tip lies 50 before the first rail
            let (from, to) = (laid.line(0.0), laid.line(1.0));
            assert!((to.1.abs() - FRAC_PI_2 * 0.6).abs() < 1e-9, "{to:?}");
            let far = 50.0 + lift * 0.8 / 0.6;
            let tip = |([x, y], a): ([f64; 2], f64)| [x - far * a.cos(), y - far * a.sin()];
            let (a, b) = (tip(from), tip(to));
            assert!((a[0] - b[0]).hypot(a[1] - b[1]) < 1e-8, "{a:?} {b:?}");
        }
    }

    /// Distances along curves on an oblique cone are kept.
    #[test]
    fn an_oblique_cone_keeps_its_lengths() {
        let s = between(
            (Vec3::new(20.0, 20.0, 0.0), 5.0),
            (Vec3::new(3.0, -4.0, 50.0), 40.0),
        );
        let d = Arc::new(Developable::of(&s).unwrap());
        let laid = Laid::new(d.clone(), 0.0);
        let on = |x: f64| {
            let l = d.line(0.1 + 0.8 * x);
            l.ends[0] + (l.ends[1] - l.ends[0]) * (0.2 + 0.5 * x + 0.1 * (9.0 * x).sin())
        };
        let n = 4000;
        let (mut round, mut flat) = (0.0, 0.0);
        let mut last: Option<(Vec3, [f64; 2])> = None;
        for i in 0..=n {
            let p = on(i as f64 / n as f64);
            let u = d.at(p, None);
            assert!((u - 0.1 - 0.8 * i as f64 / n as f64).abs() < 1e-9);
            let q = laid.point(p, u);
            if let Some((a, b)) = last {
                round += (p - a).length();
                flat += (q[0] - b[0]).hypot(q[1] - b[1]);
            }
            last = Some((p, q));
        }
        assert!((round - flat).abs() < 1e-6 * round, "{round} {flat}");
    }

    /// A ruled surface whose normal turns along its lines cannot be laid flat.
    #[test]
    fn a_twisted_strip_is_none() {
        let (a, b) = (Vec3::new(0.0, 0.0, 0.0), Vec3::new(10.0, 0.0, 0.0));
        let (c, d) = (Vec3::new(0.0, 10.0, 0.0), Vec3::new(10.0, 10.0, 4.0));
        let knots = vec![0.0, 0.0, 1.0, 1.0];
        let s = NurbsSurface::new(1, 1, knots.clone(), knots, 2, 2, &[a, c, b, d], &[1.0; 4]);
        assert!(Developable::of(&s.unwrap()).is_none());
    }
}
