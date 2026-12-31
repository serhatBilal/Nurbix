//! Outlines of a drawing with its smooth curves as they are: a profile ([`crate::Profile`]) has
//! arcs standing for a spline, tens of them to a letter's bend; here each curve is one piece.

use crate::profile::{Loop2, Profile, Seg2};
use nurbix_nurbs::{NurbsCurve, NurbsSurface, Vec3};
use std::sync::Arc;

/// A piece of an outline, walked from 0 to 1.
#[derive(Clone, Debug)]
pub enum Piece {
    /// A line or an arc.
    Seg(Seg2),
    /// A plane curve (its z is 0) between two of its parameters, walked from the first.
    Curve(Arc<NurbsCurve>, [f64; 2]),
    /// About a centre with two half axes, square to one another, between two angles.
    Ellipse([[f64; 2]; 3], [f64; 2]),
}

/// A region of a drawing: its outline and the holes in it.
#[derive(Clone, Debug, Default)]
pub struct Region {
    pub outer: Vec<Piece>,
    pub holes: Vec<Vec<Piece>>,
}

fn between([a, b]: [f64; 2], k: f64) -> f64 {
    match k == 1.0 {
        true => b,
        false => a + (b - a) * k,
    }
}

impl Piece {
    pub fn at(&self, k: f64) -> [f64; 2] {
        match self {
            Piece::Seg(Seg2::Line { a, b }) => [between([a[0], b[0]], k), between([a[1], b[1]], k)],
            Piece::Seg(Seg2::Arc { center, r, a0, a1 }) => {
                let (sin, cos) = between([*a0, *a1], k).sin_cos();
                [center[0] + r * cos, center[1] + r * sin]
            }
            Piece::Curve(c, ends) => {
                let p = c.point_at(between(*ends, k));
                [p.x, p.y]
            }
            Piece::Ellipse([o, u, v], ends) => {
                let (sin, cos) = between(*ends, k).sin_cos();
                [
                    o[0] + u[0] * cos + v[0] * sin,
                    o[1] + u[1] * cos + v[1] * sin,
                ]
            }
        }
    }

    /// The part of it from `from` to `to`.
    pub fn part(&self, from: f64, to: f64) -> Piece {
        let cut = |ends: [f64; 2]| [between(ends, from), between(ends, to)];
        match self {
            Piece::Seg(Seg2::Line { .. }) => Piece::Seg(Seg2::Line {
                a: self.at(from),
                b: self.at(to),
            }),
            Piece::Seg(Seg2::Arc { center, r, a0, a1 }) => {
                let [a0, a1] = cut([*a0, *a1]);
                let (center, r) = (*center, *r);
                Piece::Seg(Seg2::Arc { center, r, a0, a1 })
            }
            Piece::Curve(c, ends) => Piece::Curve(c.clone(), cut(*ends)),
            Piece::Ellipse(axes, ends) => Piece::Ellipse(*axes, cut(*ends)),
        }
    }

    pub fn reversed(&self) -> Piece {
        self.part(1.0, 0.0)
    }

    /// Where on it, from 0 to 1, it bends in another way than before: between two of these it
    /// is one polynomial, or one turn of at most an eighth.
    pub fn breaks(&self) -> Vec<f64> {
        let mut out = vec![0.0];
        match self {
            Piece::Seg(Seg2::Line { .. }) => {}
            Piece::Seg(Seg2::Arc { a0, a1, .. }) | Piece::Ellipse(_, [a0, a1]) => {
                let n = ((a1 - a0).abs() / std::f64::consts::FRAC_PI_4 - 1e-9).ceil() as usize;
                out.extend((1..n).map(|i| i as f64 / n as f64));
            }
            Piece::Curve(c, [a, b]) => {
                let mut inner: Vec<f64> = (c.knots().iter())
                    .map(|t| (t - a) / (b - a))
                    .filter(|k| *k > 1e-9 && *k < 1.0 - 1e-9)
                    .collect();
                inner.sort_by(f64::total_cmp);
                inner.dedup_by(|x, y| (*x - *y).abs() < 1e-9);
                out.extend(inner);
            }
        }
        out.push(1.0);
        out
    }

    /// Its points at `n` places to each of its stretches, without its end.
    fn points(&self, n: usize) -> Vec<[f64; 2]> {
        let breaks = self.breaks();
        let to = |w: &[f64]| {
            let [a, b] = [w[0], w[1]];
            (0..n).map(move |i| a + (b - a) * i as f64 / n as f64)
        };
        breaks.windows(2).flat_map(to).map(|k| self.at(k)).collect()
    }

    /// Twice the area it sweeps as seen from the origin.
    fn swept(&self) -> f64 {
        if let Piece::Seg(Seg2::Line { a, b }) = self {
            return a[0] * b[1] - b[0] * a[1];
        }
        // (Boole's rule on fine steps)
        let p: Vec<[f64; 2]> = self.points(64).into_iter().chain([self.at(1.0)]).collect();
        let cross = |a: &[f64; 2], b: &[f64; 2]| a[0] * b[1] - b[0] * a[1];
        let by = |step: usize| -> f64 {
            let at = |i: usize| cross(&p[i * step], &p[(i + 1) * step]);
            (0..(p.len() - 1) / step).map(at).sum()
        };
        let (one, two, four) = (by(1), by(2), by(4));
        let half = |fine: f64, coarse: f64| fine + (fine - coarse) / 3.0;
        half(one, two) + (half(one, two) - half(two, four)) / 15.0
    }
}

/// The area within an outline, above 0 where it is walked counter-clockwise.
pub fn area(outline: &[Piece]) -> f64 {
    0.5 * outline.iter().map(Piece::swept).sum::<f64>()
}

/// The corners of an outline, its curves as polygons.
pub fn polygon(outline: &[Piece]) -> Vec<[f64; 2]> {
    let of = |p: &Piece| match p {
        Piece::Seg(Seg2::Line { a, .. }) => vec![*a],
        p => p.points(6),
    };
    outline.iter().flat_map(of).collect()
}

impl From<&Loop2> for Vec<Piece> {
    fn from(l: &Loop2) -> Self {
        l.segs.iter().map(|s| Piece::Seg(*s)).collect()
    }
}

impl From<&Profile> for Region {
    fn from(p: &Profile) -> Region {
        Region {
            outer: (&p.outer).into(),
            holes: p.holes.iter().map(Into::into).collect(),
        }
    }
}

impl Region {
    /// It grown by the factor `s` about the origin.
    pub fn scaled(&self, s: f64) -> Region {
        let by = |p: [f64; 2]| [p[0] * s, p[1] * s];
        let piece = |p: &Piece| match p {
            Piece::Seg(Seg2::Line { a, b }) => Piece::Seg(Seg2::Line {
                a: by(*a),
                b: by(*b),
            }),
            Piece::Seg(Seg2::Arc { center, r, a0, a1 }) => Piece::Seg(Seg2::Arc {
                center: by(*center),
                r: r * s,
                a0: *a0,
                a1: *a1,
            }),
            Piece::Curve(c, ends) => {
                let grown = crate::Xform {
                    s,
                    ..crate::Xform::IDENTITY
                };
                match grown.curve(&crate::geom::Curve::Nurbs(c.clone())) {
                    crate::geom::Curve::Nurbs(c) => Piece::Curve(c, *ends),
                    _ => unreachable!("a curve grown is a curve"),
                }
            }
            Piece::Ellipse(axes, ends) => Piece::Ellipse(axes.map(by), *ends),
        };
        let outline = |l: &Vec<Piece>| l.iter().map(piece).collect();
        Region {
            outer: outline(&self.outer),
            holes: self.holes.iter().map(outline).collect(),
        }
    }

    pub fn area(&self) -> f64 {
        area(&self.outer).abs() - self.holes.iter().map(|h| area(h).abs()).sum::<f64>()
    }

    /// Its outlines, each walked with what it encloses on its left; none where one is empty or
    /// does not close.
    pub fn walked(&self) -> Option<Vec<Vec<Piece>>> {
        let closed = |l: &[Piece]| {
            let gap = |i: usize| {
                let (a, b) = (l[i].at(1.0), l[(i + 1) % l.len()].at(0.0));
                (a[0] - b[0]).hypot(a[1] - b[1])
            };
            !l.is_empty() && (0..l.len()).all(|i| gap(i) < 1e-9)
        };
        let turned = |l: &Vec<Piece>, left: bool| match (area(l) > 0.0) == left {
            true => l.clone(),
            false => l.iter().rev().map(Piece::reversed).collect(),
        };
        let all = std::iter::once(&self.outer).chain(&self.holes);
        let all = all
            .enumerate()
            .map(|(i, l)| closed(l).then(|| turned(l, i == 0)));
        all.collect()
    }
}

/// How many steps a stretch is looked at in: the points where cosines fall.
const M: usize = 9;

fn nodes() -> [f64; M + 1] {
    std::array::from_fn(|i| 0.5 - 0.5 * (std::f64::consts::PI * i as f64 / M as f64).cos())
}

/// How the values at the [`nodes`] tell of the slope at each.
fn slopes() -> [[f64; M + 1]; M + 1] {
    let x = nodes();
    let weight = |i: usize| {
        let half = if i == 0 || i == M { 0.5 } else { 1.0 };
        if i.is_multiple_of(2) {
            half
        } else {
            -half
        }
    };
    let mut d = [[0.0; M + 1]; M + 1];
    for i in 0..=M {
        for j in (0..=M).filter(|j| *j != i) {
            d[i][j] = weight(j) / weight(i) / (x[i] - x[j]);
            d[i][i] -= d[i][j];
        }
    }
    d
}

/// A point of a curve, and its first and second derivative there.
#[derive(Clone, Copy)]
struct Jet {
    p: Vec3,
    d: Vec3,
    dd: Vec3,
}

/// The two ends of a stretch of length 1, from its points at the [`nodes`].
fn jets(d: &[[f64; M + 1]; M + 1], p: &dyn Fn(usize) -> Vec3) -> [Jet; 2] {
    let slope = |v: &dyn Fn(usize) -> Vec3, i: usize| -> Vec3 {
        (0..=M).fold(Vec3::ZERO, |s, j| s + v(j) * d[i][j])
    };
    let first: [Vec3; M + 1] = std::array::from_fn(|i| slope(p, i));
    [0, M].map(|i| Jet {
        p: p(i),
        d: first[i],
        dd: slope(&|j| first[j], i),
    })
}

/// The point at `x` of the quintic that leaves `a` at 0 and comes to `b` at 1 as they say.
fn between_jets(a: &Jet, b: &Jet, x: f64) -> Vec3 {
    let mut p = [
        a.p,
        a.p + a.d * 0.2,
        a.p + a.d * 0.4 + a.dd * 0.05,
        b.p - b.d * 0.4 + b.dd * 0.05,
        b.p - b.d * 0.2,
        b.p,
    ];
    for n in (1..6).rev() {
        for i in 0..n {
            p[i] = p[i] * (1.0 - x) + p[i + 1] * x;
        }
    }
    p[0]
}

/// Curves cut into stretches a quintic each follows.
pub(crate) struct Stretches {
    /// Where each stretch begins, and the end of the last.
    pub at: Vec<f64>,
    /// The curves' points at the nodes of each stretch: `points[stretch][node][curve]`.
    points: Vec<Vec<Vec<Vec3>>>,
    /// Those of the breaks where one runs on or bends otherwise than before.
    sharp: Vec<f64>,
}

/// The curves `at(k)` between the first and the last of `breaks` (between which they are smooth)
/// in as many stretches as it takes to follow them all to within `tol`; none where that is too
/// many.
pub(crate) fn stretches<E>(
    at: &dyn Fn(f64) -> Result<Vec<Vec3>, E>,
    breaks: &[f64],
    tol: f64,
) -> Result<Option<Stretches>, E> {
    let (x, d) = (nodes(), slopes());
    let mut out = Stretches {
        at: vec![breaks[0]],
        points: Vec::new(),
        sharp: Vec::new(),
    };
    let mut before: Option<Vec<Jet>> = None;
    let mut todo: Vec<([f64; 2], usize)> =
        breaks.windows(2).rev().map(|w| ([w[0], w[1]], 0)).collect();
    while let Some(([a, b], deep)) = todo.pop() {
        let p = (x.iter())
            .map(|x| at(between([a, b], *x)))
            .collect::<Result<Vec<_>, E>>()?;
        let ends: Vec<[Jet; 2]> = (0..p[0].len()).map(|c| jets(&d, &|i| p[i][c])).collect();
        let mut fits = true;
        for x in [0.5, 0.23, 0.77] {
            let on = at(a + (b - a) * x)?;
            let off = |(on, [a, b]): (&Vec3, &[Jet; 2])| (between_jets(a, b, x) - *on).length();
            fits &= on.iter().zip(&ends).all(|c| off(c) <= 0.5 * tol);
        }
        if fits {
            let h = b - a;
            let real = |j: Jet| Jet {
                d: j.d * (1.0 / h),
                dd: j.dd * (1.0 / (h * h)),
                ..j
            };
            let strays = |(l, [r, _]): (&Jet, &[Jet; 2])| {
                let r = real(*r);
                // (as far as the mean of the two would lead away from either)
                0.08 * (l.d - r.d).length() * h + 0.005 * (l.dd - r.dd).length() * h * h > 0.4 * tol
            };
            let broken =
                breaks.contains(&a) && before.iter().any(|l| l.iter().zip(&ends).any(strays));
            if broken {
                out.sharp.push(a);
            }
            before = Some(ends.iter().map(|e| real(e[1])).collect());
            out.at.push(b);
            out.points.push(p);
            continue;
        }
        if deep == 10 {
            return Ok(None);
        }
        let m = 0.5 * (a + b);
        todo.extend([([m, b], deep + 1), ([a, m], deep + 1)]);
    }
    Ok(Some(out))
}

/// The knots of quintics over stretches from `at` to `at`, bending evenly from one to the next
/// but for where it is `sharp`.
fn quintic_knots(at: &[f64], sharp: &[f64]) -> Vec<f64> {
    let (first, last) = (at[0], at[at.len() - 1]);
    let mut out = vec![first; 6];
    let times = |k: &f64| if sharp.contains(k) { 5 } else { 3 };
    out.extend(at[1..at.len() - 1].iter().flat_map(|k| vec![*k; times(k)]));
    out.extend([last; 6]);
    out
}

/// The control points of one curve over the stretches `at`, on [`quintic_knots`], from its points
/// at the nodes: `p(stretch, node)`. Where two stretches meet, the mean of what both say, but
/// where it is `sharp`.
fn quintic_net(at: &[f64], sharp: &[f64], p: &dyn Fn(usize, usize) -> Vec3) -> Vec<Vec3> {
    let (n, d) = (at.len() - 1, slopes());
    let sides: Vec<[Jet; 2]> = (0..n)
        .map(|s| {
            let h = at[s + 1] - at[s];
            jets(&d, &|i| p(s, i)).map(|j| Jet {
                p: j.p,
                d: j.d * (1.0 / h),
                dd: j.dd * (1.0 / (h * h)),
            })
        })
        .collect();
    let mean = |a: Vec3, b: Vec3| (a + b) * 0.5;
    let mut out = Vec::with_capacity(3 * n + 3);
    let point = |j: &Jet, x: f64, y: f64| j.p + j.d * ((x + y) / 5.0) + j.dd * (x * y / 20.0);
    for i in 0..=n {
        let (back, on) = (at[i.saturating_sub(1)] - at[i], at[(i + 1).min(n)] - at[i]);
        if 0 < i && i < n && sharp.contains(&at[i]) {
            let (a, b) = (sides[i - 1][1], sides[i][0]);
            out.extend([
                point(&a, back, back),
                point(&a, back, 0.0),
                (a.p + b.p) * 0.5,
            ]);
            out.extend([point(&b, 0.0, on), point(&b, on, on)]);
            continue;
        }
        let j = match i {
            0 => sides[0][0],
            i if i == n => sides[n - 1][1],
            i => {
                let (a, b) = (sides[i - 1][1], sides[i][0]);
                Jet {
                    p: mean(a.p, b.p),
                    d: mean(a.d, b.d),
                    dd: mean(a.dd, b.dd),
                }
            }
        };
        out.extend([(back, back), (back, on), (on, on)].map(|(x, y)| point(&j, x, y)));
    }
    out
}

/// The curves through `at(k)` between the first and the last of `breaks`, to within `tol`, their
/// ends given: quintic, on the same knots, bending evenly throughout, each stretch within one of
/// `breaks` (between which `at` is smooth).
pub(crate) fn fitted<const N: usize, E>(
    at: &dyn Fn(f64) -> Result<[Vec3; N], E>,
    breaks: &[f64],
    ends: [[Vec3; N]; 2],
    tol: f64,
) -> Result<Option<Fitted<N>>, E> {
    let Some(s) = stretches(&|k| at(k).map(|p| p.to_vec()), breaks, tol)? else {
        return Ok(None);
    };
    let nets: [Vec<Vec3>; N] = std::array::from_fn(|c| {
        let mut net = quintic_net(&s.at, &s.sharp, &|i, k| s.points[i][k][c]);
        let last = net.len() - 1;
        (net[0], net[last]) = (ends[0][c], ends[1][c]);
        net
    });
    let made = Fitted {
        knots: quintic_knots(&s.at, &s.sharp),
        nets,
    };
    // (where how `at` bends jumps between two stretches the mean is neither)
    let curves: Option<Vec<NurbsCurve>> = (made.nets.iter())
        .map(|net| NurbsCurve::new_bspline(5, made.knots.clone(), net).ok())
        .collect();
    let Some(curves) = curves else {
        return Ok(None);
    };
    for w in s.at.windows(2) {
        for x in [0.23, 0.5, 0.77] {
            let t = w[0] + (w[1] - w[0]) * x;
            let on = at(t)?;
            if (curves.iter().zip(on)).any(|(c, p)| (c.point_at(t) - p).length() > tol) {
                return Ok(None);
            }
        }
    }
    Ok(Some(made))
}

/// The curves [`fitted`] made: quintic, on the same knots.
pub(crate) struct Fitted<const N: usize> {
    pub knots: Vec<f64>,
    pub nets: [Vec<Vec3>; N],
}

/// The surface through `at(u, v)`, to within `tol`: quintic both ways, bending evenly, its
/// stretches within `breaks` (between which `at` is smooth).
pub(crate) fn fitted_surface(
    at: &(dyn Fn(f64, f64) -> Vec3 + Sync),
    breaks: [&[f64]; 2],
    tol: f64,
) -> Option<NurbsSurface> {
    use rayon::prelude::*;
    let x = nodes();
    // the stretches along each way that follow a few lines across the other
    let lines = |b: &[f64]| -> Vec<f64> {
        let each = b.windows(2);
        let inner = each.flat_map(|w| [0.0, 0.3, 0.7].map(|x| w[0] + (w[1] - w[0]) * x));
        inner.chain(b.last().copied()).collect()
    };
    let (us, vs) = (lines(breaks[0]), lines(breaks[1]));
    let along = |line: &dyn Fn(f64) -> Vec<Vec3>, breaks: &[f64]| {
        let fit = stretches(&|k| Ok::<_, ()>(line(k)), breaks, 0.5 * tol);
        fit.ok()?.map(|s| (s.at, s.sharp))
    };
    let (mut u, su) = along(&|u| vs.iter().map(|v| at(u, *v)).collect(), breaks[0])?;
    let (mut v, sv) = along(&|v| us.iter().map(|u| at(*u, v)).collect(), breaks[1])?;
    for _ in 0..4 {
        if (u.len() - 1) * (v.len() - 1) > 4000 {
            return None;
        }
        // (first the control points of the lines across at every node, then theirs)
        let nodes_of = |b: &[f64]| -> Vec<f64> {
            let each = b.windows(2);
            each.flat_map(|w| x.map(|x| between([w[0], w[1]], x)))
                .collect()
        };
        let (at_u, at_v) = (nodes_of(&u), nodes_of(&v));
        let rows: Vec<Vec<Vec3>> = (at_v.par_iter())
            .map(|v| {
                let p: Vec<Vec3> = at_u.iter().map(|u| at(*u, *v)).collect();
                quintic_net(&u, &su, &|s, i| p[s * (M + 1) + i])
            })
            .collect();
        let nu = rows[0].len();
        let columns: Vec<Vec<Vec3>> = (0..nu)
            .map(|c| quintic_net(&v, &sv, &|s, i| rows[s * (M + 1) + i][c]))
            .collect();
        let net: Vec<Vec3> = columns.iter().flatten().copied().collect();
        let made = NurbsSurface::new(
            5,
            5,
            quintic_knots(&u, &su),
            quintic_knots(&v, &sv),
            nu,
            columns[0].len(),
            &net,
            &vec![1.0; net.len()],
        )
        .ok()?;
        // where it strays, finer
        let far: Vec<(usize, usize)> = (0..u.len() - 1)
            .flat_map(|i| (0..v.len() - 1).map(move |j| (i, j)))
            .collect();
        let strays = |&(i, j): &(usize, usize)| {
            [0.26, 0.5, 0.74].iter().any(|x| {
                [0.24, 0.5, 0.76].iter().any(|y| {
                    let s = u[i] + (u[i + 1] - u[i]) * x;
                    let t = v[j] + (v[j + 1] - v[j]) * y;
                    (made.point_at(s, t) - at(s, t)).length() > tol
                })
            })
        };
        if !far.par_iter().any(strays) {
            return Some(made);
        }
        let halved = |b: &[f64]| -> Vec<f64> {
            let each = b.windows(2);
            let inner = each.flat_map(|w| [w[0], 0.5 * (w[0] + w[1])]);
            inner.chain(b.last().copied()).collect()
        };
        (u, v) = (halved(&u), halved(&v));
    }
    None
}
