//! Outlines of a drawing with its smooth curves as they are: a profile ([`crate::Profile`]) has
//! arcs standing for a spline, tens of them to a letter's bend; here each curve is one piece.

use crate::profile::{Loop2, Profile, Seg2};
use nurbix_nurbs::{NurbsCurve, Vec3};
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

/// The curve through `at(k)` for k from 0 to 1, to within `tol`, its ends given: quintic, bending
/// evenly throughout, in as many stretches as it takes, each within one of `breaks` (between
/// which `at` is smooth). Several at once (`N` of them), in the same stretches.
pub(crate) fn fitted<const N: usize, E>(
    at: &dyn Fn(f64) -> Result<[Vec3; N], E>,
    breaks: &[f64],
    ends: [[Vec3; N]; 2],
    tol: f64,
) -> Result<Option<Fitted<N>>, E> {
    // the points where cosines fall, and how the value at each tells of the way the curve runs
    // and bends at the ends
    const M: usize = 9;
    let x: Vec<f64> = (0..=M)
        .map(|i| 0.5 - 0.5 * (std::f64::consts::PI * i as f64 / M as f64).cos())
        .collect();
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
    let jets = |p: &[[Vec3; N]]| -> [[Jet; N]; 2] {
        let slope = |v: &dyn Fn(usize) -> Vec3, i: usize| {
            (0..=M).fold(Vec3::ZERO, |s, j| s + v(j) * d[i][j])
        };
        [0, M].map(|i| {
            std::array::from_fn(|c| {
                let first: Vec<Vec3> = (0..=M).map(|i| slope(&|j| p[j][c], i)).collect();
                Jet {
                    p: p[i][c],
                    d: first[i],
                    dd: slope(&|j| first[j], i),
                }
            })
        })
    };
    // (its value and what its first two derivatives are at each end of each stretch)
    struct Span<const N: usize> {
        ends: [f64; 2],
        jets: [[Jet; N]; 2],
    }
    let mut spans: Vec<Span<N>> = Vec::new();
    let mut todo: Vec<([f64; 2], usize)> =
        breaks.windows(2).rev().map(|w| ([w[0], w[1]], 0)).collect();
    while let Some(([a, b], deep)) = todo.pop() {
        let p = x
            .iter()
            .map(|x| at(a + (b - a) * x))
            .collect::<Result<Vec<_>, E>>()?;
        let jets = jets(&p);
        let off = |x: f64| -> Result<f64, E> {
            let on = at(a + (b - a) * x)?;
            let far = (0..N).map(|c| (between_jets(&jets[0][c], &jets[1][c], x) - on[c]).length());
            Ok(far.fold(0.0, f64::max))
        };
        if off(0.5)?.max(off(0.23)?).max(off(0.77)?) <= 0.5 * tol {
            spans.push(Span { ends: [a, b], jets });
            continue;
        }
        if deep == 10 {
            return Ok(None);
        }
        let m = 0.5 * (a + b);
        todo.extend([([m, b], deep + 1), ([a, m], deep + 1)]);
    }
    // one curve of them: where two meet the mean of what both say
    let n = spans.len();
    let knots: Vec<f64> = (spans.iter().map(|s| s.ends[0])).chain([1.0]).collect();
    let jet = |i: usize, c: usize| -> Jet {
        let side = |span: &Span<N>, end: usize| {
            let (j, h) = (span.jets[end][c], span.ends[1] - span.ends[0]);
            Jet {
                p: j.p,
                d: j.d * (1.0 / h),
                dd: j.dd * (1.0 / (h * h)),
            }
        };
        let mean = |a: Vec3, b: Vec3| (a + b) * 0.5;
        match i {
            0 => Jet {
                p: ends[0][c],
                ..side(&spans[0], 0)
            },
            i if i == n => Jet {
                p: ends[1][c],
                ..side(&spans[n - 1], 1)
            },
            i => {
                let (a, b) = (side(&spans[i - 1], 1), side(&spans[i], 0));
                Jet {
                    p: mean(a.p, b.p),
                    d: mean(a.d, b.d),
                    dd: mean(a.dd, b.dd),
                }
            }
        }
    };
    let mut all: Vec<f64> = vec![0.0; 6];
    all.extend(knots[1..n].iter().flat_map(|k| [*k; 3]));
    all.extend([1.0; 6]);
    let net = |c: usize| -> Vec<Vec3> {
        let mut out = Vec::with_capacity(3 * n + 3);
        for i in 0..=n {
            let j = jet(i, c);
            let t = |k: usize| knots[k] - knots[i];
            let (back, on) = (t(i.saturating_sub(1)), t((i + 1).min(n)));
            for (x, y) in [(back, back), (back, on), (on, on)] {
                out.push(j.p + j.d * ((x + y) / 5.0) + j.dd * (x * y / 20.0));
            }
        }
        out
    };
    // (where what `at` bends like jumps between two stretches the mean is neither)
    for i in 0..n {
        let h = knots[i + 1] - knots[i];
        for c in 0..N {
            let [a, b] = [jet(i, c), jet(i + 1, c)].map(|j| Jet {
                p: j.p,
                d: j.d * h,
                dd: j.dd * (h * h),
            });
            for x in [0.23, 0.5, 0.77] {
                let on = at(knots[i] + h * x)?[c];
                if (between_jets(&a, &b, x) - on).length() > tol {
                    return Ok(None);
                }
            }
        }
    }
    Ok(Some(Fitted {
        knots: all,
        nets: std::array::from_fn(net),
    }))
}

/// The curves [`fitted`] made: quintic, on the same knots.
pub(crate) struct Fitted<const N: usize> {
    pub knots: Vec<f64>,
    pub nets: [Vec<Vec3>; N],
}

/// A point of a curve, and its first and second derivative there.
#[derive(Clone, Copy)]
struct Jet {
    p: Vec3,
    d: Vec3,
    dd: Vec3,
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
