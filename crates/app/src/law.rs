//! Laws: how a value changes along a path, by the share of it run (0 at its start, 1 at its
//! end). They give a sweep its size, its turn and the dimensions of its section.

use nurbix_solver::{Constraint, Sketch};
use std::collections::HashMap;

#[derive(Clone, Debug, PartialEq)]
pub enum Law {
    /// One value all along.
    Constant(f64),
    /// Evenly from one value to the other.
    Linear(f64, f64),
    /// From one value to the other, leaving the first and arriving at the last level.
    Smooth(f64, f64),
    /// Smoothly through values at shares of the path: `[share, value]`, in order.
    Through(Vec<[f64; 2]>),
    /// A formula in `s`, the share of the path run.
    Formula(String),
}

impl Law {
    pub const KINDS: [&'static str; 5] = [
        "Constant",
        "Linear",
        "Smooth step",
        "Through points",
        "Formula",
    ];

    pub fn kind(&self) -> usize {
        match self {
            Law::Constant(_) => 0,
            Law::Linear(..) => 1,
            Law::Smooth(..) => 2,
            Law::Through(_) => 3,
            Law::Formula(_) => 4,
        }
    }

    /// The law of another kind that keeps as much of this one as it can.
    pub fn turned_into(&self, kind: usize) -> Law {
        let (a, b) = (self.at(0.0).unwrap_or(1.0), self.at(1.0).unwrap_or(1.0));
        match kind {
            0 => Law::Constant(a),
            1 => Law::Linear(a, b),
            2 => Law::Smooth(a, b),
            3 => {
                let mid = self.at(0.5).unwrap_or(0.5 * (a + b));
                Law::Through(vec![[0.0, a], [0.5, mid], [1.0, b]])
            }
            _ => {
                let show = crate::expr::show;
                Law::Formula(match self {
                    Law::Formula(f) => f.clone(),
                    _ if a == b => show(a),
                    _ => format!("{} + ({}) * s", show(a), show(b - a)),
                })
            }
        }
    }

    /// The value it has at its start (0) or its end (1), where that is a number of its own (one
    /// value all along is that at its start).
    pub fn end_mut(&mut self, end: usize) -> Option<&mut f64> {
        match (self, end) {
            (Law::Constant(v), 0) => Some(v),
            (Law::Linear(a, _) | Law::Smooth(a, _), 0) => Some(a),
            (Law::Linear(_, b) | Law::Smooth(_, b), _) => Some(b),
            _ => None,
        }
    }

    /// Whether it is `v` all along, so that it changes nothing.
    pub fn is(&self, v: f64) -> bool {
        *self == Law::Constant(v)
    }

    /// The value at the share `s`.
    pub fn at(&self, s: f64) -> Result<f64, String> {
        match self {
            Law::Constant(v) => Ok(*v),
            Law::Linear(a, b) => Ok(a + (b - a) * s),
            Law::Smooth(a, b) => {
                let k = s.clamp(0.0, 1.0);
                Ok(a + (b - a) * k * k * k * (10.0 + k * (6.0 * k - 15.0)))
            }
            Law::Through(p) => through(p, s),
            Law::Formula(f) => {
                let vars = HashMap::from([("s".to_string(), s)]);
                crate::expr::eval(f, &vars)
            }
        }
    }

    /// Whether it can be worked out all along.
    pub fn check(&self) -> Result<(), String> {
        for k in 0..=16 {
            self.at(k as f64 / 16.0)?;
        }
        Ok(())
    }
}

/// The spline without curvature at its ends through the points, at `s`; level beyond them.
fn through(p: &[[f64; 2]], s: f64) -> Result<f64, String> {
    let n = p.len();
    if n == 0 {
        return Err("a law needs a value".into());
    }
    if p.windows(2).any(|w| w[1][0] - w[0][0] < 1e-6) {
        return Err("the places of a law must rise from one to the next".into());
    }
    // (straight on past its ends, so that nothing bends where they are not at 0 and 1)
    let h = |i: usize| p[i + 1][0] - p[i][0];
    let chord = |i: usize| (p[i + 1][1] - p[i][1]) / h(i);
    if n == 1 {
        return Ok(p[0][1]);
    }
    // second derivatives, none at the ends
    let (mut over, mut m) = (vec![0.0; n], vec![0.0; n]);
    for i in 1..n - 1 {
        let pivot = 2.0 * (h(i - 1) + h(i)) - h(i - 1) * over[i - 1];
        over[i] = h(i) / pivot;
        m[i] = (6.0 * (chord(i) - chord(i - 1)) - h(i - 1) * m[i - 1]) / pivot;
    }
    for i in (1..n - 1).rev() {
        m[i] -= over[i] * m[i + 1];
    }
    if s < p[0][0] {
        return Ok(p[0][1] + (chord(0) - h(0) * m[1] / 6.0) * (s - p[0][0]));
    }
    if s > p[n - 1][0] {
        let slope = chord(n - 2) + h(n - 2) * m[n - 2] / 6.0;
        return Ok(p[n - 1][1] + slope * (s - p[n - 1][0]));
    }
    let i = p.partition_point(|q| q[0] <= s).clamp(1, n - 1) - 1;
    let (a, b, h) = (p[i + 1][0] - s, s - p[i][0], h(i));
    Ok((m[i] * a.powi(3) + m[i + 1] * b.powi(3)) / (6.0 * h)
        + (p[i][1] / h - m[i] * h / 6.0) * a
        + (p[i + 1][1] / h - m[i + 1] * h / 6.0) * b)
}

/// A dimension of a sketch by its place among the constraints, what it measures and its value
/// (degrees for an angle).
pub fn dimension(sk: &Sketch, i: usize) -> Option<(&'static str, f64)> {
    use Constraint as K;
    if sk.is_reference(i) {
        return None;
    }
    Some(match sk.constraints().get(i)? {
        K::Distance(_, _, d) => ("Distance", *d),
        K::HorizontalDistance(_, _, d) => ("Horizontal distance", *d),
        K::VerticalDistance(_, _, d) => ("Vertical distance", *d),
        K::Radius(_, r) | K::ArcRadius(_, r) => ("Radius", *r),
        K::Angle(_, _, t) => ("Angle", t.to_degrees()),
        K::ArcLength(_, l) => ("Arc length", *l),
        K::PointLineDistance(_, _, d) => ("Distance from a line", d.abs()),
        _ => return None,
    })
}

/// The dimensions of a sketch.
pub fn dimensions(sk: &Sketch) -> Vec<(usize, &'static str, f64)> {
    let of = |i| dimension(sk, i).map(|(what, v)| (i, what, v));
    (0..sk.constraints().len()).filter_map(of).collect()
}

/// A dimension of the section that follows a law.
#[derive(Clone, Debug, PartialEq)]
pub struct Driven {
    /// Its place among the sketch's constraints, and what it measures (another there: the
    /// sketch was changed under the law).
    pub at: usize,
    pub what: String,
    pub law: Law,
}

/// A sketch solved with its dimensions as the laws have them, anywhere along the path.
pub struct Sections<'a> {
    driven: &'a [Driven],
    /// Solved one after the other from the sketch as drawn, at equal shares.
    solved: Vec<Sketch>,
}

impl<'a> Sections<'a> {
    pub fn new(sk: &Sketch, driven: &'a [Driven]) -> Result<Sections<'a>, String> {
        const STEPS: usize = 32;
        for d in driven {
            match dimension(sk, d.at) {
                Some((what, _)) if what == d.what => d.law.check()?,
                _ => {
                    return Err(
                        "a dimension of the section that a law drives is no longer there".into(),
                    )
                }
            }
        }
        // from what is drawn to where the laws begin, then on along them
        let drawn: Vec<f64> = driven
            .iter()
            .map(|d| dimension(sk, d.at).map_or(0.0, |x| x.1))
            .collect();
        let mut now = sk.clone();
        for k in 1..=8 {
            let f = k as f64 / 8.0;
            let mut values = Vec::new();
            for (d, v) in driven.iter().zip(&drawn) {
                values.push(v + (d.law.at(0.0)? - v) * f);
            }
            now = solved(&now, driven, &values)?;
        }
        let mut all = vec![now];
        for k in 1..=STEPS {
            let s = k as f64 / STEPS as f64;
            all.push(at(&all[k - 1], driven, s)?);
        }
        Ok(Sections {
            driven,
            solved: all,
        })
    }

    /// The sketch at the share `s`.
    pub fn at(&self, s: f64) -> Result<Sketch, String> {
        let last = self.solved.len() - 1;
        let k = ((s * last as f64) as usize).min(last);
        at(&self.solved[k], self.driven, s)
    }
}

fn at(from: &Sketch, driven: &[Driven], s: f64) -> Result<Sketch, String> {
    let values: Vec<f64> = driven
        .iter()
        .map(|d| d.law.at(s))
        .collect::<Result<_, _>>()?;
    solved(from, driven, &values)
}

fn solved(from: &Sketch, driven: &[Driven], values: &[f64]) -> Result<Sketch, String> {
    let mut sk = from.clone();
    for (d, v) in driven.iter().zip(values) {
        sk.set_value(d.at, *v);
    }
    if !sk.solve().is_solved() {
        return Err("the section does not solve with the values of its laws".into());
    }
    Ok(sk)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn laws_give_their_values() {
        let near = |l: &Law, s: f64, v: f64| {
            let got = l.at(s).unwrap();
            assert!((got - v).abs() < 1e-12, "{l:?} at {s}: {got} for {v}");
        };
        near(&Law::Linear(2.0, 6.0), 0.25, 3.0);
        let smooth = Law::Smooth(2.0, 6.0);
        near(&smooth, 0.0, 2.0);
        near(&smooth, 0.5, 4.0);
        near(&smooth, 1.0, 6.0);
        assert!(
            (smooth.at(1e-3).unwrap() - 2.0).abs() < 1e-7,
            "it leaves level"
        );
        near(&Law::Formula("1 + s^2".into()), 0.5, 1.25);
        assert!(Law::Formula("1 + t".into()).check().is_err());
        let p = Law::Through(vec![[0.0, 1.0], [0.3, 2.0], [0.8, 0.5], [1.0, 1.0]]);
        for [s, v] in [[0.0, 1.0], [0.3, 2.0], [0.8, 0.5], [1.0, 1.0]] {
            near(&p, s, v);
        }
        // its slope and its bend run on through a point
        let d = |s: f64, h: f64| {
            let f = |x: f64| p.at(x).unwrap();
            (
                (f(s + h) - f(s)) / h,
                (f(s + 2.0 * h) - 2.0 * f(s + h) + f(s)) / (h * h),
            )
        };
        let (a, b) = (d(0.3, 1e-4), d(0.3, -1e-4));
        assert!(
            (a.0 - b.0).abs() < 1e-2 && (a.1 - b.1).abs() < 1e-1,
            "{a:?} {b:?}"
        );
        near(&Law::Through(vec![[0.0, 1.0], [1.0, 3.0]]), 0.25, 1.5);
        assert!(Law::Through(vec![[0.0, 1.0], [0.0, 3.0]]).check().is_err());
        // into another kind and the ends stay
        for kind in 0..5 {
            let l = Law::Linear(2.0, 6.0).turned_into(kind);
            near(&l, 0.0, 2.0);
            assert_eq!(l.kind(), kind);
        }
    }
}
