//! Arcs in place of runs of short lines: the cutting moves of a program that lie on a circle
//! in the XY plane (within a tolerance) become one `G2`/`G3` arc, helical when the height
//! changes evenly along it, and those on one straight line one move.
//!
//! A run becomes an arc only where the arc stays within the tolerance of every line it
//! replaces: each point within half of it of the circle, and each line's sag from the arc
//! (its chord's sagitta) within the other half; the points go round one way, less than 350°
//! in all, at least four of them. The circle is the least-squares one through the points
//! (Kåsa's fit), its centre then moved onto the bisector of the run's two ends so that both
//! lie on it exactly. A straight run is kept where every point is within the tolerance of the
//! line between its ends, in order along it. At each point the longer of the two runs found is
//! taken (by doubling, then halving), a line to the next point when neither is.
//!
//! Commercial CAM systems fit arcs the same way in their output (biarc or circle fitting
//! within a tolerance); FreeCAD's CAM and LinuxCNC's interpreter were read for what a
//! controller accepts (arcs in the selected plane with the centre as `I`, `J` from the start).

use crate::post::{Move, Program};
use std::f64::consts::PI;

/// The most an arc may turn.
const MAX_SWEEP: f64 = 350.0 * PI / 180.0;
/// Larger arcs are as good as straight to a controller and lose precision in `I`, `J`.
const MAX_RADIUS: f64 = 1e4;

/// `prog` with its runs of cutting moves made arcs and longer lines where they stay within
/// `tol` (mm) of the moves they replace. `tol` of zero or less leaves it as it is.
pub fn fit(prog: &Program, tol: f64) -> Program {
    if tol.is_nan() || tol <= 0.0 {
        return prog.clone();
    }
    let moves = &prog.moves;
    let mut out = Vec::with_capacity(moves.len());
    let mut pos = [f64::NAN; 3];
    let mut i = 0;
    while i < moves.len() {
        if let Move::Cut { feed, restate, .. } = moves[i] {
            if pos.iter().all(|v| v.is_finite()) {
                // the run of cuts at this feed
                let mut pts = vec![pos];
                let mut j = i;
                while let Some(Move::Cut {
                    x, y, z, feed: f, ..
                }) = moves.get(j)
                {
                    if *f != feed {
                        break;
                    }
                    let l = pts[pts.len() - 1];
                    let p = [x.unwrap_or(l[0]), y.unwrap_or(l[1]), z.unwrap_or(l[2])];
                    if p != l {
                        pts.push(p);
                    }
                    j += 1;
                }
                emit(&pts, feed, restate, tol, &mut out);
                pos = pts[pts.len() - 1];
                i = j;
                continue;
            }
        }
        let m = &moves[i];
        match *m {
            Move::Rapid { x, y, z } | Move::Cut { x, y, z, .. } => {
                for (k, v) in [x, y, z].into_iter().enumerate() {
                    if let Some(v) = v {
                        pos[k] = v;
                    }
                }
            }
            // a cycle ends back at the height it began from
            Move::Drill { x, y, .. } => {
                pos[0] = x;
                pos[1] = y;
            }
            Move::Arc { x, y, z, .. } => pos = [x, y, z],
            Move::Note(_) | Move::Tool { .. } | Move::Spindle { .. } | Move::Dwell(_) => {}
            Move::Lean { at, .. } | Move::Axes { at, .. } => pos = at,
            Move::Follow(_) => pos = [f64::NAN; 3],
            Move::Sense(_) => {}
            Move::Find(ref f) => pos = f.start(),
            Move::Side { .. } => pos = [f64::NAN; 3],
            // the height is counted anew from where the probe stopped
            Move::Probe { set_z, .. } => pos[2] = set_z,
        }
        out.push(m.clone());
        i += 1;
    }
    Program {
        moves: out,
        ..prog.clone()
    }
}

/// The places an arc goes through after `from`, on chords no farther than `off` from it.
pub fn chords(from: [f64; 3], m: &Move, off: f64) -> Vec<[f64; 3]> {
    let Move::Arc {
        x,
        y,
        z,
        cx,
        cy,
        ccw,
        ..
    } = *m
    else {
        return Vec::new();
    };
    if from.iter().any(|v| v.is_nan()) {
        return vec![[x, y, z]];
    }
    let r = (from[0] - cx).hypot(from[1] - cy);
    let a0 = (from[1] - cy).atan2(from[0] - cx);
    let mut sweep = (y - cy).atan2(x - cx) - a0;
    if ccw && sweep <= 0.0 {
        sweep += 2.0 * PI;
    } else if !ccw && sweep >= 0.0 {
        sweep -= 2.0 * PI;
    }
    let turn = 2.0 * (1.0 - (off / r.max(1e-9)).min(1.0)).acos();
    let n = ((sweep.abs() / turn.max(1e-3)).ceil() as usize).max(1);
    let on = |s: usize| {
        let t = s as f64 / n as f64;
        let a = a0 + sweep * t;
        [
            cx + r * a.cos(),
            cy + r * a.sin(),
            from[2] + (z - from[2]) * t,
        ]
    };
    (1..n).map(on).chain([[x, y, z]]).collect()
}

/// The moves from `pts[0]` through the rest of `pts`.
fn emit(pts: &[[f64; 3]], feed: f64, restate: bool, tol: f64, out: &mut Vec<Move>) {
    let n = pts.len() - 1;
    let mut i = 0;
    let mut first = restate;
    while i < n {
        let ks = longest(i, n, i + 1, |k| straight(pts, i, k, tol));
        let ka = longest(i, n, i + 3, |k| circle(pts, i, k, tol).is_some());
        let arc = (ka >= i + 3 && ka > ks)
            .then(|| circle(pts, i, ka, tol).map(|c| (ka, c)))
            .flatten();
        match arc {
            Some((k, (centre, ccw))) => {
                let p = pts[k];
                out.push(Move::Arc {
                    x: p[0],
                    y: p[1],
                    z: p[2],
                    cx: centre[0],
                    cy: centre[1],
                    ccw,
                    feed,
                });
                i = k;
            }
            None => {
                let p = pts[ks];
                out.push(Move::Cut {
                    x: Some(p[0]),
                    y: Some(p[1]),
                    z: Some(p[2]),
                    feed,
                    restate: first,
                });
                i = ks;
            }
        }
        first = false;
    }
}

/// The furthest `k` in `min..=n` for which `ok(k)` holds, searched by doubling the reach
/// from `i` and then halving between the last that held and the first that did not;
/// `min - 1` (at least `i + 1`) when it does not hold at `min`. The runs tested hold or
/// fail for good as they grow, nearly always; where they do not, a shorter one is taken.
fn longest(i: usize, n: usize, min: usize, ok: impl Fn(usize) -> bool) -> usize {
    let none = (min - 1).max(i + 1);
    if min > n || !ok(min) {
        return none.min(n);
    }
    let (mut good, mut step) = (min, 1);
    let mut bad = loop {
        let k = (good + step).min(n);
        if k == good {
            return good;
        }
        if ok(k) {
            good = k;
            step *= 2;
        } else {
            break k;
        }
    };
    while bad - good > 1 {
        let mid = (good + bad) / 2;
        if ok(mid) {
            good = mid;
        } else {
            bad = mid;
        }
    }
    good
}

/// Every point of `pts[i..=k]` within `tol` of the line from `pts[i]` to `pts[k]`, in order
/// along it.
fn straight(pts: &[[f64; 3]], i: usize, k: usize, tol: f64) -> bool {
    let (a, b) = (pts[i], pts[k]);
    let d = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let len2 = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
    if len2 <= 0.0 {
        return k == i + 1;
    }
    let mut last = 0.0;
    for p in &pts[i + 1..k] {
        let v = [p[0] - a[0], p[1] - a[1], p[2] - a[2]];
        let t = (v[0] * d[0] + v[1] * d[1] + v[2] * d[2]) / len2;
        if t < last || t > 1.0 {
            return false;
        }
        last = t;
        let off = [v[0] - d[0] * t, v[1] - d[1] * t, v[2] - d[2] * t];
        if off[0] * off[0] + off[1] * off[1] + off[2] * off[2] > tol * tol {
            return false;
        }
    }
    true
}

/// The arc through `pts[i..=k]` within `tol` of the lines between them (see the module
/// notes): its centre and whether it turns anticlockwise seen from above.
fn circle(pts: &[[f64; 3]], i: usize, k: usize, tol: f64) -> Option<([f64; 2], bool)> {
    if k < i + 3 {
        return None;
    }
    let run = &pts[i..=k];
    // Kåsa's fit about the points' mean: x² + y² + a x + b y + c = 0
    let m = run.len() as f64;
    let (mx, my) = run
        .iter()
        .fold((0.0, 0.0), |s, p| (s.0 + p[0] / m, s.1 + p[1] / m));
    let mut ata = [[0.0f64; 3]; 3];
    let mut atb = [0.0f64; 3];
    for p in run {
        let (x, y) = (p[0] - mx, p[1] - my);
        let row = [x, y, 1.0];
        let rhs = -(x * x + y * y);
        for r in 0..3 {
            for c in 0..3 {
                ata[r][c] += row[r] * row[c];
            }
            atb[r] += row[r] * rhs;
        }
    }
    let sol = solve3(ata, atb)?;
    let (mut cx, mut cy) = (mx - 0.5 * sol[0], my - 0.5 * sol[1]);
    // onto the bisector of the two ends, so that both lie on the circle
    let (s, e) = (run[0], run[run.len() - 1]);
    let (dx, dy) = (e[0] - s[0], e[1] - s[1]);
    let chord = dx.hypot(dy);
    if chord <= tol {
        return None;
    }
    let (px, py) = (-dy / chord, dx / chord);
    let (hx, hy) = (0.5 * (s[0] + e[0]), 0.5 * (s[1] + e[1]));
    let t = (cx - hx) * px + (cy - hy) * py;
    (cx, cy) = (hx + px * t, hy + py * t);
    let r = (s[0] - cx).hypot(s[1] - cy);
    if !(r.is_finite() && r <= MAX_RADIUS) {
        return None;
    }
    let half = 0.5 * tol;
    let ang = |p: &[f64; 3]| (p[1] - cy).atan2(p[0] - cx);
    let (mut sweep, mut turns) = (0.0f64, Vec::with_capacity(run.len()));
    turns.push(0.0);
    for w in run.windows(2) {
        let (a, b) = (&w[0], &w[1]);
        if ((b[0] - cx).hypot(b[1] - cy) - r).abs() > half {
            return None;
        }
        let mut d = ang(b) - ang(a);
        if d > PI {
            d -= 2.0 * PI;
        } else if d <= -PI {
            d += 2.0 * PI;
        }
        // one way round, each step a turn of its own
        if d == 0.0 || (sweep != 0.0 && d.signum() != sweep.signum()) {
            return None;
        }
        sweep += d;
        turns.push(sweep);
        let c = (b[0] - a[0]).hypot(b[1] - a[1]);
        if c > 2.0 * r || r - (r * r - 0.25 * c * c).max(0.0).sqrt() > half {
            return None;
        }
    }
    if sweep.abs() > MAX_SWEEP {
        return None;
    }
    // the height changes evenly with the turn (a helix), or not at all
    let (z0, z1) = (s[2], e[2]);
    for (p, t) in run.iter().zip(&turns) {
        let z = z0 + (z1 - z0) * t / sweep;
        if (p[2] - z).abs() > half {
            return None;
        }
    }
    Some(([cx, cy], sweep > 0.0))
}

/// `a x = b` for a 3 × 3 system, `None` when it is singular.
fn solve3(mut a: [[f64; 3]; 3], mut b: [f64; 3]) -> Option<[f64; 3]> {
    let scale = a.iter().flatten().fold(0.0f64, |s, v| s.max(v.abs()));
    for c in 0..3 {
        let p = (c..3).max_by(|&i, &j| a[i][c].abs().total_cmp(&a[j][c].abs()))?;
        if a[p][c].abs() <= 1e-14 * scale {
            return None;
        }
        a.swap(c, p);
        b.swap(c, p);
        for r in c + 1..3 {
            let f = a[r][c] / a[c][c];
            let pivot = a[c];
            for (v, q) in a[r].iter_mut().zip(pivot).skip(c) {
                *v -= f * q;
            }
            b[r] -= f * b[c];
        }
    }
    let mut x = [0.0; 3];
    for r in (0..3).rev() {
        let s: f64 = (r + 1..3).map(|k| a[r][k] * x[k]).sum();
        x[r] = (b[r] - s) / a[r][r];
    }
    Some(x)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cut(p: [f64; 3]) -> Move {
        Move::Cut {
            x: Some(p[0]),
            y: Some(p[1]),
            z: Some(p[2]),
            feed: 600.0,
            restate: false,
        }
    }

    fn prog(start: [f64; 3], pts: &[[f64; 3]]) -> Program {
        let mut moves = vec![Move::Rapid {
            x: Some(start[0]),
            y: Some(start[1]),
            z: Some(start[2]),
        }];
        moves.extend(pts.iter().map(|p| cut(*p)));
        Program {
            notes: Vec::new(),
            spindle: 1000.0,
            moves,
        }
    }

    /// The points along the moves of `p` from its first rapid, arcs sampled finely.
    fn trace(p: &Program) -> Vec<[f64; 3]> {
        let mut pos = [0.0; 3];
        let mut out = Vec::new();
        for m in &p.moves {
            match *m {
                Move::Rapid { x, y, z } | Move::Cut { x, y, z, .. } => {
                    let to = [
                        x.unwrap_or(pos[0]),
                        y.unwrap_or(pos[1]),
                        z.unwrap_or(pos[2]),
                    ];
                    for s in 0..=50 {
                        let t = s as f64 / 50.0;
                        out.push([
                            pos[0] + (to[0] - pos[0]) * t,
                            pos[1] + (to[1] - pos[1]) * t,
                            pos[2] + (to[2] - pos[2]) * t,
                        ]);
                    }
                    pos = to;
                }
                Move::Arc {
                    x,
                    y,
                    z,
                    cx,
                    cy,
                    ccw,
                    ..
                } => {
                    let r = (pos[0] - cx).hypot(pos[1] - cy);
                    let a0 = (pos[1] - cy).atan2(pos[0] - cx);
                    let mut sweep = (y - cy).atan2(x - cx) - a0;
                    if ccw && sweep <= 0.0 {
                        sweep += 2.0 * PI;
                    }
                    if !ccw && sweep >= 0.0 {
                        sweep -= 2.0 * PI;
                    }
                    for s in 0..=200 {
                        let t = s as f64 / 200.0;
                        let a = a0 + sweep * t;
                        out.push([
                            cx + r * a.cos(),
                            cy + r * a.sin(),
                            pos[2] + (z - pos[2]) * t,
                        ]);
                    }
                    pos = [x, y, z];
                }
                _ => {}
            }
        }
        out
    }

    /// The largest distance from a point of `a` to the polyline `b`.
    fn away(a: &[[f64; 3]], b: &[[f64; 3]]) -> f64 {
        a.iter()
            .map(|p| {
                b.windows(2)
                    .map(|w| {
                        let d = [w[1][0] - w[0][0], w[1][1] - w[0][1], w[1][2] - w[0][2]];
                        let v = [p[0] - w[0][0], p[1] - w[0][1], p[2] - w[0][2]];
                        let l2 = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
                        let t = if l2 > 0.0 {
                            ((v[0] * d[0] + v[1] * d[1] + v[2] * d[2]) / l2).clamp(0.0, 1.0)
                        } else {
                            0.0
                        };
                        let o = [v[0] - d[0] * t, v[1] - d[1] * t, v[2] - d[2] * t];
                        (o[0] * o[0] + o[1] * o[1] + o[2] * o[2]).sqrt()
                    })
                    .fold(f64::MAX, f64::min)
            })
            .fold(0.0, f64::max)
    }

    #[test]
    fn a_polygon_round_a_circle_becomes_one_arc() {
        // 72 lines round three quarters of a circle of radius 10 (each sagging 0.0095 off it)
        let pts: Vec<[f64; 3]> = (1..=54)
            .map(|k| {
                let t = 2.0 * PI * k as f64 / 72.0;
                [10.0 * t.cos(), 10.0 * t.sin(), -1.0]
            })
            .collect();
        let p = prog([10.0, 0.0, -1.0], &pts);
        let f = fit(&p, 0.02);
        let arcs: Vec<&Move> = f
            .moves
            .iter()
            .filter(|m| matches!(m, Move::Arc { .. }))
            .collect();
        assert_eq!(arcs.len(), 1, "{:?}", f.moves);
        assert_eq!(f.moves.len(), 2, "{:?}", f.moves);
        let Move::Arc { cx, cy, ccw, .. } = arcs[0] else {
            unreachable!()
        };
        assert!(cx.hypot(*cy) < 0.01 && *ccw, "{cx} {cy}");
        // within the tolerance of the lines both ways
        let (a, b) = (trace(&f), trace(&p));
        assert!(away(&a, &b) <= 0.02 + 1e-9, "{}", away(&a, &b));
        assert!(away(&b, &a) <= 0.02 + 1e-9, "{}", away(&b, &a));
    }

    #[test]
    fn too_coarse_a_polygon_stays_lines() {
        // 8 lines round a circle of radius 10 sag 0.39 off it: no arc within 0.05
        let pts: Vec<[f64; 3]> = (1..=6)
            .map(|k| {
                let t = 2.0 * PI * k as f64 / 8.0;
                [10.0 * t.cos(), 10.0 * t.sin(), 0.0]
            })
            .collect();
        let p = prog([10.0, 0.0, 0.0], &pts);
        let f = fit(&p, 0.05);
        assert!(f.moves.iter().all(|m| !matches!(m, Move::Arc { .. })));
        assert_eq!(f.moves.len(), p.moves.len());
    }

    #[test]
    fn a_ramp_round_a_circle_becomes_a_helix_and_a_square_corners_stay() {
        // down 2 mm along half a turn, then the lines of a square's corner
        let mut pts: Vec<[f64; 3]> = (1..=36)
            .map(|k| {
                let t = PI * k as f64 / 36.0;
                [5.0 * t.cos(), 5.0 * t.sin(), -2.0 * k as f64 / 36.0]
            })
            .collect();
        pts.extend([[-5.0, -5.0, -2.0], [5.0, -5.0, -2.0], [5.0, 0.0, -2.0]]);
        let p = prog([5.0, 0.0, 0.0], &pts);
        let f = fit(&p, 0.01);
        let kinds: Vec<&str> = f
            .moves
            .iter()
            .map(|m| match m {
                Move::Arc { .. } => "arc",
                Move::Cut { .. } => "line",
                _ => "other",
            })
            .collect();
        assert_eq!(
            kinds,
            ["other", "arc", "line", "line", "line"],
            "{:?}",
            f.moves
        );
        let (a, b) = (trace(&f), trace(&p));
        assert!(away(&a, &b) <= 0.01 + 1e-9, "{}", away(&a, &b));
    }

    #[test]
    fn points_along_a_line_become_one_move_and_other_moves_stay() {
        let mut moves = vec![
            Move::Note("start".into()),
            Move::Rapid {
                x: Some(0.0),
                y: Some(0.0),
                z: Some(5.0),
            },
            Move::Cut {
                x: None,
                y: None,
                z: Some(-1.0),
                feed: 100.0,
                restate: true,
            },
        ];
        moves.extend((1..=20).map(|k| Move::Cut {
            x: Some(k as f64),
            y: Some(0.5 * k as f64),
            z: None,
            feed: 600.0,
            restate: k == 1,
        }));
        moves.push(Move::Rapid {
            x: None,
            y: None,
            z: Some(5.0),
        });
        let p = Program {
            notes: Vec::new(),
            spindle: 1000.0,
            moves,
        };
        let f = fit(&p, 0.01);
        assert_eq!(f.moves.len(), 5, "{:?}", f.moves);
        assert_eq!(
            f.moves[3],
            Move::Cut {
                x: Some(20.0),
                y: Some(10.0),
                z: Some(-1.0),
                feed: 600.0,
                restate: true
            }
        );
        // a tolerance of nothing changes nothing
        assert_eq!(fit(&p, 0.0).moves, p.moves);
    }

    #[test]
    fn a_wave_is_not_taken_for_an_arc() {
        // points along a sine wave turn both ways: lines (straight runs where they are)
        let pts: Vec<[f64; 3]> = (1..=60)
            .map(|k| {
                let x = k as f64 * 0.25;
                [x, 2.0 * (x * 0.8).sin(), 0.0]
            })
            .collect();
        let p = prog([0.0, 0.0, 0.0], &pts);
        let f = fit(&p, 0.005);
        let (a, b) = (trace(&f), trace(&p));
        assert!(away(&a, &b) <= 0.005 + 1e-9, "{}", away(&a, &b));
        assert!(away(&b, &a) <= 0.005 + 1e-9, "{}", away(&b, &a));
    }
}
