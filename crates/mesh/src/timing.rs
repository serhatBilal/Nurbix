//! How long a program runs on a machine with limits: the feed is not reached at once, and
//! corners and small arcs slow the tool down.
//!
//! The moves become straight pieces (arcs in short chords), each with the speed it may not
//! exceed (its feed, or the rapid rate, capped by every axis' own limit along its direction;
//! on an arc also by the speed whose centripetal acceleration the axes can give, √(a r)) and
//! the acceleration along it (the axes' limits along its direction). Between two pieces the
//! tool passes at the speed a corner allows it, by GRBL's junction deviation (the path may
//! round the corner by a set distance at speed: v² = a δ sin(θ/2) / (1 − sin(θ/2)), θ the turn);
//! it stops where the program waits (a dwell, a tool change, a probe, the spindle switched).
//! Speeds are then brought within reach of the acceleration backward and forward along each
//! run, and each piece timed as a trapezoid (or a triangle where the top speed is not
//! reached), as LinuxCNC's time estimate and GRBL's planner do.

use crate::post::{Cycle, Move, Program};
use std::f64::consts::PI;

/// A machine's limits.
#[derive(Clone, Debug, PartialEq)]
pub struct Limits {
    /// Rapid rate of each axis (mm/min).
    pub rapid: [f64; 3],
    /// The fastest each axis feeds (mm/min); faster feeds are slowed to it.
    pub max_feed: [f64; 3],
    /// Acceleration of each axis (mm/s²).
    pub accel: [f64; 3],
    /// How far from a corner the path may pass it at speed (mm).
    pub deviation: f64,
    /// Seconds a tool change takes.
    pub tool_change: f64,
    /// How fast the rotary axes turn (degrees a minute).
    pub turn: f64,
}

impl Default for Limits {
    fn default() -> Self {
        Limits {
            rapid: [5000.0, 5000.0, 3000.0],
            max_feed: [5000.0, 5000.0, 3000.0],
            accel: [500.0, 500.0, 300.0],
            deviation: 0.02,
            tool_change: 6.0,
            turn: 5000.0,
        }
    }
}

/// How the time of a program falls (seconds).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Timing {
    pub total: f64,
    pub cutting: f64,
    pub rapid: f64,
    /// Dwells and probing.
    pub waiting: f64,
    pub tool_changes: f64,
    /// The cutting moves' length over their feed alone (no acceleration, corners at speed).
    pub at_feed: f64,
}

/// A straight piece: its length, direction, top speed (mm/s), acceleration (mm/s²), and
/// whether it is a rapid.
struct Piece {
    len: f64,
    dir: [f64; 3],
    vmax: f64,
    accel: f64,
    rapid: bool,
    /// Its corner with the piece before is a chord's corner on one arc (passed at speed).
    smooth: bool,
}

/// The time `prog` takes on a machine with `lim`.
pub fn estimate(prog: &Program, lim: &Limits) -> Timing {
    let mut t = Timing::default();
    let mut run: Vec<Piece> = Vec::new();
    let mut pos = [f64::NAN; 3];
    let mut lean = [0.0, 0.0, 1.0];
    let along = |dir: [f64; 3], per_axis: [f64; 3]| {
        (0..3)
            .filter(|&k| dir[k].abs() > 1e-12)
            .map(|k| per_axis[k] / dir[k].abs())
            .fold(f64::INFINITY, f64::min)
    };
    let piece = |from: [f64; 3], to: [f64; 3], rapid: bool, feed: f64, smooth: bool| {
        let d = [to[0] - from[0], to[1] - from[1], to[2] - from[2]];
        let len = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
        // (a NaN length too)
        if len.is_nan() || len <= 1e-12 {
            return None;
        }
        let dir = [d[0] / len, d[1] / len, d[2] / len];
        let per = |v: [f64; 3]| [v[0] / 60.0, v[1] / 60.0, v[2] / 60.0];
        let vmax = if rapid {
            along(dir, per(lim.rapid))
        } else {
            (feed / 60.0).min(along(dir, per(lim.max_feed)))
        };
        Some(Piece {
            len,
            dir,
            vmax: vmax.max(1e-9),
            accel: along(dir, lim.accel).max(1e-9),
            rapid,
            smooth,
        })
    };
    let flush = |run: &mut Vec<Piece>, t: &mut Timing| {
        let (cut, rapid) = time_run(run, lim.deviation);
        t.cutting += cut;
        t.rapid += rapid;
        run.clear();
    };
    let go = |run: &mut Vec<Piece>, pos: &mut [f64; 3], to: [f64; 3], rapid: bool, feed: f64| {
        if pos.iter().all(|v| v.is_finite()) {
            if let Some(p) = piece(*pos, to, rapid, feed, false) {
                run.push(p);
            }
        }
        *pos = to;
    };
    for m in &prog.moves {
        match *m {
            Move::Rapid { x, y, z } | Move::Cut { x, y, z, .. } => {
                let to = [
                    x.unwrap_or(pos[0]),
                    y.unwrap_or(pos[1]),
                    z.unwrap_or(pos[2]),
                ];
                let (rapid, feed) = match *m {
                    Move::Cut { feed, .. } => (false, feed),
                    _ => (true, 0.0),
                };
                if !rapid && pos.iter().all(|v| v.is_finite()) {
                    let len = (0..3).map(|k| (to[k] - pos[k]).powi(2)).sum::<f64>().sqrt();
                    t.at_feed += len / (feed / 60.0).max(1e-9);
                }
                go(&mut run, &mut pos, to, rapid, feed);
            }
            Move::Arc {
                x,
                y,
                z,
                cx,
                cy,
                ccw,
                feed,
            } => {
                if !pos.iter().all(|v| v.is_finite()) {
                    pos = [x, y, z];
                    continue;
                }
                let r = (pos[0] - cx).hypot(pos[1] - cy);
                let a0 = (pos[1] - cy).atan2(pos[0] - cx);
                let mut sweep = (y - cy).atan2(x - cx) - a0;
                if ccw && sweep <= 0.0 {
                    sweep += 2.0 * PI;
                } else if !ccw && sweep >= 0.0 {
                    sweep -= 2.0 * PI;
                }
                t.at_feed += (r * sweep).hypot(z - pos[2]) / (feed / 60.0).max(1e-9);
                // the speed the axes can turn the tool at round this radius
                let turn = (lim.accel[0].min(lim.accel[1]) * r).sqrt();
                let n = ((sweep.abs() / (PI / 36.0)).ceil() as usize).max(1);
                let start = pos;
                for k in 1..=n {
                    let f = k as f64 / n as f64;
                    let a = a0 + sweep * f;
                    let q = if k == n {
                        [x, y, z]
                    } else {
                        [
                            cx + r * a.cos(),
                            cy + r * a.sin(),
                            start[2] + (z - start[2]) * f,
                        ]
                    };
                    if let Some(mut p) = piece(pos, q, false, feed, k > 1) {
                        p.vmax = p.vmax.min(turn);
                        run.push(p);
                    }
                    pos = q;
                }
            }
            Move::Drill {
                x,
                y,
                bottom,
                retract,
                feed,
                cycle,
            } => {
                let level = pos[2];
                go(&mut run, &mut pos, [x, y, level], true, 0.0);
                go(&mut run, &mut pos, [x, y, retract], true, 0.0);
                match cycle {
                    Cycle::Peck(q) if q > 0.0 => {
                        let mut at = retract;
                        while at > bottom + 1e-9 {
                            let next = (at - q).max(bottom);
                            go(&mut run, &mut pos, [x, y, next], false, feed);
                            if next > bottom + 1e-9 {
                                go(&mut run, &mut pos, [x, y, retract], true, 0.0);
                                go(&mut run, &mut pos, [x, y, next], true, 0.0);
                            }
                            at = next;
                        }
                    }
                    _ => go(&mut run, &mut pos, [x, y, bottom], false, feed),
                }
                t.at_feed += (retract - bottom).abs() / (feed / 60.0).max(1e-9);
                if let Cycle::Tap(_) | Cycle::Bore = cycle {
                    // out as slowly as in
                    go(&mut run, &mut pos, [x, y, retract], false, feed);
                    t.at_feed += (retract - bottom).abs() / (feed / 60.0).max(1e-9);
                }
                if let Cycle::Dwell(s) = cycle {
                    flush(&mut run, &mut t);
                    t.waiting += s;
                }
                let back = if level.is_finite() { level } else { retract };
                go(&mut run, &mut pos, [x, y, back], true, 0.0);
            }
            Move::Lean { at, axis, feed } => {
                // (about as long as the rotary axes take for the angle it turns by)
                let v = |a: [f64; 3]| nurbix_nurbs::Vec3::new(a[0], a[1], a[2]);
                let angle = crate::cutter::angle(v(lean), v(axis)).to_degrees();
                let turning = angle / lim.turn.max(1.0) * 60.0;
                lean = axis;
                let len = (v(at) - v(pos)).length();
                if feed.is_some() && len.is_finite() {
                    t.at_feed += len / (feed.unwrap_or(1.0) / 60.0).max(1e-9);
                }
                if len.is_finite() && len <= 1e-9 {
                    flush(&mut run, &mut t);
                    t.waiting += turning;
                } else {
                    let n = run.len();
                    go(&mut run, &mut pos, at, feed.is_none(), feed.unwrap_or(0.0));
                    if let Some(p) = run[n..].last_mut().filter(|_| turning > 1e-9) {
                        p.vmax = p.vmax.min(len / turning);
                    }
                }
                pos = at;
            }
            Move::Axes { at, pace, .. } => {
                let feed = match pace {
                    crate::post::Pace::Rapid => None,
                    crate::post::Pace::Feed(f) => Some(f),
                    crate::post::Pace::Minutes(m) => {
                        flush(&mut run, &mut t);
                        t.cutting += 60.0 * m;
                        pos = at;
                        continue;
                    }
                };
                go(&mut run, &mut pos, at, feed.is_none(), feed.unwrap_or(0.0));
            }
            Move::Follow(_) => flush(&mut run, &mut t),
            Move::Sense(_) => flush(&mut run, &mut t),
            Move::Find(ref f) => {
                go(&mut run, &mut pos, f.start(), true, 0.0);
                flush(&mut run, &mut t);
                for l in f.path() {
                    go(&mut run, &mut pos, l.to, false, l.feed);
                    t.at_feed += 0.0;
                    if l.touches {
                        flush(&mut run, &mut t);
                    }
                }
                flush(&mut run, &mut t);
            }
            Move::Dwell(s) => {
                flush(&mut run, &mut t);
                t.waiting += s.max(0.0);
            }
            Move::Probe { z, feed, set_z } => {
                flush(&mut run, &mut t);
                // down until it touches: at most the whole way, taken as half of it
                if pos[2].is_finite() {
                    t.waiting += 0.5 * (pos[2] - z).abs() / (feed / 60.0).max(1e-9);
                }
                pos[2] = set_z;
            }
            Move::Tool { .. } => {
                flush(&mut run, &mut t);
                t.tool_changes += lim.tool_change;
            }
            Move::Spindle { .. } => flush(&mut run, &mut t),
            // (how long the work takes to be turned is not told; where the tool is is not known)
            Move::Side { .. } => {
                flush(&mut run, &mut t);
                pos = [f64::NAN; 3];
            }
            Move::Note(_) => {}
        }
    }
    flush(&mut run, &mut t);
    t.total = t.cutting + t.rapid + t.waiting + t.tool_changes;
    t
}

/// The time of a run of pieces from a stop to a stop: (cutting, rapid) seconds.
fn time_run(run: &[Piece], deviation: f64) -> (f64, f64) {
    let n = run.len();
    if n == 0 {
        return (0.0, 0.0);
    }
    // the speed each corner allows (entry speed of piece i)
    let mut entry = vec![0.0f64; n + 1];
    for i in 1..n {
        let (a, b) = (&run[i - 1], &run[i]);
        let cap = a.vmax.min(b.vmax);
        entry[i] = if b.smooth {
            cap
        } else {
            let cos = -(a.dir[0] * b.dir[0] + a.dir[1] * b.dir[1] + a.dir[2] * b.dir[2]);
            let sin_half = (0.5 * (1.0 - cos)).max(0.0).sqrt();
            if sin_half > 0.999999 {
                cap
            } else {
                let acc = a.accel.min(b.accel);
                (acc * deviation * sin_half / (1.0 - sin_half))
                    .sqrt()
                    .min(cap)
            }
        };
    }
    entry[0] = 0.0;
    entry[n] = 0.0;
    // backward: each piece can slow to its exit speed within its length
    for i in (0..n).rev() {
        let reach = (entry[i + 1] * entry[i + 1] + 2.0 * run[i].accel * run[i].len).sqrt();
        entry[i] = entry[i].min(reach);
    }
    // forward: each piece can speed up to its exit speed within its length
    for i in 0..n {
        let reach = (entry[i] * entry[i] + 2.0 * run[i].accel * run[i].len).sqrt();
        entry[i + 1] = entry[i + 1].min(reach);
    }
    let (mut cut, mut rapid) = (0.0, 0.0);
    for (i, p) in run.iter().enumerate() {
        let dt = trapezoid(p.len, entry[i], entry[i + 1], p.vmax, p.accel);
        if p.rapid {
            rapid += dt;
        } else {
            cut += dt;
        }
    }
    (cut, rapid)
}

/// The time to go `len` from speed `v0` to `v1`, no faster than `vmax`, accelerating at `a`.
fn trapezoid(len: f64, v0: f64, v1: f64, vmax: f64, a: f64) -> f64 {
    let up = (vmax * vmax - v0 * v0) / (2.0 * a);
    let down = (vmax * vmax - v1 * v1) / (2.0 * a);
    if up + down <= len {
        (vmax - v0) / a + (vmax - v1) / a + (len - up - down) / vmax
    } else {
        // the top speed it reaches
        let peak = ((2.0 * a * len + v0 * v0 + v1 * v1) / 2.0).sqrt();
        (peak - v0).max(0.0) / a + (peak - v1).max(0.0) / a
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn prog(moves: Vec<Move>) -> Program {
        Program {
            notes: Vec::new(),
            spindle: 1000.0,
            moves,
        }
    }

    fn cut(x: f64, y: f64, f: f64) -> Move {
        Move::Cut {
            x: Some(x),
            y: Some(y),
            z: Some(0.0),
            feed: f,
            restate: false,
        }
    }

    fn start() -> Move {
        Move::Rapid {
            x: Some(0.0),
            y: Some(0.0),
            z: Some(0.0),
        }
    }

    fn limits(accel: f64, deviation: f64) -> Limits {
        Limits {
            rapid: [1e6; 3],
            max_feed: [1e6; 3],
            accel: [accel; 3],
            deviation,
            tool_change: 5.0,
            turn: 1e6,
        }
    }

    #[test]
    fn a_line_takes_its_length_over_the_feed_and_the_ramps_up_and_down() {
        let p = prog(vec![start(), cut(100.0, 0.0, 600.0)]);
        // nearly no acceleration limit: 100 mm at 10 mm/s
        let t = estimate(&p, &limits(1e9, 0.0));
        assert!((t.total - 10.0).abs() < 1e-3, "{t:?}");
        // at 10 mm/s²: a second (5 mm) up, a second down, 90 mm at speed
        let t = estimate(&p, &limits(10.0, 0.0));
        assert!((t.total - 11.0).abs() < 1e-9, "{t:?}");
        assert!((t.at_feed - 10.0).abs() < 1e-9);
        // too short to reach the feed: 4 mm at 10 mm/s² peaks at √40 mm/s
        let p = prog(vec![start(), cut(4.0, 0.0, 600.0)]);
        let t = estimate(&p, &limits(10.0, 0.0));
        assert!((t.total - 2.0 * 40f64.sqrt() / 10.0).abs() < 1e-9, "{t:?}");
    }

    #[test]
    fn square_corners_stop_the_tool_unless_it_may_round_them() {
        let sq = prog(vec![
            start(),
            cut(100.0, 0.0, 600.0),
            cut(100.0, 100.0, 600.0),
            cut(0.0, 100.0, 600.0),
            cut(0.0, 0.0, 600.0),
        ]);
        // no deviation: a stop at each corner, each side 11 s
        let t = estimate(&sq, &limits(10.0, 0.0));
        assert!((t.total - 44.0).abs() < 1e-9, "{t:?}");
        // a large deviation lets it round each corner at the feed: up once, down once
        let t = estimate(&sq, &limits(10.0, 1e3));
        assert!((t.total - 41.0).abs() < 1e-9, "{t:?}");
        // going straight on costs nothing at the joint
        let line = prog(vec![start(), cut(50.0, 0.0, 600.0), cut(100.0, 0.0, 600.0)]);
        assert!((estimate(&line, &limits(10.0, 0.0)).total - 11.0).abs() < 1e-9);
    }

    #[test]
    fn a_small_circle_is_slowed_to_what_the_axes_can_turn() {
        // a full circle of radius 10 at 100 mm/s with axes of 100 mm/s²: √(100 · 10) mm/s
        let p = prog(vec![
            Move::Rapid {
                x: Some(10.0),
                y: Some(0.0),
                z: Some(0.0),
            },
            Move::Arc {
                x: 10.0,
                y: 0.0,
                z: 0.0,
                cx: 0.0,
                cy: 0.0,
                ccw: true,
                feed: 6000.0,
            },
        ]);
        let t = estimate(&p, &limits(100.0, 0.0));
        let v = 1000f64.sqrt();
        // the chords' length (72 of them) at that speed, and the ramps up from rest and down
        // at the end, at the axes' acceleration along the chords: 100 mm/s² square to an axis,
        // up to √2 times that diagonally
        let len = 72.0 * 2.0 * 10.0 * (PI / 72.0).sin();
        let (fast, slow) = (len / v + v / (100.0 * 2f64.sqrt()), len / v + v / 100.0);
        assert!(
            t.total >= fast - 1e-9 && t.total <= slow + 1e-9,
            "{} not in {fast}..{slow}",
            t.total
        );
        assert!((t.at_feed - 2.0 * PI * 10.0 / 100.0).abs() < 1e-9);
    }

    #[test]
    fn waits_and_tool_changes_add_their_time() {
        let p = prog(vec![
            start(),
            Move::Dwell(1.5),
            Move::Tool {
                number: 2,
                spindle: 1000.0,
                note: String::new(),
            },
            cut(100.0, 0.0, 600.0),
        ]);
        let t = estimate(&p, &limits(1e9, 0.0));
        assert!((t.waiting - 1.5).abs() < 1e-12 && (t.tool_changes - 5.0).abs() < 1e-12);
        assert!((t.total - 16.5).abs() < 1e-3, "{t:?}");
    }

    #[test]
    fn a_real_program_takes_longer_than_at_feed_alone() {
        let block = crate::shapes::cuboid(40.0, 30.0, 10.0);
        let prm = crate::cam::CamParams::default();
        let tp = crate::cam::rough(&block, &prm).unwrap();
        let p = crate::cam::program(&tp, &prm, "rough");
        let t = estimate(&p, &Limits::default());
        assert!(t.cutting > t.at_feed * 0.999, "{t:?}");
        assert!(t.total > 0.0 && t.rapid > 0.0);
        // its G-code read back takes the same time (within the digits written)
        let text = crate::post::write(&p, &crate::post::Post::default());
        let (back, _) = crate::gcode::read(&text, 1e-3);
        let tb = estimate(&back, &Limits::default());
        assert!(
            (tb.total - t.total).abs() < 1e-3 * t.total,
            "{} vs {}",
            tb.total,
            t.total
        );
    }
}
