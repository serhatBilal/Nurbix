//! A wire cutting job as it is drawn: the wire's way along both outlines, the wall it has cut so
//! far, the wire between its guides, moved along move by move.

use crate::gpu::LineVertex;
use crate::job_show::{axes, tone, Solid};
use crate::wire_job::{Job, Planned};
use nurbix_mesh::setup::Side;
use nurbix_mesh::wire::{Seg, Wall};
use nurbix_nurbs::Vec3;

const GREY: [f32; 3] = [0.55, 0.55, 0.6];
const RED: [f32; 3] = [0.95, 0.25, 0.2];
const BRASS: [f32; 3] = [0.93, 0.74, 0.28];

/// A stretch of the way, and when it ends.
struct Step {
    /// Which of the planned outlines, and the pass.
    line: usize,
    pass: usize,
    way: Wall,
    /// It runs along the wall, not to or from it.
    wall: bool,
    /// The seconds until then.
    end: f64,
}

/// A job's cutting shown move by move.
pub struct Player {
    steps: Vec<Step>,
    pub at: f64,
    pub total: f64,
}

impl Player {
    pub fn new(job: &Job, p: &Planned) -> Option<Player> {
        let mut steps = Vec::new();
        let mut end = 0.0;
        for (k, m) in p.lines.iter().enumerate() {
            let Some(cut) = m.cut.as_ref().ok().filter(|_| job.lines[m.line].on) else {
                continue;
            };
            for run in &cut.runs {
                let rate = job.passes.get(run.pass).map_or(100.0, |p| p.rate.max(0.01));
                for w in &run.way {
                    let long = 0.5 * (w.low.length() + w.high.length());
                    end += 60.0 * long * p.stage.high / rate;
                    steps.push(Step {
                        line: k,
                        pass: run.pass,
                        way: *w,
                        wall: run.wall,
                        end,
                    });
                }
            }
        }
        (end > 0.0).then_some(Player {
            steps,
            at: 0.0,
            total: end,
        })
    }

    pub fn go(&mut self, t: f64) {
        self.at = t.clamp(0.0, self.total);
    }

    /// When an outline is begun.
    pub fn begins(&self, line: usize) -> Option<f64> {
        let k = self.steps.iter().position(|s| s.line == line)?;
        Some(if k == 0 { 0.0 } else { self.steps[k - 1].end })
    }

    /// The step under way, how far along it is, its outline and pass.
    fn now(&self) -> Option<(usize, f64)> {
        let k = self.steps.partition_point(|s| s.end < self.at);
        let k = k.min(self.steps.len().checked_sub(1)?);
        let begin = if k == 0 { 0.0 } else { self.steps[k - 1].end };
        let long = (self.steps[k].end - begin).max(1e-9);
        Some((k, ((self.at - begin) / long).clamp(0.0, 1.0)))
    }

    /// Which outline and pass are under way.
    pub fn doing(&self) -> Option<(usize, usize)> {
        let (k, _) = self.now()?;
        Some((self.steps[k].line, self.steps[k].pass))
    }
}

/// Places along a stretch: as many as its arcs need, both ends in step.
fn along(w: &Wall, to: f64) -> Vec<[[f64; 2]; 2]> {
    let arc = |s: &Seg| matches!(s, Seg::Arc { .. });
    let n = match arc(&w.low) || arc(&w.high) {
        // (a step every five degrees or so)
        true => 72.0 * to * turned(&w.low).max(turned(&w.high)) / std::f64::consts::TAU,
        false => 1.0,
    };
    let n = n.ceil().clamp(1.0, 144.0) as usize;
    (0..=n)
        .map(|i| to * i as f64 / n as f64)
        .map(|t| [w.low.at(t), w.high.at(t)])
        .collect()
}

fn turned(s: &Seg) -> f64 {
    match s {
        Seg::Arc { a, c, .. } => s.length() / (a[0] - c[0]).hypot(a[1] - c[1]).max(1e-9),
        Seg::Line { .. } => 0.0,
    }
}

struct Drawing<'a> {
    side: &'a Side,
    high: f64,
    solid: Solid,
    lines: Vec<LineVertex>,
}

impl Drawing<'_> {
    fn at(&self, p: [f64; 2], z: f64) -> Vec3 {
        self.side.from(Vec3::new(p[0], p[1], z))
    }

    fn line(&mut self, a: Vec3, b: Vec3, color: [f32; 3]) {
        self.lines.extend([a, b].map(|p| LineVertex {
            pos: [p.x as f32, p.y as f32, p.z as f32],
            color,
        }));
    }

    /// Both outlines of a stretch.
    fn way(&mut self, w: &Wall, color: [f32; 3]) {
        for p in along(w, 1.0).windows(2) {
            for (k, z) in [0.0, self.high].into_iter().enumerate() {
                let (a, b) = (self.at(p[0][k], z), self.at(p[1][k], z));
                self.line(a, b, color);
            }
        }
    }

    /// The wall a stretch cuts, as far as `to` of it.
    fn wall(&mut self, w: &Wall, to: f64, color: [f32; 3]) {
        for p in along(w, to).windows(2) {
            let (a, b) = (self.at(p[0][0], 0.0), self.at(p[1][0], 0.0));
            let (c, d) = (self.at(p[1][1], self.high), self.at(p[0][1], self.high));
            self.solid.face([a, b, c, d], color);
        }
    }

    /// A round bar from `a` to `b`, thicker at one end or not.
    fn bar(&mut self, a: Vec3, b: Vec3, r: [f64; 2], color: [f32; 3]) {
        let d = (b - a) / (b - a).length().max(1e-12);
        let x = match d.x.abs() < 0.8 {
            true => d.cross(Vec3::new(1.0, 0.0, 0.0)),
            false => d.cross(Vec3::new(0.0, 1.0, 0.0)),
        };
        let x = x / x.length();
        let y = d.cross(x);
        let n = 16;
        let on = |c: Vec3, r: f64, k: usize| {
            let t = std::f64::consts::TAU * k as f64 / n as f64;
            c + (x * t.cos() + y * t.sin()) * r
        };
        for k in 0..n {
            let (p, q) = (on(a, r[0], k), on(a, r[0], k + 1));
            let (s, t) = (on(b, r[1], k + 1), on(b, r[1], k));
            self.solid.face([p, q, s, t], color);
            self.solid.face([a, q, p, a], color);
            self.solid.face([b, t, s, b], color);
        }
    }

    /// The wire standing in two places, with the guides that hold it.
    fn wire(&mut self, low: [f64; 2], high: [f64; 2], thick: f64) {
        let (a, b) = (self.at(low, 0.0), self.at(high, self.high));
        let d = (b - a) / (b - a).length();
        let more = (0.25 * self.high).clamp(3.0, 15.0);
        let (a, b) = (a - d * more, b + d * more);
        // (no thinner than it can be seen)
        let r = (0.5 * thick).max(0.006 * self.high);
        self.bar(a, b, [r, r], BRASS);
        let size = (0.12 * self.high).clamp(1.5, 6.0);
        let steel = [0.62, 0.66, 0.72];
        self.bar(a, a - d * (1.5 * size), [0.35 * size, size], steel);
        self.bar(b, b + d * (1.5 * size), [0.35 * size, size], steel);
    }
}

/// The job as it is now: what the wire has cut so far where it is played, otherwise the walls
/// of the outline `only`.
pub fn scene(
    job: &Job,
    p: &Planned,
    only: Option<usize>,
    player: Option<&Player>,
) -> (Solid, Vec<LineVertex>) {
    let stage = &p.stage;
    let mut d = Drawing {
        side: &stage.side,
        high: stage.high,
        solid: Solid::default(),
        lines: Vec::new(),
    };
    for (k, m) in p.lines.iter().enumerate() {
        let on = job.lines[m.line].on;
        let color = match (on, m.sound()) {
            _ if only.is_some_and(|o| o != k) => GREY,
            (_, false) => RED,
            (false, _) => GREY,
            _ => tone(k),
        };
        let Ok(cut) = &m.cut else {
            for w in &stage.rings[m.ring].1.walls {
                d.way(w, color);
            }
            continue;
        };
        if !on && only != Some(k) && !m.sound() {
            continue;
        }
        // (the other passes lie a hair beside the first)
        for run in cut.runs.iter().filter(|r| r.pass == 0) {
            for w in &run.way {
                d.way(w, color);
                if player.is_none() && only == Some(k) && run.wall {
                    d.wall(w, 1.0, color);
                }
            }
        }
        // the start hole
        let size = (0.02 * stage.high.max(20.0)).clamp(0.4, 1.5);
        let ring = |z: f64, i: usize| {
            let (s, c) = (std::f64::consts::TAU * i as f64 / 16.0).sin_cos();
            d.side
                .from(Vec3::new(m.start[0] + size * c, m.start[1] + size * s, z))
        };
        let round: Vec<(Vec3, Vec3)> = [0.0, stage.high]
            .iter()
            .flat_map(|z| (0..16).map(|i| (ring(*z, i), ring(*z, i + 1))))
            .collect();
        for (a, b) in round {
            d.line(a, b, color);
        }
        let (a, b) = (d.at(m.start, 0.0), d.at(m.start, stage.high));
        d.line(a, b, color);
    }
    if let Some((play, (now, part))) = player.and_then(|p| Some((p, p.now()?))) {
        let here = (play.steps[now].line, play.steps[now].pass);
        for (i, s) in play.steps[..=now].iter().enumerate() {
            let to = if i == now { part } else { 1.0 };
            // (what is cut once is cut; the pass under way stands out)
            let color = match (s.line, s.pass) == here {
                true => tone(s.line),
                false if s.line == here.0 => tone(s.line).map(|c| 0.55 * c + 0.25),
                false => GREY,
            };
            if s.wall || i == now || (s.line, s.pass) == here {
                d.wall(&s.way, to, if s.wall { color } else { GREY });
            }
        }
        let w = &play.steps[now].way;
        d.wire(w.low.at(part), w.high.at(part), job.wire);
    } else if let Some(m) = only.and_then(|k| p.lines.get(k)) {
        d.wire(m.start, m.start, job.wire);
    }
    let size = 0.35 * stage.high.max(20.0);
    d.lines.extend(axes(&stage.side, size));
    (d.solid, d.lines)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire_job::{plan, Input};
    use crate::wire_rings::tests::die;
    use nurbix_brep::Xform;
    use std::sync::Arc;

    #[test]
    fn the_player_goes_all_the_way_round() {
        let input = Input {
            parts: vec![(1, "die".into(), Arc::new(die()), Xform::IDENTITY)],
        };
        let (job, p) = plan(&Job::default(), &input, None).unwrap();
        let mut play = Player::new(&job, &p).unwrap();
        // as long as the job says
        assert!((play.total / 60.0 - p.minutes).abs() < 0.02 * p.minutes);
        assert_eq!(play.doing(), Some((0, 0)));
        let second = play.begins(1).unwrap();
        play.go(second + 1e-3);
        assert_eq!(play.doing(), Some((1, 0)));
        let (half, _) = scene(&job, &p, None, Some(&play));
        play.go(f64::MAX);
        let (all, lines) = scene(&job, &p, None, Some(&play));
        assert!(play.at == play.total && all.tris.len() > half.tris.len());
        assert!(!lines.is_empty());
        assert!((all.tris.iter()).all(|v| v.pos.iter().chain(&v.normal).all(|x| x.is_finite())));
    }
}
