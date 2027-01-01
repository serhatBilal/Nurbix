//! Large assemblies made up and frames timed (PLAN 167). `NURBIX_BENCH_GRID=n[xk][own]` starts
//! the app on `n` bodies in a grid, placements of `k` different parts (20 when not given), or
//! each body its own copy of one (`own`), for the frame time to be measured on them; any opened
//! file can be measured too. `NURBIX_BENCH=frames` turns the view a little every frame, with
//! nothing else changing, and after that many frames (once the model is built and drawn) prints
//! the frame times and closes the app:
//!
//!     NURBIX_BENCH=300 NURBIX_BENCH_GRID=10000 nurbix
//!     NURBIX_BENCH=300 nurbix model.step

use crate::model::{Body, Geometry, Operand};
use nurbix_brep::{Part, Xform};
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;
use std::sync::Arc;
use std::time::Instant;

/// Part `k` of a small set of different parts: a block with a hole, sizes by `k`.
pub fn part(k: usize) -> Arc<Part> {
    let s = 1.0 + (k % 7) as f64 * 0.3;
    let g = Geometry::Boolean {
        a: Arc::new(Operand {
            geom: Geometry::Box {
                sx: 10.0 * s,
                sy: 6.0 + k as f64 * 0.1,
                sz: 4.0,
            },
            xf: Xform::IDENTITY,
        }),
        b: Arc::new(Operand {
            geom: Geometry::Cylinder {
                r: 1.0 + (k % 3) as f64 * 0.4,
                h: 6.0,
            },
            xf: Xform::translation(Vec3::new(5.0 * s, 3.0, -1.0)),
        }),
        op: BoolOp::Subtract,
    };
    g.part().expect("a block with a hole is built")
}

/// `n` bodies (ids from `first_id`) in a square grid, each a placement of one of `parts`.
pub fn grid(n: usize, parts: &[Arc<Part>], first_id: u64) -> Vec<Body> {
    let side = (n as f64).sqrt().ceil() as usize;
    (0..n)
        .map(|i| {
            let at = Vec3::new((i % side) as f64 * 25.0, (i / side) as f64 * 15.0, 0.0);
            Body {
                id: first_id + i as u64,
                name: format!("Part {}", i + 1),
                geom: Geometry::Brep(parts[i % parts.len()].clone()),
                xf: Xform::translation(at),
                rot: [0.0; 3],
                pos: [0.0; 3],
                color: crate::files::PALETTE[i % crate::files::PALETTE.len()],
                card: Default::default(),
                density: 1.0,
                mates: Vec::new(),
                visible: true,
                rev: 1,
                tail: Default::default(),
                used: false,
                callouts: Vec::new(),
                looks: Default::default(),
                member: None,
            }
        })
        .collect()
}

/// The assembly `NURBIX_BENCH_GRID` asks for ("10000", "1000x50", "1000own"), if any.
pub fn grid_from_env(first_id: u64) -> Option<Vec<Body>> {
    let spec = std::env::var("NURBIX_BENCH_GRID").ok()?;
    let own = spec.ends_with("own");
    let spec = spec.trim_end_matches("own");
    let (n, k) = match spec.split_once('x') {
        Some((n, k)) => (n.parse().ok()?, k.parse().ok()?),
        None => (spec.parse().ok()?, 20),
    };
    let shared: Vec<Arc<Part>> = (0..k.max(1)).map(part).collect();
    let parts = if own {
        (0..n)
            .map(|i| Arc::new((*shared[i % shared.len()]).clone()))
            .collect()
    } else {
        shared
    };
    Some(grid(n, &parts, first_id))
}

/// Frame times gathered while the view turns.
pub struct Bench {
    frames: usize,
    /// when the app started, and how long until the model was first drawn
    created: Instant,
    ready: Option<f64>,
    /// frames drawn since the model was ready (the first few are let go: uploads)
    seen: usize,
    last: Option<Instant>,
    /// time from one frame to the next, and the time the frame's own work took, in ms
    wall: Vec<f64>,
    cpu: Vec<f64>,
}

impl Bench {
    pub fn from_env() -> Option<Bench> {
        let frames = std::env::var("NURBIX_BENCH").ok()?.trim().parse().ok()?;
        Some(Bench {
            frames,
            created: Instant::now(),
            ready: None,
            seen: 0,
            last: None,
            wall: Vec::new(),
            cpu: Vec::new(),
        })
    }

    /// One frame drawn with the model ready, its own work having taken `cpu_ms`. True when
    /// enough have been: the report is printed.
    pub fn frame(&mut self, cpu_ms: f64) -> bool {
        const WARM: usize = 10;
        let now = Instant::now();
        self.ready
            .get_or_insert_with(|| (now - self.created).as_secs_f64());
        self.seen += 1;
        if self.seen > WARM {
            if let Some(last) = self.last {
                self.wall.push((now - last).as_secs_f64() * 1e3);
                self.cpu.push(cpu_ms);
            }
        }
        self.last = Some(now);
        if self.wall.len() < self.frames {
            return false;
        }
        let stats = |v: &mut Vec<f64>| {
            v.sort_by(f64::total_cmp);
            let at = |q: f64| v[((v.len() - 1) as f64 * q).round() as usize];
            let mean = v.iter().sum::<f64>() / v.len() as f64;
            format!(
                "mean {mean:.2} ms, median {:.2}, 95% {:.2}, max {:.2}",
                at(0.5),
                at(0.95),
                at(1.0)
            )
        };
        println!("bench ready after {:.2} s", self.ready.unwrap_or(0.0));
        println!("bench memory: {:.0} MB", rss_mb());
        println!("bench frames: {}", self.wall.len());
        println!("bench frame time: {}", stats(&mut self.wall));
        println!("bench frame work: {}", stats(&mut self.cpu));
        true
    }
}

/// The memory the process holds (Linux; 0 elsewhere).
pub fn rss_mb() -> f64 {
    std::fs::read_to_string("/proc/self/status")
        .ok()
        .and_then(|s| {
            s.lines()
                .find(|l| l.starts_with("VmRSS:"))
                .and_then(|l| l.split_whitespace().nth(1)?.parse::<f64>().ok())
        })
        .map_or(0.0, |kb| kb / 1024.0)
}
