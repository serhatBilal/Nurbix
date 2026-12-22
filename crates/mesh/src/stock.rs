//! Stock simulation: a block of material over the part kept as a height map (the top of the
//! material over each cell of a grid), cut by the tool wherever a program moves it, then
//! compared with the part: the material still on it, gouges (cells cut below the part's
//! surface), rapid moves through material, and material standing higher above the tip than
//! the flutes reach.
//!
//! The grid sees what is wider than a cell: near a vertical wall a cell is measured against
//! the highest and the lowest of the part under it and its neighbours, so a wall neither
//! counts as material left nor as a gouge.

use crate::post::{Move, Program};
use crate::TriMesh;
use nurbix_nurbs::Vec3;

/// The shape of a tool's end.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Shape {
    Flat,
    Ball,
    /// A bull-nose end mill: its corner radius.
    Bull(f64),
    /// A drill: the included angle of its point, degrees.
    Point(f64),
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tool {
    pub shape: Shape,
    pub diameter: f64,
    /// How far above its tip the tool cuts (0: not checked).
    pub flute: f64,
}

impl Tool {
    /// How far the tool's surface stands above its tip at `d` from its axis (`None` beyond
    /// its radius).
    fn rise(&self, d: f64) -> Option<f64> {
        let r = 0.5 * self.diameter;
        if d > r {
            return None;
        }
        Some(match self.shape {
            Shape::Flat => 0.0,
            Shape::Ball => r - (r * r - d * d).max(0.0).sqrt(),
            Shape::Bull(corner) => {
                let rc = corner.clamp(0.0, r);
                let flat = r - rc;
                if d <= flat {
                    0.0
                } else {
                    rc - (rc * rc - (d - flat).powi(2)).max(0.0).sqrt()
                }
            }
            Shape::Point(angle) => d / (0.5 * angle.to_radians()).tan().max(1e-9),
        })
    }
}

/// The material as a height map.
#[derive(Clone, Debug)]
pub struct Stock {
    /// The grid's corner and the size of its cells.
    pub lo: [f64; 2],
    pub cell: f64,
    pub nx: usize,
    pub ny: usize,
    pub bottom: f64,
    /// The top of the material over each cell, row by row (x fastest).
    pub z: Vec<f64>,
}

impl Stock {
    /// A block from `lo` to `hi` (xy), `bottom` to `top`, in cells about `cell` wide.
    pub fn block(lo: [f64; 2], hi: [f64; 2], bottom: f64, top: f64, cell: f64) -> Stock {
        let n = |k: usize| (((hi[k] - lo[k]) / cell).ceil() as usize).max(2);
        let (nx, ny) = (n(0), n(1));
        // the cells just fill the block
        let cell = ((hi[0] - lo[0]) / nx as f64).max((hi[1] - lo[1]) / ny as f64);
        Stock {
            lo,
            cell,
            nx,
            ny,
            bottom,
            z: vec![top; nx * ny],
        }
    }

    pub fn center(&self, i: usize, j: usize) -> [f64; 2] {
        [
            self.lo[0] + (i as f64 + 0.5) * self.cell,
            self.lo[1] + (j as f64 + 0.5) * self.cell,
        ]
    }

    /// The material's volume.
    pub fn volume(&self) -> f64 {
        self.z.iter().map(|z| z - self.bottom).sum::<f64>() * self.cell * self.cell
    }

    /// The top of the material at `(x, y)` (the cell's), if inside the grid.
    pub fn height(&self, x: f64, y: f64) -> Option<f64> {
        let i = ((x - self.lo[0]) / self.cell).floor();
        let j = ((y - self.lo[1]) / self.cell).floor();
        if i < 0.0 || j < 0.0 || i >= self.nx as f64 || j >= self.ny as f64 {
            return None;
        }
        Some(self.z[j as usize * self.nx + i as usize])
    }

    /// The material as a closed mesh: its top through the cells' centres (the outer ones
    /// pushed out to the block's edges), its sides and its bottom.
    pub fn mesh(&self) -> TriMesh {
        let (nx, ny) = (self.nx, self.ny);
        let x = |i: usize| match i {
            0 => self.lo[0],
            _ if i == nx - 1 => self.lo[0] + nx as f64 * self.cell,
            _ => self.center(i, 0)[0],
        };
        let y = |j: usize| match j {
            0 => self.lo[1],
            _ if j == ny - 1 => self.lo[1] + ny as f64 * self.cell,
            _ => self.center(0, j)[1],
        };
        let mut m = TriMesh::default();
        for (layer, top) in [(0, true), (1, false)] {
            let _ = layer;
            for j in 0..ny {
                for i in 0..nx {
                    let z = if top { self.z[j * nx + i] } else { self.bottom };
                    m.vertices.push(Vec3::new(x(i), y(j), z));
                }
            }
        }
        let top = |i: usize, j: usize| (j * nx + i) as u32;
        let bot = |i: usize, j: usize| (nx * ny + j * nx + i) as u32;
        for j in 0..ny - 1 {
            for i in 0..nx - 1 {
                let (a, b, c, d) = (top(i, j), top(i + 1, j), top(i + 1, j + 1), top(i, j + 1));
                m.triangles.push([a, b, c]);
                m.triangles.push([a, c, d]);
                let (a, b, c, d) = (bot(i, j), bot(i + 1, j), bot(i + 1, j + 1), bot(i, j + 1));
                m.triangles.push([a, c, b]);
                m.triangles.push([a, d, c]);
            }
        }
        // the sides, round the grid counter-clockwise
        let mut ring: Vec<(usize, usize)> = (0..nx).map(|i| (i, 0)).collect();
        ring.extend((1..ny).map(|j| (nx - 1, j)));
        ring.extend((0..nx - 1).rev().map(|i| (i, ny - 1)));
        ring.extend((1..ny - 1).rev().map(|j| (0, j)));
        for k in 0..ring.len() {
            let (a, b) = (ring[k], ring[(k + 1) % ring.len()]);
            let (ta, tb, ba, bb) = (top(a.0, a.1), top(b.0, b.1), bot(a.0, a.1), bot(b.0, b.1));
            m.triangles.push([ta, ba, bb]);
            m.triangles.push([ta, bb, tb]);
        }
        m
    }
}

/// What a simulation found.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Report {
    /// Volume cut away.
    pub removed: f64,
    /// Volume still over the part (and around it), and the thickest of it and where.
    pub left: f64,
    pub thickest: f64,
    pub thickest_at: [f64; 3],
    /// Cells cut below the part's surface (more than the tolerance), the deepest and where.
    pub gouges: usize,
    pub gouge_area: f64,
    pub deepest_gouge: f64,
    pub gouge_at: [f64; 3],
    /// Rapid moves that ran through material, and where the first did.
    pub rapid_hits: usize,
    pub rapid_at: [f64; 3],
    /// Cutting moves that met material higher above the tip than the flutes, and where.
    pub shank_hits: usize,
    pub shank_at: [f64; 3],
}

/// A stock being cut.
pub struct Sim {
    pub stock: Stock,
    /// The part's top over each cell (the stock's bottom where there is none).
    part: Vec<f64>,
    tol: f64,
    /// The highest the material stands (it only gets lower).
    peak: f64,
    tool: Tool,
    /// Where the tool's tip is (an axis not known yet is NaN).
    pos: [f64; 3],
    report: Report,
}

impl Sim {
    /// A block round `part` (z up), `margin` past its outline, `above` over its top, in
    /// cells about `cell` wide; gouges and material left are measured beyond `tol`.
    pub fn new(part: &TriMesh, margin: f64, above: f64, cell: f64, tol: f64) -> Option<Sim> {
        let (lo, hi) = part.bounds()?;
        if cell.is_nan() || cell <= 0.0 {
            return None;
        }
        let stock = Stock::block(
            [lo.x - margin, lo.y - margin],
            [hi.x + margin, hi.y + margin],
            lo.z,
            hi.z + above.max(0.0),
            cell,
        );
        let mut top = vec![lo.z; stock.nx * stock.ny];
        for t in 0..part.triangles.len() {
            let [a, b, c] = part.triangle_vertices(t);
            let det = (b.x - a.x) * (c.y - a.y) - (c.x - a.x) * (b.y - a.y);
            if det.abs() < 1e-12 {
                continue;
            }
            let cells = |lo: f64, hi: f64, o: f64, n: usize| {
                let first = ((lo - o) / stock.cell - 0.5).ceil().max(0.0) as usize;
                let last = (((hi - o) / stock.cell - 0.5).floor()).min(n as f64 - 1.0);
                (first, last)
            };
            let (i0, i1) = cells(
                a.x.min(b.x).min(c.x),
                a.x.max(b.x).max(c.x),
                stock.lo[0],
                stock.nx,
            );
            let (j0, j1) = cells(
                a.y.min(b.y).min(c.y),
                a.y.max(b.y).max(c.y),
                stock.lo[1],
                stock.ny,
            );
            if i1 < 0.0 || j1 < 0.0 {
                continue;
            }
            for j in j0..=j1 as usize {
                for i in i0..=i1 as usize {
                    let p = stock.center(i, j);
                    let u = ((p[0] - a.x) * (c.y - a.y) - (c.x - a.x) * (p[1] - a.y)) / det;
                    let v = ((b.x - a.x) * (p[1] - a.y) - (p[0] - a.x) * (b.y - a.y)) / det;
                    let e = 1e-9;
                    if u < -e || v < -e || u + v > 1.0 + e {
                        continue;
                    }
                    let z = a.z + u * (b.z - a.z) + v * (c.z - a.z);
                    let k = j * stock.nx + i;
                    top[k] = top[k].max(z);
                }
            }
        }
        Some(Sim {
            peak: hi.z + above.max(0.0),
            stock,
            part: top,
            tol,
            tool: Tool {
                shape: Shape::Flat,
                diameter: 1.0,
                flute: 0.0,
            },
            pos: [f64::NAN; 3],
            report: Report::default(),
        })
    }

    /// Runs `prog` with the tool `first`, changing to the tool of each number in `tools` at
    /// a tool change.
    pub fn run(&mut self, prog: &Program, tools: &[(u32, Tool)], first: Tool) {
        self.tool = first;
        for m in &prog.moves {
            nurbix_nurbs::work::checkpoint();
            match *m {
                Move::Note(_) | Move::Spindle { .. } | Move::Dwell(_) => {}
                // (thermal cutting: not simulated as milling)
                Move::Probe { set_z, .. } => self.pos[2] = set_z,
                Move::Tool { number, .. } => {
                    if let Some((_, t)) = tools.iter().find(|(n, _)| *n == number) {
                        self.tool = *t;
                    }
                }
                Move::Rapid { x, y, z } => self.go([x, y, z], false),
                Move::Cut { x, y, z, .. } => self.go([x, y, z], true),
                Move::Arc {
                    x,
                    y,
                    z,
                    cx,
                    cy,
                    ccw,
                    ..
                } => {
                    // along the arc in steps no longer than half a cell
                    let from = self.pos;
                    if from.iter().any(|v| v.is_nan()) {
                        self.go([Some(x), Some(y), Some(z)], true);
                        continue;
                    }
                    let r = (from[0] - cx).hypot(from[1] - cy);
                    let a0 = (from[1] - cy).atan2(from[0] - cx);
                    let tau = 2.0 * std::f64::consts::PI;
                    let mut sweep = (y - cy).atan2(x - cx) - a0;
                    if ccw && sweep <= 0.0 {
                        sweep += tau;
                    } else if !ccw && sweep >= 0.0 {
                        sweep -= tau;
                    }
                    let n = ((sweep.abs() * r / (0.5 * self.stock.cell)).ceil() as usize).max(1);
                    for s in 1..=n {
                        let t = s as f64 / n as f64;
                        let a = a0 + sweep * t;
                        let p = if s == n {
                            [x, y, z]
                        } else {
                            [
                                cx + r * a.cos(),
                                cy + r * a.sin(),
                                from[2] + (z - from[2]) * t,
                            ]
                        };
                        self.go([Some(p[0]), Some(p[1]), Some(p[2])], true);
                    }
                }
                Move::Drill {
                    x,
                    y,
                    bottom,
                    retract,
                    ..
                } => {
                    let level = self.pos[2];
                    self.go([Some(x), Some(y), None], false);
                    self.go([None, None, Some(retract)], false);
                    self.go([None, None, Some(bottom)], true);
                    let back = if level.is_nan() { retract } else { level };
                    self.go([None, None, Some(back)], false);
                }
            }
        }
    }

    /// Moves the tip to `to` (an axis left out stays), cutting on the way.
    fn go(&mut self, to: [Option<f64>; 3], cut: bool) {
        let from = self.pos;
        let mut next = from;
        for k in 0..3 {
            if let Some(v) = to[k] {
                next[k] = v;
            }
        }
        self.pos = next;
        if from.iter().chain(next.iter()).any(|v| v.is_nan()) {
            return;
        }
        let d = [next[0] - from[0], next[1] - from[1], next[2] - from[2]];
        let len = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
        // above all the material the tool touches nothing
        if from[2].min(next[2]) >= self.peak {
            return;
        }
        let n = ((len / (0.5 * self.stock.cell)).ceil() as usize).max(1);
        let (mut hit, mut shank) = (None, None);
        for s in 0..=n {
            let t = s as f64 / n as f64;
            let p = [from[0] + d[0] * t, from[1] + d[1] * t, from[2] + d[2] * t];
            let (h, sh) = self.stamp(p, cut);
            hit = hit.or(h);
            shank = shank.or(sh);
        }
        if let Some(at) = hit {
            if self.report.rapid_hits == 0 {
                self.report.rapid_at = at;
            }
            self.report.rapid_hits += 1;
        }
        if let Some(at) = shank {
            if self.report.shank_hits == 0 {
                self.report.shank_at = at;
            }
            self.report.shank_hits += 1;
        }
    }

    /// Cuts the material with the tool's tip at `p`: where a rapid move went through material
    /// and where a cut met material above the flutes.
    fn stamp(&mut self, p: [f64; 3], cut: bool) -> (Option<[f64; 3]>, Option<[f64; 3]>) {
        let s = &mut self.stock;
        let r = 0.5 * self.tool.diameter;
        let range = |c: f64, o: f64, n: usize| {
            let a = ((c - r - o) / s.cell - 0.5).ceil().max(0.0);
            let b = ((c + r - o) / s.cell - 0.5).floor().min(n as f64 - 1.0);
            (a as usize, b)
        };
        let (i0, i1) = range(p[0], s.lo[0], s.nx);
        let (j0, j1) = range(p[1], s.lo[1], s.ny);
        let (mut hit, mut shank) = (None, None);
        if i1 < 0.0 || j1 < 0.0 {
            return (hit, shank);
        }
        let flute = self.tool.flute;
        for j in j0..=j1 as usize {
            for i in i0..=i1 as usize {
                let c = [
                    s.lo[0] + (i as f64 + 0.5) * s.cell,
                    s.lo[1] + (j as f64 + 0.5) * s.cell,
                ];
                let Some(rise) = self.tool.rise((c[0] - p[0]).hypot(c[1] - p[1])) else {
                    continue;
                };
                let k = j * s.nx + i;
                let (old, low) = (s.z[k], (p[2] + rise).max(s.bottom));
                if old <= low {
                    continue;
                }
                if !cut && old > low + self.tol {
                    hit = hit.or(Some([c[0], c[1], old]));
                }
                if cut && flute > 0.0 && old - p[2] > flute + self.tol {
                    shank = shank.or(Some([c[0], c[1], old]));
                }
                self.report.removed += (old - low) * s.cell * s.cell;
                s.z[k] = low;
            }
        }
        (hit, shank)
    }

    /// What was found: the moves' and the material's against the part.
    pub fn report(&self) -> Report {
        let s = &self.stock;
        let mut r = self.report.clone();
        let area = s.cell * s.cell;
        for j in 0..s.ny {
            for i in 0..s.nx {
                let (mut lo, mut hi) = (f64::MAX, f64::MIN);
                for jj in j.saturating_sub(1)..=(j + 1).min(s.ny - 1) {
                    for ii in i.saturating_sub(1)..=(i + 1).min(s.nx - 1) {
                        let v = self.part[jj * s.nx + ii];
                        lo = lo.min(v);
                        hi = hi.max(v);
                    }
                }
                let z = s.z[j * s.nx + i];
                let c = s.center(i, j);
                if z < lo - self.tol {
                    r.gouges += 1;
                    if lo - z > r.deepest_gouge {
                        r.deepest_gouge = lo - z;
                        r.gouge_at = [c[0], c[1], z];
                    }
                }
                if z > hi + self.tol {
                    r.left += (z - hi) * area;
                    if z - hi > r.thickest {
                        r.thickest = z - hi;
                        r.thickest_at = [c[0], c[1], z];
                    }
                }
            }
        }
        r.gouge_area = r.gouges as f64 * area;
        r
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::shapes::cuboid;

    fn flat(d: f64) -> Tool {
        Tool {
            shape: Shape::Flat,
            diameter: d,
            flute: 0.0,
        }
    }

    fn rapid(x: f64, y: f64, z: f64) -> Move {
        Move::Rapid {
            x: Some(x),
            y: Some(y),
            z: Some(z),
        }
    }

    fn cut(x: f64, y: f64, z: f64) -> Move {
        Move::Cut {
            x: Some(x),
            y: Some(y),
            z: Some(z),
            feed: 500.0,
            restate: false,
        }
    }

    fn program(moves: Vec<Move>) -> Program {
        Program {
            notes: Vec::new(),
            spindle: 1000.0,
            moves,
        }
    }

    /// Lines along x over the block 40 × 30 at height `z`, `step` apart.
    fn facing(z: f64, step: f64) -> Vec<Move> {
        let mut moves = vec![rapid(-5.0, 0.0, 20.0)];
        let mut y = 0.0;
        while y <= 30.0 + 1e-9 {
            moves.push(rapid(-5.0, y, 20.0));
            moves.push(cut(-5.0, y, z));
            moves.push(cut(45.0, y, z));
            moves.push(rapid(45.0, y, 20.0));
            y += step;
        }
        moves
    }

    #[test]
    fn facing_the_top_takes_the_layer_above_the_part_and_leaves_nothing() {
        let part = cuboid(40.0, 30.0, 10.0);
        let mut sim = Sim::new(&part, 0.0, 2.0, 0.25, 0.01).unwrap();
        let before = sim.stock.volume();
        assert!((before - 40.0 * 30.0 * 12.0).abs() < 1e-6 * before);
        sim.run(&program(facing(10.0, 3.0)), &[], flat(6.0));
        let r = sim.report();
        assert!(
            (r.removed - 40.0 * 30.0 * 2.0).abs() < 1e-6 * 2400.0,
            "{r:?}"
        );
        assert!((before - sim.stock.volume() - r.removed).abs() < 1e-6);
        assert_eq!((r.gouges, r.rapid_hits, r.shank_hits), (0, 0, 0), "{r:?}");
        assert!(r.left < 1e-9, "{r:?}");
        // facing half as deep leaves the other millimetre
        let mut sim = Sim::new(&part, 0.0, 2.0, 0.25, 0.01).unwrap();
        sim.run(&program(facing(11.0, 3.0)), &[], flat(6.0));
        let r = sim.report();
        assert!((r.left - 1200.0).abs() < 1e-6 * 1200.0 && (r.thickest - 1.0).abs() < 1e-9);
    }

    #[test]
    fn a_plunge_into_the_part_is_a_gouge_and_a_rapid_through_the_stock_is_a_crash() {
        let part = cuboid(40.0, 30.0, 10.0);
        let mut sim = Sim::new(&part, 0.0, 2.0, 0.25, 0.01).unwrap();
        let mut moves = facing(10.0, 3.0);
        moves.extend([
            rapid(20.0, 15.0, 15.0),
            cut(20.0, 15.0, 9.0),
            rapid(20.0, 15.0, 15.0),
        ]);
        sim.run(&program(moves), &[], flat(4.0));
        let r = sim.report();
        assert!(
            r.gouges > 0 && (r.deepest_gouge - 1.0).abs() < 1e-9,
            "{r:?}"
        );
        let at = r.gouge_at;
        assert!((at[0] - 20.0).hypot(at[1] - 15.0) <= 2.0, "{at:?}");
        // the gouge is a round 4 across
        assert!(
            (r.gouge_area - std::f64::consts::PI * 4.0).abs() < 2.0,
            "{}",
            r.gouge_area
        );
        assert_eq!(r.rapid_hits, 0);
        // a rapid across the uncut stock
        let mut sim = Sim::new(&part, 0.0, 2.0, 0.25, 0.01).unwrap();
        sim.run(
            &program(vec![rapid(-5.0, 15.0, 11.0), rapid(45.0, 15.0, 11.0)]),
            &[],
            flat(4.0),
        );
        let r = sim.report();
        assert_eq!(r.rapid_hits, 1);
        assert!(r.rapid_at[0] < 2.0, "{:?}", r.rapid_at);
    }

    #[test]
    fn a_ball_cuts_a_round_groove_and_a_deep_slot_rubs_the_shank() {
        let part = cuboid(40.0, 30.0, 10.0);
        let ball = Tool {
            shape: Shape::Ball,
            diameter: 6.0,
            flute: 0.0,
        };
        let mut sim = Sim::new(&part, 0.0, 5.0, 0.1, 0.01).unwrap();
        sim.run(
            &program(vec![
                rapid(-5.0, 15.05, 20.0),
                cut(-5.0, 15.05, 12.0),
                cut(45.0, 15.05, 12.0),
            ]),
            &[],
            ball,
        );
        let z = |y: f64| sim.stock.height(20.05, y).unwrap();
        assert!((z(15.05) - 12.0).abs() < 1e-9);
        // two from the axis: 12 + 3 - sqrt(9 - 4)
        assert!(
            (z(17.05) - (15.0 - 5f64.sqrt())).abs() < 1e-9,
            "{}",
            z(17.05)
        );
        assert_eq!(z(18.5), 15.0);
        // a flat 6 with 5 of flute slotting 8 deep in one go
        let mut sim = Sim::new(&part, 0.0, 5.0, 0.25, 0.01).unwrap();
        let tool = Tool {
            flute: 5.0,
            ..flat(6.0)
        };
        sim.run(
            &program(vec![
                rapid(-5.0, 15.0, 20.0),
                cut(-5.0, 15.0, 7.0),
                cut(45.0, 15.0, 7.0),
            ]),
            &[],
            tool,
        );
        let r = sim.report();
        assert_eq!(r.shank_hits, 1, "{r:?}");
        assert!(r.gouges > 0);
    }

    #[test]
    fn drilling_with_tool_changes_cuts_pointed_holes() {
        use crate::drill::{program, DrillParams, Hole};
        let part = cuboid(40.0, 30.0, 10.0);
        let holes = [
            Hole {
                x: 10.0,
                y: 15.0,
                top: 10.0,
                bottom: 4.0,
                diameter: 5.0,
                through: false,
            },
            Hole {
                x: 30.0,
                y: 15.0,
                top: 10.0,
                bottom: 0.0,
                diameter: 8.0,
                through: true,
            },
        ];
        let p = DrillParams::default();
        let prog = program(&holes, 10.0, &p, "t").unwrap();
        let groups = crate::drill::groups(&holes, &p);
        let tools: Vec<(u32, Tool)> = groups
            .iter()
            .map(|g| {
                (
                    g.tool,
                    Tool {
                        shape: Shape::Point(p.point_angle),
                        diameter: g.diameter,
                        flute: 0.0,
                    },
                )
            })
            .collect();
        let mut sim = Sim::new(&part, 0.0, 0.0, 0.2, 0.01).unwrap();
        sim.run(&prog, &tools, tools[0].1);
        let r = sim.report();
        assert_eq!(r.rapid_hits, 0, "{r:?}");
        // the through hole goes to the bottom of the stock over its whole width
        assert_eq!(sim.stock.height(30.1, 15.1), Some(0.0));
        assert_eq!(sim.stock.height(32.1, 15.1), Some(0.0));
        // the blind one is 5 across, deepest on its axis
        let axis = sim.stock.height(10.1, 15.1).unwrap();
        let side = sim.stock.height(12.1, 15.1).unwrap();
        assert!(axis < side && side < 10.0, "{axis} {side}");
        assert_eq!(sim.stock.height(13.1, 15.1), Some(10.0));
    }

    #[test]
    fn roughing_and_finishing_a_pocketed_block_neither_gouges_nor_crashes() {
        use crate::cam::{program as rough_program, rough, CamParams};
        use crate::csg::{boolean, BoolOp};
        use crate::finish::{finish, program as finish_program, Cutter, FinishParams};
        let block = cuboid(40.0, 30.0, 10.0);
        let mut pocket = cuboid(16.0, 12.0, 8.0);
        for v in &mut pocket.vertices {
            *v += Vec3::new(12.0, 9.0, 4.0);
        }
        let part = boolean(&block, &pocket, BoolOp::Subtract);
        let prm = CamParams {
            tool_diameter: 4.0,
            stepover: 0.5,
            stepdown: 2.0,
            allowance: 0.3,
            stock_margin: 3.0,
            ..CamParams::default()
        };
        let tp = rough(&part, &prm).unwrap();
        let mut sim = Sim::new(&part, prm.stock_margin, 1.0, 0.25, 0.02).unwrap();
        let before = sim.stock.volume();
        sim.run(&rough_program(&tp, &prm, "rough"), &[], flat(4.0));
        let r = sim.report();
        assert_eq!((r.gouges, r.rapid_hits), (0, 0), "{r:?}");
        // the pocket is cleared, its floor not cut into (roughing keeps its allowance off the
        // walls; a floor that lies on one of its depths it takes down to the floor)
        let floor = sim.stock.height(20.1, 15.1).unwrap();
        assert!((4.0 - 1e-9..4.0 + 0.3 + 2.0).contains(&floor), "{floor}");
        assert!(r.removed > 0.5 * (before - part.signed_volume()), "{r:?}");
        // a ball finish after it takes most of what is left without gouging
        let fp = FinishParams {
            cutter: Cutter::Ball,
            tool_diameter: 3.0,
            stepover: 0.4,
            ..FinishParams::default()
        };
        let f = finish(&part, &fp).unwrap();
        let ball = Tool {
            shape: Shape::Ball,
            diameter: 3.0,
            flute: 0.0,
        };
        let left = r.left;
        sim.run(&finish_program(&f, &fp, "finish"), &[], ball);
        let r = sim.report();
        assert_eq!((r.gouges, r.rapid_hits), (0, 0), "{r:?}");
        assert!(r.left < 0.5 * left, "{} after {left}", r.left);
    }

    #[test]
    fn adaptive_roughing_takes_what_offset_roughing_takes_without_gouging() {
        use crate::cam::{program as rough_program, rough, CamParams};
        use crate::csg::{boolean, BoolOp};
        let block = cuboid(40.0, 30.0, 10.0);
        let mut pocket = cuboid(16.0, 12.0, 8.0);
        for v in &mut pocket.vertices {
            *v += Vec3::new(12.0, 9.0, 4.0);
        }
        let part = boolean(&block, &pocket, BoolOp::Subtract);
        let left = |adaptive: bool| {
            let prm = CamParams {
                tool_diameter: 4.0,
                stepover: if adaptive { 0.2 } else { 0.5 },
                stepdown: 2.0,
                allowance: 0.3,
                stock_margin: 3.0,
                ramp_angle: 3.0,
                adaptive,
                ..CamParams::default()
            };
            let tp = rough(&part, &prm).unwrap();
            // (the stock's top the part's, as the roughing takes it)
            let mut sim = Sim::new(&part, prm.stock_margin, 0.0, 0.25, 0.02).unwrap();
            sim.run(&rough_program(&tp, &prm, "rough"), &[], flat(4.0));
            let r = sim.report();
            assert_eq!(
                (r.gouges, r.rapid_hits),
                (0, 0),
                "adaptive {adaptive}: {r:?}"
            );
            r.left
        };
        let (offset, adaptive) = (left(false), left(true));
        // the same material left on the part, to within a few percent
        assert!(
            (adaptive - offset).abs() < 0.05 * offset.max(1.0),
            "{adaptive} vs {offset}"
        );
    }

    #[test]
    fn the_stock_mesh_is_closed_and_holds_the_stock() {
        let part = cuboid(40.0, 30.0, 10.0);
        let mut sim = Sim::new(&part, 2.0, 2.0, 0.5, 0.01).unwrap();
        sim.run(&program(facing(10.0, 3.0)), &[], flat(6.0));
        let m = sim.stock.mesh();
        assert!(m.is_watertight());
        let (v, want) = (m.signed_volume(), sim.stock.volume());
        assert!((v - want).abs() < 0.02 * want, "{v} vs {want}");
    }
}
