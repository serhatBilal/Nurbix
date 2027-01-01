//! Setups: a part is machined from several sides, each looked at with the tool coming down its
//! own `z`. What one side cut is kept as the height map it left ([`Stock`]); what stands when
//! the work is turned is the blank less all of them, looked at from the new side
//! ([`Work::seen`]). So every setup starts from the material the ones before it left, whatever
//! their directions.

use crate::carve::Carved;
use crate::stock::Stock;
use crate::TriMesh;
use nurbix_nurbs::Vec3;
use rayon::prelude::*;

/// Where a setup looks from: its origin (the program's zero) and axes in the world, `z`
/// towards the spindle.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Side {
    pub o: Vec3,
    pub x: Vec3,
    pub y: Vec3,
    pub z: Vec3,
}

impl Side {
    /// The tool coming down against `z`, the program's X as near `x` as that allows.
    pub fn new(o: Vec3, x: Vec3, z: Vec3) -> Option<Side> {
        let l = z.length();
        if l <= 0.0 || !l.is_finite() {
            return None;
        }
        let z = z / l;
        let flat = |v: Vec3| v - z * v.dot(z);
        let far = |v: Vec3| v.length() > 1e-6;
        // (an X along the tool: the world's axis farthest from it)
        let x = [
            flat(x),
            flat(Vec3::new(1.0, 0.0, 0.0)),
            flat(Vec3::new(0.0, 1.0, 0.0)),
        ]
        .into_iter()
        .find(|v| far(*v))?;
        let x = x / x.length();
        Some(Side {
            o,
            x,
            y: z.cross(x),
            z,
        })
    }

    /// A point of the world as the setup's program has it.
    pub fn to(&self, p: Vec3) -> Vec3 {
        let d = p - self.o;
        Vec3::new(d.dot(self.x), d.dot(self.y), d.dot(self.z))
    }

    /// A point of the setup's program in the world.
    pub fn from(&self, q: Vec3) -> Vec3 {
        self.o + self.x * q.x + self.y * q.y + self.z * q.z
    }

    /// The same work seen from below: X the other way.
    pub fn under(&self) -> Side {
        Side {
            o: self.o,
            x: self.x * -1.0,
            y: self.y,
            z: self.z * -1.0,
        }
    }

    /// A mesh of the world as the setup has it.
    pub fn mesh(&self, m: &TriMesh) -> TriMesh {
        TriMesh {
            vertices: m.vertices.iter().map(|p| self.to(*p)).collect(),
            normals: Vec::new(),
            triangles: m.triangles.clone(),
        }
    }
}

/// The work: the blank and what was cut off it from each side so far.
#[derive(Clone, Debug)]
pub struct Work {
    /// The blank in the world, as solid as its outside is (seen from any side, all below its
    /// top is material).
    pub blank: TriMesh,
    pub cuts: Vec<(Side, Stock)>,
    /// What was cut with the tool leaning.
    pub carved: Vec<Carved>,
}

impl Work {
    pub fn new(blank: TriMesh) -> Work {
        Work {
            blank,
            cuts: Vec::new(),
            carved: Vec::new(),
        }
    }

    /// Whether material stands at a point of the world within the blank.
    fn stands(&self, p: Vec3, slack: f64) -> bool {
        self.cuts.iter().all(|(side, stock)| {
            let q = side.to(p);
            // (cut down to the blank's very bottom is cut through: no film of no thickness)
            let there = |h: f64| h > stock.bottom + slack && q.z <= h + slack;
            stock.height(q.x, q.y).is_none_or(there)
        }) && self.carved.iter().all(|c| c.air(c.side.to(p)) <= slack)
    }

    /// What stands, seen from `side`, in cells about `cell` wide, with `room` round the blank;
    /// the grid reaches over the box `also` (in the setup's own axes) too.
    pub fn seen(
        &self,
        side: &Side,
        cell: f64,
        room: f64,
        also: Option<(Vec3, Vec3)>,
    ) -> Option<Stock> {
        let blank = side.mesh(&self.blank);
        let (lo, hi) = blank.bounds()?;
        if cell.is_nan() || cell <= 0.0 {
            return None;
        }
        let (mut a, mut b) = ([lo.x - room, lo.y - room], [hi.x + room, hi.y + room]);
        if let Some((l, h)) = also {
            a = [a[0].min(l.x), a[1].min(l.y)];
            b = [b[0].max(h.x), b[1].max(h.y)];
        }
        // the cells of every setup lie on one lattice through the world's origin: seen from the
        // same side, or from the one opposite, they are the same cells
        let origin = side.to(Vec3::ZERO);
        let first =
            [(a[0], origin.x), (a[1], origin.y)].map(|(a, o)| ((a - o) / cell).floor() * cell + o);
        let n = |k: usize| (((b[k] - first[k]) / cell).ceil() as usize).max(2);
        let (nx, ny) = (n(0), n(1));
        let mut s = Stock {
            lo: first,
            cell,
            nx,
            ny,
            bottom: lo.z,
            z: vec![lo.z; nx * ny],
            blur: 0.0,
        };
        s.z = s.tops(&blank, lo.z);
        // (a side looked at along another's axis, or cells of another size: what was cut there
        // is known to a cell)
        let aslant = |(o, c): &&(Side, Stock)| {
            o.z.cross(side.z).length() > 1e-6 || (c.cell - cell).abs() > 1e-9 * cell
        };
        s.blur = (self.cuts.iter().filter(aslant))
            .map(|(_, c)| c.cell.max(c.blur))
            .chain(self.carved.iter().map(|c| c.after.cell))
            .fold(0.0, f64::max);
        if self.cuts.is_empty() && self.carved.is_empty() {
            return Some(s);
        }
        let size = (hi - lo).length();
        let slack = 1e-7 * size;
        let step = (self.cuts.iter())
            .map(|(_, c)| 0.5 * c.cell)
            .chain(self.carved.iter().map(|c| 0.5 * c.after.cell))
            .fold(0.5 * s.cell, f64::min);
        let tops: Vec<f64> = (0..s.z.len())
            .into_par_iter()
            .map(|k| {
                let top = s.z[k];
                if top <= s.bottom {
                    return top;
                }
                let [x, y] = s.center(k % s.nx, k / s.nx);
                let at = |z: f64| self.stands(side.from(Vec3::new(x, y, z)), slack);
                let mut above = top;
                let mut z = top;
                while !at(z) {
                    above = z;
                    z -= step;
                    if z <= s.bottom {
                        return s.bottom;
                    }
                }
                if z < above {
                    let mut below = z;
                    for _ in 0..12 {
                        let mid = 0.5 * (above + below);
                        if at(mid) {
                            below = mid;
                        } else {
                            above = mid;
                        }
                    }
                    return below;
                }
                z
            })
            .collect();
        s.z = tops;
        Some(s)
    }

    /// What the setup from `side` leaves of `start`, what it had: only what it cut is kept, for
    /// an edge cut from another side is known best there.
    pub fn take(&mut self, side: Side, start: &Stock, mut left: Stock) {
        let (nx, ny) = (left.nx, left.ny);
        let cut = |k: usize| left.z[k] < start.z[k];
        let z = |k: usize| {
            if cut(k) {
                return left.z[k];
            }
            // (the edge of the material may run through a cell with nothing at its centre: it
            // went with the cells beside it)
            let (i, j) = (k % nx, k / nx);
            let beside = (j.saturating_sub(1)..(j + 2).min(ny))
                .flat_map(|j| (i.saturating_sub(1)..(i + 2).min(nx)).map(move |i| j * nx + i));
            (beside.filter(|&n| start.z[k] <= start.bottom && cut(n)))
                .map(|n| left.z[n])
                .fold(None, |a: Option<f64>, z| Some(a.map_or(z, |a| a.max(z))))
                .unwrap_or(f64::INFINITY)
        };
        let z: Vec<f64> = (0..left.z.len()).map(z).collect();
        left.z = z;
        self.cuts.push((side, left));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::{face, rough_blank, Blank, CamParams};
    use crate::shapes::cuboid;
    use crate::stock::{Shape, Sim, Tool};

    fn moved(mut m: TriMesh, d: Vec3) -> TriMesh {
        for v in &mut m.vertices {
            *v += d;
        }
        m
    }

    /// The volume of what stands, counted on a grid of points of the world.
    fn volume(w: &Work, (lo, hi): (Vec3, Vec3), n: usize) -> f64 {
        let at = |a: f64, b: f64, k: usize| a + (b - a) * (k as f64 + 0.5) / n as f64;
        let mut inside = 0;
        for i in 0..n {
            for j in 0..n {
                for k in 0..n {
                    let p = Vec3::new(at(lo.x, hi.x, i), at(lo.y, hi.y, j), at(lo.z, hi.z, k));
                    inside += usize::from(w.stands(p, 0.0));
                }
            }
        }
        let d = hi - lo;
        d.x * d.y * d.z * inside as f64 / (n * n * n) as f64
    }

    #[test]
    fn a_part_turned_over_is_machined_all_round_out_of_what_is_left() {
        // a block 60 × 40 × 20 out of one 5 larger all round: from above down past its middle,
        // turned over, the rest from below
        let part = moved(cuboid(60.0, 40.0, 20.0), Vec3::new(-30.0, -20.0, -10.0));
        let (lo, hi) = part.bounds().unwrap();
        assert!((hi - lo - Vec3::new(60.0, 40.0, 20.0)).length() < 1e-9);
        let blank = moved(cuboid(70.0, 50.0, 30.0), Vec3::new(-35.0, -25.0, -15.0));
        let mut work = Work::new(blank);
        let up = Vec3::new(0.0, 0.0, 1.0);
        let x = Vec3::new(1.0, 0.0, 0.0);
        let tool = Tool {
            shape: Shape::Flat,
            diameter: 8.0,
            ..Tool::default()
        };
        for z in [up, -up] {
            let side = Side::new(Vec3::ZERO, x, z).unwrap();
            let mesh = side.mesh(&part);
            for (adaptive, bottom) in [(false, Some(10.0)), (true, Some(-2.0))] {
                let now = work.seen(&side, 0.25, 10.0, None).unwrap();
                let prm = CamParams {
                    tool_diameter: 8.0,
                    stepdown: 3.0,
                    adaptive,
                    ..CamParams::default()
                };
                let blank = Blank { now: &now, bottom };
                let tp = match adaptive {
                    false => face(&prm, &blank, 10.0),
                    true => rough_blank(&mesh, &prm, &blank),
                }
                .unwrap();
                let prog = crate::cam::program(&tp, &prm, "test");
                let mut sim = Sim::on(now.clone(), &mesh, 0.02);
                sim.run(&prog, &[], tool);
                let r = sim.report();
                assert_eq!((r.gouges, r.rapid_hits), (0, 0), "{r:?}");
                work.take(side, &now, sim.stock);
            }
        }
        let left = volume(
            &work,
            (Vec3::new(-35.0, -25.0, -15.0), Vec3::new(35.0, 25.0, 15.0)),
            120,
        );
        assert!((left - 48_000.0).abs() < 500.0, "{left}");
        // nothing is left to cut from either side, nor from a third one but the walls' error
        for z in [up, -up, x] {
            let side = Side::new(Vec3::ZERO, Vec3::new(0.0, 1.0, 0.0), z).unwrap();
            let now = work.seen(&side, 0.25, 10.0, None).unwrap();
            let blank = Blank {
                now: &now,
                bottom: Some(0.0),
            };
            let prm = CamParams::default();
            assert!(
                rough_blank(&side.mesh(&part), &prm, &blank).is_err(),
                "{z:?}"
            );
        }
    }

    #[test]
    fn a_smaller_tool_cuts_only_the_corners_and_comes_down_at_rapid() {
        // a pocket 40 × 30, 12 deep, in a block 60 × 50 × 20
        let block = cuboid(60.0, 50.0, 20.0);
        let hole = moved(cuboid(40.0, 30.0, 12.0), Vec3::new(10.0, 10.0, 8.0));
        let part = crate::csg::boolean(&block, &hole, crate::csg::BoolOp::Subtract);
        let side = Side::new(
            Vec3::ZERO,
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
        )
        .unwrap();
        let mut work = Work::new(cuboid(60.0, 50.0, 20.0));
        let mut cut = Vec::new();
        for d in [12.0, 4.0] {
            let now = work.seen(&side, 0.2, 5.0, None).unwrap();
            let prm = CamParams {
                tool_diameter: d,
                stepdown: 4.0,
                ..CamParams::default()
            };
            let blank = Blank {
                now: &now,
                bottom: None,
            };
            let tp = rough_blank(&part, &prm, &blank).unwrap();
            cut.push(tp.cut_length);
            let prog = crate::cam::program(&tp, &prm, "test");
            let mut sim = Sim::on(now.clone(), &part, 0.02);
            let tool = Tool {
                diameter: d,
                ..Tool::default()
            };
            sim.run(&prog, &[], tool);
            let r = sim.report();
            assert_eq!((r.gouges, r.rapid_hits), (0, 0), "{d}: {r:?}");
            // each path of the small tool is down in the pocket, near a corner
            if d == 4.0 {
                for p in tp.passes.iter().flat_map(|p| &p.paths).flatten() {
                    let c = [(p[0] - 30.0).abs(), (p[1] - 25.0).abs()];
                    assert!(c[0] > 20.0 - 7.0 && c[1] > 15.0 - 7.0, "{p:?}");
                }
            }
            work.take(side, &now, sim.stock);
        }
        assert!(cut[1] < 0.4 * cut[0], "{cut:?}");
    }

    #[test]
    fn the_holder_is_told_from_the_tool() {
        // a slot 10 wide, 30 deep between walls: a tool of 8 sticking out 20 of a holder of 40
        let block = cuboid(60.0, 50.0, 40.0);
        let slot = moved(cuboid(60.0, 10.0, 30.0), Vec3::new(0.0, 20.0, 10.0));
        let part = crate::csg::boolean(&block, &slot, crate::csg::BoolOp::Subtract);
        let side = Side::new(
            Vec3::ZERO,
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
        )
        .unwrap();
        let work = Work::new(block);
        let prm = CamParams {
            tool_diameter: 8.0,
            stepdown: 5.0,
            ..CamParams::default()
        };
        let now = work.seen(&side, 0.25, 6.0, None).unwrap();
        let blank = Blank {
            now: &now,
            bottom: None,
        };
        let tp = rough_blank(&part, &prm, &blank).unwrap();
        let prog = crate::cam::program(&tp, &prm, "test");
        for (reach, hits) in [(20.0, true), (31.0, false)] {
            let mut sim = Sim::on(now.clone(), &part, 0.02);
            let tool = Tool {
                diameter: 8.0,
                reach,
                holder: 40.0,
                ..Tool::default()
            };
            sim.run(&prog, &[], tool);
            let r = sim.report();
            assert_eq!(r.holder_hits > 0, hits, "{reach}: {r:?}");
            assert!((r.reach - 30.0).abs() < 0.1, "{r:?}");
        }
    }
}
