//! Adaptive clearing: at every depth the tool keeps the same load all the way, the area it
//! cuts per step held at the stepover's width times the step, instead of the full width it
//! takes going into a corner on offset paths.
//!
//! What has been cut at a depth is kept on a grid a twelfth of the tool's radius fine (where
//! the tool may go is told by the roughing's finer distance field). Each step the tool turns as far
//! as it takes for the area newly cut (the uncut cells its body sweeps from where it is to
//! where it goes) to come to the target, the material kept on its right (climb milling with
//! the spindle turning clockwise); the angle is found among samples from past hard right round
//! to straight back, then by halving. When nothing is left within reach it
//! goes on through what it has cut to the nearest uncut place without lifting; when nothing is
//! left that way it starts again from the air beyond the stock, or in a closed pocket with a
//! circle the ramp turns into a helix. A pass along the part ends each depth.
//!
//! The idea is FreeCAD's adaptive clearing (libarea's Adaptive2d, which tracks the cleared area
//! as polygons); here the cleared area is a grid, written for Nurbix.

use super::blank::{self, Blank, Now};
use super::{
    add_pass, clear_move, contours, path_length, simplify, CamParams, Grid, Material, Pass, Stock,
    Toolpath,
};
use crate::TriMesh;
use std::collections::VecDeque;

/// The cleared state of one depth and how the tool may move in it.
struct Depth<'a> {
    st: &'a Stock,
    /// The distance from each cell of the stock's grid to the material or the far border.
    field: Vec<f64>,
    /// How far the tool's centre keeps from the material.
    keep: f64,
    r: f64,
    /// The coarser grid the cutting is followed on.
    cg: Grid,
    /// Its cells with nothing (more) to cut: cut already, air, material, or out of reach.
    cleared: Vec<bool>,
}

impl Depth<'_> {
    /// Whether the tool's centre may stand at `p`.
    fn allowed(&self, p: [f64; 2]) -> bool {
        self.field[self.st.cell_of(p)] >= self.keep + self.st.g.cell
    }

    /// The centre of the coarse cell `k`.
    fn centre(&self, k: usize) -> [f64; 2] {
        self.cg.center(k % self.cg.nx, k / self.cg.nx)
    }

    /// The coarse cell holding `p` (clamped).
    fn cell_of(&self, p: [f64; 2]) -> usize {
        let g = &self.cg;
        let i = ((p[0] - g.lo[0]) / g.cell - 0.5)
            .round()
            .clamp(0.0, g.nx as f64 - 1.0) as usize;
        let j = ((p[1] - g.lo[1]) / g.cell - 0.5)
            .round()
            .clamp(0.0, g.ny as f64 - 1.0) as usize;
        j * g.nx + i
    }

    /// The radius within which a cell's centre lies for the whole cell to be under a tool of
    /// radius `rad`: only cells cut all over count as cut, so no sliver is left standing
    /// between passes for being half under the tool.
    fn whole(&self, rad: f64) -> f64 {
        (rad - self.cg.cell * std::f64::consts::FRAC_1_SQRT_2).max(0.0)
    }

    /// The area (in cells) the tool newly cuts going from `a` to `b`.
    fn engagement(&self, a: [f64; 2], b: [f64; 2]) -> usize {
        let mut n = 0;
        self.cg
            .capsule(a, b, self.whole(self.r), |k| n += !self.cleared[k] as usize);
        n
    }

    /// The tool's body swept from `a` to `b` (radius `rad`) marked cut.
    fn cut(&mut self, a: [f64; 2], b: [f64; 2], rad: f64) {
        let mut ks = Vec::new();
        self.cg.capsule(a, b, self.whole(rad), |k| ks.push(k));
        for k in ks {
            self.cleared[k] = true;
        }
    }

    /// The way through cut cells where the tool may stand, from `sources` to the nearest
    /// cell left to cut that the tool engages there by at least `least` cells (smaller ones
    /// passed over and taken as cut): its cells in order, the source first.
    fn route(&mut self, sources: &[usize], least: usize) -> Option<Vec<usize>> {
        let (nx, ny) = (self.cg.nx, self.cg.ny);
        let mut from = vec![usize::MAX; nx * ny];
        let mut queue: VecDeque<usize> = VecDeque::new();
        for &s in sources {
            if from[s] == usize::MAX {
                from[s] = s;
                queue.push_back(s);
            }
        }
        let open = |d: &Depth, k: usize| d.allowed(d.centre(k));
        nurbix_nurbs::work::checkpoint();
        while let Some(k) = queue.pop_front() {
            let (i, j) = ((k % nx) as i64, (k / nx) as i64);
            for (di, dj) in [
                (1, 0),
                (-1, 0),
                (0, 1),
                (0, -1),
                (1, 1),
                (1, -1),
                (-1, 1),
                (-1, -1),
            ] {
                let (a, b) = (i + di, j + dj);
                if a < 0 || b < 0 || a >= nx as i64 || b >= ny as i64 {
                    continue;
                }
                let n = b as usize * nx + a as usize;
                if from[n] != usize::MAX || !open(self, n) {
                    continue;
                }
                from[n] = k;
                if !self.cleared[n] {
                    let c = self.centre(n);
                    if self.engagement(c, c) >= least {
                        let mut way = vec![n];
                        let mut at = n;
                        while from[at] != at {
                            at = from[at];
                            way.push(at);
                        }
                        way.reverse();
                        return Some(way);
                    }
                    // too little to go for: taken as cut, passed through
                    self.cut(c, c, self.r);
                }
                queue.push_back(n);
            }
        }
        None
    }
}

/// An open polyline simplified within `tol` (Douglas–Peucker), its ends kept. Distances are
/// to the chord's segment, not its line: a path that runs out and back along one line keeps
/// the point it turns at.
pub(super) fn simplify_open(p: &[[f64; 2]], tol: f64) -> Vec<[f64; 2]> {
    fn rec(p: &[[f64; 2]], a: usize, b: usize, tol: f64, keep: &mut [bool]) {
        let (pa, pb) = (p[a], p[b]);
        let (dx, dy) = (pb[0] - pa[0], pb[1] - pa[1]);
        let ll = dx * dx + dy * dy;
        let mut best = (0.0, a);
        for (k, q) in p.iter().enumerate().take(b).skip(a + 1) {
            let t = if ll > 0.0 {
                (((q[0] - pa[0]) * dx + (q[1] - pa[1]) * dy) / ll).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let d = (q[0] - pa[0] - dx * t).hypot(q[1] - pa[1] - dy * t);
            if d > best.0 {
                best = (d, k);
            }
        }
        if best.0 > tol {
            keep[best.1] = true;
            rec(p, a, best.1, tol, keep);
            rec(p, best.1, b, tol, keep);
        }
    }
    if p.len() < 3 {
        return p.to_vec();
    }
    let mut keep = vec![false; p.len()];
    keep[0] = true;
    keep[p.len() - 1] = true;
    rec(p, 0, p.len() - 1, tol, &mut keep);
    (0..p.len()).filter(|&k| keep[k]).map(|k| p[k]).collect()
}

fn rotate(v: [f64; 2], a: f64) -> [f64; 2] {
    let (s, c) = a.sin_cos();
    [v[0] * c - v[1] * s, v[0] * s + v[1] * c]
}

/// Adaptive roughing paths for `mesh` (a closed part, z up, the tool coming from above); see
/// the module notes.
pub fn adaptive(mesh: &TriMesh, prm: &CamParams) -> Result<Toolpath, String> {
    adaptive_in(mesh, prm, None)
}

/// [`adaptive`], out of the material `blank` where it is given.
pub(super) fn adaptive_in(
    mesh: &TriMesh,
    prm: &CamParams,
    blank: Option<&Blank>,
) -> Result<Toolpath, String> {
    let r = super::check(prm)?;
    let keep = r + prm.allowance.max(0.0);
    // room beyond the stock for the tool to stand clear of it, to start from the air; the
    // grid as fine as offset roughing's without that room
    let reach = Stock::reach(prm, r, keep);
    let b = reach + 2.0 * r + keep;
    let (lo, hi) = mesh.bounds().ok_or("nothing to machine")?;
    let extent = (hi.x - lo.x).max(hi.y - lo.y) + 2.0 * (prm.stock_margin + reach);
    let fine = r.min(4.0 * extent / 1000.0);
    let st = match blank {
        Some(blank) => Stock::of(mesh, prm, fine, b, blank)?,
        None => Stock::new(mesh, prm, fine, b)?,
    };
    let border = st.border(b);
    let mut now = blank.map(|b| Now::new(b, &st.g, prm.stepdown));
    let mut material = Material::new(&st, prm.stepdown);
    let mut tp = Toolpath {
        top: st.top,
        ..Toolpath::default()
    };
    let g = &st.g;
    // the coarse grid over the same ground
    let cc = (r / 12.0).max(g.cell);
    let cg = Grid {
        lo: g.lo,
        cell: cc,
        nx: ((g.nx as f64 * g.cell) / cc).ceil() as usize,
        ny: ((g.ny as f64 * g.cell) / cc).ceil() as usize,
    };
    let cell2 = cc * cc;
    let ae = 2.0 * r * prm.stepover;
    let levels = match blank {
        Some(_) => blank::levels(mesh, &st, prm),
        None => (st.depths(prm.stepdown).into_iter())
            .map(|z| (z, None))
            .collect(),
    };
    for (z, floor) in levels {
        material.down_to(mesh, &st, z);
        let field = st.clearance(&material.mask, &border);
        // what is to be cut: within the stock, off the part by the allowance, and within the
        // reach of a tool standing where it may
        let stand: Vec<bool> = field.iter().map(|f| *f >= keep + g.cell).collect();
        // (the distance to the nearest cell the tool may stand in)
        let to_stand = super::distance(&stand, g);
        let fine = |k: usize| st.cell_of(cg.center(k % cg.nx, k / cg.nx));
        // (of a blank: what of it stands at this depth)
        let rest = match &now {
            Some(now) => {
                let at = (&material.mask[..], &stand[..], r);
                match blank::rest_at(now, g, (z, &floor), at) {
                    None => continue,
                    rest => rest,
                }
            }
            None => None,
        };
        let outside = |p: [f64; 2]| match &rest {
            Some(rest) => rest.off[st.cell_of(p)],
            None => st.outside(p),
        };
        let cleared: Vec<bool> = (0..cg.nx * cg.ny)
            .map(|k| {
                let f = fine(k);
                match &rest {
                    Some(rest) => !rest.cells[f],
                    None => !(st.inside(f) && !material.mask[f] && to_stand[f] <= r),
                }
            })
            .collect();
        let mut d = Depth {
            st: &st,
            field,
            keep,
            r,
            cg: Grid { ..cg },
            cleared,
        };
        let mut paths: Vec<Vec<[f64; 2]>> = Vec::new();
        let mut linked: Vec<bool> = Vec::new();
        let mut open: Vec<bool> = Vec::new();
        let step0 = (0.15 * 2.0 * r).max(2.0 * g.cell);
        let target = ae * step0 / cell2;
        let least = ((0.02 * target).ceil() as usize).max(1);
        // where the tool stands clear of the stock
        let air: Vec<usize> = (0..cg.nx * cg.ny)
            .filter(|&k| stand[fine(k)] && outside(cg.center(k % cg.nx, k / cg.nx)) >= r)
            .collect();
        let mut guard = 0usize;
        let limit = 50 * d.cleared.len() / (target.max(1.0) as usize) + 100_000;
        loop {
            // a new start: from the air beyond the stock, or a circle in a closed pocket
            let start = d.route(&air, least);
            let (mut p, mut heading, mut path) = match start {
                Some(way) => {
                    let pts: Vec<[f64; 2]> = way.iter().map(|&k| d.centre(k)).collect();
                    // in the air down to the depth, then through the air to the material
                    for w in pts.windows(2) {
                        d.cut(w[0], w[1], r);
                    }
                    let n = pts.len();
                    let h = if n >= 2 {
                        let (a, c) = (pts[n - 2], pts[n - 1]);
                        let l = (c[0] - a[0]).hypot(c[1] - a[1]).max(1e-300);
                        [(c[0] - a[0]) / l, (c[1] - a[1]) / l]
                    } else {
                        [1.0, 0.0]
                    };
                    linked.push(false);
                    open.push(true);
                    (pts[n - 1], h, pts)
                }
                None => {
                    // the roomiest place left to cut that the tool can stand in
                    let best = (0..d.cleared.len())
                        .filter(|&k| !d.cleared[k] && stand[fine(k)])
                        .max_by(|&x, &y| d.field[fine(x)].total_cmp(&d.field[fine(y)]));
                    let Some(k) = best else {
                        break;
                    };
                    let c = d.centre(k);
                    if d.engagement(c, c) < least {
                        d.cut(c, c, r);
                        continue;
                    }
                    // a circle (the ramp makes it a helix) clearing round the start
                    let hr = (0.5 * r)
                        .min(d.field[fine(k)] - keep - 2.0 * g.cell)
                        .max(0.0);
                    let n = 24;
                    let circle: Vec<[f64; 2]> = (0..n)
                        .map(|i| {
                            let a = std::f64::consts::TAU * i as f64 / n as f64;
                            [c[0] + hr * a.cos(), c[1] + hr * a.sin()]
                        })
                        .collect();
                    d.cut(c, c, r + hr);
                    let s = circle[0];
                    paths.push(circle);
                    linked.push(false);
                    open.push(false);
                    // on from the circle's start, round the way it went
                    linked.push(true);
                    open.push(true);
                    (s, [0.0, 1.0], vec![s])
                }
            };
            // cut on until nothing is left within reach, then on through what is cut
            // (steps since something was cut, and ways gone since then)
            let (mut idle, mut ways) = (0, 0);
            loop {
                nurbix_nurbs::work::checkpoint();
                guard += 1;
                #[cfg(test)]
                tests::STEPS.with(|s| s.set(s.get() + 1));
                if guard > limit {
                    return Err("adaptive clearing did not finish".into());
                }
                match next_step(&d, p, heading, step0, target, least).filter(|_| idle < 40) {
                    Some((q, h)) => {
                        idle += 1;
                        if d.engagement(p, q) > 0 {
                            (idle, ways) = (0, 0);
                        }
                        d.cut(p, q, r);
                        path.push(q);
                        p = q;
                        heading = h;
                    }
                    None => {
                        let here = d.cell_of(p);
                        let Some(way) = d.route(&[here], least) else {
                            break;
                        };
                        let pts: Vec<[f64; 2]> = way.iter().skip(1).map(|&k| d.centre(k)).collect();
                        // along the way while it cuts no more than the load allows: where it
                        // would bite deeper, the steps take over (if they can: where they
                        // come back time and again, it goes all of the way)
                        let mut at = p;
                        for q in &pts {
                            let len = (q[0] - at[0]).hypot(q[1] - at[1]).max(1e-300);
                            let load = d.engagement(at, *q) as f64 / len;
                            if load > 1.5 * target / step0 && at != p && ways < 8 {
                                break;
                            }
                            d.cut(at, *q, r);
                            heading = [(q[0] - at[0]) / len, (q[1] - at[1]) / len];
                            path.push(*q);
                            at = *q;
                        }
                        p = at;
                        (idle, ways) = (0, ways + 1);
                    }
                }
            }
            let path = simplify_open(&path, 0.5 * g.cell);
            if path.len() >= 2 {
                paths.push(path);
            } else {
                linked.pop();
                open.pop();
            }
        }
        if let (Some(now), Some(rest)) = (&mut now, &rest) {
            // what is there comes off path by path, the passes along the part last
            let mut pass = Pass {
                z,
                ..Pass::default()
            };
            let mut at = None;
            let with = (g, r, prm);
            for ((p, l), o) in paths.into_iter().zip(linked).zip(open) {
                let end = if o { p[p.len() - 1] } else { p[0] };
                blank::push(&mut pass, &mut tp, now, with, at, p, o, l);
                at = Some(end);
            }
            if !pass.paths.is_empty() {
                tp.passes.push(pass);
            }
            let walls = blank::walls(&d.field, g, keep, rest, (&st, r));
            blank::lay(&mut tp, now, with, (z, 2.0 * ae), walls, |a, c| {
                clear_move(&st, &d.field, keep, a, c)
            });
            continue;
        }
        // the pass along the part, as offset roughing ends
        let mut walls: Vec<Vec<[f64; 2]>> = contours(&d.field, g, keep)
            .into_iter()
            .map(|c| simplify(&c, g.cell * 0.5))
            .filter(|p| p.len() >= 3 && path_length(p) > g.cell * 4.0)
            .collect();
        walls.retain(|p| p.iter().any(|q| st.outside(*q) < r));
        let first_wall = tp.passes.len();
        add_pass(&mut tp, z, walls, 2.0 * ae, |a, c| {
            clear_move(&st, &d.field, keep, a, c)
        });
        // the adaptive paths before the walls
        let mut pass = Pass {
            z,
            ..Pass::default()
        };
        let mut at: Option<[f64; 2]> = None;
        for ((p, l), o) in paths.into_iter().zip(linked).zip(open) {
            if let Some(a) = at {
                let gap = (a[0] - p[0][0]).hypot(a[1] - p[0][1]);
                if l {
                    tp.cut_length += gap;
                } else {
                    tp.rapid_length += gap;
                }
            }
            tp.cut_length += if o {
                p.windows(2)
                    .map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]))
                    .sum()
            } else {
                path_length(&p)
            };
            at = Some(if o { p[p.len() - 1] } else { p[0] });
            pass.paths.push(p);
            pass.linked.push(l);
            pass.open.push(o);
        }
        if tp.passes.len() > first_wall {
            let walls = tp.passes.remove(first_wall);
            // the first wall linked only if the tool can go there straight from where it is
            let mut linked = walls.linked;
            if let (Some(a), Some(w)) = (at, walls.paths.first()) {
                linked[0] = clear_move(&st, &d.field, keep, a, w[0]);
                let gap = (a[0] - w[0][0]).hypot(a[1] - w[0][1]);
                if linked[0] {
                    tp.cut_length += gap;
                } else {
                    tp.rapid_length += gap;
                }
            }
            pass.open
                .extend(std::iter::repeat_n(false, walls.paths.len()));
            pass.paths.extend(walls.paths);
            pass.linked.extend(linked);
        }
        if !pass.paths.is_empty() {
            tp.passes.push(pass);
        }
    }
    if tp.passes.is_empty() {
        return Err(match blank {
            Some(_) => "nothing to cut here that the tool reaches".into(),
            None => "the tool fits nowhere around the part".into(),
        });
    }
    super::exact::true_up(&mut tp, mesh, (keep, prm.allowance.max(0.0)), st.g.cell);
    Ok(tp)
}

/// A step tried: where it goes, the heading it leaves on, the area it cuts (cells).
type Try = ([f64; 2], [f64; 2], f64);

/// The next step from `p` heading along `heading`: turned so that the area newly cut comes to
/// `target` cells, the material on the right; shorter where even turning hard left it cuts
/// much more. `None` when it would cut fewer than `least` cells whichever way it went.
fn next_step(
    d: &Depth,
    p: [f64; 2],
    heading: [f64; 2],
    step0: f64,
    target: f64,
    least: usize,
) -> Option<([f64; 2], [f64; 2])> {
    use std::f64::consts::FRAC_PI_2;
    let mut step = step0;
    for _ in 0..4 {
        let goal = target * step / step0;
        let at = |phi: f64| -> Option<Try> {
            let h = rotate(heading, phi);
            let q = [p[0] + h[0] * step, p[1] + h[1] * step];
            let mid = [p[0] + h[0] * step * 0.5, p[1] + h[1] * step * 0.5];
            (d.allowed(q) && d.allowed(mid)).then(|| (q, h, d.engagement(p, q) as f64))
        };
        // from past hard right (more material) round to straight back (into what is cut):
        // where everything ahead is too much, the tool turns back along the cut
        let n = 30;
        let (from, to) = (-1.5 * FRAC_PI_2, std::f64::consts::PI);
        let samples: Vec<(f64, Option<Try>)> = (0..=n)
            .map(|k| {
                let phi = from + (to - from) * k as f64 / n as f64;
                (phi, at(phi))
            })
            .collect();
        // the first change from enough to too little, going left from the right
        let bracket = samples.windows(2).find_map(|w| match (w[0].1, w[1].1) {
            (Some(a), Some(b)) if a.2 >= goal && b.2 < goal => Some((w[0].0, w[1].0)),
            _ => None,
        });
        if let Some((mut lo, mut hi)) = bracket {
            // halved down to the angle whose cut is nearest the goal
            let mut best = at(hi).filter(|s| s.2 >= least as f64);
            for _ in 0..6 {
                let mid = 0.5 * (lo + hi);
                match at(mid) {
                    Some(s) if s.2 >= goal => {
                        lo = mid;
                        if s.2 <= 1.25 * goal {
                            best = Some(s);
                        }
                    }
                    Some(s) => {
                        hi = mid;
                        if s.2 >= least as f64 {
                            best = Some(s);
                        }
                    }
                    None => break,
                }
            }
            if let Some((q, h, _)) = best.or_else(|| at(lo)) {
                return Some((q, h));
            }
        }
        let valid: Vec<Try> = samples.iter().filter_map(|s| s.1).collect();
        if valid.is_empty() {
            return None;
        }
        let most = valid.iter().copied().max_by(|a, b| a.2.total_cmp(&b.2))?;
        if most.2 < goal {
            // too little everywhere: the most there is, if it is worth going for
            return (most.2 >= least as f64).then_some((most.0, most.1));
        }
        // too much everywhere: the least of it, or a shorter step
        let fewest = valid.iter().copied().min_by(|a, b| a.2.total_cmp(&b.2))?;
        if fewest.2 <= 1.5 * goal || step <= 2.0 * d.st.g.cell {
            return Some((fewest.0, fewest.1));
        }
        step *= 0.5;
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    thread_local! {
        /// The steps taken on this thread.
        pub(super) static STEPS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
    }
    use crate::shapes::cuboid;
    use nurbix_nurbs::Vec3;

    /// A 40 × 30 block 10 high with a pocket 20 × 14, 6 deep, in the middle of its top.
    fn pocketed() -> TriMesh {
        let block = cuboid(40.0, 30.0, 10.0);
        let mut pocket = cuboid(20.0, 14.0, 8.0);
        for v in &mut pocket.vertices {
            *v += Vec3::new(10.0, 8.0, 4.0);
        }
        crate::csg::boolean(&block, &pocket, crate::csg::BoolOp::Subtract)
    }

    #[test]
    fn simplifying_keeps_where_a_path_turns_back() {
        let p = [
            [0.0, 0.0],
            [1.0, 0.0],
            [2.0, 0.0],
            [3.0, 0.0],
            [2.0, 0.0],
            [1.0, 0.0],
        ];
        let s = simplify_open(&p, 0.01);
        assert_eq!(s, vec![[0.0, 0.0], [3.0, 0.0], [1.0, 0.0]]);
    }

    /// The newly cut area (mm²) of the tool (radius `r`) swept from `a` to `b` over the
    /// pocket's cells (0.1 mm) in `cut`, which it marks.
    fn sweep(a: [f64; 2], b: [f64; 2], r: f64, cut: &mut [bool]) -> f64 {
        let d = [b[0] - a[0], b[1] - a[1]];
        let dd = d[0] * d[0] + d[1] * d[1];
        let mut n = 0usize;
        for j in 80..220 {
            for i in 100..300 {
                let c = [(i as f64 + 0.5) * 0.1, (j as f64 + 0.5) * 0.1];
                let t = if dd > 0.0 {
                    (((c[0] - a[0]) * d[0] + (c[1] - a[1]) * d[1]) / dd).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                let (ex, ey) = (c[0] - a[0] - d[0] * t, c[1] - a[1] - d[1] * t);
                let k = j * 400 + i;
                if ex * ex + ey * ey <= r * r && !cut[k] {
                    cut[k] = true;
                    n += 1;
                }
            }
        }
        n as f64 * 0.01
    }

    #[test]
    fn the_load_stays_near_the_stepover_and_the_pocket_is_cleared() {
        let part = pocketed();
        let prm = CamParams {
            tool_diameter: 4.0,
            stepover: 0.25,
            stepdown: 3.0,
            stock_margin: 3.0,
            ..CamParams::default()
        };
        let tp = adaptive(&part, &prm).unwrap();
        let in_pocket = |q: &[f64; 2]| q[0] > 10.0 && q[0] < 30.0 && q[1] > 8.0 && q[1] < 22.0;
        let off_block = |q: &[f64; 2]| q[0] < 0.0 || q[0] > 40.0 || q[1] < 0.0 || q[1] > 30.0;
        // every point where the tool may stand: in the pocket only down to its floor, and off
        // its walls by the tool's radius
        for pass in &tp.passes {
            for q in pass.paths.iter().flatten() {
                let ok = off_block(q) || (pass.z >= 4.0 - 1e-9 && in_pocket(q));
                assert!(ok, "a path point in the material at z {}: {q:?}", pass.z);
                if in_pocket(q) {
                    let off = (q[0] - 10.0)
                        .min(30.0 - q[0])
                        .min(q[1] - 8.0)
                        .min(22.0 - q[1]);
                    // (to within the stock grid's cell, as the offset roughing)
                    assert!(off >= 2.0 - 0.05, "too near a pocket wall: {q:?}");
                }
            }
        }
        // the pocket's first depth: started from the air clear of the stock (3 beyond the
        // block), the pocket entered by a circle (a helix with a ramp) and on from it
        let pass = tp.passes.iter().find(|p| (p.z - 7.0).abs() < 1e-9).unwrap();
        assert!(pass.open[0] && !pass.linked[0]);
        let s = pass.paths[0][0];
        let out = (-3.0 - s[0])
            .max(s[0] - 43.0)
            .max(0.0)
            .hypot((-3.0 - s[1]).max(s[1] - 33.0).max(0.0));
        assert!(out >= 2.0 - 1e-9, "the air start {s:?}");
        let helix = (0..pass.paths.len() - 1)
            .find(|&k| !pass.open[k] && pass.open[k + 1] && pass.linked[k + 1])
            .unwrap();
        assert!(in_pocket(&pass.paths[helix][0]));
        // replayed: no step cuts much more than the stepover's width (1 mm) along it
        let mut cut = vec![false; 400 * 300];
        let mut worst: f64 = 0.0;
        for (k, (path, &o)) in pass.paths.iter().zip(&pass.open).enumerate() {
            let pts: Vec<[f64; 2]> = if o {
                path.clone()
            } else {
                path.iter().chain(path.first()).copied().collect()
            };
            for (n, w) in pts.windows(2).enumerate() {
                let len = (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
                let area = sweep(w[0], w[1], 2.0, &mut cut);
                // (an entry circle and the first step on from it cut their own way in)
                let entry = k > 0 && !pass.open[k - 1] && n == 0;
                if o && !entry && len > 0.3 {
                    worst = worst.max(area / len);
                }
            }
        }
        assert!(worst < 1.6, "a step cut {worst} mm² a mm");
        // and the floor cut everywhere the tool reaches (the corners' fillets aside)
        let mut left = 0;
        for j in 80..220 {
            for i in 100..300 {
                let c = [(i as f64 + 0.5) * 0.1, (j as f64 + 0.5) * 0.1];
                let corner = [[10.0, 8.0], [30.0, 8.0], [30.0, 22.0], [10.0, 22.0]]
                    .iter()
                    .any(|k| (c[0] - k[0]).abs() < 2.0 && (c[1] - k[1]).abs() < 2.0);
                if !corner && !cut[j * 400 + i] {
                    left += 1;
                }
            }
        }
        assert!(left < 40, "{left} cells of the pocket left");
    }

    /// A housing's half: a deep hollow, walls with bosses and ribs, on a wide foot. Every depth
    /// is done with steps enough to cut it, not by going back and forth.
    #[test]
    fn it_goes_on_where_every_way_on_cuts_too_much() {
        use crate::csg::{boolean, BoolOp};
        let at = |x: f64, y: f64, z: f64, w: [f64; 3]| {
            let mut c = cuboid(w[0], w[1], w[2]);
            c.vertices.iter_mut().for_each(|v| *v += Vec3::new(x, y, z));
            c
        };
        let mut part = at(0.0, 0.0, 0.0, [135.0, 74.0, 6.0]);
        for b in [
            at(7.0, 21.0, 5.0, [122.0, 32.0, 53.0]),
            at(0.0, 12.0, 52.0, [135.0, 50.0, 6.0]),
            at(11.0, 14.0, 40.0, [38.0, 46.0, 18.0]),
            at(57.0, 14.0, 34.0, [48.0, 46.0, 24.0]),
            at(27.5, 14.0, 5.0, [5.0, 46.0, 40.0]),
            at(78.5, 14.0, 5.0, [5.0, 46.0, 40.0]),
        ] {
            part = boolean(&part, &b, BoolOp::Union);
        }
        part = boolean(
            &part,
            &at(11.0, 25.0, 10.0, [114.0, 24.0, 60.0]),
            BoolOp::Subtract,
        );
        // (the widest tool is the one that gets stuck: it stands in few places, and all ways on
        // from them cut too much)
        for (d, stepover, allowance) in [(20.0, 0.1, 0.5), (20.0, 0.2, 0.5), (12.0, 0.4, 0.3)] {
            let prm = CamParams {
                tool_diameter: d,
                stepover,
                stepdown: 17.0,
                stock_margin: 2.0,
                allowance,
                ..CamParams::default()
            };
            STEPS.with(|s| s.set(0));
            let tp = adaptive(&part, &prm).unwrap();
            assert_eq!(tp.passes.len(), 4);
            // (counted, not timed: how busy the computer is makes no difference)
            let steps = STEPS.with(|s| s.get());
            assert!(steps < 15_000, "{d} {stepover}: {steps} steps");
        }
    }
}
