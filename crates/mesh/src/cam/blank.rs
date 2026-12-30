//! Roughing by what is there: the material as the operations before left it (a height map, see
//! [`crate::stock::Stock`]) instead of a block round the part. The tool cuts only where
//! material stands above a depth, whatever took the rest away, and comes down at rapid to just
//! over what it will meet. Rest roughing after any tools, facing, and roughing a part turned
//! over are all this.

use super::{
    check, clear_move, contours, distance, fill_triangles, offset_paths, path_length, simplify,
    CamParams, Grid, Material, Pass, Stock, Toolpath,
};
use crate::stock;
use crate::TriMesh;
use nurbix_nurbs::Vec3;

/// What there is to cut and how deep the tool may go.
#[derive(Clone, Copy, Debug)]
pub struct Blank<'a> {
    /// The material as it stands.
    pub now: &'a stock::Stock,
    /// The tool's tip stays at or above this height (`None`: the part's bottom).
    pub bottom: Option<f64>,
}

/// The material over the grid of an operation, lowered as its paths cut.
pub(super) struct Now {
    /// Its top over each cell (`-∞` where none ever was).
    top: Vec<f64>,
    /// The same, lowered only where a cell was cut all over: along the edge of a cut a sliver
    /// narrower than a cell may stand, which nothing may run into at rapid.
    sure: Vec<f64>,
    /// How far off the edge of what stands may be (the height map's cells).
    blur: f64,
    /// What stands no higher than this above a depth is not worth cutting there.
    thin: f64,
    /// How far off the heights may be.
    slack: f64,
}

impl Now {
    pub(super) fn new(blank: &Blank, g: &Grid, stepdown: f64) -> Now {
        let s = blank.now;
        // (cells coarser than the height map's take the highest of it at their corners too)
        let at = |x: f64, y: f64| s.height(x, y).unwrap_or(f64::NEG_INFINITY);
        let q = if g.cell > s.cell { 0.4 * g.cell } else { 0.0 };
        let top = (0..g.nx * g.ny).map(|k| {
            let [x, y] = g.center(k % g.nx, k / g.nx);
            let mut top = at(x, y);
            if q > 0.0 {
                for (dx, dy) in [(-q, -q), (q, -q), (q, q), (-q, q)] {
                    top = top.max(at(x + dx, y + dy));
                }
            }
            top
        });
        let top: Vec<f64> = top.collect();
        Now {
            sure: top.clone(),
            top,
            blur: s.cell.max(g.cell),
            thin: (0.02 * stepdown).clamp(0.002, 0.05).max(1.2 * s.blur),
            slack: s.blur,
        }
    }

    /// Where material stands above `z`.
    pub(super) fn above(&self, z: f64) -> Vec<bool> {
        self.top.iter().map(|t| *t > z + self.thin).collect()
    }

    /// The cells of `mask` but for slivers as wide as the height map's own error: along a wall
    /// already cut its cells stand or not by a hair.
    pub(super) fn worth(&self, mask: &[bool], g: &Grid) -> Vec<bool> {
        let e = 1.05 * self.blur;
        let off: Vec<bool> = mask.iter().map(|m| !m).collect();
        let core: Vec<bool> = distance(&off, g).iter().map(|d| *d > e).collect();
        let near = distance(&core, g);
        (mask.iter().zip(near))
            .map(|(m, d)| *m && d <= e + g.cell)
            .collect()
    }

    /// The highest the material stands under a tool of radius `r` anywhere along `path`.
    pub(super) fn under(&self, g: &Grid, path: &[[f64; 2]], r: f64) -> f64 {
        let mut top = f64::NEG_INFINITY;
        each_segment(path, |a, b| {
            g.capsule(a, b, r + g.cell, |k| top = top.max(self.sure[k]));
        });
        top + self.slack
    }

    /// Whether a tool of radius `r` standing at `q` touches nothing above `z`.
    fn clear_at(&self, g: &Grid, q: [f64; 2], r: f64, z: f64) -> bool {
        let mut clear = true;
        g.capsule(q, q, r + g.cell, |k| clear &= self.sure[k] <= z + self.thin);
        clear
    }

    /// Where a tool of radius `r` can come straight down to `z` beside `path` and go on to one
    /// of its points (the nearest such place; along a `closed` one any point will do, else only
    /// the first): the point's index and the place. `clear` says whether a straight move keeps
    /// off the part.
    fn way_in(
        &self,
        g: &Grid,
        (r, z): (f64, f64),
        (path, closed): (&[[f64; 2]], bool),
        clear: impl Fn([f64; 2], [f64; 2]) -> bool,
    ) -> Option<(usize, [f64; 2])> {
        const WAYS: usize = 12;
        let n = if closed { path.len().min(WAYS) } else { 1 };
        for d in [0.0, 0.25, 0.5, 1.0, 1.5, 2.0, 3.0] {
            for i in 0..n {
                let k = i * path.len() / n;
                for w in 0..if d > 0.0 { WAYS } else { 1 } {
                    let (s, c) = (std::f64::consts::TAU * w as f64 / WAYS as f64).sin_cos();
                    let q = [path[k][0] + d * r * c, path[k][1] + d * r * s];
                    if self.clear_at(g, q, r, z) && clear(q, path[k]) {
                        return Some((k, q));
                    }
                }
            }
        }
        None
    }

    /// The material cut down to `z` by a tool of radius `r` going along `path`.
    pub(super) fn cut(&mut self, g: &Grid, path: &[[f64; 2]], r: f64, z: f64) {
        each_segment(path, |a, b| {
            g.capsule(a, b, r, |k| self.top[k] = self.top[k].min(z));
            let whole = r - g.cell * std::f64::consts::FRAC_1_SQRT_2;
            if whole > 0.0 {
                g.capsule(a, b, whole, |k| self.sure[k] = self.sure[k].min(z));
            }
        });
    }
}

fn each_segment(path: &[[f64; 2]], mut f: impl FnMut([f64; 2], [f64; 2])) {
    match path {
        [a] => f(*a, *a),
        _ => path.windows(2).for_each(|w| f(w[0], w[1])),
    }
}

impl Grid {
    /// The cells within `rad` of the segment `a b`: `f` called with each one's index.
    pub(super) fn capsule(&self, a: [f64; 2], b: [f64; 2], rad: f64, mut f: impl FnMut(usize)) {
        let (x0, x1) = (a[0].min(b[0]) - rad, a[0].max(b[0]) + rad);
        let (y0, y1) = (a[1].min(b[1]) - rad, a[1].max(b[1]) + rad);
        let ix = |x: f64| ((x - self.lo[0]) / self.cell - 0.5).clamp(0.0, self.nx as f64 - 1.0);
        let iy = |y: f64| ((y - self.lo[1]) / self.cell - 0.5).clamp(0.0, self.ny as f64 - 1.0);
        let (i0, i1) = (ix(x0).floor() as usize, ix(x1).ceil() as usize);
        let (j0, j1) = (iy(y0).floor() as usize, iy(y1).ceil() as usize);
        let d = [b[0] - a[0], b[1] - a[1]];
        let dd = d[0] * d[0] + d[1] * d[1];
        let r2 = rad * rad;
        for j in j0..=j1 {
            for i in i0..=i1 {
                let c = self.center(i, j);
                let t = if dd > 0.0 {
                    (((c[0] - a[0]) * d[0] + (c[1] - a[1]) * d[1]) / dd).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                let (ex, ey) = (c[0] - a[0] - d[0] * t, c[1] - a[1] - d[1] * t);
                if ex * ex + ey * ey <= r2 {
                    f(j * self.nx + i);
                }
            }
        }
    }
}

/// The depths of an operation: the stepdown's from the top of what is there to the bottom, and
/// each floor of the part (an upward horizontal face) `allowance` over it, with the triangles
/// of the floor: there only what lies on it is cut.
pub(super) fn levels(
    mesh: &TriMesh,
    st: &Stock,
    prm: &CamParams,
) -> Vec<(f64, Option<Vec<[Vec3; 3]>>)> {
    let eps = (st.hi - st.lo).length().max(1e-9) * 1e-6;
    let depths = st.depths(prm.stepdown);
    let mut out: Vec<(f64, Option<Vec<[Vec3; 3]>>)> = depths.iter().map(|z| (*z, None)).collect();
    for (z, tris) in floors(mesh, 10.0 * eps) {
        let at = z + prm.allowance.max(0.0) + eps;
        if at >= st.top - eps || at <= st.low + eps {
            continue;
        }
        // (a depth just over it leaves nothing worth a pass of its own)
        if depths
            .iter()
            .any(|d| *d >= at - eps && *d - at < 0.02 * prm.stepdown)
        {
            continue;
        }
        out.push((at, Some(tris)));
    }
    out.sort_by(|a, b| b.0.total_cmp(&a.0));
    out
}

/// The upward horizontal faces of a part, by height.
pub(super) fn floors(mesh: &TriMesh, tol: f64) -> Vec<(f64, Vec<[Vec3; 3]>)> {
    let mut flat: Vec<(f64, Vec<[Vec3; 3]>)> = Vec::new();
    for t in 0..mesh.triangles.len() {
        let v = mesh.triangle_vertices(t);
        let n = (v[1] - v[0]).cross(v[2] - v[0]);
        let l = n.length();
        if l <= 0.0 || n.z / l < 1.0 - 1e-6 {
            continue;
        }
        match flat.iter_mut().find(|f| (f.0 - v[0].z).abs() < tol) {
            Some(f) => f.1.push(v),
            None => flat.push((v[0].z, vec![v])),
        }
    }
    flat
}

/// What there is to cut at a depth.
pub(super) struct Rest {
    /// The cells to cut that the tool reaches.
    pub(super) cells: Vec<bool>,
    /// How far each cell is from any material standing there.
    pub(super) off: Vec<f64>,
    /// How far each cell is from the nearest of `cells`.
    pub(super) to: Vec<f64>,
}

/// What stands above `z`, off the part (`mask`), within the reach of a tool of radius `r`
/// standing where `stand` says, and on `floor` where one is given; `None` where that is nothing.
pub(super) fn rest_at(
    now: &Now,
    g: &Grid,
    (z, floor): (f64, &Option<Vec<[Vec3; 3]>>),
    (mask, stand, r): (&[bool], &[bool], f64),
) -> Option<Rest> {
    let there = now.above(z);
    let to_stand = distance(stand, g);
    let over = floor.as_ref().map(|tris| {
        let mut over = vec![false; there.len()];
        fill_triangles(tris, g, &mut over);
        over
    });
    let cells: Vec<bool> = (0..there.len())
        .map(|k| there[k] && !mask[k] && to_stand[k] <= r && over.as_ref().is_none_or(|o| o[k]))
        .collect();
    let cells = now.worth(&cells, g);
    if !cells.iter().any(|c| *c) {
        return None;
    }
    Some(Rest {
        off: distance(&there, g),
        to: distance(&cells, g),
        cells,
    })
}

/// The stretches of the closed path `p` that run where `near` says, those less than `gap` apart
/// joined, a little run-in kept at the ends: each with whether it is open (all of `p`: closed).
pub(crate) fn stretches(
    p: &[[f64; 2]],
    near: impl Fn([f64; 2]) -> bool,
    step: f64,
    gap: f64,
) -> Vec<(Vec<[f64; 2]>, bool)> {
    let mut pts: Vec<([f64; 2], bool)> = Vec::new();
    for (i, a) in p.iter().enumerate() {
        let b = p[(i + 1) % p.len()];
        let n = (((b[0] - a[0]).hypot(b[1] - a[1]) / step).ceil() as usize).max(1);
        for s in 0..n {
            let t = s as f64 / n as f64;
            let q = [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t];
            pts.push((q, near(q)));
        }
    }
    let Some(first) = pts.iter().position(|q| !q.1) else {
        return vec![(p.to_vec(), false)];
    };
    pts.rotate_left(first);
    let n = pts.len();
    // (from, to): the runs near, from one before to one after
    let mut runs: Vec<(usize, usize)> = Vec::new();
    let mut k = 0;
    while k < n {
        if !pts[k].1 {
            k += 1;
            continue;
        }
        let from = k - 1;
        while k < n && pts[k].1 {
            k += 1;
        }
        match runs.last_mut() {
            Some(last) if (from.saturating_sub(last.1)) as f64 * step < gap => last.1 = k,
            _ => runs.push((from, k)),
        }
    }
    let all: usize = runs.iter().map(|(a, b)| b - a).sum();
    if all as f64 >= 0.9 * n as f64 {
        return vec![(p.to_vec(), false)];
    }
    runs.iter()
        .map(|(a, b)| {
            let run: Vec<[f64; 2]> = (*a..=*b).map(|k| pts[k % n].0).collect();
            (super::adaptive::simplify_open(&run, 1e-3 * step), true)
        })
        .collect()
}

/// Paths laid at `z` one after the other: a closed one started at its point nearest to where
/// the tool is; the tool stays down between two no farther apart than `reach` where `clear`
/// says the straight move keeps off the part, and comes down elsewhere: in the open beside the
/// path if there is room, going in from the side, else on it, at rapid to just over the
/// material there.
pub(super) fn lay(
    tp: &mut Toolpath,
    now: &mut Now,
    (g, r, prm): (&Grid, f64, &CamParams),
    (z, reach): (f64, f64),
    paths: Vec<(Vec<[f64; 2]>, bool)>,
    clear: impl Fn([f64; 2], [f64; 2]) -> bool,
) {
    let mut pass = Pass {
        z,
        ..Pass::default()
    };
    let far = |a: [f64; 2], b: [f64; 2]| (a[0] - b[0]).hypot(a[1] - b[1]);
    let mut at: Option<[f64; 2]> = None;
    for (mut p, mut open) in paths {
        if p.is_empty() {
            continue;
        }
        if let (Some(a), false) = (at, open) {
            let k = (0..p.len())
                .min_by(|&x, &y| far(p[x], a).total_cmp(&far(p[y], a)))
                .unwrap_or(0);
            p.rotate_left(k);
        }
        let linked = at.is_some_and(|a| far(a, p[0]) <= reach && clear(a, p[0]));
        if !linked {
            if let Some((k, q)) = now.way_in(g, (r, z), (&p, !open), &clear) {
                if !open {
                    p.rotate_left(k);
                    p.push(p[0]);
                    open = true;
                }
                if q != p[0] {
                    p.insert(0, q);
                }
            }
        }
        push(&mut pass, tp, now, (g, r, prm), at, p, open, linked);
        let last = &pass.paths[pass.paths.len() - 1];
        at = Some(if open { last[last.len() - 1] } else { last[0] });
    }
    if !pass.paths.is_empty() {
        tp.passes.push(pass);
    }
}

/// One path put into `pass`, its lengths counted, how far down the way to it is free noted, and
/// the material it cuts taken off.
#[allow(clippy::too_many_arguments)]
pub(super) fn push(
    pass: &mut Pass,
    tp: &mut Toolpath,
    now: &mut Now,
    (g, r, prm): (&Grid, f64, &CamParams),
    at: Option<[f64; 2]>,
    p: Vec<[f64; 2]>,
    open: bool,
    linked: bool,
) {
    let far = |a: [f64; 2], b: [f64; 2]| (a[0] - b[0]).hypot(a[1] - b[1]);
    if let Some(a) = at {
        let gap = far(a, p[0]);
        if linked {
            tp.cut_length += gap;
            now.cut(g, &[a, p[0]], r, pass.z);
        } else {
            tp.rapid_length += gap;
        }
    }
    let mut round = p.clone();
    if !open {
        round.push(p[0]);
    }
    tp.cut_length += round.windows(2).map(|w| far(w[0], w[1])).sum::<f64>();
    // (a ramp comes down along the path)
    let ramps = !open && prm.ramp_angle > 0.0;
    let first = [p[0]];
    let way = if ramps { &round[..] } else { &first[..] };
    pass.free.push(if linked {
        pass.z
    } else {
        now.under(g, way, r).max(pass.z)
    });
    now.cut(g, &round, r, pass.z);
    pass.paths.push(p);
    pass.linked.push(linked);
    pass.open.push(open);
}

/// Roughing paths for `mesh` out of the material `blank`: offset paths round what there is to
/// cut at each depth and along the part, or adaptive clearing where `prm` asks for it. Only
/// what stands is cut, so after a larger tool this is rest roughing.
pub fn rough_blank(mesh: &TriMesh, prm: &CamParams, blank: &Blank) -> Result<Toolpath, String> {
    // (the material has its own outline: no margin round the part)
    let prm = &CamParams {
        stock_margin: 0.0,
        ..prm.clone()
    };
    if prm.adaptive {
        return super::adaptive::adaptive_in(mesh, prm, Some(blank));
    }
    let r = check(prm)?;
    let keep = r + prm.allowance.max(0.0);
    let b = Stock::reach(prm, r, keep);
    let st = Stock::of(mesh, prm, r, b, blank)?;
    let border = st.border(b);
    let mut now = Now::new(blank, &st.g, prm.stepdown);
    let mut material = Material::new(&st, prm.stepdown);
    let mut tp = Toolpath {
        top: st.top,
        ..Toolpath::default()
    };
    let g = &st.g;
    let step = r * 2.0 * prm.stepover;
    // the outermost loop bites a stepover into the material from outside
    let edge = (r - step).max(0.1 * r);
    for (z, floor) in levels(mesh, &st, prm) {
        nurbix_nurbs::work::checkpoint();
        material.down_to(mesh, &st, z);
        let field = st.clearance(&material.mask, &border);
        let stand: Vec<bool> = field.iter().map(|d| *d >= keep).collect();
        let Some(rest) = rest_at(&now, g, (z, &floor), (&material.mask, &stand, r)) else {
            continue;
        };
        let gone: Vec<bool> = rest.cells.iter().map(|c| !c).collect();
        let into = distance(&gone, g);
        let region: Vec<f64> = (0..field.len())
            .map(|k| (field[k] - keep).min(edge - (rest.to[k] - into[k])))
            .collect();
        let paths = offset_paths(&region, g, 0.0, step);
        let paths = paths.into_iter().map(|p| (p, false)).collect();
        lay(
            &mut tp,
            &mut now,
            (g, r, prm),
            (z, 2.0 * step),
            paths,
            |a, b| clear_move(&st, &field, keep, a, b),
        );
    }
    if tp.passes.is_empty() {
        return Err("nothing to cut here that the tool reaches".into());
    }
    super::exact::true_up(&mut tp, mesh, (keep, prm.allowance.max(0.0)), st.g.cell);
    Ok(tp)
}

/// The loops a tool runs along the part at a depth, only where they come near `rest`.
pub(super) fn walls(
    field: &[f64],
    g: &Grid,
    keep: f64,
    rest: &Rest,
    (st, r): (&Stock, f64),
) -> Vec<(Vec<[f64; 2]>, bool)> {
    contours(field, g, keep)
        .into_iter()
        .map(|c| simplify(&c, g.cell * 0.5))
        .filter(|p| p.len() >= 3 && path_length(p) > g.cell * 4.0)
        .flat_map(|p| {
            let near = |q: [f64; 2]| rest.to[st.cell_of(q)] <= r;
            stretches(&p, near, 0.25 * r, 2.0 * r)
        })
        .collect()
}

/// Facing: straight passes over the material standing above the part, from side to side along
/// its longer way, down to `to` (the last one there; `None`: the part's top).
pub fn face(prm: &CamParams, blank: &Blank, to: f64) -> Result<Toolpath, String> {
    let r = check(prm)?;
    let s = blank.now;
    let top = s.z.iter().copied().fold(f64::MIN, f64::max);
    if top <= to + 1e-6 {
        return Err("nothing stands above the part to face off".into());
    }
    let wide = [s.nx as f64 * s.cell, s.ny as f64 * s.cell];
    let along = usize::from(wide[1] > wide[0]);
    let across = 1 - along;
    let n = (((top - to) / prm.stepdown).ceil() as usize).max(1);
    let step = 2.0 * r * prm.stepover;
    // from where the first line bites a stepover to where nothing is left beyond the last
    let lines = ((wide[across] / step).ceil() as usize).max(1);
    let mut tp = Toolpath {
        top,
        ..Toolpath::default()
    };
    // (clear of the material at both ends)
    let ends = [s.lo[along] - r - 1.0, s.lo[along] + wide[along] + r + 1.0];
    for k in 1..=n {
        let z = top + (to - top) * k as f64 / n as f64;
        let mut path = Vec::new();
        for i in 0..lines {
            let c = s.lo[across] - r + step * (i + 1) as f64;
            // (the last one no farther than it need be)
            let c = c.min((s.lo[across] + wide[across] - r + step).max(s.lo[across] + r));
            for side in if i % 2 == 0 { [0, 1] } else { [1, 0] } {
                let mut q = [0.0; 2];
                q[along] = ends[side];
                q[across] = c;
                path.push(q);
            }
        }
        let far = |w: &[[f64; 2]]| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
        tp.cut_length += path.windows(2).map(far).sum::<f64>();
        tp.passes.push(Pass {
            z,
            paths: vec![path],
            linked: vec![false],
            open: vec![true],
            free: vec![z],
        });
    }
    Ok(tp)
}
