//! 3-axis finishing with ball, flat and bull-nose (corner radius) end mills on a triangle mesh.
//!
//! Drop-cutter: at any (x, y) the tool comes down from above until it touches the surface; the
//! highest contact over the triangles (with a corner, inside a face, or along an edge) is where
//! the tool tip stops, so the tool never cuts into the part. Raster finishing follows lines
//! of such points (zigzag, the links between lines also dropped onto the part); waterline
//! finishing follows the contours of the tool-tip height at levels from the top down.
//!
//! The waterline's grid only finds the contours; each point is then put on the exact contour
//! by the drop-cutter, and more where a chord strays from it. The grid misses nothing the
//! tool can follow: the field it samples is the tool's resting height, the part grown by the
//! tool, whose features are never narrower than the tool (a fin thinner than a cell stands in
//! it as wide as the fin and the cutter), and the cells are a quarter of the tool's radius at
//! most. So the push-cutter of pycam and OpenCAMLib (the tool pushed along fibres against the
//! triangles) would find the same contours; it is not needed here.

use crate::cam::{contours, num, simplify, Grid};
use crate::post::{write, Move, Post, Program};
use crate::TriMesh;
use nurbix_nurbs::Vec3;
use rayon::prelude::*;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cutter {
    Ball,
    Flat,
    /// A flat end mill with rounded corners (a torus round a flat disc): its corner radius is
    /// [`FinishParams::corner`].
    Bull,
}

impl Cutter {
    pub fn name(self) -> &'static str {
        match self {
            Cutter::Ball => "ball",
            Cutter::Flat => "flat",
            Cutter::Bull => "bull-nose",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Strategy {
    /// Lines along x, stepping over in y.
    RasterX,
    /// Lines along y, stepping over in x.
    RasterY,
    /// Constant-height contours.
    Waterline,
}

#[derive(Clone, Debug)]
pub struct FinishParams {
    pub cutter: Cutter,
    pub tool_diameter: f64,
    /// A bull-nose end mill's corner radius (at most half the diameter).
    pub corner: f64,
    /// Distance between neighbouring raster lines; for waterline it sets how finely the levels
    /// are searched for contours (half of it), the levels themselves being `z_step` apart.
    pub stepover: f64,
    pub z_step: f64,
    pub strategy: Strategy,
    /// The paths stay within this of the exact tool positions.
    pub tolerance: f64,
    /// The machined area reaches this far past the part's outline.
    pub margin: f64,
    pub clearance: f64,
    pub feed: f64,
    pub plunge_feed: f64,
    pub spindle: f64,
}

impl Default for FinishParams {
    fn default() -> Self {
        FinishParams {
            cutter: Cutter::Ball,
            tool_diameter: 6.0,
            corner: 1.0,
            stepover: 0.5,
            z_step: 0.5,
            strategy: Strategy::RasterX,
            tolerance: 0.01,
            margin: 3.0,
            clearance: 5.0,
            feed: 1500.0,
            plunge_feed: 300.0,
            spindle: 15000.0,
        }
    }
}

/// The drop-cutter of one tool over one mesh.
pub struct DropCutter {
    cutter: Cutter,
    r: f64,
    /// A bull-nose's corner radius.
    corner: f64,
    /// Triangles with their upward unit normals.
    tris: Vec<([Vec3; 3], Vec3)>,
    lo: [f64; 2],
    cell: f64,
    n: [usize; 2],
    bins: Vec<Vec<u32>>,
    /// The lowest the tip goes (the bottom of the part).
    pub floor: f64,
}

/// Whether `p` lies in the triangle's projection on the xy plane.
fn inside_xy(p: [f64; 2], t: &[Vec3; 3]) -> bool {
    let cross = |a: Vec3, b: Vec3| (b.x - a.x) * (p[1] - a.y) - (b.y - a.y) * (p[0] - a.x);
    let (e0, e1, e2) = (cross(t[0], t[1]), cross(t[1], t[2]), cross(t[2], t[0]));
    (e0 >= 0.0 && e1 >= 0.0 && e2 >= 0.0) || (e0 <= 0.0 && e1 <= 0.0 && e2 <= 0.0)
}

impl DropCutter {
    pub fn new(mesh: &TriMesh, cutter: Cutter, radius: f64) -> DropCutter {
        let (lo3, hi3) = mesh
            .bounds()
            .unwrap_or((Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0)));
        let r = radius.max(1e-9);
        let ext = (hi3.x - lo3.x).max(hi3.y - lo3.y).max(1e-9);
        let cell = (ext / 200.0).max(r * 0.5);
        let lo = [lo3.x - r - cell, lo3.y - r - cell];
        let n = [
            (((hi3.x + r + cell) - lo[0]) / cell).ceil() as usize + 1,
            (((hi3.y + r + cell) - lo[1]) / cell).ceil() as usize + 1,
        ];
        let mut bins = vec![Vec::new(); n[0] * n[1]];
        let mut tris = Vec::with_capacity(mesh.triangles.len());
        for t in 0..mesh.triangles.len() {
            let p = mesh.triangle_vertices(t);
            let nn = (p[1] - p[0]).cross(p[2] - p[0]);
            let l = nn.length();
            if l <= 0.0 {
                continue;
            }
            // the tool meets a face from above: its upper side
            let up = if nn.z < 0.0 {
                nn * (-1.0 / l)
            } else {
                nn * (1.0 / l)
            };
            let idx = tris.len() as u32;
            tris.push((p, up));
            let (xmin, xmax) = (
                p.iter().map(|v| v.x).fold(f64::MAX, f64::min) - r,
                p.iter().map(|v| v.x).fold(f64::MIN, f64::max) + r,
            );
            let (ymin, ymax) = (
                p.iter().map(|v| v.y).fold(f64::MAX, f64::min) - r,
                p.iter().map(|v| v.y).fold(f64::MIN, f64::max) + r,
            );
            let ix = |v: f64| (((v - lo[0]) / cell).floor().max(0.0) as usize).min(n[0] - 1);
            let iy = |v: f64| (((v - lo[1]) / cell).floor().max(0.0) as usize).min(n[1] - 1);
            for j in iy(ymin)..=iy(ymax) {
                for i in ix(xmin)..=ix(xmax) {
                    bins[j * n[0] + i].push(idx);
                }
            }
        }
        DropCutter {
            cutter,
            r,
            corner: 0.5 * r,
            tris,
            lo,
            cell,
            n,
            bins,
            floor: lo3.z,
        }
    }

    /// The same with a bull-nose's corner radius (kept within the tool's radius).
    pub fn with_corner(mut self, corner: f64) -> DropCutter {
        self.corner = corner.clamp(0.0, self.r);
        self
    }

    /// Height of the tool tip at `(x, y)` resting on the part (or on the floor beside it).
    pub fn height(&self, x: f64, y: f64) -> f64 {
        nurbix_nurbs::work::checkpoint();
        let i = ((x - self.lo[0]) / self.cell).floor();
        let j = ((y - self.lo[1]) / self.cell).floor();
        let mut z = self.floor;
        if i < 0.0 || j < 0.0 || i >= self.n[0] as f64 || j >= self.n[1] as f64 {
            return z;
        }
        let bin = &self.bins[j as usize * self.n[0] + i as usize];
        if self.cutter == Cutter::Bull {
            // corners and faces first: the edges are searched only where they can rise above
            for &t in bin {
                let (p, n) = &self.tris[t as usize];
                if let Some(c) = self.bull(x, y, p, *n) {
                    z = z.max(c);
                }
            }
            for &t in bin {
                let p = &self.tris[t as usize].0;
                for k in 0..3 {
                    let (a, b) = (p[k], p[(k + 1) % 3]);
                    if a.z.max(b.z) > z {
                        if let Some(c) = self.bull_edge(x, y, a, b, z) {
                            z = z.max(c);
                        }
                    }
                }
            }
            return z;
        }
        for &t in bin {
            let (p, n) = &self.tris[t as usize];
            let c = match self.cutter {
                Cutter::Ball => self.ball(x, y, p, *n),
                Cutter::Flat | Cutter::Bull => self.flat(x, y, p, *n),
            };
            if let Some(c) = c {
                z = z.max(c);
            }
        }
        z
    }

    /// How high a bull-nose's tip stands over a point of the part `d` off its axis that it
    /// touches (`None` beyond its radius).
    fn bull_rise(&self, d: f64) -> Option<f64> {
        let (r, rc) = (self.r, self.corner);
        let flat = r - rc;
        if d > r {
            None
        } else if d <= flat {
            Some(0.0)
        } else {
            Some(rc - (rc * rc - (d - flat).powi(2)).max(0.0).sqrt())
        }
    }

    /// Highest tip of a bull-nose touching a corner or the face of triangle `p`.
    fn bull(&self, x: f64, y: f64, p: &[Vec3; 3], n: Vec3) -> Option<f64> {
        let (r, rc) = (self.r, self.corner);
        let mut best: Option<f64> = None;
        let mut take = |z: f64| best = Some(best.map_or(z, |b: f64| b.max(z)));
        for v in p {
            if let Some(rise) = self.bull_rise((x - v.x).hypot(y - v.y)) {
                take(v.z - rise);
            }
        }
        if n.z > 1e-12 {
            // the torus rests on the plane at its corner circle's point uphill of the axis (on a
            // level face, anywhere on the disc), the contact rc from it against the normal
            let s = n.x.hypot(n.y);
            let flat = r - rc;
            let u = if s > 1e-12 {
                [n.x / s, n.y / s]
            } else {
                [0.0, 0.0]
            };
            let tip = (n.dot(p[0]) + flat * s + rc - n.x * x - n.y * y) / n.z - rc;
            let contact = [x - flat * u[0] - rc * n.x, y - flat * u[1] - rc * n.y];
            if inside_xy(contact, p) {
                take(tip);
            }
        }
        best
    }

    /// Highest tip of a bull-nose touching the segment `a`–`b`: the tip each point of it holds
    /// the tool at is concave along it, so a ternary search finds its highest.
    fn bull_edge(&self, x: f64, y: f64, a: Vec3, b: Vec3, floor: f64) -> Option<f64> {
        let r = self.r;
        let (dx, dy) = (b.x - a.x, b.y - a.y);
        let (fx, fy) = (a.x - x, a.y - y);
        let qa = dx * dx + dy * dy;
        if qa <= 1e-300 {
            return None;
        }
        // where the edge lies within the tool's reach
        let qb = 2.0 * (fx * dx + fy * dy);
        let qc = fx * fx + fy * fy - r * r;
        let disc = qb * qb - 4.0 * qa * qc;
        if disc < 0.0 {
            return None;
        }
        let root = disc.sqrt();
        let (t0, t1) = (
            ((-qb - root) / (2.0 * qa)).max(0.0),
            ((-qb + root) / (2.0 * qa)).min(1.0),
        );
        if t1 < t0 {
            return None;
        }
        // nowhere higher than the edge's top less the least the tool rises over it
        let tn = (-qb / (2.0 * qa)).clamp(t0, t1);
        let nearest = (fx + dx * tn).hypot(fy + dy * tn);
        let bound = a.z.max(b.z) - self.bull_rise(nearest).unwrap_or(0.0);
        if bound <= floor {
            return None;
        }
        let f = |t: f64| {
            let q = a + (b - a) * t;
            let rise = self
                .bull_rise((q.x - x).hypot(q.y - y))
                .unwrap_or(f64::INFINITY);
            q.z - rise
        };
        // golden-section search: one new point a step
        let g = 0.5 * (5f64.sqrt() - 1.0);
        let (mut lo, mut hi) = (t0, t1);
        let (mut m1, mut m2) = (hi - g * (hi - lo), lo + g * (hi - lo));
        let (mut f1, mut f2) = (f(m1), f(m2));
        while (hi - lo) * qa.sqrt() > 1e-9 * r {
            if f1 < f2 {
                lo = m1;
                (m1, f1) = (m2, f2);
                m2 = lo + g * (hi - lo);
                f2 = f(m2);
            } else {
                hi = m2;
                (m2, f2) = (m1, f1);
                m1 = hi - g * (hi - lo);
                f1 = f(m1);
            }
        }
        let z = f1.max(f2).max(f(t0)).max(f(t1));
        z.is_finite().then_some(z)
    }

    /// Highest tip of a ball end mill touching triangle `p`.
    fn ball(&self, x: f64, y: f64, p: &[Vec3; 3], n: Vec3) -> Option<f64> {
        let r = self.r;
        let mut best: Option<f64> = None;
        let mut take = |z: f64| best = Some(best.map_or(z, |b: f64| b.max(z)));
        // corners
        for v in p {
            let d2 = (x - v.x).powi(2) + (y - v.y).powi(2);
            if d2 <= r * r {
                take(v.z + (r * r - d2).sqrt() - r);
            }
        }
        // the face: centre r above the plane, the contact r below the centre inside it
        if n.z > 1e-12 {
            let zc = (r + n.dot(p[0]) - n.x * x - n.y * y) / n.z;
            let cp = Vec3::new(x, y, zc) - n * r;
            if inside_xy([cp.x, cp.y], p) {
                take(zc - r);
            }
        }
        // edges: the centre r away from the edge's line, its foot within the edge
        for k in 0..3 {
            let (a, b) = (p[k], p[(k + 1) % 3]);
            let d = b - a;
            let w0 = Vec3::new(x - a.x, y - a.y, -a.z);
            let ez = Vec3::new(0.0, 0.0, 1.0);
            let (aa, bb) = (w0.cross(d), ez.cross(d));
            let (qa, qb, qc) = (bb.dot(bb), 2.0 * aa.dot(bb), aa.dot(aa) - r * r * d.dot(d));
            if qa <= 1e-300 {
                continue;
            }
            let disc = qb * qb - 4.0 * qa * qc;
            if disc < 0.0 {
                continue;
            }
            let zc = (-qb + disc.sqrt()) / (2.0 * qa);
            let c = Vec3::new(x, y, zc);
            let t = (c - a).dot(d) / d.dot(d);
            if (0.0..=1.0).contains(&t) {
                take(zc - r);
            }
        }
        best
    }

    /// Highest tip of a flat end mill (a disc of radius r) touching triangle `p`.
    fn flat(&self, x: f64, y: f64, p: &[Vec3; 3], n: Vec3) -> Option<f64> {
        let r = self.r;
        let mut best: Option<f64> = None;
        let mut take = |z: f64| best = Some(best.map_or(z, |b: f64| b.max(z)));
        for v in p {
            if (x - v.x).powi(2) + (y - v.y).powi(2) <= r * r {
                take(v.z);
            }
        }
        if n.z > 1e-12 {
            let plane = |qx: f64, qy: f64| (n.dot(p[0]) - n.x * qx - n.y * qy) / n.z;
            let s = n.x.hypot(n.y);
            // the disc rests on the face at its rim point uphill
            let q = if s > 1e-12 {
                [x - r * n.x / s, y - r * n.y / s]
            } else {
                [x, y]
            };
            if inside_xy(q, p) {
                take(plane(q[0], q[1]));
            }
        }
        // edges crossing the rim: the edge's height where it enters or leaves the disc
        for k in 0..3 {
            let (a, b) = (p[k], p[(k + 1) % 3]);
            let (dx, dy) = (b.x - a.x, b.y - a.y);
            let (fx, fy) = (a.x - x, a.y - y);
            let qa = dx * dx + dy * dy;
            if qa <= 1e-300 {
                continue;
            }
            let qb = 2.0 * (fx * dx + fy * dy);
            let qc = fx * fx + fy * fy - r * r;
            let disc = qb * qb - 4.0 * qa * qc;
            if disc < 0.0 {
                continue;
            }
            for t in [
                (-qb - disc.sqrt()) / (2.0 * qa),
                (-qb + disc.sqrt()) / (2.0 * qa),
            ] {
                if (0.0..=1.0).contains(&t) {
                    take(a.z + (b.z - a.z) * t);
                }
            }
        }
        best
    }
}

/// Douglas–Peucker on an open 3D polyline.
fn simplify3(pts: &[Vec3], tol: f64) -> Vec<Vec3> {
    fn rec(p: &[Vec3], a: usize, b: usize, tol: f64, keep: &mut [bool]) {
        let (pa, pb) = (p[a], p[b]);
        let d = pb - pa;
        let l2 = d.dot(d);
        let mut best = (0.0, a);
        for (k, q) in p.iter().enumerate().take(b).skip(a + 1) {
            let t = if l2 > 0.0 {
                ((*q - pa).dot(d) / l2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let e = (*q - (pa + d * t)).length();
            if e > best.0 {
                best = (e, k);
            }
        }
        if best.0 > tol {
            keep[best.1] = true;
            rec(p, a, best.1, tol, keep);
            rec(p, best.1, b, tol, keep);
        }
    }
    if pts.len() < 3 {
        return pts.to_vec();
    }
    let mut keep = vec![false; pts.len()];
    keep[0] = true;
    keep[pts.len() - 1] = true;
    rec(pts, 0, pts.len() - 1, tol, &mut keep);
    pts.iter()
        .zip(&keep)
        .filter(|(_, &k)| k)
        .map(|(p, _)| *p)
        .collect()
}

/// `pts` (tip positions along a line) with samples added wherever the tip height between two
/// neighbours strays more than `tol` from their chord, down to `tol` apart: a step in the
/// height, as at a wall, is then crossed within `tol` of where it is instead of cut across.
/// (Bumps in the height are as wide as the tool, so the samples miss none.)
fn refined(dc: &DropCutter, pts: &[Vec3], tol: f64) -> Vec<Vec3> {
    fn rec(dc: &DropCutter, p: Vec3, q: Vec3, tol: f64, depth: u32, out: &mut Vec<Vec3>) {
        if depth == 0 || (q.x - p.x).hypot(q.y - p.y) <= tol {
            return;
        }
        let (x, y) = (0.5 * (p.x + q.x), 0.5 * (p.y + q.y));
        let m = Vec3::new(x, y, dc.height(x, y));
        if (m.z - 0.5 * (p.z + q.z)).abs() > tol {
            rec(dc, p, m, tol, depth - 1, out);
            out.push(m);
            rec(dc, m, q, tol, depth - 1, out);
        }
    }
    let mut out = Vec::with_capacity(pts.len());
    out.extend(pts.first().copied());
    for w in pts.windows(2) {
        rec(dc, w[0], w[1], tol, 32, &mut out);
        out.push(w[1]);
    }
    out
}

/// The point where the tip height crosses `z` on the line through `q` along the unit `u`,
/// within `reach` of `q` (by bisection, which also holds where the height jumps).
fn onto_contour(dc: &DropCutter, z: f64, q: [f64; 2], u: [f64; 2], reach: f64) -> Option<[f64; 2]> {
    let f = |t: f64| dc.height(q[0] + u[0] * t, q[1] + u[1] * t) - z;
    let (mut a, mut b) = (-reach, reach);
    let fa = f(a);
    if fa * f(b) > 0.0 {
        return None;
    }
    let sa = fa > 0.0;
    for _ in 0..30 {
        let mid = 0.5 * (a + b);
        if (f(mid) > 0.0) == sa {
            a = mid;
        } else {
            b = mid;
        }
    }
    let t = 0.5 * (a + b);
    Some([q[0] + u[0] * t, q[1] + u[1] * t])
}

/// Contour points between `a` and `b` (both on the contour at `z`) wherever the chord strays
/// more than `tol` from the contour.
fn contour_between(
    dc: &DropCutter,
    z: f64,
    a: [f64; 2],
    b: [f64; 2],
    tol: f64,
    depth: u32,
    out: &mut Vec<[f64; 2]>,
) {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let l = dx.hypot(dy);
    if depth == 0 || l <= tol {
        return;
    }
    let m = [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])];
    let Some(c) = onto_contour(dc, z, m, [-dy / l, dx / l], 0.5 * l) else {
        return;
    };
    if (c[0] - m[0]).hypot(c[1] - m[1]) > tol {
        contour_between(dc, z, a, c, tol, depth - 1, out);
        out.push(c);
        contour_between(dc, z, c, b, tol, depth - 1, out);
    }
}

/// Finishing paths: tool-tip positions, each path cut in one go.
#[derive(Clone, Debug, Default)]
pub struct Finish {
    pub paths: Vec<Vec<Vec3>>,
    /// Highest tip position (rapids run `clearance` above it).
    pub top: f64,
    pub cut_length: f64,
    /// For rest finishing, the larger tool that finished before.
    pub rest_after: Option<(Cutter, f64)>,
    /// How far down the way to the start of each path is known to be free of material
    /// (missing: not known).
    pub free: Vec<f64>,
}

impl Finish {
    /// The tool, `diameter` wide, comes down at rapid to just over what stands in `now` at each
    /// path's start, and goes from path to path above all of it.
    pub fn mind(&mut self, now: &crate::stock::Stock, diameter: f64) {
        let start = |p: &Vec<Vec3>| p.first().copied().unwrap_or(Vec3::ZERO);
        self.free = (self.paths.iter().map(start))
            .map(|q| now.highest(q.x, q.y, 0.5 * diameter) + now.blur)
            .collect();
        self.top = now.z.iter().copied().fold(self.top, f64::max);
    }
}

/// How far a finish goes: how deep, and over which faces.
#[derive(Clone, Copy, Debug, Default)]
pub struct Within<'a> {
    /// The tool's tip stays at or above this.
    pub bottom: Option<f64>,
    /// Only over these triangles of the part (the tool's radius past them).
    pub over: Option<&'a [[Vec3; 3]]>,
    /// Only over what slopes between these angles (degrees; 0 lies flat, 90 stands).
    pub slope: Option<(f64, f64)>,
}

impl Within<'_> {
    /// The triangles meant, if not the whole part.
    fn triangles(&self, mesh: &TriMesh) -> Option<Vec<[Vec3; 3]>> {
        if self.over.is_none() && self.slope.is_none() {
            return None;
        }
        let all: Vec<[Vec3; 3]> = match self.over {
            Some(t) => t.to_vec(),
            None => (0..mesh.triangles.len())
                .map(|t| mesh.triangle_vertices(t))
                .collect(),
        };
        let (a, b) = self.slope.unwrap_or((0.0, 90.0));
        let meant = |t: &[Vec3; 3]| {
            let n = (t[1] - t[0]).cross(t[2] - t[0]);
            let l = n.length();
            // (one that looks down is not reached from above)
            l > 0.0 && n.z > -1e-9 * l && {
                let slope = (n.z / l).clamp(-1.0, 1.0).acos().to_degrees();
                slope >= a - 1e-6 && slope <= b + 1e-6
            }
        };
        Some(all.into_iter().filter(meant).collect())
    }
}

/// Cells of a grid the tool's axis may stand over.
struct Area {
    g: Grid,
    on: Vec<bool>,
}

impl Area {
    /// What `on` marks, grown by `by`.
    fn grown(g: Grid, on: &[bool], by: f64) -> Area {
        let near = crate::cam::distance(on, &g);
        Area {
            on: near.iter().map(|d| *d <= by).collect(),
            g,
        }
    }

    /// Over `tris`, and `r` round them.
    fn over(tris: &[[Vec3; 3]], r: f64, step: f64) -> Result<Area, String> {
        let xy = |k: usize| tris.iter().flatten().map(move |p| [p.x, p.y][k]);
        if tris.is_empty() {
            return Err("none of the faces is reached from above".into());
        }
        let low = |k: usize| xy(k).fold(f64::MAX, f64::min);
        let high = |k: usize| xy(k).fold(f64::MIN, f64::max);
        let (lo, hi) = ([low(0), low(1)], [high(0), high(1)]);
        let wide = (hi[0] - lo[0]).max(hi[1] - lo[1]) + 2.0 * r;
        let cell = (r / 4.0).min(step).max(wide / 3000.0).max(1e-3);
        let reach = r + 3.0 * cell;
        let g = Grid {
            lo: [lo[0] - reach, lo[1] - reach],
            cell,
            nx: ((hi[0] - lo[0] + 2.0 * reach) / cell).ceil() as usize + 1,
            ny: ((hi[1] - lo[1] + 2.0 * reach) / cell).ceil() as usize + 1,
        };
        let mut on = vec![false; g.nx * g.ny];
        crate::cam::fill_triangles(tris, &g, &mut on);
        // (a wall, or a sliver between two rows of cells, covers none: its edges do)
        for t in tris {
            for k in 0..3 {
                let (a, b) = (t[k], t[(k + 1) % 3]);
                let n = (((b - a).length() / cell).ceil() as usize).max(1);
                for s in 0..=n {
                    let q = a + (b - a) * (s as f64 / n as f64);
                    if let Some(k) = Area::cell(&g, q.x, q.y) {
                        on[k] = true;
                    }
                }
            }
        }
        Ok(Area::grown(g, &on, r))
    }

    fn cell(g: &Grid, x: f64, y: f64) -> Option<usize> {
        let i = ((x - g.lo[0]) / g.cell - 0.5).round();
        let j = ((y - g.lo[1]) / g.cell - 0.5).round();
        (i >= 0.0 && j >= 0.0 && (i as usize) < g.nx && (j as usize) < g.ny)
            .then(|| j as usize * g.nx + i as usize)
    }

    fn holds(&self, x: f64, y: f64) -> bool {
        Area::cell(&self.g, x, y).is_some_and(|k| self.on[k])
    }
}

/// The raster lines of `p` where `area` lets the tool stand, between `lo` and `hi` in the
/// plane: each run a path of its own.
fn runs_over(
    dc: &DropCutter,
    p: &FinishParams,
    area: &Area,
    (lo, hi): ([f64; 2], [f64; 2]),
) -> Vec<Vec<Vec3>> {
    let tol = 0.5 * p.tolerance;
    let ds = (0.5 * p.tool_diameter / 8.0)
        .min(p.stepover)
        .clamp(1e-3, 1.0);
    let along_x = p.strategy != Strategy::RasterY;
    let (a0, a1, b0, b1) = if along_x {
        (lo[0], hi[0], lo[1], hi[1])
    } else {
        (lo[1], hi[1], lo[0], hi[0])
    };
    let lines = ((b1 - b0) / p.stepover).ceil() as usize + 1;
    let n = (((a1 - a0) / ds).ceil() as usize + 1).max(2);
    let runs: Vec<Vec<Vec<Vec3>>> = (0..lines)
        .into_par_iter()
        .map(|k| {
            let b = (b0 + k as f64 * p.stepover).min(b1);
            let mut out = Vec::new();
            let mut run: Vec<Vec3> = Vec::new();
            for i in 0..n {
                let a = a0 + (a1 - a0) * i as f64 / (n - 1) as f64;
                let (x, y) = if along_x { (a, b) } else { (b, a) };
                if area.holds(x, y) {
                    run.push(Vec3::new(x, y, dc.height(x, y)));
                } else if !run.is_empty() {
                    out.push(std::mem::take(&mut run));
                }
            }
            if !run.is_empty() {
                out.push(run);
            }
            let mut paths: Vec<Vec<Vec3>> = out
                .into_iter()
                .filter(|r| r.len() >= 2)
                .map(|r| simplify3(&refined(dc, &r, tol), tol))
                .collect();
            // every other line the other way
            if k % 2 == 1 {
                paths.reverse();
                for p in &mut paths {
                    p.reverse();
                }
            }
            paths
        })
        .collect();
    joined(dc, runs, (p.stepover, Some(area)), (ds, tol), true)
}

/// Paths in rows (lines side by side, or levels one under the other) run one into the next
/// where an end of the next row's lies near: the tool then stays on the part instead of going up
/// and down again. The way between them is dropped onto the part, no longer than three rows are
/// apart, or two of the tool's radii where all of it is over `area`. `turn`: a path may be run
/// the other way round.
fn joined(
    dc: &DropCutter,
    rows: Vec<Vec<Vec<Vec3>>>,
    (apart, area): (f64, Option<&Area>),
    (ds, tol): (f64, f64),
    turn: bool,
) -> Vec<Vec<Vec3>> {
    let far = |a: Vec3, b: Vec3| (a.x - b.x).hypot(a.y - b.y);
    let link = |a: Vec3, b: Vec3| -> Option<Vec<Vec3>> {
        let long = far(a, b);
        if long > (3.0 * apart).max(2.0 * dc.r) {
            return None;
        }
        let m = ((long / ds).ceil() as usize).max(1);
        let way: Vec<Vec3> = (0..=m)
            .map(|k| a + (b - a) * (k as f64 / m as f64))
            .collect();
        let over = |q: &Vec3| area.is_none_or(|area| area.holds(q.x, q.y));
        if long > 3.0 * apart && !way.iter().all(over) {
            return None;
        }
        let mut way: Vec<Vec3> = (way.iter())
            .map(|q| Vec3::new(q.x, q.y, dc.height(q.x, q.y)))
            .collect();
        (way[0], way[m]) = (a, b);
        let way = refined(dc, &way, tol);
        Some(way[1..way.len() - 1].to_vec())
    };
    let mut rows: Vec<Vec<Option<Vec<Vec3>>>> = (rows.into_iter())
        .map(|r| r.into_iter().filter(|p| p.len() >= 2).map(Some).collect())
        .collect();
    let mut out = Vec::new();
    for first in 0..rows.len() {
        for i in 0..rows[first].len() {
            let Some(mut path) = rows[first][i].take() else {
                continue;
            };
            for row in rows.iter_mut().skip(first + 1) {
                let at = path[path.len() - 1];
                // the nearest place to go on: an end, or any point of a closed path
                let mut best: Option<(f64, usize, usize)> = None;
                for (i, p) in row.iter().enumerate() {
                    let Some(p) = p else { continue };
                    let last = p.len() - 1;
                    let starts = match (p[0] == p[last], turn) {
                        (true, _) => 0..last,
                        (false, _) => 0..1,
                    };
                    for k in starts.chain((turn && p[0] != p[last]).then_some(last)) {
                        let d = far(at, p[k]);
                        if best.is_none_or(|b| d < b.0) {
                            best = Some((d, i, k));
                        }
                    }
                }
                let Some((_, i, k)) = best else { break };
                let Some(p) = &row[i] else { break };
                let Some(way) = link(at, p[k]) else { break };
                let Some(mut p) = row[i].take() else { break };
                if p[0] == p[p.len() - 1] {
                    p.pop();
                    p.rotate_left(k);
                    p.push(p[0]);
                } else if k > 0 {
                    p.reverse();
                }
                path.extend(way);
                path.extend(p);
            }
            out.push(path);
        }
    }
    out
}

/// Finishing paths over `mesh` (z up) with the given tool and strategy.
pub fn finish(mesh: &TriMesh, p: &FinishParams) -> Result<Finish, String> {
    finish_within(mesh, p, &Within::default())
}

/// [`finish`], only as deep and over the faces `within` says.
pub fn finish_within(mesh: &TriMesh, p: &FinishParams, within: &Within) -> Result<Finish, String> {
    let (lo, hi) = mesh.bounds().ok_or("nothing to machine")?;
    let r = 0.5 * p.tool_diameter;
    if r <= 0.0 || p.stepover <= 0.0 || p.tolerance <= 0.0 {
        return Err("tool diameter, stepover and tolerance must be positive".into());
    }
    let mut dc = DropCutter::new(mesh, p.cutter, r).with_corner(p.corner);
    if let Some(bottom) = within.bottom {
        dc.floor = dc.floor.max(bottom);
    }
    let dc = dc;
    let area = match within.triangles(mesh) {
        Some(tris) => Some(Area::over(&tris, r, 0.5 * p.stepover)?),
        None => None,
    };
    let (x0, x1) = (lo.x - p.margin, hi.x + p.margin);
    let (y0, y1) = (lo.y - p.margin, hi.y + p.margin);
    // half the tolerance for sampling, half for dropping the points not needed
    let tol = 0.5 * p.tolerance;
    // samples along a line: fine enough that the tolerance decides what is kept
    let ds = (r / 8.0).min(p.stepover).clamp(1e-3, 1.0);
    let mut paths: Vec<Vec<Vec3>> = Vec::new();
    match p.strategy {
        Strategy::RasterX | Strategy::RasterY if area.is_some() => {
            let area = area.as_ref().ok_or("nothing to machine")?;
            paths = runs_over(&dc, p, area, ([x0, y0], [x1, y1]));
        }
        Strategy::RasterX | Strategy::RasterY => {
            let along_x = p.strategy == Strategy::RasterX;
            let (a0, a1, b0, b1) = if along_x {
                (x0, x1, y0, y1)
            } else {
                (y0, y1, x0, x1)
            };
            let lines = ((b1 - b0) / p.stepover).ceil() as usize + 1;
            let n = ((a1 - a0) / ds).ceil() as usize + 1;
            let at = |a: f64, b: f64| {
                let (x, y) = if along_x { (a, b) } else { (b, a) };
                Vec3::new(x, y, dc.height(x, y))
            };
            let rows: Vec<Vec<Vec3>> = (0..lines)
                .into_par_iter()
                .map(|k| {
                    let b = (b0 + k as f64 * p.stepover).min(b1);
                    let mut row: Vec<Vec3> = (0..n)
                        .map(|i| at(a0 + (a1 - a0) * i as f64 / (n - 1) as f64, b))
                        .collect();
                    if k % 2 == 1 {
                        row.reverse();
                    }
                    refined(&dc, &row, tol)
                })
                .collect();
            // one zigzag: every row, and between rows a link dropped onto the part too
            let mut path: Vec<Vec3> = Vec::new();
            for (k, row) in rows.iter().enumerate() {
                if k > 0 {
                    let (from, to) = (path[path.len() - 1], row[0]);
                    let m = (((to - from).length() / ds).ceil() as usize).max(1);
                    let link: Vec<Vec3> = (0..=m)
                        .map(|s| {
                            let q = from + (to - from) * (s as f64 / m as f64);
                            Vec3::new(q.x, q.y, dc.height(q.x, q.y))
                        })
                        .collect();
                    let link = refined(&dc, &link, tol);
                    path.extend_from_slice(&link[1..link.len() - 1]);
                }
                path.extend_from_slice(row);
            }
            paths.push(simplify3(&path, tol));
        }
        Strategy::Waterline => {
            if p.z_step <= 0.0 {
                return Err("the level step must be positive".into());
            }
            let cell = (p.stepover / 2.0).min(r / 4.0).max(1e-3);
            // the contours lie within the tool's reach of the part: the grid goes past it, so
            // each closes
            let reach = r + 2.0 * cell;
            let g = Grid {
                lo: [lo.x - reach, lo.y - reach],
                cell,
                nx: ((hi.x - lo.x + 2.0 * reach) / cell).ceil() as usize + 1,
                ny: ((hi.y - lo.y + 2.0 * reach) / cell).ceil() as usize + 1,
            };
            if g.nx * g.ny > 25_000_000 {
                return Err("the stepover is too small for the part".into());
            }
            let field: Vec<f64> = (0..g.nx * g.ny)
                .into_par_iter()
                .map(|k| {
                    let (i, j) = (k % g.nx, k / g.nx);
                    dc.height(
                        g.lo[0] + (i as f64 + 0.5) * cell,
                        g.lo[1] + (j as f64 + 0.5) * cell,
                    )
                })
                .collect();
            let top = field.iter().copied().fold(f64::MIN, f64::max);
            let mut levels = Vec::new();
            let mut z = top - 0.5 * p.z_step.min(top - dc.floor);
            while z > dc.floor + 1e-9 * (hi - lo).length() {
                levels.push(z);
                z -= p.z_step;
            }
            let per_level: Vec<Vec<Vec<Vec3>>> = levels
                .par_iter()
                .map(|&z| {
                    let mut out = Vec::new();
                    // the contours run with the part on their left: climb milling with the
                    // spindle turning clockwise
                    for ring in contours(&field, &g, z) {
                        // each point put on the exact contour across it (the normal from the
                        // neighbouring points)
                        let m = ring.len();
                        let exact: Vec<[f64; 2]> = (0..m)
                            .map(|k| {
                                let q = ring[k];
                                let (prev, next) = (ring[(k + m - 1) % m], ring[(k + 1) % m]);
                                let (tx, ty) = (next[0] - prev[0], next[1] - prev[1]);
                                let l = tx.hypot(ty);
                                if l <= 0.0 {
                                    return q;
                                }
                                onto_contour(&dc, z, q, [-ty / l, tx / l], 1.5 * cell).unwrap_or(q)
                            })
                            .collect();
                        // and more where a chord strays from the contour
                        let mut dense = Vec::with_capacity(2 * m);
                        for k in 0..m {
                            dense.push(exact[k]);
                            contour_between(
                                &dc,
                                z,
                                exact[k],
                                exact[(k + 1) % m],
                                tol,
                                16,
                                &mut dense,
                            );
                        }
                        let kept = simplify(&dense, tol);
                        if let (Some(area), true) = (&area, kept.len() >= 3) {
                            let near = |q: [f64; 2]| area.holds(q[0], q[1]);
                            for (run, open) in crate::cam::stretches(&kept, near, 0.25 * r, 2.0 * r)
                            {
                                let lift = |q: &[f64; 2]| Vec3::new(q[0], q[1], z);
                                let mut path: Vec<Vec3> = run.iter().map(lift).collect();
                                if !open {
                                    path.push(path[0]);
                                }
                                out.push(path);
                            }
                        } else if kept.len() >= 3 {
                            let mut path: Vec<Vec3> =
                                kept.iter().map(|q| Vec3::new(q[0], q[1], z)).collect();
                            path.push(path[0]);
                            out.push(path);
                        }
                    }
                    out
                })
                .collect();
            paths = joined(&dc, per_level, (p.z_step, area.as_ref()), (ds, tol), false);
        }
    }
    if paths.is_empty() {
        return Err("nothing to finish there that the tool reaches".into());
    }
    let top = paths.iter().flatten().map(|q| q.z).fold(dc.floor, f64::max);
    let cut_length = paths
        .iter()
        .map(|pth| pth.windows(2).map(|w| (w[1] - w[0]).length()).sum::<f64>())
        .sum();
    Ok(Finish {
        paths,
        top,
        cut_length,
        rest_after: None,
        free: Vec::new(),
    })
}

/// The height of a tool's cutting surface `d` off its axis, over its tip.
fn profile(cutter: Cutter, r: f64, corner: f64, d: f64) -> f64 {
    match cutter {
        Cutter::Ball => r - (r * r - d * d).max(0.0).sqrt(),
        Cutter::Flat => 0.0,
        Cutter::Bull => {
            let (rc, flat) = (corner.clamp(0.0, r), r - corner.clamp(0.0, r));
            if d <= flat {
                0.0
            } else {
                rc - (rc * rc - (d - flat).powi(2)).max(0.0).sqrt()
            }
        }
    }
}

/// Rest finishing: raster passes of the tool of `p` only where a larger tool (`prev`: its
/// cutter and diameter) that finished before left material: concave corners and fillets
/// tighter than it. What the larger tool left is the lowest its cutting surface came over each
/// point of a fine grid, as if it had passed everywhere (its stepover's scallops are not rest);
/// a point is rest where this tool's tip goes lower than that by more than twice the tolerance.
/// The passes run over the rest grown by this tool's radius, each run of a raster line through
/// it a path of its own.
pub fn rest_finish(
    mesh: &TriMesh,
    p: &FinishParams,
    prev: (Cutter, f64),
) -> Result<Finish, String> {
    let (lo, hi) = mesh.bounds().ok_or("nothing to machine")?;
    let r = 0.5 * p.tool_diameter;
    let r1 = 0.5 * prev.1;
    if r <= 0.0 || p.stepover <= 0.0 || p.tolerance <= 0.0 {
        return Err("tool diameter, stepover and tolerance must be positive".into());
    }
    if r1 < r {
        return Err("the previous tool must be at least as large".into());
    }
    let (dc, dc1) = (
        DropCutter::new(mesh, p.cutter, r).with_corner(p.corner),
        DropCutter::new(mesh, prev.0, r1).with_corner(p.corner),
    );
    let cell = (r / 4.0).min(p.stepover / 2.0).max(1e-3);
    let reach = p.margin + r1 + 2.0 * cell;
    let g = Grid {
        lo: [lo.x - reach, lo.y - reach],
        cell,
        nx: ((hi.x - lo.x + 2.0 * reach) / cell).ceil() as usize + 1,
        ny: ((hi.y - lo.y + 2.0 * reach) / cell).ceil() as usize + 1,
    };
    if g.nx * g.ny > 16_000_000 {
        return Err("the stepover is too small for the part".into());
    }
    let centre = |k: usize| {
        let (i, j) = (k % g.nx, k / g.nx);
        (
            g.lo[0] + (i as f64 + 0.5) * cell,
            g.lo[1] + (j as f64 + 0.5) * cell,
        )
    };
    let tips1: Vec<f64> = (0..g.nx * g.ny)
        .into_par_iter()
        .map(|k| {
            let (x, y) = centre(k);
            dc1.height(x, y)
        })
        .collect();
    // the larger tool's cut: the lowest its surface came over each point
    let span = (r1 / cell).ceil() as isize;
    let left: Vec<f64> = (0..g.nx * g.ny)
        .into_par_iter()
        .map(|k| {
            let (i, j) = ((k % g.nx) as isize, (k / g.nx) as isize);
            let mut low = f64::MAX;
            for dj in -span..=span {
                for di in -span..=span {
                    let (a, b) = (i + di, j + dj);
                    if a < 0 || b < 0 || a >= g.nx as isize || b >= g.ny as isize {
                        continue;
                    }
                    let d = cell * ((di * di + dj * dj) as f64).sqrt();
                    if d <= r1 {
                        let t = tips1[b as usize * g.nx + a as usize]
                            + profile(prev.0, r1, p.corner.min(r1), d);
                        low = low.min(t);
                    }
                }
            }
            low
        })
        .collect();
    let gap = 2.0 * p.tolerance;
    let rest: Vec<bool> = (0..g.nx * g.ny)
        .into_par_iter()
        .map(|k| {
            let (x, y) = centre(k);
            left[k] - dc.height(x, y) > gap
        })
        .collect();
    if !rest.iter().any(|b| *b) {
        return Err("no rest material: the larger tool reached everywhere this one does".into());
    }
    // the rest grown by this tool's radius, so the passes run into and out of it
    let area = Area::grown(g, &rest, r);
    let (from, to) = (
        [lo.x - p.margin, lo.y - p.margin],
        [hi.x + p.margin, hi.y + p.margin],
    );
    let paths = runs_over(&dc, p, &area, (from, to));
    let top = paths.iter().flatten().map(|q| q.z).fold(dc.floor, f64::max);
    let cut_length = paths
        .iter()
        .map(|pth| pth.windows(2).map(|w| (w[1] - w[0]).length()).sum::<f64>())
        .sum();
    Ok(Finish {
        paths,
        top,
        cut_length,
        rest_after: Some(prev),
        free: Vec::new(),
    })
}

/// The finishing paths as machine moves for a post-processor ([`crate::post`]).
pub fn program(f: &Finish, p: &FinishParams, title: &str) -> Program {
    let safe = f.top + p.clearance;
    let tool = match p.cutter {
        Cutter::Bull => format!("bull-nose R{}", num(p.corner)),
        c => c.name().to_string(),
    };
    let notes = vec![
        match f.rest_after {
            Some((c, d)) => format!(
                "Nurbix 3-axis rest finishing after a {} D{}: {title}",
                c.name(),
                num(d)
            ),
            None => format!("Nurbix 3-axis finishing: {title}"),
        },
        format!(
            "tool: {tool} end mill D{} mm, tip positions; stepover {} mm, tolerance {} mm",
            num(p.tool_diameter),
            num(p.stepover),
            num(p.tolerance)
        ),
    ];
    let up = Move::Rapid {
        x: None,
        y: None,
        z: Some(safe),
    };
    let mut moves = vec![up.clone()];
    for (k, path) in f.paths.iter().enumerate() {
        let Some(first) = path.first() else { continue };
        moves.push(Move::Rapid {
            x: Some(first.x),
            y: Some(first.y),
            z: None,
        });
        if let Some(free) = f.free.get(k) {
            let over = free.max(first.z) + crate::cam::RAMP_GAP;
            moves.push(Move::Rapid {
                x: None,
                y: None,
                z: Some(over.min(safe)),
            });
        }
        moves.push(Move::Cut {
            x: None,
            y: None,
            z: Some(first.z),
            feed: p.plunge_feed,
            restate: true,
        });
        for (k, q) in path[1..].iter().enumerate() {
            moves.push(Move::Cut {
                x: Some(q.x),
                y: Some(q.y),
                z: Some(q.z),
                feed: p.feed,
                restate: k == 0,
            });
        }
        moves.push(up.clone());
    }
    Program {
        notes,
        spindle: p.spindle,
        moves,
    }
}

/// G-code (metric, absolute) for finishing paths, in Nurbix's plain dialect; [`program`] and
/// [`crate::post::write`] give the other controllers'.
pub fn gcode(f: &Finish, p: &FinishParams, title: &str) -> String {
    write(&program(f, p, title), &Post::default())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::shapes::sphere;

    fn square(z: f64) -> TriMesh {
        TriMesh {
            vertices: vec![
                Vec3::new(0.0, 0.0, z),
                Vec3::new(10.0, 0.0, z),
                Vec3::new(10.0, 10.0, z),
                Vec3::new(0.0, 10.0, z),
            ],
            normals: Vec::new(),
            triangles: vec![[0, 1, 2], [0, 2, 3]],
        }
    }

    #[test]
    fn a_finish_keeps_to_its_faces_its_slopes_and_its_depth() {
        // half a ball of 10 on a plate at its middle height
        let mut m = sphere(10.0, 48);
        let base = m.vertices.len() as u32;
        let far = 25.0;
        m.vertices.extend([
            Vec3::new(-far, -far, 0.0),
            Vec3::new(far, -far, 0.0),
            Vec3::new(far, far, 0.0),
            Vec3::new(-far, far, 0.0),
        ]);
        m.triangles.push([base, base + 1, base + 2]);
        m.triangles.push([base, base + 2, base + 3]);
        let p = FinishParams {
            cutter: Cutter::Ball,
            tool_diameter: 4.0,
            stepover: 0.5,
            tolerance: 0.02,
            margin: 0.0,
            strategy: Strategy::RasterX,
            ..FinishParams::default()
        };
        let points = |w: &Within| -> Vec<Vec3> {
            let f = finish_within(&m, &p, w).unwrap();
            f.paths.into_iter().flatten().collect()
        };
        let all = points(&Within {
            bottom: Some(0.0),
            ..Within::default()
        });
        assert!(all.iter().any(|q| q.x < -22.0) && all.iter().all(|q| q.z >= -1e-9));
        // only the ball: nowhere far out on the plate
        let ball: Vec<[Vec3; 3]> = (0..m.triangles.len() - 2)
            .map(|t| m.triangle_vertices(t))
            .collect();
        let over = points(&Within {
            bottom: Some(0.0),
            over: Some(&ball),
            slope: None,
        });
        let out = |q: &Vec3| q.x.hypot(q.y);
        assert!(
            !over.is_empty() && over.iter().all(|q| out(q) < 12.8),
            "{:?}",
            over.iter().map(out).fold(0.0, f64::max)
        );
        assert!(over.iter().any(|q| out(q) < 1.0));
        // only its flat crown: nothing where it is steeper, nor the plate... which is flat too
        let crown = points(&Within {
            bottom: Some(0.0),
            over: Some(&ball),
            slope: Some((0.0, 30.0)),
        });
        // (30 degrees are 5 mm from its axis; the tool's middle goes its radius on)
        assert!(crown.iter().all(|q| out(q) < 8.5) && crown.iter().any(|q| out(q) > 4.0));
        // nothing below a depth
        let shallow = points(&Within {
            bottom: Some(6.0),
            ..Within::default()
        });
        assert!(shallow.iter().all(|q| q.z >= 6.0 - 1e-9));
        // nothing slopes so: said, not an empty path
        let none = finish_within(
            &square(0.0),
            &p,
            &Within {
                slope: Some((40.0, 50.0)),
                ..Within::default()
            },
        );
        assert!(none.is_err());
    }

    #[test]
    fn ball_on_a_plate_and_past_its_edge() {
        // the plate at z = 2, and far away a speck at z = 0 that sets the floor
        let mut m = square(2.0);
        let base = m.vertices.len() as u32;
        m.vertices.extend([
            Vec3::new(50.0, 0.0, 0.0),
            Vec3::new(51.0, 0.0, 0.0),
            Vec3::new(50.0, 1.0, 0.0),
        ]);
        m.triangles.push([base, base + 1, base + 2]);
        let dc = DropCutter::new(&m, Cutter::Ball, 1.5);
        assert!((dc.height(5.0, 5.0) - 2.0).abs() < 1e-12);
        // 1 mm past the edge x = 10: the ball rests on the edge
        let expected = 2.0 + (1.5f64 * 1.5 - 1.0).sqrt() - 1.5;
        assert!((dc.height(11.0, 5.0) - expected).abs() < 1e-12);
        // beyond the ball's reach: down to the floor
        assert!(dc.height(12.0, 5.0).abs() < 1e-12);
    }

    #[test]
    fn flat_on_a_slope() {
        // z = 0.5 x over [0, 10]²
        let mut m = square(0.0);
        for v in &mut m.vertices {
            v.z = 0.5 * v.x;
        }
        let dc = DropCutter::new(&m, Cutter::Flat, 1.0);
        // the disc rests on its uphill rim point
        assert!((dc.height(5.0, 5.0) - 0.5 * 6.0).abs() < 1e-12);
    }

    #[test]
    fn ball_over_a_sphere_touches_without_gouging() {
        let (rs, r) = (10.0, 2.0);
        let s = sphere(rs, 96);
        let dc = DropCutter::new(&s, Cutter::Ball, r);
        // at a horizontal distance d from the centre the ball centre is R + r away from it
        for d in [0.0, 3.0, 6.0, 9.0] {
            let tip = dc.height(d, 0.0);
            let expected = ((rs + r).powi(2) - d * d).sqrt() - r;
            assert!((tip - expected).abs() < 0.05, "at {d}: {tip} vs {expected}");
        }
        // never into the faceted surface: the ball centre at least r from every triangle
        for k in 0..200 {
            let (x, y) = ((k % 20) as f64 * 1.3 - 12.0, (k / 20) as f64 * 2.4 - 12.0);
            let c = Vec3::new(x, y, dc.height(x, y) + r);
            let nearest = (0..s.triangles.len())
                .map(|t| {
                    let [a, b, cc] = s.triangle_vertices(t);
                    let q = crate::finish::tests::closest(c, a, b, cc);
                    (q - c).length()
                })
                .fold(f64::MAX, f64::min);
            assert!(nearest >= r - 1e-9, "gouge at ({x}, {y}): {nearest}");
        }
    }

    /// Closest point of a triangle (for the gouge check).
    pub fn closest(p: Vec3, a: Vec3, b: Vec3, c: Vec3) -> Vec3 {
        // sample the triangle densely enough for the check, plus its edges exactly
        let mut best = a;
        let mut take = |q: Vec3| {
            if (q - p).length() < (best - p).length() {
                best = q;
            }
        };
        for (u, v) in [(a, b), (b, c), (c, a)] {
            let d = v - u;
            let t = ((p - u).dot(d) / d.dot(d)).clamp(0.0, 1.0);
            take(u + d * t);
        }
        let n = (b - a).cross(c - a);
        let l = n.length();
        if l > 0.0 {
            let n = n * (1.0 / l);
            let q = p - n * (p - a).dot(n);
            // inside test by areas
            let s = |x: Vec3, y: Vec3| (y - x).cross(q - x).dot(n);
            if s(a, b) >= 0.0 && s(b, c) >= 0.0 && s(c, a) >= 0.0 {
                take(q);
            }
        }
        best
    }

    /// Whether the tool at `q` lies within `tol` of a resting position: no more than `tol`
    /// below one, or `tol` beside one (as across a wall, where the height jumps).
    fn near_rest(dc: &DropCutter, q: Vec3, tol: f64) -> bool {
        dc.height(q.x, q.y) <= q.z + tol
            || (0..32).any(|k| {
                let a = k as f64 * std::f64::consts::TAU / 32.0;
                dc.height(q.x + tol * a.cos(), q.y + tol * a.sin()) <= q.z + tol
            })
    }

    #[test]
    fn no_gouge_between_the_points_at_walls_and_holes() {
        // a 20 × 20 × 5 block with an 8 × 8 boss up to z = 10 and a round boss on it, so the
        // paths cross walls, where the height jumps, and curved sides
        let mut m = crate::shapes::cuboid(20.0, 20.0, 5.0);
        let mut boss = crate::shapes::cuboid(8.0, 8.0, 10.0);
        for v in &mut boss.vertices {
            *v += Vec3::new(6.0, 6.0, 0.0);
        }
        m.append(&boss);
        let mut post = crate::shapes::cylinder(2.5, 13.0, 48);
        for v in &mut post.vertices {
            *v += Vec3::new(10.0, 10.0, 0.0);
        }
        m.append(&post);
        for cutter in [Cutter::Ball, Cutter::Flat, Cutter::Bull] {
            for strategy in [Strategy::RasterX, Strategy::RasterY, Strategy::Waterline] {
                let p = FinishParams {
                    cutter,
                    strategy,
                    tool_diameter: 3.0,
                    stepover: 1.0,
                    z_step: 1.0,
                    tolerance: 0.01,
                    margin: 2.0,
                    ..FinishParams::default()
                };
                let dc = DropCutter::new(&m, cutter, 1.5).with_corner(p.corner);
                let f = finish(&m, &p).unwrap();
                assert!(!f.paths.is_empty());
                for path in &f.paths {
                    for w in path.windows(2) {
                        for k in 0..=40 {
                            let q = w[0] + (w[1] - w[0]) * (k as f64 / 40.0);
                            assert!(
                                near_rest(&dc, q, p.tolerance + 1e-9),
                                "{cutter:?} {strategy:?}: gouge at {q:?}, height {}",
                                dc.height(q.x, q.y)
                            );
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn a_bull_nose_rests_between_a_flat_and_a_ball_and_matches_sampling() {
        // a dome on a plate with a step: faces, edges and corners at every slope
        let mut m = sphere(8.0, 24);
        for v in &mut m.vertices {
            *v += Vec3::new(10.0, 10.0, 0.0);
        }
        m.append(&crate::shapes::cuboid(20.0, 20.0, 2.0));
        let mut step = crate::shapes::cuboid(4.0, 20.0, 5.0);
        for v in &mut step.vertices {
            *v += Vec3::new(16.0, 0.0, 0.0);
        }
        m.append(&step);
        let r = 2.0;
        let ball = DropCutter::new(&m, Cutter::Ball, r);
        let flat = DropCutter::new(&m, Cutter::Flat, r);
        let as_ball = DropCutter::new(&m, Cutter::Bull, r).with_corner(r);
        let as_flat = DropCutter::new(&m, Cutter::Bull, r).with_corner(0.0);
        let bull = DropCutter::new(&m, Cutter::Bull, r).with_corner(0.8);
        // the mesh's points, finely, for a brute-force drop
        let mut pts = Vec::new();
        for t in 0..m.triangles.len() {
            let [a, b, c] = m.triangle_vertices(t);
            let longest = (b - a).length().max((c - a).length()).max((c - b).length());
            let n = ((longest / 0.15).ceil() as usize).max(2);
            for i in 0..=n {
                for j in 0..=n - i {
                    let (u, v) = (i as f64 / n as f64, j as f64 / n as f64);
                    pts.push(a + (b - a) * u + (c - a) * v);
                }
            }
        }
        for k in 0..120 {
            let (x, y) = (
                -1.9 + 24.0 * ((k * 37) % 101) as f64 / 101.0,
                -1.9 + 24.0 * ((k * 53) % 97) as f64 / 97.0,
            );
            let (hb, hf, h) = (ball.height(x, y), flat.height(x, y), bull.height(x, y));
            assert!((as_ball.height(x, y) - hb).abs() < 1e-7, "{x} {y}");
            assert!((as_flat.height(x, y) - hf).abs() < 1e-7, "{x} {y}");
            assert!(hb - 1e-9 <= h && h <= hf + 1e-9, "{x} {y}: {hb} {h} {hf}");
            let brute = pts
                .iter()
                .filter_map(|q| {
                    bull.bull_rise((q.x - x).hypot(q.y - y))
                        .map(|rise| q.z - rise)
                })
                .fold(m.bounds().unwrap().0.z, f64::max);
            assert!(
                h >= brute - 1e-9 && h - brute < 0.02,
                "{x} {y}: {h} vs sampled {brute}"
            );
        }
    }

    #[test]
    fn raster_and_waterline_over_a_dome() {
        let (rs, r) = (10.0, 2.0);
        let s = sphere(rs, 64);
        let dc = DropCutter::new(&s, Cutter::Ball, r);
        let base = FinishParams {
            tool_diameter: 2.0 * r,
            stepover: 2.0,
            z_step: 2.0,
            tolerance: 0.01,
            margin: 1.0,
            ..FinishParams::default()
        };
        let raster = finish(
            &s,
            &FinishParams {
                strategy: Strategy::RasterX,
                ..base.clone()
            },
        )
        .unwrap();
        assert_eq!(raster.paths.len(), 1);
        // every point is a resting position of the tool (within the tolerance)
        for q in &raster.paths[0] {
            assert!((q.z - dc.height(q.x, q.y)).abs() < 1e-9);
        }
        let water = finish(
            &s,
            &FinishParams {
                strategy: Strategy::Waterline,
                ..base.clone()
            },
        )
        .unwrap();
        // the levels run one into the next, the tool never going up between them
        assert_eq!(water.paths.len(), 1);
        let mut levels: Vec<f64> = water.paths[0].iter().map(|q| q.z).collect();
        levels.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
        let whole = |z: f64| water.paths[0].iter().filter(|q| q.z == z).count() > 8;
        levels.retain(|z| whole(*z));
        assert!(levels.len() >= 5, "{levels:?}");
        for path in &water.paths {
            for q in path.iter().filter(|q| levels.contains(&q.z)) {
                // where the ball rests on the dome its centre is R + r from the sphere's
                // centre; lower levels lie on the drop beside it, R + r out
                let horizontal = q.x.hypot(q.y);
                let expected = if q.z + r >= 0.0 {
                    ((rs + r).powi(2) - (q.z + r).powi(2)).sqrt()
                } else {
                    rs + r
                };
                assert!(
                    (horizontal - expected).abs() < 0.08,
                    "{q:?}: {horizontal} vs {expected}"
                );
            }
        }
        let g = gcode(&water, &base, "dome");
        assert!(g.contains("G1 Z") && g.trim_end().ends_with("M30"));
    }
}

#[cfg(test)]
mod thin_tests {
    use super::*;

    fn at(mut m: TriMesh, d: Vec3) -> TriMesh {
        for v in &mut m.vertices {
            *v += d;
        }
        m
    }

    #[test]
    fn a_fin_thinner_than_the_grid_is_followed_at_every_level() {
        // a plate 40 × 40 × 2 with a fin 0.4 thick, 20 long, 10 high on it: the grid's cells
        // (0.75) are wider than the fin, but the tool's resting heights round it span the
        // fin and the tool's width (6.4), so every level finds it, a radius off it
        let mut part = crate::shapes::cuboid(40.0, 40.0, 2.0);
        part.append(&at(
            crate::shapes::cuboid(0.4, 20.0, 10.0),
            Vec3::new(19.8, 10.0, 2.0),
        ));
        let p = FinishParams {
            cutter: Cutter::Flat,
            tool_diameter: 6.0,
            stepover: 4.0,
            z_step: 1.0,
            tolerance: 0.005,
            margin: 1.0,
            strategy: Strategy::Waterline,
            ..FinishParams::default()
        };
        let f = finish(&part, &p).unwrap();
        // the fin's outline offset by the radius: the distance from a point to the rectangle
        let to_fin = |q: &Vec3| {
            let dx = (19.8 - q.x).max(q.x - 20.2).max(0.0);
            let dy = (10.0 - q.y).max(q.y - 30.0).max(0.0);
            dx.hypot(dy)
        };
        let mut levels = std::collections::BTreeSet::new();
        for q in f.paths.iter().flatten() {
            if (2.5..11.9).contains(&q.z) {
                levels.insert((q.z * 1000.0).round() as i64);
                assert!((to_fin(q) - 3.0).abs() < 0.01, "{q:?}: {}", to_fin(q));
            }
        }
        // the levels 2.5 … 11.5 apart by 1 above the plate: all ten round the fin
        assert!(levels.len() >= 9, "{levels:?}");
    }
}

#[cfg(test)]
mod rest_tests {
    use super::*;
    use crate::csg::{boolean, BoolOp};
    use crate::shapes::cuboid;

    fn moved(mut m: TriMesh, d: Vec3) -> TriMesh {
        for v in &mut m.vertices {
            *v += d;
        }
        m
    }

    #[test]
    fn rest_finishing_works_only_along_the_corner_the_larger_ball_missed() {
        // a 40 × 30 × 5 plate with a 15 wide wall 10 high along x = 0..15: a sharp concave
        // corner along x = 15 at z = 5
        let plate = cuboid(40.0, 30.0, 5.0);
        let wall = moved(cuboid(15.0, 30.0, 10.0), Vec3::new(0.0, 0.0, 0.0));
        let part = boolean(&plate, &wall, BoolOp::Union);
        let p = FinishParams {
            cutter: Cutter::Ball,
            tool_diameter: 2.0,
            stepover: 1.0,
            margin: 2.0,
            ..FinishParams::default()
        };
        let f = rest_finish(&part, &p, (Cutter::Ball, 8.0)).unwrap();
        assert_eq!(f.rest_after, Some((Cutter::Ball, 8.0)));
        // its lines run one into the next along the corner
        assert!(f.paths.len() <= 5, "{} paths", f.paths.len());
        let mut lines: Vec<i64> = (f.paths.iter().flatten())
            .map(|q| (q.y * 1000.0).round() as i64)
            .collect();
        lines.sort_unstable();
        lines.dedup();
        assert!(lines.len() >= 25, "{lines:?}");
        let dc = DropCutter::new(&part, Cutter::Ball, 1.0);
        let mut outside = 0;
        for path in &f.paths {
            for q in path {
                // on the part, never into it
                assert!((dc.height(q.x, q.y) - q.z).abs() < 0.02, "{q:?}");
                if q.x > 0.0 && q.x < 40.0 && q.y > 0.0 && q.y < 30.0 {
                    // over the part only in the corner the 4 mm ball could not fill (a radius
                    // of this tool round it)
                    assert!(
                        q.x > 15.0 - 1.0 - 0.3 && q.x < 15.0 + 4.0 + 1.0 + 0.3,
                        "{q:?}"
                    );
                } else {
                    // and round the foot of the outside walls, where the larger ball also
                    // left its radius
                    outside += 1;
                }
            }
        }
        assert!(outside > 0);
        // the whole length of the corner is run
        for y in [1.0, 10.0, 20.0, 29.0] {
            assert!(
                f.paths
                    .iter()
                    .any(|pth| pth.iter().any(|q| (q.y - y).abs() <= 0.5 && q.x > 15.0)),
                "nothing at y {y}"
            );
        }
        let g = gcode(&f, &p, "corner");
        assert!(g.starts_with("(Nurbix 3-axis rest finishing after a ball D8"));
        // nothing left for the same tool; on a plain plate only round the foot of its sides
        assert!(rest_finish(&part, &p, (Cutter::Ball, 2.0)).is_err());
        let plain = rest_finish(&plate, &p, (Cutter::Ball, 8.0)).unwrap();
        for q in plain.paths.iter().flatten() {
            assert!(q.x < 0.3 || q.x > 39.7 || q.y < 0.3 || q.y > 29.7, "{q:?}");
        }
        assert!(rest_finish(&part, &p, (Cutter::Ball, 1.0)).is_err());
    }
}
