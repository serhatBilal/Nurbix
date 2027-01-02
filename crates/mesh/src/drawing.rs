//! Technical drawings: orthographic views of triangle meshes with their model edges and
//! silhouettes, split into visible and hidden lines, laid out first-angle (ISO E) on a sheet
//! with dimensions and geometric tolerances (see [`layout_annotated`]), and written as SVG,
//! DXF, DWG or PDF.

use crate::TriMesh;
use nurbix_nurbs::Vec3;
use std::collections::HashMap;
use std::fmt::Write as _;

mod annotate;
mod arrange;
mod bends;
mod board;
mod check;
mod cuts;
mod dwg;
pub mod gdt;
mod given;
mod pdf;
pub mod placed;
mod sheets;
mod tables;
pub use annotate::{
    layout_annotated, Annotations, ArrowMark, DetailMark, Feature, HoleNote, PartRow, SectionMark,
    Tolerances,
};
pub use bends::BendNote;
pub use board::{board_sheets, Board, Listed, Stand, Stretch};
pub use check::{check, Checked, Field, Finding, What};
pub use cuts::CutRow;
pub use dwg::to_dwg;
pub use given::Given;
pub use pdf::{to_pdf, to_pdf_pages};
pub use sheets::{
    compose, Blast, Broken, Detail, Drawing, Drawn, Exploded, Format, GivenAt, Half, HiddenLines,
    Opening, Other, Paper, Revision, Section, Setup, Shown, Side,
};

/// One body to draw: its triangles and its model edges (polylines), in world coordinates.
pub struct Body<'a> {
    pub mesh: &'a TriMesh,
    pub edges: &'a [Vec<Vec3>],
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Visible,
    Hidden,
    /// Dimension and extension lines, leaders, frames, the border and the title block.
    Thin,
    /// Centre lines (long dash, dot).
    Center,
    /// What is there at another time: the other position of what moves (long dash, two dots).
    Phantom,
}

impl Kind {
    const ALL: [Kind; 5] = [
        Kind::Visible,
        Kind::Hidden,
        Kind::Thin,
        Kind::Center,
        Kind::Phantom,
    ];

    /// The layer its lines are on in a DXF.
    fn layer(self) -> &'static str {
        match self {
            Kind::Visible => "VISIBLE",
            Kind::Hidden => "HIDDEN",
            Kind::Thin => "THIN",
            Kind::Center => "CENTER",
            Kind::Phantom => "PHANTOM",
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Line {
    pub a: [f64; 2],
    pub b: [f64; 2],
    pub kind: Kind,
}

/// An arc of a circle: about `c` with radius `r`, counter-clockwise from the angle `a0` to `a1`
/// (radians, `a0 < a1`; a whole circle turns `2π`).
#[derive(Clone, Debug, PartialEq)]
pub struct CircArc {
    pub c: [f64; 2],
    pub r: f64,
    pub a0: f64,
    pub a1: f64,
    pub kind: Kind,
}

impl CircArc {
    pub fn point(&self, a: f64) -> [f64; 2] {
        [self.c[0] + self.r * a.cos(), self.c[1] + self.r * a.sin()]
    }

    /// Whether it is a whole circle.
    pub fn full(&self) -> bool {
        self.a1 - self.a0 >= std::f64::consts::TAU - 1e-9
    }

    /// Its points, the chords within `tol` of it (both ends included).
    pub fn polyline(&self, tol: f64) -> Vec<[f64; 2]> {
        let step = if tol > 0.0 && tol < self.r {
            2.0 * (1.0 - tol / self.r).acos()
        } else {
            0.5
        };
        let n = (((self.a1 - self.a0) / step.max(1e-3)).ceil() as usize).clamp(1, 4096);
        (0..=n)
            .map(|k| self.point(self.a0 + (self.a1 - self.a0) * k as f64 / n as f64))
            .collect()
    }

    /// The box round it.
    pub fn bounds(&self) -> ([f64; 2], [f64; 2]) {
        let (mut lo, mut hi) = ([f64::MAX; 2], [f64::MIN; 2]);
        let mut add = |p: [f64; 2]| {
            lo = [lo[0].min(p[0]), lo[1].min(p[1])];
            hi = [hi[0].max(p[0]), hi[1].max(p[1])];
        };
        add(self.point(self.a0));
        add(self.point(self.a1));
        // the quadrant points it passes
        let first = (self.a0 / std::f64::consts::FRAC_PI_2).ceil() as i64;
        let last = (self.a1 / std::f64::consts::FRAC_PI_2).floor() as i64;
        for k in first..=last.min(first + 4) {
            add(self.point(k as f64 * std::f64::consts::FRAC_PI_2));
        }
        (lo, hi)
    }

    /// The same arc scaled by `s` about the origin and moved by `o`.
    pub fn mapped(&self, s: f64, o: [f64; 2]) -> CircArc {
        CircArc {
            c: [self.c[0] * s + o[0], self.c[1] * s + o[1]],
            r: self.r * s,
            ..self.clone()
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Text {
    pub at: [f64; 2],
    /// Height in sheet millimetres.
    pub height: f64,
    pub text: String,
    /// Centred on `at` (otherwise starting at it).
    pub centred: bool,
    /// Counterclockwise rotation in degrees (90 for the values of vertical dimensions).
    pub angle: f64,
}

/// A view: looking along `dir`, with `up` pointing up on the sheet.
#[derive(Clone, Copy, Debug)]
pub struct ViewSpec {
    pub name: &'static str,
    pub dir: Vec3,
    pub up: Vec3,
}

/// The four views of a first-angle drawing: front, top (below it), left (right of it) and an
/// isometric view.
pub fn standard_views() -> [ViewSpec; 4] {
    [Side::Front, Side::Top, Side::Left, Side::Isometric].map(Side::spec)
}

/// The lines of one view in its own plane coordinates (model units): a point `p` is at
/// `(p · right, p · up)`.
#[derive(Clone, Debug, Default)]
pub struct View {
    pub name: String,
    pub lines: Vec<Line>,
    /// Lines that are arcs of circles (exact views: circles seen square on, spheres' outlines).
    pub arcs: Vec<CircArc>,
    pub min: [f64; 2],
    pub max: [f64; 2],
    pub right: Vec3,
    pub up: Vec3,
    /// The viewing direction (away from the viewer).
    pub dir: Vec3,
    /// A section view's cut faces: per body the outlines of what the plane cuts of it (closed,
    /// holes among them), to be hatched.
    pub regions: Vec<Vec<Vec<[f64; 2]>>>,
    /// The planes a section view is cut at: the direction along the cutting line, the piece of
    /// the line (from, to along it) each stands on and its depth along the view.
    pub planes: Vec<CutPlane>,
    /// A detail view's boundary circle: centre and radius.
    pub round: Option<([f64; 2], f64)>,
    /// A broken view's gaps: the left and right edge of each (view x) and the length taken
    /// out there.
    pub breaks: Vec<[f64; 3]>,
    /// What was opened of it: broken-out sections.
    pub opened: Vec<OpenSpec>,
    /// It was to be opened and could not be.
    pub refused: bool,
    /// A half section's middle: the direction along its cutting line and where on it the cut
    /// ends.
    pub middle: Option<([f64; 2], f64)>,
    /// Other positions of what moves, in lines that are neither hidden nor measured.
    pub ghost: Ghost,
    /// The scale it is drawn at.
    pub scaled: Scaled,
}

/// Lines beside those of a view (in its coordinates).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Ghost {
    pub lines: Vec<Line>,
    pub arcs: Vec<CircArc>,
}

impl Ghost {
    /// Their least and greatest corner; `None` when there are none.
    pub fn bounds(&self) -> Option<([f64; 2], [f64; 2])> {
        let ends = self.lines.iter().flat_map(|l| [l.a, l.b]);
        let round = self.arcs.iter().map(CircArc::bounds);
        ends.chain(round.flat_map(|(a, b)| [a, b])).fold(
            None,
            |b: Option<([f64; 2], [f64; 2])>, p| {
                let (lo, hi) = b.unwrap_or((p, p));
                Some((
                    [lo[0].min(p[0]), lo[1].min(p[1])],
                    [hi[0].max(p[0]), hi[1].max(p[1])],
                ))
            },
        )
    }
}

/// The lines of `sheet` of one kind, those that go on smoothly from one to the next together:
/// their places, and the points they go through. (The dashes of a curve drawn in short pieces
/// run on over them.)
pub fn runs(sheet: &Sheet, kind: Kind) -> Vec<(usize, Vec<[f64; 2]>)> {
    let mut out: Vec<(usize, Vec<[f64; 2]>)> = Vec::new();
    let mut last = usize::MAX;
    let dashed = !matches!(kind, Kind::Visible | Kind::Thin);
    for (i, l) in sheet
        .lines
        .iter()
        .enumerate()
        .filter(|(_, l)| l.kind == kind)
    {
        let goes_on = |pts: &Vec<[f64; 2]>| {
            let [a, b] = pts[pts.len() - 2..] else {
                return false;
            };
            let (u, v) = (
                [b[0] - a[0], b[1] - a[1]],
                [l.b[0] - l.a[0], l.b[1] - l.a[1]],
            );
            let long = u[0].hypot(u[1]) * v[0].hypot(v[1]);
            (b[0] - l.a[0]).hypot(b[1] - l.a[1]) < 1e-9 && u[0] * v[0] + u[1] * v[1] > 0.9 * long
        };
        match out.last_mut() {
            Some((_, pts)) if dashed && last.wrapping_add(1) == i && goes_on(pts) => {
                pts.push(l.b);
            }
            _ => out.push((i, vec![l.a, l.b])),
        }
        last = i;
    }
    out
}

/// A broken-out section: within a closed outline (in the view's coordinates, its last point
/// not the first again) all is taken away down to a depth along the viewing direction.
#[derive(Clone, Debug, PartialEq)]
pub struct OpenSpec {
    pub outline: Vec<[f64; 2]>,
    pub depth: f64,
}

/// Whether `p` lies within the closed outline `o` (its last point not the first again).
pub fn in_outline(o: &[[f64; 2]], p: [f64; 2]) -> bool {
    let mut within = false;
    for (i, a) in o.iter().enumerate() {
        let b = o[(i + 1) % o.len()];
        if (a[1] > p[1]) != (b[1] > p[1]) {
            let x = a[0] + (b[0] - a[0]) * (p[1] - a[1]) / (b[1] - a[1]);
            within ^= p[0] < x;
        }
    }
    within
}

/// The pieces of the segment `a b` within the closed outline `o`.
pub fn within_outline(o: &[[f64; 2]], a: [f64; 2], b: [f64; 2]) -> Vec<([f64; 2], [f64; 2])> {
    let d = [b[0] - a[0], b[1] - a[1]];
    let mut at = vec![0.0, 1.0];
    for (i, p) in o.iter().enumerate() {
        let q = o[(i + 1) % o.len()];
        let e = [q[0] - p[0], q[1] - p[1]];
        let w = [p[0] - a[0], p[1] - a[1]];
        let det = d[0] * e[1] - d[1] * e[0];
        if det.abs() < 1e-300 {
            continue;
        }
        let t = (w[0] * e[1] - w[1] * e[0]) / det;
        let u = (w[0] * d[1] - w[1] * d[0]) / det;
        if t > 0.0 && t < 1.0 && (0.0..=1.0).contains(&u) {
            at.push(t);
        }
    }
    at.sort_by(f64::total_cmp);
    let point = |t: f64| [a[0] + d[0] * t, a[1] + d[1] * t];
    let mut out: Vec<(f64, f64)> = Vec::new();
    for w in at.windows(2) {
        if w[1] - w[0] < 1e-12 || !in_outline(o, point(0.5 * (w[0] + w[1]))) {
            continue;
        }
        match out.last_mut() {
            Some(last) if last.1 == w[0] => last.1 = w[1],
            _ => out.push((w[0], w[1])),
        }
    }
    out.into_iter().map(|(t, u)| (point(t), point(u))).collect()
}

/// A smooth closed line through `points`, as the hand draws one; `None` where there are not
/// three of them apart or it runs over itself.
pub fn freehand(points: &[[f64; 2]]) -> Option<Vec<[f64; 2]>> {
    let n = points.len();
    if n < 3 || points.iter().flatten().any(|x| !x.is_finite()) {
        return None;
    }
    let gap = |a: [f64; 2], b: [f64; 2]| (a[0] - b[0]).hypot(a[1] - b[1]);
    let size = points
        .iter()
        .map(|p| gap(*p, points[0]))
        .fold(0.0, f64::max);
    if size <= 0.0 || (0..n).any(|i| gap(points[i], points[(i + 1) % n]) < 1e-6 * size) {
        return None;
    }
    let mut out = Vec::new();
    let steps = (48 / n).clamp(3, 12);
    for i in 0..n {
        let [a, b, c, d] = [n - 1, 0, 1, 2].map(|k| points[(i + k) % n]);
        // (centripetal Catmull-Rom: it does not loop between points close together)
        let (t1, t2, t3) = {
            let t1 = gap(a, b).sqrt();
            let t2 = t1 + gap(b, c).sqrt();
            (t1, t2, t2 + gap(c, d).sqrt())
        };
        let mix = |p: [f64; 2], q: [f64; 2], u: f64, v: f64, t: f64| {
            let w = if v > u { (t - u) / (v - u) } else { 0.0 };
            [p[0] + (q[0] - p[0]) * w, p[1] + (q[1] - p[1]) * w]
        };
        for k in 0..steps {
            let t = t1 + (t2 - t1) * k as f64 / steps as f64;
            let (p, q, r) = (
                mix(a, b, 0.0, t1, t),
                mix(b, c, t1, t2, t),
                mix(c, d, t2, t3, t),
            );
            out.push(mix(mix(p, q, 0.0, t2, t), mix(q, r, t1, t3, t), t1, t2, t));
        }
    }
    // over itself: two sides that are not neighbours cross
    let m = out.len();
    let side = |a: [f64; 2], b: [f64; 2], p: [f64; 2]| {
        (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])
    };
    for i in 0..m {
        for j in i + 2..m {
            if i == 0 && j == m - 1 {
                continue;
            }
            let (a, b) = (out[i], out[(i + 1) % m]);
            let (c, d) = (out[j], out[(j + 1) % m]);
            if (side(a, b, c) > 0.0) != (side(a, b, d) > 0.0)
                && (side(c, d, a) > 0.0) != (side(c, d, b) > 0.0)
            {
                return None;
            }
        }
    }
    Some(out)
}

/// The scale of a view on its sheet.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum Scaled {
    /// The sheet's (the isometric view a step or two smaller where that lets the others be
    /// larger).
    #[default]
    Sheet,
    /// So many times the sheet's.
    Times(f64),
    /// Its own: sheet millimetres per model millimetre.
    Fixed(f64),
}

/// How the locating dimensions along each side of a view are drawn.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum DimStyle {
    /// Each from the datum, stacked (parallel dimensioning).
    #[default]
    Baseline,
    /// Each from the one before (chain dimensioning).
    Chain,
    /// Each as its distance from the datum written at the end of its extension line
    /// (ordinate dimensioning, ISO 129-1), the datum marked 0.
    Ordinate,
}

/// How a surface's texture is to be made (ISO 1302's three symbols).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Removal {
    /// Any process.
    #[default]
    Any,
    /// Material removal required (machined).
    Required,
    /// Material removal not allowed.
    Prohibited,
}

/// Weld symbols of ISO 2553 drawn on the reference line.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum WeldKind {
    #[default]
    Fillet,
    SquareButt,
    SingleV,
    SingleBevel,
    Spot,
}

/// A symbol written on a view.
#[derive(Clone, Debug, PartialEq)]
pub enum SymbolKind {
    /// Surface texture: its Ra (µm) and how it is to be made.
    Roughness { ra: f64, removal: Removal },
    /// A weld: its kind and size (the leg or throat, mm), on the other side of the joint
    /// (the symbol under the reference line), all round.
    Weld {
        kind: WeldKind,
        size: f64,
        other_side: bool,
        all_around: bool,
    },
}

/// A symbol on a view: which view, where its leader points (shares of the view's width and
/// height), and what it is.
#[derive(Clone, Debug, PartialEq)]
pub struct Symbol {
    pub view: String,
    pub at: [f64; 2],
    pub kind: SymbolKind,
}

struct Frame {
    dir: Vec3,
    right: Vec3,
    up: Vec3,
}

impl Frame {
    fn new(spec: &ViewSpec) -> Frame {
        let dir = spec.dir * (1.0 / spec.dir.length());
        let right = dir.cross(spec.up);
        let right = right * (1.0 / right.length());
        Frame {
            dir,
            right,
            up: right.cross(dir),
        }
    }
    /// Sheet position and depth (larger is farther from the viewer).
    fn map(&self, p: Vec3) -> ([f64; 2], f64) {
        ([p.dot(self.right), p.dot(self.up)], p.dot(self.dir))
    }
}

/// Triangles in view coordinates, binned on a grid for the visibility queries.
struct Occluders {
    tris: Vec<[([f64; 2], f64); 3]>,
    lo: [f64; 2],
    cell: f64,
    n: usize,
    bins: Vec<Vec<u32>>,
}

impl Occluders {
    fn new(tris: Vec<[([f64; 2], f64); 3]>, lo: [f64; 2], hi: [f64; 2]) -> Occluders {
        let n = 192;
        let cell = ((hi[0] - lo[0]).max(hi[1] - lo[1]) / n as f64).max(1e-12);
        let mut bins = vec![Vec::new(); n * n];
        let idx = |v: f64, o: f64| (((v - o) / cell).floor().max(0.0) as usize).min(n - 1);
        for (t, tri) in tris.iter().enumerate() {
            let (mut a, mut b) = ([f64::MAX; 2], [f64::MIN; 2]);
            for (p, _) in tri {
                a = [a[0].min(p[0]), a[1].min(p[1])];
                b = [b[0].max(p[0]), b[1].max(p[1])];
            }
            for i in idx(a[0], lo[0])..=idx(b[0], lo[0]) {
                for j in idx(a[1], lo[1])..=idx(b[1], lo[1]) {
                    bins[j * n + i].push(t as u32);
                }
            }
        }
        Occluders {
            tris,
            lo,
            cell,
            n,
            bins,
        }
    }

    /// Whether a triangle lies in front of the point `q` at depth `d` (by more than `eps`).
    fn hides(&self, q: [f64; 2], d: f64, eps: f64) -> bool {
        let (i, j) = (
            ((q[0] - self.lo[0]) / self.cell).floor(),
            ((q[1] - self.lo[1]) / self.cell).floor(),
        );
        // points on the far border of the view fall just past the last cell
        let top = self.n as f64;
        if i < -1.0 || j < -1.0 || i > top || j > top {
            return false;
        }
        let (i, j) = (
            i.clamp(0.0, top - 1.0) as usize,
            j.clamp(0.0, top - 1.0) as usize,
        );
        let bin = &self.bins[j * self.n + i];
        bin.iter().any(|&t| {
            let [(a, da), (b, db), (c, dc)] = self.tris[t as usize];
            let det = (b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1]);
            if det.abs() < 1e-300 {
                return false;
            }
            let u = ((q[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (q[1] - a[1])) / det;
            let v = ((b[0] - a[0]) * (q[1] - a[1]) - (q[0] - a[0]) * (b[1] - a[1])) / det;
            // borders count: a line behind a face's edge is hidden (the depth test keeps the
            // face's own edges visible)
            let m = 1e-9;
            if u < -m || v < -m || u + v > 1.0 + m {
                return false;
            }
            da + (db - da) * u + (dc - da) * v < d - eps
        })
    }
}

/// Silhouette segments of a mesh seen along `dir`: smooth mesh edges between a front and a
/// back facing triangle (sharp edges are model edges already).
pub fn mesh_silhouettes(mesh: &TriMesh, dir: Vec3, weld: f64) -> Vec<[Vec3; 2]> {
    let key = |p: Vec3| {
        [
            (p.x / weld).round() as i64,
            (p.y / weld).round() as i64,
            (p.z / weld).round() as i64,
        ]
    };
    let mut ids: HashMap<[i64; 3], usize> = HashMap::new();
    let vid: Vec<usize> = mesh
        .vertices
        .iter()
        .map(|p| {
            let n = ids.len();
            *ids.entry(key(*p)).or_insert(n)
        })
        .collect();
    let normal = |t: usize| {
        let [a, b, c] = mesh.triangle_vertices(t);
        let n = (b - a).cross(c - a);
        let l = n.length();
        (l > 0.0).then(|| n * (1.0 / l))
    };
    let mut edges: HashMap<(usize, usize), (Vec<usize>, [Vec3; 2])> = HashMap::new();
    for (t, tri) in mesh.triangles.iter().enumerate() {
        for k in 0..3 {
            let (i, j) = (tri[k] as usize, tri[(k + 1) % 3] as usize);
            let (a, b) = (vid[i], vid[j]);
            if a == b {
                continue;
            }
            let e = edges
                .entry((a.min(b), a.max(b)))
                .or_insert((Vec::new(), [mesh.vertices[i], mesh.vertices[j]]));
            e.0.push(t);
        }
    }
    let smooth = 30f64.to_radians().cos();
    edges
        .into_values()
        .filter_map(|(ts, seg)| {
            let [t1, t2] = ts[..] else { return None };
            let (n1, n2) = (normal(t1)?, normal(t2)?);
            let (f1, f2) = (n1.dot(dir), n2.dot(dir));
            (n1.dot(n2) > smooth && (f1 < 0.0) != (f2 < 0.0)).then_some(seg)
        })
        .collect()
}

/// Distance from `q` to the segment `a`–`b`.
fn seg_dist(q: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let l2 = dx * dx + dy * dy;
    let t = if l2 > 0.0 {
        (((q[0] - a[0]) * dx + (q[1] - a[1]) * dy) / l2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (q[0] - a[0] - t * dx).hypot(q[1] - a[1] - t * dy)
}

/// Lines drawn twice are drawn once: visible lines first, then hidden ones; a line lying along
/// lines already kept is dropped (so hidden lines behind visible ones disappear too).
fn dedupe(lines: &mut Vec<Line>, tol: f64, cell: f64) {
    let key = |p: [f64; 2]| [(p[0] / cell).floor() as i64, (p[1] / cell).floor() as i64];
    let mut sorted = std::mem::take(lines);
    sorted.sort_by_key(|l| l.kind != Kind::Visible);
    let mut grid: HashMap<[i64; 2], Vec<usize>> = HashMap::new();
    for l in sorted {
        let on_kept = |q: [f64; 2], kept: &[Line]| {
            let k = key(q);
            (-1..=1).any(|dx| {
                (-1..=1).any(|dy| {
                    grid.get(&[k[0] + dx, k[1] + dy])
                        .is_some_and(|v| v.iter().any(|&i| seg_dist(q, kept[i].a, kept[i].b) < tol))
                })
            })
        };
        let probes = [l.a, l.b, [(l.a[0] + l.b[0]) * 0.5, (l.a[1] + l.b[1]) * 0.5]];
        if probes.iter().all(|q| on_kept(*q, lines)) {
            continue;
        }
        let (ka, kb) = (key(l.a), key(l.b));
        for x in ka[0].min(kb[0])..=ka[0].max(kb[0]) {
            for y in ka[1].min(kb[1])..=ka[1].max(kb[1]) {
                grid.entry([x, y]).or_default().push(lines.len());
            }
        }
        lines.push(l);
    }
}

/// The part of `mesh` at or behind the plane `p · dir = depth` (as loose triangles).
fn behind(mesh: &TriMesh, dir: Vec3, depth: f64) -> TriMesh {
    let mut out = TriMesh::default();
    let mut push = |a: Vec3, b: Vec3, c: Vec3| {
        let n = out.vertices.len() as u32;
        out.vertices.extend([a, b, c]);
        out.triangles.push([n, n + 1, n + 2]);
    };
    for t in 0..mesh.triangles.len() {
        let v = mesh.triangle_vertices(t);
        let d = v.map(|p| p.dot(dir) - depth);
        let kept = d.iter().filter(|x| **x >= 0.0).count();
        if kept == 3 {
            push(v[0], v[1], v[2]);
        } else if kept > 0 {
            // start at a corner whose predecessor lies on the other side
            let i = (0..3)
                .find(|&i| (d[i] >= 0.0) != (d[(i + 2) % 3] >= 0.0) && d[i] >= 0.0)
                .unwrap_or(0);
            let (a, b, c) = (i, (i + 1) % 3, (i + 2) % 3);
            let cut = |p: usize, q: usize| v[p] + (v[q] - v[p]) * (d[p] / (d[p] - d[q]));
            if kept == 1 {
                push(v[a], cut(a, b), cut(a, c));
            } else {
                // a and b behind, c in front
                let (pb, pa) = (cut(b, c), cut(a, c));
                push(v[a], v[b], pb);
                push(v[a], pb, pa);
            }
        }
    }
    out
}

/// The closed outlines of the section of `mesh` at `p · dir = depth`. Along a seam, where the
/// corners lie on the plane but for their last digits, chains can stay open: then a hair
/// beside it.
fn closed_loops(mesh: &TriMesh, dir: Vec3, depth: f64) -> Vec<Vec<Vec3>> {
    let closed = |l: &Vec<Vec3>| (l[0] - l[l.len() - 1]).length() < 1e-9;
    let mut here = mesh.section_loops(dir, depth, |p| p);
    if !here.iter().all(closed) {
        let size = mesh.bounds().map_or(0.0, |(lo, hi)| (hi - lo).length());
        for d in [1e-5, -1e-5] {
            let beside = mesh.section_loops(dir, depth + d * size, |p| p);
            if !beside.is_empty() && beside.iter().all(closed) {
                return beside;
            }
        }
        here.retain(closed);
    }
    here
}

/// Whether `q` lies within the outlines `loops` (holes among them: an odd number round it).
pub(crate) fn inside(loops: &[Vec<[f64; 2]>], q: [f64; 2]) -> bool {
    let mut odd = false;
    for l in loops {
        for w in l.windows(2) {
            let (a, b) = (w[0], w[1]);
            if (a[1] > q[1]) != (b[1] > q[1])
                && q[0] < a[0] + (b[0] - a[0]) * (q[1] - a[1]) / (b[1] - a[1])
            {
                odd = !odd;
            }
        }
    }
    odd
}

/// One view of the bodies: model edges and silhouettes, each piece visible or hidden.
pub fn view(bodies: &[Body], spec: &ViewSpec) -> View {
    project(bodies, spec, None)
}

/// Where a section cuts: planes square to the view, each on a piece of the cutting line.
#[derive(Clone, Debug)]
pub struct CutSpec {
    pub spec: ViewSpec,
    /// The direction along the cutting line (square to `spec.dir`).
    pub across: Vec3,
    /// The planes: from and to along `across`, and the depth along `spec.dir`; minus infinity
    /// where all is seen as it is. Where there is none nothing is seen.
    pub bands: Vec<(f64, f64, f64)>,
    /// The bodies turned first, for the arm of an aligned section past its bend.
    pub turn: Option<Turn>,
}

impl CutSpec {
    /// The planes as the view keeps them.
    pub fn planes(&self) -> Vec<CutPlane> {
        self.bands
            .iter()
            .filter(|b| b.2.is_finite())
            .map(|&(from, to, depth)| CutPlane {
                across: self.across,
                span: [from, to],
                depth,
                turn: self.turn,
            })
            .collect()
    }
}

/// A plane a section view was cut by.
#[derive(Clone, Copy, Debug)]
pub struct CutPlane {
    /// The direction along the cutting line and the piece of it the plane stands on.
    pub across: Vec3,
    pub span: [f64; 2],
    /// Where along the view direction it stands.
    pub depth: f64,
    /// The bodies were turned first.
    pub turn: Option<Turn>,
}

/// A turn by `angle` radians about the axis along `axis` (length 1) through `at`.
#[derive(Clone, Copy, Debug)]
pub struct Turn {
    pub at: Vec3,
    pub axis: Vec3,
    pub angle: f64,
}

impl Turn {
    pub(crate) fn point(&self, p: Vec3) -> Vec3 {
        let (s, c) = self.angle.sin_cos();
        let (z, v) = (self.axis, p - self.at);
        self.at + v * c + z.cross(v) * s + z * (z.dot(v) * (1.0 - c))
    }
}

/// The section view of triangles: the planes standing each on its band. The steps between
/// them are not drawn, as stepped sections are.
pub fn cut_view(bodies: &[Body], cut: &CutSpec) -> View {
    let Some(turn) = &cut.turn else {
        return project(bodies, &cut.spec, Some(cut));
    };
    let meshes: Vec<TriMesh> = bodies
        .iter()
        .map(|b| TriMesh {
            vertices: b.mesh.vertices.iter().map(|v| turn.point(*v)).collect(),
            normals: Vec::new(),
            triangles: b.mesh.triangles.clone(),
        })
        .collect();
    let edges: Vec<Vec<Vec<Vec3>>> = bodies
        .iter()
        .map(|b| {
            b.edges
                .iter()
                .map(|e| e.iter().map(|v| turn.point(*v)).collect())
                .collect()
        })
        .collect();
    let turned: Vec<Body> = meshes
        .iter()
        .zip(&edges)
        .map(|(mesh, edges)| Body { mesh, edges })
        .collect();
    project(&turned, &cut.spec, Some(cut))
}

/// Take out the lines where the cutting plane goes over to the next, at `at` along `across`,
/// with cut faces on both sides: the steps and the bend of a section are not drawn.
pub fn without_steps(v: &mut View, across: Vec3, at: &[f64]) {
    let along = [across.dot(v.right), across.dot(v.up)];
    let size = (v.max[0] - v.min[0]).max(v.max[1] - v.min[1]).max(1e-9);
    let regions = std::mem::take(&mut v.regions);
    v.lines.retain(|l| {
        let t = |p: [f64; 2]| p[0] * along[0] + p[1] * along[1];
        let on = at
            .iter()
            .any(|s| (t(l.a) - s).abs() < 1e-6 * size && (t(l.b) - s).abs() < 1e-6 * size);
        let beside = |d: f64| {
            let p = [
                0.5 * (l.a[0] + l.b[0]) + along[0] * d,
                0.5 * (l.a[1] + l.b[1]) + along[1] * d,
            ];
            regions.iter().any(|loops| inside(loops, p))
        };
        !(on && beside(1e-3 * size) && beside(-1e-3 * size))
    });
    v.regions = regions;
}

/// Take out the lines at `at` along `across`, where a half section ends: its middle line stands
/// there. Those of `outside`, the same view with nothing cut, are edges of the bodies and stay.
pub fn without_middle(v: &mut View, across: Vec3, at: f64, outside: Option<&View>) {
    let along = [across.dot(v.right), across.dot(v.up)];
    let size = (v.max[0] - v.min[0]).max(v.max[1] - v.min[1]).max(1e-9);
    let on = |l: &Line| {
        let t = |p: [f64; 2]| p[0] * along[0] + p[1] * along[1];
        (t(l.a) - at).abs() < 1e-6 * size && (t(l.b) - at).abs() < 1e-6 * size
    };
    v.lines.retain(|l| !on(l));
    if let Some(o) = outside {
        let edges = o.lines.iter().filter(|l| l.kind == Kind::Visible && on(l));
        v.lines.extend(edges.cloned());
    }
    v.middle = Some((along, at));
}

/// The two arms of an aligned section as one view: lines together, each body's cut faces
/// together.
fn joined(near: View, far: View) -> View {
    let mut v = near;
    if v.lines.is_empty() && v.arcs.is_empty() {
        return far;
    }
    if far.lines.is_empty() && far.arcs.is_empty() {
        return v;
    }
    v.lines.extend(far.lines);
    v.arcs.extend(far.arcs);
    if v.regions.len() == far.regions.len() {
        for (a, b) in v.regions.iter_mut().zip(far.regions) {
            a.extend(b);
        }
    } else {
        v.regions.extend(far.regions);
    }
    v.planes.extend(far.planes);
    v.min = [v.min[0].min(far.min[0]), v.min[1].min(far.min[1])];
    v.max = [v.max[0].max(far.max[0]), v.max[1].max(far.max[1])];
    v
}

impl CutSpec {
    /// The depth of the plane at the point `p`.
    fn depth_at(&self, p: Vec3) -> f64 {
        let t = p.dot(self.across);
        self.bands
            .iter()
            .find(|b| t >= b.0 && t <= b.1)
            .or(self.bands.last())
            .map_or(0.0, |b| b.2)
    }
}

/// The piece of the segment `a b` on the side `p · n ≥ d` of a plane.
fn clip_segment(a: Vec3, b: Vec3, n: Vec3, d: f64) -> Option<(Vec3, Vec3)> {
    let (da, db) = (a.dot(n) - d, b.dot(n) - d);
    if da < 0.0 && db < 0.0 {
        return None;
    }
    let at = |t: f64| a + (b - a) * t;
    let (mut p, mut q) = (a, b);
    if da < 0.0 {
        p = at(da / (da - db));
    }
    if db < 0.0 {
        q = at(da / (da - db));
    }
    Some((p, q))
}

/// The closed polygon `poly` (first point repeated last) clipped to the side `f(p) ≥ 0` of a
/// line (Sutherland–Hodgman), closed again; empty when nothing is left.
fn clip_polygon(poly: &[Vec3], f: impl Fn(Vec3) -> f64) -> Vec<Vec3> {
    let pts = &poly[..poly.len().saturating_sub(1)];
    let mut out = Vec::new();
    for i in 0..pts.len() {
        let (p, q) = (pts[i], pts[(i + 1) % pts.len()]);
        let (fp, fq) = (f(p), f(q));
        if fp >= 0.0 {
            out.push(p);
        }
        if (fp >= 0.0) != (fq >= 0.0) {
            out.push(p + (q - p) * (fp / (fp - fq)));
        }
    }
    if out.len() < 3 {
        return Vec::new();
    }
    out.push(out[0]);
    out
}

fn project(bodies: &[Body], spec: &ViewSpec, cut: Option<&CutSpec>) -> View {
    let fr = Frame::new(spec);
    // a section: the meshes and edges behind the plane, and what the plane cuts
    let cut_meshes: Vec<TriMesh>;
    let cut_edges: Vec<Vec<Vec<Vec3>>>;
    let mut regions: Vec<Vec<Vec<[f64; 2]>>> = Vec::new();
    let held: Vec<Body>;
    let bodies: &[Body] = match cut {
        None => bodies,
        Some(cut) => {
            // each band's slab of each body, what stands before its plane taken away
            let slab = |mesh: &TriMesh, &(lo, hi, depth): &(f64, f64, f64)| {
                let mut m = mesh.clone();
                if lo.is_finite() {
                    m = behind(&m, cut.across, lo);
                }
                if hi.is_finite() {
                    m = behind(&m, -cut.across, -hi);
                }
                match depth.is_finite() {
                    true => behind(&m, fr.dir, depth),
                    false => m,
                }
            };
            cut_meshes = bodies
                .iter()
                .map(|b| {
                    let mut all = TriMesh::default();
                    for band in &cut.bands {
                        all.append(&slab(b.mesh, band));
                    }
                    all
                })
                .collect();
            cut_edges = bodies
                .iter()
                .map(|b| {
                    let mut out = Vec::new();
                    for poly in b.edges {
                        for w in poly.windows(2) {
                            for &(lo, hi, depth) in &cut.bands {
                                let mut seg = Some((w[0], w[1]));
                                if lo.is_finite() {
                                    seg = seg.and_then(|(a, c)| clip_segment(a, c, cut.across, lo));
                                }
                                if hi.is_finite() {
                                    seg =
                                        seg.and_then(|(a, c)| clip_segment(a, c, -cut.across, -hi));
                                }
                                if depth.is_finite() {
                                    seg = seg.and_then(|(a, c)| clip_segment(a, c, fr.dir, depth));
                                }
                                if let Some((a, c)) = seg {
                                    out.push(vec![a, c]);
                                }
                            }
                        }
                    }
                    out
                })
                .collect();
            for b in bodies {
                let mut loops: Vec<Vec<[f64; 2]>> = Vec::new();
                for &(lo, hi, depth) in cut.bands.iter().filter(|b| b.2.is_finite()) {
                    for l in closed_loops(b.mesh, fr.dir, depth) {
                        if l.len() <= 3 {
                            continue;
                        }
                        // the band's piece of it
                        let mut l = l;
                        if lo.is_finite() {
                            l = clip_polygon(&l, |p| p.dot(cut.across) - lo);
                        }
                        if hi.is_finite() && !l.is_empty() {
                            l = clip_polygon(&l, |p| hi - p.dot(cut.across));
                        }
                        if l.len() > 3 {
                            loops.push(l.into_iter().map(|p| fr.map(p).0).collect());
                        }
                    }
                }
                // (a body the planes miss has none, so that each stays the body's)
                regions.push(loops);
            }
            held = cut_meshes
                .iter()
                .zip(&cut_edges)
                .map(|(mesh, edges)| Body { mesh, edges })
                .collect();
            &held
        }
    };
    let (mut lo, mut hi) = ([f64::MAX; 2], [f64::MIN; 2]);
    let mut tris = Vec::new();
    let (mut zlo, mut zhi) = (f64::MAX, f64::MIN);
    for b in bodies {
        for t in 0..b.mesh.triangles.len() {
            let tri = b.mesh.triangle_vertices(t).map(|p| fr.map(p));
            for (p, d) in &tri {
                lo = [lo[0].min(p[0]), lo[1].min(p[1])];
                hi = [hi[0].max(p[0]), hi[1].max(p[1])];
                zlo = zlo.min(*d);
                zhi = zhi.max(*d);
            }
            tris.push(tri);
        }
    }
    if tris.is_empty() {
        return View {
            name: spec.name.into(),
            right: fr.right,
            up: fr.up,
            dir: fr.dir,
            ..View::default()
        };
    }
    let size = (hi[0] - lo[0]).max(hi[1] - lo[1]).max(zhi - zlo).max(1e-9);
    let occ = Occluders::new(tris, lo, hi);
    let eps = size * 2e-3;
    let step = size / 400.0;
    let mut lines = Vec::new();
    let mut add = |a: Vec3, b: Vec3| {
        nurbix_nurbs::work::checkpoint();
        let n = (((b - a).length() / step).ceil() as usize).clamp(1, 400);
        let mut run: Option<([f64; 2], bool)> = None;
        let mut last = fr.map(a).0;
        for i in 0..n {
            let (p, q) = (
                a + (b - a) * (i as f64 / n as f64),
                a + (b - a) * ((i + 1) as f64 / n as f64),
            );
            let (m, dm) = fr.map((p + q) * 0.5);
            // behind a cut face is hidden too
            let hidden = occ.hides(m, dm, eps)
                || cut.is_some_and(|c| {
                    dm > c.depth_at((p + q) * 0.5) + eps && regions.iter().any(|r| inside(r, m))
                });
            let (pp, qq) = (fr.map(p).0, fr.map(q).0);
            match run {
                Some((start, h)) if h == hidden => {
                    last = qq;
                    run = Some((start, h));
                }
                Some((start, h)) => {
                    lines.push(Line {
                        a: start,
                        b: last,
                        kind: if h { Kind::Hidden } else { Kind::Visible },
                    });
                    run = Some((pp, hidden));
                    last = qq;
                }
                None => {
                    run = Some((pp, hidden));
                    last = qq;
                }
            }
        }
        if let Some((start, h)) = run {
            lines.push(Line {
                a: start,
                b: last,
                kind: if h { Kind::Hidden } else { Kind::Visible },
            });
        }
    };
    for b in bodies {
        for poly in b.edges {
            for w in poly.windows(2) {
                add(w[0], w[1]);
            }
        }
        for [a, c] in mesh_silhouettes(b.mesh, fr.dir, size * 1e-7) {
            add(a, c);
        }
    }
    if cut.is_some() {
        lines.retain(|l| l.kind == Kind::Visible);
        for l in regions.iter().flatten() {
            for w in l.windows(2) {
                lines.push(Line {
                    a: w[0],
                    b: w[1],
                    kind: Kind::Visible,
                });
            }
        }
    }
    // pieces seen end-on (along the view) are points
    lines.retain(|l| (l.a[0] - l.b[0]).hypot(l.a[1] - l.b[1]) > size * 1e-9);
    dedupe(&mut lines, size * 1e-5, step);
    View {
        name: spec.name.into(),
        lines,
        arcs: Vec::new(),
        min: lo,
        max: hi,
        right: fr.right,
        up: fr.up,
        dir: fr.dir,
        regions,
        planes: cut.map_or_else(Vec::new, CutSpec::planes),
        round: None,
        breaks: Vec::new(),
        opened: Vec::new(),
        refused: false,
        middle: None,
        ghost: Ghost::default(),
        scaled: Scaled::Sheet,
    }
}

/// The piece of the segment from `a` to `b` within the circle of radius `r` about `c`.
fn inside_circle(a: [f64; 2], b: [f64; 2], c: [f64; 2], r: f64) -> Option<([f64; 2], [f64; 2])> {
    // the piece of a + t (b - a) inside the circle
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let (fx, fy) = (a[0] - c[0], a[1] - c[1]);
    let (qa, qb, qc) = (
        dx * dx + dy * dy,
        2.0 * (fx * dx + fy * dy),
        fx * fx + fy * fy - r * r,
    );
    let disc = qb * qb - 4.0 * qa * qc;
    if qa <= 0.0 || disc <= 0.0 {
        return None;
    }
    let root = disc.sqrt();
    let (t0, t1) = (
        ((-qb - root) / (2.0 * qa)).max(0.0),
        ((-qb + root) / (2.0 * qa)).min(1.0),
    );
    let at = |t: f64| [a[0] + dx * t, a[1] + dy * t];
    (t1 > t0).then(|| (at(t0), at(t1)))
}

/// The part of `parent` within the circle of `radius` about `centre` (in the view's own
/// coordinates), as a view named `name`.
pub fn detail_view(parent: &View, centre: [f64; 2], radius: f64, name: &str) -> View {
    let lines = parent
        .lines
        .iter()
        .filter_map(|l| {
            let (a, b) = inside_circle(l.a, l.b, centre, radius)?;
            Some(Line { a, b, kind: l.kind })
        })
        .collect();
    let mut arcs = Vec::new();
    for a in &parent.arcs {
        for (lo, hi) in arc_inside_circle(a, centre, radius) {
            arcs.push(CircArc {
                a0: lo,
                a1: hi,
                ..a.clone()
            });
        }
    }
    View {
        name: name.into(),
        lines,
        arcs,
        min: [centre[0] - radius, centre[1] - radius],
        max: [centre[0] + radius, centre[1] + radius],
        right: parent.right,
        up: parent.up,
        dir: parent.dir,
        regions: parent.regions.clone(),
        planes: parent.planes.clone(),
        round: Some((centre, radius)),
        breaks: Vec::new(),
        opened: parent.opened.clone(),
        refused: parent.refused,
        middle: parent.middle,
        ghost: Ghost::default(),
        scaled: Scaled::Sheet,
    }
}

/// `parent` with the band of it between `from` and `to` along its x taken out and the part
/// right of the band moved left to stand `gap` from the rest, as a view named `name`: a long
/// part drawn shorter. Its `breaks` record the gap and the length taken out.
pub fn broken_view(parent: &View, from: f64, to: f64, gap: f64, name: &str) -> View {
    let (from, to) = (from.min(to), from.max(to));
    let shift = to - from - gap;
    let mut lines = Vec::new();
    let mut piece = |a: [f64; 2], b: [f64; 2], kind: Kind| {
        // the parts left of `from` and right of `to`
        let x_at = |x: f64| {
            let t = (x - a[0]) / (b[0] - a[0]);
            [x, a[1] + (b[1] - a[1]) * t]
        };
        let (l, r) = if a[0] <= b[0] { (a, b) } else { (b, a) };
        if l[0] < from {
            let end = if r[0] <= from { r } else { x_at(from) };
            lines.push(Line { a: l, b: end, kind });
        }
        if r[0] > to {
            let start = if l[0] >= to { l } else { x_at(to) };
            lines.push(Line {
                a: [start[0] - shift, start[1]],
                b: [r[0] - shift, r[1]],
                kind,
            });
        }
    };
    for l in &parent.lines {
        piece(l.a, l.b, l.kind);
    }
    let mut arcs = Vec::new();
    for a in &parent.arcs {
        let (lo, hi) = a.bounds();
        if hi[0] <= from {
            arcs.push(a.clone());
        } else if lo[0] >= to {
            arcs.push(CircArc {
                c: [a.c[0] - shift, a.c[1]],
                ..a.clone()
            });
        } else if !(lo[0] >= from && hi[0] <= to) {
            // across an edge of the band: as chords, cut there
            let size = (parent.max[0] - parent.min[0]).max(parent.max[1] - parent.min[1]);
            let pts = a.polyline(size * 1e-4);
            for w in pts.windows(2) {
                piece(w[0], w[1], a.kind);
            }
        }
    }
    View {
        name: name.into(),
        lines,
        arcs,
        min: parent.min,
        max: [parent.max[0] - shift, parent.max[1]],
        right: parent.right,
        up: parent.up,
        dir: parent.dir,
        regions: Vec::new(),
        planes: Vec::new(),
        round: None,
        breaks: vec![[from, from + gap, shift]],
        opened: Vec::new(),
        refused: false,
        middle: None,
        ghost: Ghost::default(),
        scaled: Scaled::Sheet,
    }
}

/// The angle ranges of the arc `a` that lie within the circle of `radius` about `centre`.
fn arc_inside_circle(a: &CircArc, centre: [f64; 2], radius: f64) -> Vec<(f64, f64)> {
    use std::f64::consts::TAU;
    let (dx, dy) = (centre[0] - a.c[0], centre[1] - a.c[1]);
    let d = dx.hypot(dy);
    let inside = |t: f64| {
        let p = a.point(t);
        (p[0] - centre[0]).hypot(p[1] - centre[1]) < radius
    };
    let k = if d > 1e-12 && a.r > 0.0 {
        (d * d + a.r * a.r - radius * radius) / (2.0 * d * a.r)
    } else {
        2.0
    };
    if k.abs() >= 1.0 {
        // wholly in or wholly out
        return if inside(0.5 * (a.a0 + a.a1)) {
            vec![(a.a0, a.a1)]
        } else {
            Vec::new()
        };
    }
    // inside about the direction towards the centre, `alpha` either way
    let (phi, alpha) = (dy.atan2(dx), k.acos());
    let mut out = Vec::new();
    let start = ((a.a0 - (phi + alpha)) / TAU).floor() as i64 - 1;
    for n in start..start + 4 {
        let (lo, hi) = (phi - alpha + n as f64 * TAU, phi + alpha + n as f64 * TAU);
        let (lo, hi) = (lo.max(a.a0), hi.min(a.a1));
        if hi > lo + 1e-12 {
            out.push((lo, hi));
        }
    }
    out
}

/// A drawing sheet in millimetres (origin at the lower left corner).
#[derive(Clone, Debug, Default)]
pub struct Sheet {
    pub width: f64,
    pub height: f64,
    pub lines: Vec<Line>,
    /// The views' arcs.
    pub arcs: Vec<CircArc>,
    pub texts: Vec<Text>,
    /// Filled triangles: arrowheads and datum triangles.
    pub solids: Vec<[[f64; 2]; 3]>,
    /// Sheet millimetres per model unit.
    pub scale: f64,
    /// What can be changed by hand: dimensions and callouts, each with what it draws.
    pub items: Vec<Item>,
    /// Where each view's own lines lie on the sheet.
    pub frames: Vec<ViewBox>,
    /// The changes made by hand to the view being drawn (see [`Edit`]).
    pub(crate) edits: Vec<Edit>,
    /// The views do not fit the paper at the scale asked for.
    pub overfull: bool,
    /// Room of the view being drawn that the dimensions' values keep clear of.
    pub(crate) clear: Vec<[f64; 4]>,
    /// How much of the dimensions was left out for want of room: 1 those of steps, 2 the places
    /// too, 3 all but the overall sizes.
    pub(crate) left_out: usize,
    /// The room of the title block and the tables.
    pub(crate) rooms: Vec<[f64; 4]>,
    /// What it says of the part (see [`check`]).
    pub(crate) gives: check::Gives,
}

/// A dimension or a callout of a view: what it draws on the sheet, as ranges of the sheet's
/// lines, texts and solids (empty when hidden).
#[derive(Clone, Debug, PartialEq)]
pub struct Item {
    /// The name of its view.
    pub view: String,
    /// What names it within its view, the same from one layout to the next: its kind, what
    /// it says and which of those saying the same it is (`H40#0`, `V12.5#1`, `CØ8 THRU#0`).
    pub key: String,
    /// A dimension along sheet y: it moves along x (the others along y).
    pub vertical: bool,
    /// A dimension (its line can be moved); else a callout.
    pub movable: bool,
    /// A dimension placed by hand: which of the sheet's.
    pub placed: Option<usize>,
    pub lines: [usize; 2],
    pub texts: [usize; 2],
    pub solids: [usize; 2],
    /// Given to the model's faces (see [`Given`]).
    pub given: Option<GivenItem>,
}

/// One of those given to the model's faces as it stands on its view.
#[derive(Clone, Debug, PartialEq)]
pub struct GivenItem {
    pub key: String,
    /// Where it stands (see [`gdt::Block::place`]).
    pub place: [f64; 3],
    /// The box of what is written, without the leader.
    pub area: [f64; 4],
}

/// The box of a view's own lines on the sheet.
#[derive(Clone, Debug, PartialEq)]
pub struct ViewBox {
    pub name: String,
    pub min: [f64; 2],
    pub max: [f64; 2],
}

/// A change made by hand to an item of a view: hidden, or its dimension line moved by
/// `shift` sheet millimetres (along sheet y; along x for a vertical dimension).
#[derive(Clone, Debug, PartialEq)]
pub struct Edit {
    pub view: String,
    pub key: String,
    pub hidden: bool,
    pub shift: f64,
}

/// The fields of the title block besides the scale and the tolerances.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TitleBlock {
    /// Written instead of the file's name when not empty.
    pub title: String,
    pub drawn_by: String,
    pub date: String,
    pub material: String,
    pub number: String,
    pub revision: String,
    /// Who approved it, and when.
    pub approved: String,
}

/// "1:2", "5:1" and the like.
pub fn scale_label(s: f64) -> String {
    if s >= 1.0 {
        format!("{}:1", fmt_num(s))
    } else {
        format!("1:{}", fmt_num(1.0 / s))
    }
}

fn fmt_num(v: f64) -> String {
    let r = (v * 100.0).round() / 100.0;
    if r.fract().abs() < 1e-9 {
        format!("{}", r as i64)
    } else {
        format!("{r}")
    }
}

/// The views laid out first-angle on an A3 sheet at the largest standard scale that fits,
/// with the overall dimensions, a border and a title block.
pub fn layout(views: &[View], title: &str) -> Sheet {
    layout_annotated(views, &Annotations::default(), title)
}

fn esc(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
}

/// The sheet as SVG (millimetre units).
pub fn to_svg(sheet: &Sheet) -> String {
    let (w, h) = (sheet.width, sheet.height);
    let mut s = format!(
        "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"{w}mm\" height=\"{h}mm\" viewBox=\"0 0 {w} {h}\">\n\
         <rect width=\"{w}\" height=\"{h}\" fill=\"white\"/>\n"
    );
    let y = |v: f64| h - v;
    for (kind, style) in [
        (Kind::Thin, "stroke=\"#333\" stroke-width=\"0.18\""),
        (
            Kind::Hidden,
            "stroke=\"#555\" stroke-width=\"0.25\" stroke-dasharray=\"1.5 1\"",
        ),
        (
            Kind::Center,
            "stroke=\"#333\" stroke-width=\"0.18\" stroke-dasharray=\"6 1 0.6 1\"",
        ),
        (
            Kind::Phantom,
            "stroke=\"#333\" stroke-width=\"0.18\" stroke-dasharray=\"6 1 0.6 1 0.6 1\"",
        ),
        (
            Kind::Visible,
            "stroke=\"black\" stroke-width=\"0.5\" stroke-linecap=\"round\"",
        ),
    ] {
        let _ = writeln!(s, "<g fill=\"none\" {style}>");
        for (_, pts) in runs(sheet, kind) {
            if let [a, b] = pts[..] {
                let _ = writeln!(
                    s,
                    "<line x1=\"{:.3}\" y1=\"{:.3}\" x2=\"{:.3}\" y2=\"{:.3}\"/>",
                    a[0],
                    y(a[1]),
                    b[0],
                    y(b[1])
                );
                continue;
            }
            s.push_str("<polyline points=\"");
            for (i, p) in pts.iter().enumerate() {
                let gap = if i > 0 { " " } else { "" };
                let _ = write!(s, "{gap}{:.3},{:.3}", p[0], y(p[1]));
            }
            s.push_str("\"/>\n");
        }
        for a in sheet.arcs.iter().filter(|a| a.kind == kind) {
            if a.full() {
                let _ = writeln!(
                    s,
                    "<circle cx=\"{:.3}\" cy=\"{:.3}\" r=\"{:.3}\"/>",
                    a.c[0],
                    y(a.c[1]),
                    a.r
                );
                continue;
            }
            // counter-clockwise on the sheet is the positive way round with y down
            let (p, q) = (a.point(a.a0), a.point(a.a1));
            let large = u8::from(a.a1 - a.a0 > std::f64::consts::PI);
            let _ = writeln!(
                s,
                "<path d=\"M {:.3} {:.3} A {:.3} {:.3} 0 {large} 0 {:.3} {:.3}\"/>",
                p[0],
                y(p[1]),
                a.r,
                a.r,
                q[0],
                y(q[1])
            );
        }
        s.push_str("</g>\n");
    }
    if !sheet.solids.is_empty() {
        s.push_str("<g fill=\"#222\" stroke=\"none\">\n");
        for t in &sheet.solids {
            let _ = writeln!(
                s,
                "<polygon points=\"{:.3},{:.3} {:.3},{:.3} {:.3},{:.3}\"/>",
                t[0][0],
                y(t[0][1]),
                t[1][0],
                y(t[1][1]),
                t[2][0],
                y(t[2][1])
            );
        }
        s.push_str("</g>\n");
    }
    for t in &sheet.texts {
        let rotate = if t.angle != 0.0 {
            format!(
                " transform=\"rotate({} {:.3} {:.3})\"",
                -t.angle,
                t.at[0],
                y(t.at[1])
            )
        } else {
            String::new()
        };
        let _ =
            writeln!(
            s,
            "<text x=\"{:.3}\" y=\"{:.3}\" font-family=\"sans-serif\" font-size=\"{}\"{}{rotate}>{}</text>",
            t.at[0],
            y(t.at[1]),
            t.height,
            if t.centred { " text-anchor=\"middle\"" } else { "" },
            esc(&t.text)
        );
    }
    s.push_str("</svg>\n");
    s
}

/// How high the capitals of a text are for its height here, that of the font (DXF and DWG tell
/// that of the capitals).
const CAPITALS: f64 = 0.72;

/// A text as DXF and DWG have it: the diameter, plus-minus and degree signs as AutoCAD's codes,
/// any other letter outside ASCII by its number.
fn cad_text(says: &str) -> String {
    let mut text = String::new();
    for c in says.chars() {
        match c {
            'Ø' | '⌀' => text.push_str("%%c"),
            '±' => text.push_str("%%p"),
            '°' => text.push_str("%%d"),
            '×' => text.push('x'),
            '\u{2044}' => text.push('/'),
            c if c.is_ascii() => text.push(c),
            c => {
                let _ = write!(text, "\\U+{:04X}", c as u32);
            }
        }
    }
    text
}

/// The sheet as DXF (R12): layers VISIBLE, HIDDEN (dashed) and THIN, texts on TEXT.
pub fn to_dxf(sheet: &Sheet) -> String {
    let mut s = String::from(
        "0\nSECTION\n2\nHEADER\n9\n$INSUNITS\n70\n4\n0\nENDSEC\n\
         0\nSECTION\n2\nTABLES\n\
         0\nTABLE\n2\nLTYPE\n70\n4\n\
         0\nLTYPE\n2\nCONTINUOUS\n70\n0\n3\nSolid line\n72\n65\n73\n0\n40\n0.0\n\
         0\nLTYPE\n2\nHIDDEN\n70\n0\n3\nHidden __ __ __\n72\n65\n73\n2\n40\n2.5\n49\n1.5\n49\n-1.0\n\
         0\nLTYPE\n2\nCENTER\n70\n0\n3\nCenter ____ _ ____\n72\n65\n73\n4\n40\n8.6\n49\n6.0\n49\n-1.0\n49\n0.6\n49\n-1.0\n\
         0\nLTYPE\n2\nPHANTOM\n70\n0\n3\nPhantom ____ _ _ ____\n72\n65\n73\n6\n40\n10.2\n49\n6.0\n49\n-1.0\n49\n0.6\n49\n-1.0\n49\n0.6\n49\n-1.0\n\
         0\nENDTAB\n0\nTABLE\n2\nLAYER\n70\n6\n",
    );
    for (name, color, ltype) in [
        ("VISIBLE", 7, "CONTINUOUS"),
        ("HIDDEN", 8, "HIDDEN"),
        ("THIN", 9, "CONTINUOUS"),
        ("CENTER", 9, "CENTER"),
        ("PHANTOM", 9, "PHANTOM"),
        ("TEXT", 7, "CONTINUOUS"),
    ] {
        let _ = write!(s, "0\nLAYER\n2\n{name}\n70\n0\n62\n{color}\n6\n{ltype}\n");
    }
    s.push_str("0\nENDTAB\n0\nENDSEC\n0\nSECTION\n2\nENTITIES\n");
    for kind in Kind::ALL {
        let layer = kind.layer();
        for (_, p) in runs(sheet, kind) {
            if let [a, b] = p[..] {
                let _ = write!(
                    s,
                    "0\nLINE\n8\n{layer}\n10\n{:.4}\n20\n{:.4}\n30\n0.0\n11\n{:.4}\n21\n{:.4}\n31\n0.0\n",
                    a[0], a[1], b[0], b[1]
                );
                continue;
            }
            // a dashed curve as one polyline, its pattern going on over the corners
            let _ = write!(
                s,
                "0\nPOLYLINE\n8\n{layer}\n66\n1\n10\n0.0\n20\n0.0\n30\n0.0\n70\n128\n"
            );
            for q in p {
                let _ = write!(
                    s,
                    "0\nVERTEX\n8\n{layer}\n10\n{:.4}\n20\n{:.4}\n30\n0.0\n",
                    q[0], q[1]
                );
            }
            let _ = write!(s, "0\nSEQEND\n8\n{layer}\n");
        }
    }
    for a in &sheet.arcs {
        let layer = a.kind.layer();
        if a.full() {
            let _ = write!(
                s,
                "0\nCIRCLE\n8\n{layer}\n10\n{:.4}\n20\n{:.4}\n30\n0.0\n40\n{:.4}\n",
                a.c[0], a.c[1], a.r
            );
        } else {
            let _ = write!(
                s,
                "0\nARC\n8\n{layer}\n10\n{:.4}\n20\n{:.4}\n30\n0.0\n40\n{:.4}\n50\n{:.4}\n51\n{:.4}\n",
                a.c[0],
                a.c[1],
                a.r,
                a.a0.to_degrees().rem_euclid(360.0),
                a.a1.to_degrees().rem_euclid(360.0)
            );
        }
    }
    for t in &sheet.solids {
        let _ = write!(
            s,
            "0\nSOLID\n8\nTHIN\n10\n{:.4}\n20\n{:.4}\n30\n0.0\n11\n{:.4}\n21\n{:.4}\n31\n0.0\n12\n{:.4}\n22\n{:.4}\n32\n0.0\n13\n{:.4}\n23\n{:.4}\n33\n0.0\n",
            t[0][0], t[0][1], t[1][0], t[1][1], t[2][0], t[2][1], t[2][0], t[2][1]
        );
    }
    for t in &sheet.texts {
        let text = cad_text(&t.text);
        let _ = write!(
            s,
            "0\nTEXT\n8\nTEXT\n10\n{:.4}\n20\n{:.4}\n30\n0.0\n40\n{}\n1\n{}\n",
            t.at[0],
            t.at[1],
            fmt_num(CAPITALS * t.height),
            text
        );
        if t.angle != 0.0 {
            let _ = write!(s, "50\n{}\n", t.angle);
        }
        if t.centred {
            let _ = write!(
                s,
                "72\n1\n11\n{:.4}\n21\n{:.4}\n31\n0.0\n",
                t.at[0], t.at[1]
            );
        }
    }
    s.push_str("0\nENDSEC\n0\nEOF\n");
    s
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A box with its 12 edges.
    fn boxed(lo: Vec3, hi: Vec3) -> (TriMesh, Vec<Vec<Vec3>>) {
        let c = |i: usize| {
            Vec3::new(
                if i & 1 == 0 { lo.x } else { hi.x },
                if i & 2 == 0 { lo.y } else { hi.y },
                if i & 4 == 0 { lo.z } else { hi.z },
            )
        };
        let quads = [
            [0, 2, 3, 1],
            [4, 5, 7, 6],
            [0, 1, 5, 4],
            [2, 6, 7, 3],
            [0, 4, 6, 2],
            [1, 3, 7, 5],
        ];
        let mut m = TriMesh::default();
        for q in quads {
            let base = m.vertices.len() as u32;
            m.vertices.extend(q.iter().map(|&i| c(i)));
            m.triangles.push([base, base + 1, base + 2]);
            m.triangles.push([base, base + 2, base + 3]);
        }
        let mut edges = Vec::new();
        for i in 0..8usize {
            for bit in [1, 2, 4] {
                if i & bit == 0 {
                    edges.push(vec![c(i), c(i | bit)]);
                }
            }
        }
        (m, edges)
    }

    fn length(v: &View, kind: Kind) -> f64 {
        v.lines
            .iter()
            .filter(|l| l.kind == kind)
            .map(|l| (l.a[0] - l.b[0]).hypot(l.a[1] - l.b[1]))
            .sum()
    }

    #[test]
    fn arcs_reach_svg_dxf_and_pdf_and_a_detail_keeps_the_part_inside_it() {
        use std::f64::consts::{FRAC_PI_2, PI, TAU};
        let sheet = Sheet {
            width: 100.0,
            height: 100.0,
            arcs: vec![
                CircArc {
                    c: [50.0, 50.0],
                    r: 10.0,
                    a0: 0.0,
                    a1: FRAC_PI_2,
                    kind: Kind::Visible,
                },
                CircArc {
                    c: [20.0, 20.0],
                    r: 5.0,
                    a0: 0.0,
                    a1: TAU,
                    kind: Kind::Hidden,
                },
            ],
            ..Sheet::default()
        };
        let svg = to_svg(&sheet);
        // the quarter from (60, 50) to (50, 60): y flipped on the page
        assert!(
            svg.contains("M 60.000 50.000 A 10.000 10.000 0 0 0 50.000 40.000"),
            "{svg}"
        );
        assert!(svg.contains("<circle cx=\"20.000\" cy=\"80.000\" r=\"5.000\"/>"));
        let dxf = to_dxf(&sheet);
        assert!(dxf.contains("0\nARC\n8\nVISIBLE\n") && dxf.contains("50\n0.0000\n51\n90.0000\n"));
        assert!(dxf.contains("0\nCIRCLE\n8\nHIDDEN\n"));
        let pdf = String::from_utf8_lossy(&to_pdf(&sheet, "t")).to_string();
        assert!(pdf.len() > 100);
        // a detail round (10, 0) of radius 10 holds the part of a circle r 10 about the origin
        // within 60 degrees of its x axis
        let parent = View {
            name: "Front".into(),
            arcs: vec![CircArc {
                c: [0.0, 0.0],
                r: 10.0,
                a0: 0.0,
                a1: TAU,
                kind: Kind::Visible,
            }],
            ..View::default()
        };
        let d = detail_view(&parent, [10.0, 0.0], 10.0, "Detail B");
        let turned: f64 = d.arcs.iter().map(|a| a.a1 - a.a0).sum();
        assert!((turned - 2.0 * PI / 3.0).abs() < 1e-9, "{:?}", d.arcs);
    }

    #[test]
    fn dashes_run_on_over_the_pieces_of_a_curve_and_stop_at_a_corner() {
        let arc: Vec<[f64; 2]> = (0..=10)
            .map(|k| k as f64 * 0.05)
            .map(|t| [50.0 * t.cos(), 50.0 * t.sin()])
            .collect();
        let mut sheet = Sheet {
            width: 100.0,
            height: 100.0,
            ..Sheet::default()
        };
        for kind in [Kind::Hidden, Kind::Visible] {
            let mut add = |a: [f64; 2], b: [f64; 2]| sheet.lines.push(Line { a, b, kind });
            arc.windows(2).for_each(|w| add(w[0], w[1]));
            // a corner, and one that begins elsewhere
            add(arc[10], [0.0, 0.0]);
            add([5.0, 5.0], [9.0, 9.0]);
        }
        let of = |kind: Kind| -> Vec<(usize, usize)> {
            let all = runs(&sheet, kind).into_iter();
            all.map(|(i, pts)| (i, pts.len())).collect()
        };
        assert_eq!(of(Kind::Hidden), [(0, 11), (10, 2), (11, 2)]);
        assert_eq!(of(Kind::Visible).len(), 12);
        let svg = to_svg(&sheet);
        assert_eq!(
            (
                svg.matches("<polyline").count(),
                svg.matches("<line").count()
            ),
            (1, 14)
        );
    }

    #[test]
    fn a_parts_list_has_columns_for_what_is_written_and_stays_on_the_paper() {
        let (m, e) = boxed(Vec3::new(0.0, 0.0, 0.0), Vec3::new(40.0, 30.0, 5.0));
        let bodies = [Body {
            mesh: &m,
            edges: &e,
        }];
        let views: Vec<_> = standard_views().iter().map(|s| view(&bodies, s)).collect();
        let row = |item: usize, number: &str, description: &str| PartRow {
            item,
            qty: 1,
            name: format!("Part {item}"),
            number: number.into(),
            description: description.into(),
            material: "Steel".into(),
            anchor: None,
            seen: false,
            bodies: Vec::new(),
        };
        let sheet = |parts: Vec<PartRow>, paper: Paper| {
            let mut ann = Annotations {
                parts,
                ..Annotations::default()
            };
            ann.format.paper = paper;
            layout_annotated(&views, &ann, "assembly")
        };
        let at = |s: &Sheet, t: &str| s.texts.iter().find(|x| x.text == t).map(|x| x.at);
        // nothing written: the columns there always are, as wide as the title block
        let plain = sheet(vec![row(1, "", " ")], Paper::A3);
        assert!(at(&plain, "PART NO.").is_none() && at(&plain, "DESCRIPTION").is_none());
        assert!(at(&plain, "PART").unwrap()[0] > plain.width - 130.0);
        // written on one of them: a column for all, left of where the list began
        let both = sheet(vec![row(1, "P-001", ""), row(2, "", "a lid")], Paper::A3);
        let heads = ["ITEM", "QTY", "PART NO.", "PART", "DESCRIPTION", "MATERIAL"];
        let xs: Vec<f64> = heads.iter().map(|h| at(&both, h).unwrap()[0]).collect();
        assert!(xs.windows(2).all(|w| w[0] < w[1]), "{xs:?}");
        assert!(xs[0] < both.width - 130.0);
        let (number, lid) = (at(&both, "P-001").unwrap(), at(&both, "a lid").unwrap());
        assert!(number[0] == xs[2] && lid[0] == xs[4] && lid[1] > number[1]);
        // more rows than one column holds, on paper too narrow for wide ones side by side: all
        // of them within the border
        for paper in [Paper::A4, Paper::A3] {
            let rows = (1..=50).map(|k| row(k, &format!("P-{k:03}"), "a lid of many"));
            let many = sheet(rows.collect(), paper);
            let left = many.texts.iter().map(|t| t.at[0]).fold(f64::MAX, f64::min);
            assert!(left > 10.0, "{paper:?} {left}");
            assert!(at(&many, "P-001").is_some() && at(&many, "P-050").is_some());
        }
    }

    #[test]
    fn a_parts_list_sits_on_the_title_block_and_balloons_point_at_the_parts() {
        let (m1, e1) = boxed(Vec3::new(0.0, 0.0, 0.0), Vec3::new(40.0, 30.0, 5.0));
        let (m2, e2) = boxed(Vec3::new(10.0, 10.0, 5.0), Vec3::new(14.0, 14.0, 20.0));
        let bodies = [
            Body {
                mesh: &m1,
                edges: &e1,
            },
            Body {
                mesh: &m2,
                edges: &e2,
            },
        ];
        let views: Vec<_> = standard_views().iter().map(|s| view(&bodies, s)).collect();
        let row = |item: usize, name: &str, anchor: Vec3| PartRow {
            item,
            qty: item,
            name: name.into(),
            number: String::new(),
            description: String::new(),
            material: "Steel".into(),
            anchor: Some(anchor),
            seen: true,
            bodies: vec![item - 1],
        };
        let ann = Annotations {
            parts: vec![
                row(1, "Base", Vec3::new(40.0, 30.0, 5.0)),
                row(2, "Post", Vec3::new(12.0, 12.0, 20.0)),
            ],
            ..Annotations::default()
        };
        let sheet = layout_annotated(&views, &ann, "assembly");
        let text_at = |t: &str| {
            sheet
                .texts
                .iter()
                .find(|x| x.text == t)
                .map(|x| x.at)
                .unwrap_or_else(|| panic!("{t} missing"))
        };
        // the header just over the title block (top at 42), the items upwards
        let (head, base, post) = (text_at("ITEM"), text_at("Base"), text_at("Post"));
        assert!(head[1] > 42.0 && head[1] < 48.0, "{head:?}");
        assert!(base[1] > head[1] && post[1] > base[1]);
        // two balloons (above the list, which holds the other 1 and 2): their numbers apart, a
        // dot at the end of each leader (8 triangles)
        let list_top = post[1] + 4.0;
        let nums: Vec<[f64; 2]> = sheet
            .texts
            .iter()
            .filter(|t| t.text == "1" || t.text == "2")
            .filter(|t| t.at[1] > list_top)
            .map(|t| t.at)
            .collect();
        assert_eq!(nums.len(), 2, "{nums:?}");
        assert!((nums[0][0] - nums[1][0]).hypot(nums[0][1] - nums[1][1]) >= 2.0 * 4.0);
        assert!(sheet.solids.len() >= 16);
        // a list of more rows than there is room over: in columns, the views beside it, as
        // large as before
        let long = Annotations {
            parts: (1..=60)
                .map(|k| row(k, &format!("Part {k}"), Vec3::new(40.0, 30.0, 5.0)))
                .collect(),
            ..Annotations::default()
        };
        let many = layout_annotated(&views, &long, "assembly");
        assert!(!many.overfull && many.scale >= 0.2, "{}", many.scale);
        for k in [1, 60] {
            let name = format!("Part {k}");
            let t = many.texts.iter().find(|t| t.text == name).unwrap();
            assert!(
                t.at[1] > 42.0 && t.at[1] < many.height - 10.0,
                "{k}: {:?}",
                t.at
            );
        }
        let heads = many.texts.iter().filter(|t| t.text == "ITEM");
        let left = heads.map(|t| t.at[0]).fold(f64::MAX, f64::min) - 6.0;
        for l in many.lines.iter().filter(|l| l.kind == Kind::Visible) {
            for p in [l.a, l.b].into_iter().filter(|p| p[1] > 42.0) {
                assert!(p[0] < left, "{p:?} {left}");
            }
        }
        // the views (above the title block, whose top is at 42) keep clear of the list
        for l in sheet.lines.iter().filter(|l| l.kind == Kind::Visible) {
            for p in [l.a, l.b].into_iter().filter(|p| p[1] > 42.0) {
                assert!(p[1] > list_top || p[0] < 290.0, "{p:?}");
            }
        }
    }

    /// A turned part seen from the side only has its diameters across it; seen along its axis
    /// too, on its circles. Its hidden lines are left out where they are not usual.
    #[test]
    fn a_turned_part_has_its_diameters_where_no_view_shows_circles() {
        let rod = |r: f64, z0: f64, z1: f64| {
            let mut m = crate::shapes::cylinder(r, z1 - z0, 96);
            m.vertices.iter_mut().for_each(|v| v.z += z0);
            let f = Feature::Cylinder {
                a: Vec3::new(0.0, 0.0, z0),
                b: Vec3::new(0.0, 0.0, z1),
                radius: r,
                hole: false,
                through: false,
                sweep: std::f64::consts::TAU,
                mid: Vec3::new(1.0, 0.0, 0.0),
            };
            (m, f)
        };
        let steps = [
            rod(10.0, 0.0, 30.0),
            rod(15.0, 30.0, 60.0),
            rod(2.0, 60.0, 64.0),
        ];
        let rims = |f: &Feature| -> Vec<Vec<Vec3>> {
            let Feature::Cylinder { a, b, radius, .. } = f else {
                return Vec::new();
            };
            let round = |c: &Vec3| {
                let at = |k: usize| std::f64::consts::TAU * k as f64 / 96.0;
                let on = |t: f64| *c + Vec3::new(t.cos(), t.sin(), 0.0) * *radius;
                (0..=96).map(|k| on(at(k))).collect()
            };
            [a, b].map(round).to_vec()
        };
        let edges: Vec<Vec<Vec<Vec3>>> = steps.iter().map(|s| rims(&s.1)).collect();
        let bodies: Vec<Body> = (steps.iter().zip(&edges))
            .map(|((m, _), e)| Body { mesh: m, edges: e })
            .collect();
        // (a groove 6 wide in the first, a flat 4 deep on the second)
        let plane = |normal: f64, x: f64, z: [f64; 2]| Feature::Plane {
            normal: Vec3::new(normal, 0.0, 0.0),
            point: Vec3::new(x, 0.0, z[0]),
            area: 50.0,
            rim: z.map(|z| Vec3::new(x, 0.0, z)).to_vec(),
        };
        let cuts = [
            plane(1.0, -3.0, [5.0, 25.0]),
            plane(-1.0, 3.0, [5.0, 25.0]),
            plane(1.0, 11.0, [35.0, 55.0]),
        ];
        let ann = Annotations {
            features: steps.iter().map(|s| s.1.clone()).chain(cuts).collect(),
            gdt: true,
            ..Annotations::default()
        };
        let all = standard_views().map(|s| view(&bodies, &s));
        let says = |sheet: &Sheet, t: &str| sheet.texts.iter().filter(|x| x.text == t).count();
        let side = layout_annotated(&all[..1], &ann, "side");
        let wanted = [
            ("Ø20", 1),
            ("Ø30", 1),
            ("Ø4", 1),
            ("30", 0),
            ("64", 1),
            ("6", 1),
            ("26", 1),
        ];
        for (t, n) in wanted {
            assert_eq!(says(&side, t), n, "{t}");
        }
        // each value clear of the others
        let at = |t: &str| side.texts.iter().find(|x| x.text == t).unwrap().at;
        let (a, b, c) = (at("Ø20"), at("Ø30"), at("Ø4"));
        for (p, q) in [(a, b), (b, c)] {
            assert!((p[1] - q[1]).abs() > 5.0, "{p:?} {q:?}");
        }
        let both = layout_annotated(&all[..2], &ann, "both");
        assert_eq!((says(&both, "Ø20"), says(&both, "Ø30")), (1, 1));
        let row = |t: &str| both.texts.iter().find(|x| x.text == t).unwrap().angle;
        assert_eq!((row("Ø20"), row("Ø30")), (0.0, 0.0));
        // hidden lines: on the part's sides, not on its isometric view; everywhere if wanted
        let dashed = |ann: &Annotations| {
            let sheet = layout_annotated(&all[3..], ann, "iso");
            let n = sheet.lines.iter().filter(|l| l.kind == Kind::Hidden);
            n.count() + sheet.arcs.iter().filter(|a| a.kind == Kind::Hidden).count()
        };
        assert_eq!(dashed(&ann), 0);
        let mut every = ann.clone();
        every.format.hidden = HiddenLines::Everywhere;
        assert!(dashed(&every) > 0);
    }

    #[test]
    fn a_box_behind_a_box_is_hidden() {
        // a big box in front (smaller y) of a small one, seen from the front
        let (m1, e1) = boxed(Vec3::new(0.0, 0.0, 0.0), Vec3::new(10.0, 2.0, 10.0));
        let (m2, e2) = boxed(Vec3::new(3.0, 5.0, 3.0), Vec3::new(6.0, 8.0, 6.0));
        let bodies = [
            Body {
                mesh: &m1,
                edges: &e1,
            },
            Body {
                mesh: &m2,
                edges: &e2,
            },
        ];
        let front = view(&bodies, &standard_views()[0]);
        // visible: the big box's outline (40); the small box's 4 × 3 square behind it is hidden
        assert!(
            (length(&front, Kind::Visible) - 40.0).abs() < 0.5,
            "{}",
            length(&front, Kind::Visible)
        );
        assert!(
            (length(&front, Kind::Hidden) - 12.0).abs() < 0.5,
            "{}",
            length(&front, Kind::Hidden)
        );
        // from the top both are seen: no hidden lines
        let top = view(&bodies, &standard_views()[1]);
        assert!(length(&top, Kind::Hidden) < 1e-6);
        assert!((top.max[0] - top.min[0] - 10.0).abs() < 1e-9);
        let sheet = layout(&[front, top], "test");
        assert!(sheet.scale > 0.0);
        let svg = to_svg(&sheet);
        assert!(svg.contains("stroke-dasharray") && svg.contains(">10<"));
        let dxf = to_dxf(&sheet);
        assert!(dxf.contains("HIDDEN") && dxf.trim_end().ends_with("EOF"));
    }

    #[test]
    fn the_letters_of_every_language_reach_a_dxf_file() {
        let (m, e) = boxed(Vec3::new(0.0, 0.0, 0.0), Vec3::new(10.0, 8.0, 6.0));
        let bodies = [Body {
            mesh: &m,
            edges: &e,
        }];
        let sheet = layout(&[view(&bodies, &standard_views()[0])], "Işık 1\u{2044}4 Ø5");
        let dxf = to_dxf(&sheet);
        assert!(dxf.contains("I\\U+015F\\U+0131k 1/4 %%c5"), "{dxf}");
    }

    #[test]
    fn each_overall_size_is_given_once() {
        // a 10 × 8 × 6 box in its four views: width and height on the front, depth on the top
        let (m, e) = boxed(Vec3::new(0.0, 0.0, 0.0), Vec3::new(10.0, 8.0, 6.0));
        let bodies = [Body {
            mesh: &m,
            edges: &e,
        }];
        let views: Vec<View> = standard_views().iter().map(|s| view(&bodies, s)).collect();
        let sheet = layout(&views, "box");
        let count = |t: &str| sheet.texts.iter().filter(|x| x.text == t).count();
        assert_eq!((count("10"), count("8"), count("6")), (1, 1, 1));
        // the height reads from the right: rotated with its dimension line
        assert!(sheet.texts.iter().any(|t| t.text == "6" && t.angle == 90.0));
        assert!(sheet.scale >= 5.0, "scale {}", sheet.scale);
        // everything inside the border
        for l in &sheet.lines {
            for p in [l.a, l.b] {
                assert!(p[0] >= 10.0 - 1e-9 && p[0] <= 410.0 + 1e-9, "{p:?}");
                assert!(p[1] >= 10.0 - 1e-9 && p[1] <= 287.0 + 1e-9, "{p:?}");
            }
        }
    }

    #[test]
    fn silhouette_of_a_cylinder() {
        // a faceted cylinder (radius 1, height 4, axis z): seen from the front its outline has
        // two vertical silhouette lines of length 4
        let n = 64;
        let mut m = TriMesh::default();
        for i in 0..n {
            let a = std::f64::consts::TAU * i as f64 / n as f64;
            m.vertices.push(Vec3::new(a.cos(), a.sin(), 0.0));
            m.vertices.push(Vec3::new(a.cos(), a.sin(), 4.0));
        }
        for i in 0..n as u32 {
            let j = (i + 1) % n as u32;
            m.triangles.push([2 * i, 2 * j, 2 * j + 1]);
            m.triangles.push([2 * i, 2 * j + 1, 2 * i + 1]);
        }
        let v = view(
            &[Body {
                mesh: &m,
                edges: &[],
            }],
            &standard_views()[0],
        );
        let vis = length(&v, Kind::Visible);
        assert!((vis - 8.0).abs() < 0.2, "{vis}");
    }
}

#[cfg(test)]
mod section_tests {
    use super::*;
    use crate::csg::{boolean, BoolOp};

    /// A 40 × 30 × 20 block with a hole of radius 5 through it along z at (20, 15).
    fn drilled() -> (TriMesh, Vec<Vec<Vec3>>) {
        let block = crate::shapes::cuboid(40.0, 30.0, 20.0);
        let mut drill = crate::shapes::cylinder(5.0, 40.0, 96);
        for v in &mut drill.vertices {
            *v += Vec3::new(20.0, 15.0, -10.0);
        }
        let (lo, hi) = block.bounds().unwrap();
        let mesh = boolean(&block, &drill, BoolOp::Subtract);
        let c = |i: usize| {
            Vec3::new(
                if i & 1 == 0 { lo.x } else { hi.x },
                if i & 2 == 0 { lo.y } else { hi.y },
                if i & 4 == 0 { lo.z } else { hi.z },
            )
        };
        let mut edges = Vec::new();
        for i in 0..8usize {
            for bit in [1, 2, 4] {
                if i & bit == 0 {
                    edges.push(vec![c(i), c(i | bit)]);
                }
            }
        }
        (mesh, edges)
    }

    /// The standard views with `more`, lettered from A.
    fn with(bodies: &[Body], more: Vec<Drawn>) -> (Vec<View>, Annotations) {
        let mut d = Drawing::default();
        for m in more {
            let letter = d.free_letter();
            d.sheets[0].views.push(Shown::new(&letter, m));
        }
        compose(
            bodies,
            &d.sheets,
            0,
            &|s| view(bodies, s),
            &|_| None,
            &|_, _| None,
        )
    }

    fn area(loops: &[Vec<[f64; 2]>]) -> f64 {
        loops
            .iter()
            .map(|l| {
                0.5 * l
                    .windows(2)
                    .map(|w| w[0][0] * w[1][1] - w[1][0] * w[0][1])
                    .sum::<f64>()
            })
            .sum::<f64>()
            .abs()
    }

    #[test]
    fn a_section_shows_the_cut_faces_and_what_lies_behind_them() {
        let (mesh, edges) = drilled();
        let bodies = [Body {
            mesh: &mesh,
            edges: &edges,
        }];
        let left = ViewSpec {
            name: "Section A-A",
            dir: Vec3::new(1.0, 0.0, 0.0),
            up: Vec3::new(0.0, 0.0, 1.0),
        };
        // through the hole's axis: the block's wall on both sides of the hole
        let at = |depth: f64| {
            let cut = CutSpec {
                spec: left,
                across: left.up,
                bands: vec![(f64::NEG_INFINITY, f64::INFINITY, depth)],
                turn: None,
            };
            cut_view(&bodies, &cut)
        };
        let v = at(20.0);
        assert_eq!(v.regions.len(), 1);
        assert_eq!(v.regions[0].len(), 2);
        let cut = area(&v.regions[0]);
        assert!((cut - 2.0 * 10.0 * 20.0).abs() < 1.0, "{cut}");
        // nothing hidden is drawn, and the view is the half behind the plane: 30 × 20
        assert!(v.lines.iter().all(|l| l.kind == Kind::Visible));
        assert!(
            (v.max[0] - v.min[0] - 30.0).abs() < 1e-9 && (v.max[1] - v.min[1] - 20.0).abs() < 1e-9
        );
        // beside the hole: the full wall
        let beside = at(30.0);
        assert!((area(&beside.regions[0]) - 600.0).abs() < 1e-6);
        // past the block: nothing
        assert!(at(50.0).lines.is_empty());
        // within the outlines, outside the hole
        let r = &v.regions[0];
        let (right, up) = (v.right, v.up);
        let at = |y: f64, z: f64| {
            let p = Vec3::new(20.0, y, z);
            [p.dot(right), p.dot(up)]
        };
        assert!(inside(r, at(2.0, 10.0)) && inside(r, at(28.0, 3.0)));
        assert!(!inside(r, at(15.0, 10.0)) && !inside(r, at(-1.0, 10.0)));
    }

    #[test]
    fn a_stepped_section_cuts_each_band_at_its_own_plane() {
        let (mesh, edges) = drilled();
        let bodies = [Body {
            mesh: &mesh,
            edges: &edges,
        }];
        let left = ViewSpec {
            name: "Section A-A",
            dir: Vec3::new(1.0, 0.0, 0.0),
            up: Vec3::new(0.0, 0.0, 1.0),
        };
        // below z = 10 beside the hole (x = 30): the full wall, 30 × 10; above it through the
        // hole's axis (x = 20): two walls of 10, 10 high
        let bands = [(f64::NEG_INFINITY, 10.0, 30.0), (10.0, f64::INFINITY, 20.0)];
        let cut = CutSpec {
            spec: left,
            across: Vec3::new(0.0, 0.0, 1.0),
            bands: bands.to_vec(),
            turn: None,
        };
        let v = cut_view(&bodies, &cut);
        assert_eq!(v.regions.len(), 1);
        let cut = area(&v.regions[0]);
        assert!((cut - (300.0 + 200.0)).abs() < 1.0, "{cut}");
        let (right, up) = (v.right, v.up);
        let at = |y: f64, z: f64| {
            let p = Vec3::new(0.0, y, z);
            [p.dot(right), p.dot(up)]
        };
        // the hole is cut above the step only
        assert!(inside(&v.regions[0], at(15.0, 5.0)));
        assert!(!inside(&v.regions[0], at(15.0, 15.0)));
        assert!(v.lines.iter().all(|l| l.kind == Kind::Visible));
    }

    #[test]
    fn an_aligned_section_turns_its_second_arm_into_the_first_plane() {
        // a 40 × 30 × 40 block with two holes of radius 3 along y: one at x = 20, z = 8, the
        // other on the arm bent 30° towards +x at z = 20 from x = 20, 12 along it
        let along_y = |cx: f64, cz: f64| {
            let mut c = crate::shapes::cylinder(3.0, 40.0, 96);
            for v in &mut c.vertices {
                *v = Vec3::new(v.x + cx, v.z - 5.0, v.y + cz);
            }
            // (the swap of y and z turns it inside out)
            for t in &mut c.triangles {
                t.swap(1, 2);
            }
            c
        };
        let block = crate::shapes::cuboid(40.0, 30.0, 40.0);
        let th = 30f64.to_radians();
        let once = crate::csg::boolean(&block, &along_y(20.0, 8.0), crate::csg::BoolOp::Subtract);
        let part = crate::csg::boolean(
            &once,
            &along_y(20.0 + 12.0 * th.sin(), 20.0 + 12.0 * th.cos()),
            crate::csg::BoolOp::Subtract,
        );
        let edges: Vec<Vec<Vec3>> = Vec::new();
        let bodies = [Body {
            mesh: &part,
            edges: &edges,
        }];
        let (views, ann) = with(
            &bodies,
            vec![Drawn::Section(Section {
                at: Some(20.0),
                bend: Some([20.0, 30.0]),
                ..Section::default()
            })],
        );
        let v = views.iter().find(|v| v.name == "Section A-A").unwrap();
        // both holes cut through their axes: below the bend 30 × 20 less a strip 30 × 6, past
        // it the arm 20 / cos 30° long less another
        let arm = 20.0 / th.cos();
        let want = (30.0 * 20.0 - 180.0) + (30.0 * arm - 180.0);
        let cut: f64 = v.regions.iter().map(|r| area(r)).sum();
        assert!((cut - want).abs() < 0.01 * want, "{cut} vs {want}");
        // the cut faces reach the arm's end turned upright; behind the arm's plane the block's
        // far corner, turned, stands higher still
        let top = v
            .regions
            .iter()
            .flatten()
            .flatten()
            .map(|p| p[1])
            .fold(f64::MIN, f64::max);
        assert!((top - (20.0 + arm)).abs() < 1e-6, "{top}");
        let corner = 20.0 + 20.0 * th.sin() + 20.0 * th.cos();
        assert!((v.max[1] - corner).abs() < 1e-6, "{:?}", v.max);
        assert_eq!(ann.sections[0].bend, Some([20.0, 30.0]));
        // the sheet draws the bent line and names the view
        let sheet = layout_annotated(&views, &ann, "t");
        assert!(sheet.texts.iter().filter(|t| t.text == "A").count() >= 2);
        assert!(sheet.texts.iter().any(|t| t.text == "SECTION A-A"));
    }

    #[test]
    fn a_broken_view_takes_out_a_band_and_keeps_the_length() {
        let (mesh, edges) = drilled();
        let bodies = [Body {
            mesh: &mesh,
            edges: &edges,
        }];
        let (views, _) = with(
            &bodies,
            vec![Drawn::Broken(Broken {
                from: 0.25,
                to: 0.75,
                ..Broken::default()
            })],
        );
        let b = views.last().unwrap();
        assert_eq!(b.name, "Broken A");
        let [left, right, taken] = b.breaks[0];
        let front = &views[0];
        // 40 long, 10 to 30 taken out, a gap of a twentieth of what is left
        assert!((left - (front.min[0] + 10.0)).abs() < 1e-9);
        assert!((right - left - 1.0).abs() < 1e-9 && (taken - 19.0).abs() < 1e-9);
        assert!((b.max[0] - b.min[0] + taken - 40.0).abs() < 1e-9);
        // nothing within the gap; both ends' outlines there
        for l in &b.lines {
            for p in [l.a, l.b] {
                assert!(p[0] <= left + 1e-9 || p[0] >= right - 1e-9, "{p:?}");
            }
        }
        // the sheet writes its length as it is, with break lines
        let ann = Annotations::default();
        let sheet = layout_annotated(&views, &ann, "t");
        assert!(sheet.texts.iter().any(|t| t.text == "BROKEN A"));
        let frame = sheet.frames.iter().find(|f| f.name == "Broken A").unwrap();
        let below: Vec<&str> = sheet
            .texts
            .iter()
            .filter(|t| t.at[0] > frame.min[0] - 1.0 && t.at[0] < frame.max[0] + 1.0)
            .filter(|t| t.at[1] < frame.min[1])
            .map(|t| t.text.as_str())
            .collect();
        assert!(below.contains(&"40"), "{below:?}");
    }

    #[test]
    fn symbols_are_drawn_on_their_views() {
        let (mesh, edges) = drilled();
        let bodies = [Body {
            mesh: &mesh,
            edges: &edges,
        }];
        let views: Vec<View> = standard_views().iter().map(|s| view(&bodies, s)).collect();
        let plain = layout_annotated(&views, &Annotations::default(), "t");
        let ann = Annotations {
            symbols: vec![
                Symbol {
                    view: "Front".into(),
                    at: [0.5, 1.0],
                    kind: SymbolKind::Roughness {
                        ra: 1.6,
                        removal: Removal::Prohibited,
                    },
                },
                Symbol {
                    view: "Top".into(),
                    at: [0.0, 0.5],
                    kind: SymbolKind::Weld {
                        kind: WeldKind::Fillet,
                        size: 5.0,
                        other_side: false,
                        all_around: true,
                    },
                },
            ],
            ..Annotations::default()
        };
        let sheet = layout_annotated(&views, &ann, "t");
        assert!(sheet.texts.iter().any(|t| t.text == "Ra 1.6"));
        assert!(sheet.texts.iter().any(|t| t.text == "a5"));
        // the weld's arrow, and more lines than without them
        assert_eq!(sheet.solids.len(), plain.solids.len() + 1);
        assert!(sheet.lines.len() > plain.lines.len() + 30);
        // the roughness symbol's tip on the front view's top edge
        let front = sheet.frames.iter().find(|f| f.name == "Front").unwrap();
        let tip = [0.5 * (front.min[0] + front.max[0]), front.max[1]];
        assert!(sheet
            .lines
            .iter()
            .any(|l| (l.a[0] - tip[0]).abs() < 1e-6 && (l.a[1] - tip[1]).abs() < 1e-6));
    }

    #[test]
    fn a_sheet_with_a_section_and_a_detail_marks_and_names_them() {
        let (mesh, edges) = drilled();
        let bodies = [Body {
            mesh: &mesh,
            edges: &edges,
        }];
        let (plain, bare) = with(&bodies, vec![]);
        let plain = layout_annotated(&plain, &bare, "t");
        let (views, ann) = with(
            &bodies,
            vec![
                Drawn::Section(Section::default()),
                Drawn::Detail(Detail {
                    of: "Top".into(),
                    centre: [0.5, 0.5],
                    radius: 0.2,
                    factor: 2.0,
                }),
            ],
        );
        assert_eq!(views.len(), 6);
        // the cut through the middle (x = 20), seen along +x; the detail of the top view
        let mark = ann.sections[0].clone();
        assert_eq!((mark.horizontal, mark.at, mark.towards), (false, 20.0, 1.0));
        let d = ann.details[0].clone();
        assert_eq!((d.view.as_str(), d.radius), ("Top", 8.0));
        let detail = &views[5];
        let (c, r) = detail.round.unwrap();
        // every line of the detail lies within its circle; the hole's rim is in it
        for l in &detail.lines {
            for p in [l.a, l.b] {
                assert!((p[0] - c[0]).hypot(p[1] - c[1]) <= r + 1e-9);
            }
        }
        assert!(!detail.lines.is_empty());
        let sheet = layout_annotated(&views, &ann, "t");
        let has = |t: &str| sheet.texts.iter().any(|x| x.text == t);
        assert!(has("SECTION A-A"), "{:?}", sheet.texts);
        assert!(sheet.texts.iter().any(|x| x.text.starts_with("DETAIL B (")));
        assert_eq!(sheet.texts.iter().filter(|x| x.text == "A").count(), 2);
        assert_eq!(sheet.texts.iter().filter(|x| x.text == "B").count(), 1);
        // hatching: thin lines at 45° that the plain sheet has not
        let slanted = |s: &Sheet| {
            s.lines
                .iter()
                .filter(|l| {
                    let (dx, dy) = (l.b[0] - l.a[0], l.b[1] - l.a[1]);
                    l.kind == Kind::Thin && dx.abs() > 0.5 && (dx.abs() - dy.abs()).abs() < 1e-6
                })
                .count()
        };
        assert!(
            slanted(&sheet) >= slanted(&plain) + 10,
            "{} {}",
            slanted(&sheet),
            slanted(&plain)
        );
        // everything stays on the sheet, within its border
        for l in &sheet.lines {
            for p in [l.a, l.b] {
                assert!(p[0] >= 10.0 - 1e-9 && p[0] <= 410.0 + 1e-9, "{p:?}");
                assert!(p[1] >= 10.0 - 1e-9 && p[1] <= 287.0 + 1e-9, "{p:?}");
            }
        }
    }
}

#[cfg(test)]
mod edit_tests {
    use super::*;

    fn block() -> (TriMesh, Vec<Vec<Vec3>>) {
        let mesh = crate::shapes::cuboid(40.0, 30.0, 20.0);
        let (lo, hi) = mesh.bounds().unwrap();
        let c = |i: usize| {
            Vec3::new(
                if i & 1 == 0 { lo.x } else { hi.x },
                if i & 2 == 0 { lo.y } else { hi.y },
                if i & 4 == 0 { lo.z } else { hi.z },
            )
        };
        let mut edges = Vec::new();
        for i in 0..8usize {
            for bit in [1, 2, 4] {
                if i & bit == 0 {
                    edges.push(vec![c(i), c(i | bit)]);
                }
            }
        }
        (mesh, edges)
    }

    #[test]
    fn dimensions_can_be_hidden_and_moved_views_moved_and_the_title_block_filled() {
        let (mesh, edges) = block();
        let bodies = [Body {
            mesh: &mesh,
            edges: &edges,
        }];
        let views: Vec<View> = standard_views().iter().map(|s| view(&bodies, s)).collect();
        let plain = layout_annotated(&views, &Annotations::default(), "t");
        // the block's three sizes, each once, as items of their views
        let dims: Vec<&Item> = plain.items.iter().filter(|i| i.movable).collect();
        let mut keys: Vec<&str> = dims.iter().map(|i| i.key.as_str()).collect();
        keys.sort();
        assert_eq!(keys, ["H40#0", "V20#0", "V30#0"]);
        let text_of = |s: &Sheet, key: &str| -> Option<Text> {
            let it = s.items.iter().find(|i| i.key == key)?;
            s.texts[it.texts[0]..it.texts[1]].first().cloned()
        };
        let wide = plain
            .items
            .iter()
            .find(|i| i.key == "H40#0")
            .unwrap()
            .clone();
        assert_eq!(text_of(&plain, "H40#0").unwrap().text, "40");
        assert!(!wide.vertical && wide.lines[1] > wide.lines[0]);
        // hidden: it draws nothing, the rest stays where it was
        let edit = |hidden: bool, shift: f64| Annotations {
            edits: vec![Edit {
                view: wide.view.clone(),
                key: wide.key.clone(),
                hidden,
                shift,
            }],
            ..Annotations::default()
        };
        let hidden = layout_annotated(&views, &edit(true, 0.0), "t");
        assert!(text_of(&hidden, "H40#0").is_none());
        assert!(!hidden.texts.iter().any(|t| t.text == "40"));
        assert_eq!(hidden.frames, plain.frames);
        assert_eq!(text_of(&hidden, "V20#0"), text_of(&plain, "V20#0"));
        // moved: its value 6 mm lower, the views where they were
        let moved = layout_annotated(&views, &edit(false, -6.0), "t");
        let (a, b) = (
            text_of(&plain, "H40#0").unwrap(),
            text_of(&moved, "H40#0").unwrap(),
        );
        assert!((b.at[1] - (a.at[1] - 6.0)).abs() < 1e-9 && b.at[0] == a.at[0]);
        assert_eq!(moved.frames, plain.frames);
        // a view moved by hand: its frame and its lines with it
        let front = plain.frames.iter().find(|f| f.name == "Front").unwrap();
        let ann = Annotations {
            offsets: vec![("Front".into(), [12.0, -5.0])],
            ..Annotations::default()
        };
        let shifted = layout_annotated(&views, &ann, "t");
        let f2 = shifted.frames.iter().find(|f| f.name == "Front").unwrap();
        assert!((f2.min[0] - front.min[0] - 12.0).abs() < 1e-9);
        assert!((f2.min[1] - front.min[1] + 5.0).abs() < 1e-9);
        let top = |s: &Sheet| s.frames.iter().find(|f| f.name == "Top").cloned();
        assert_eq!(top(&shifted), top(&plain));
        // the title block: the title given instead of the file's, and the fields filled in
        let ann = Annotations {
            title: TitleBlock {
                title: "Bracket".into(),
                drawn_by: "S. Bilal".into(),
                number: "NX-001".into(),
                ..TitleBlock::default()
            },
            ..Annotations::default()
        };
        let titled = layout_annotated(&views, &ann, "t");
        let has = |s: &Sheet, t: &str| s.texts.iter().any(|x| x.text == t);
        assert!(has(&titled, "Bracket") && !has(&titled, "t"));
        assert!(has(&titled, "S. Bilal") && has(&titled, "NX-001") && has(&titled, "Drawn by"));
        assert!(has(&plain, "t") && !has(&plain, "Drawn by"));
    }
}
