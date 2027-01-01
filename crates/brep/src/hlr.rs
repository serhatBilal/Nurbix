//! Exact hidden lines for drawing views: the lines of a view are the bodies' edges (their exact
//! curves) and the outlines of their curved faces (where the surface turns away from the
//! viewer), split where they cross on the sheet and sorted into visible and hidden by rays
//! from them towards the viewer.
//!
//! - Outlines: two straight rulings on a cylinder or cone, a circle on a sphere (and on a
//!   torus seen along its axis), each kept to the part of it on its face; other faces get the
//!   outline of their triangles.
//! - Shapes: a line stays a line, a circle seen square on becomes an arc of the view (and is
//!   written as one to SVG, DXF and PDF), a circle or ellipse seen edge on a line (split where
//!   its projection turns back); anything else becomes chords within a small tolerance.
//! - Splitting: wherever two lines cross or touch on the sheet (found on a grid, refined on the
//!   exact curves), and wherever a ray test along a piece changes its answer (an edge going
//!   through a face of another body).
//! - Visibility: a ray from a point of a piece towards the viewer, met by a face of any body
//!   inside its boundary: planes, cylinders, cones and spheres exactly, other faces through
//!   their triangles. Faces seen edge on hide nothing (their edges do).
//! - Then a hidden piece lying along a visible one is left out, as is one lying along a nearer
//!   piece of the same kind; consecutive pieces of a line that are both visible or both hidden
//!   are joined again.
//!
//! The approach follows the hidden-line removal of cadrs (`cadrs_kernel/src/native/hlr.rs`,
//! MIT or Apache-2.0).

use crate::geom::{Curve, Frame, Surface};
use crate::outline::Outline;
use crate::tess::{face_outline, outline_contains, tessellate_part_tagged, TessParams};
use crate::topo::Part;
use nurbix_mesh::drawing::{mesh_silhouettes, CircArc, Kind, Line, View, ViewSpec};
use nurbix_mesh::TriMesh;
use nurbix_nurbs::Vec3;
use std::collections::HashMap;
use std::f64::consts::{PI, TAU};

/// A body to draw, in world coordinates.
#[derive(Clone, Copy)]
pub enum HlrBody<'a> {
    /// A solid's boundary.
    Brep(&'a Part),
    /// Triangles and their model edges (polylines).
    Mesh {
        mesh: &'a TriMesh,
        edges: &'a [Vec<Vec3>],
    },
}

/// One face's outline in its surface's parameters and its triangles.
struct FaceData {
    outline: Option<Outline>,
    tris: Vec<[Vec3; 3]>,
}

/// A body made ready for views.
struct Prepared<'a> {
    part: Option<&'a Part>,
    faces: Vec<FaceData>,
    /// The edges' curves, parameter ranges and the faces they lie on.
    edges: Vec<(Curve, (f64, f64), Vec<usize>)>,
    /// A mesh body's own edges and triangles (as one face).
    polys: Vec<Vec<Vec3>>,
    mesh: Option<&'a TriMesh>,
    /// The tessellation's deflection.
    defl: f64,
}

/// The bodies of a drawing, made ready once for all its views.
pub struct Scene<'a> {
    bodies: Vec<Prepared<'a>>,
    points: Vec<Vec3>,
    size: f64,
}

/// Lays out each face's outline in its parameters and tessellates the bodies.
pub fn prepare<'a>(bodies: &[HlrBody<'a>]) -> Scene<'a> {
    let mut out = Vec::new();
    let mut points = Vec::new();
    for b in bodies {
        match b {
            HlrBody::Brep(part) => {
                let params = TessParams::for_part(part);
                let (mesh, tags, _) = tessellate_part_tagged(part, &params);
                points.extend(mesh.vertices.iter().copied());
                let mut faces: Vec<FaceData> = part
                    .faces
                    .iter()
                    .map(|f| FaceData {
                        outline: face_outline(f, params.deflection),
                        tris: Vec::new(),
                    })
                    .collect();
                for (t, tag) in tags.iter().enumerate() {
                    if let Some(fd) = faces.get_mut(*tag as usize) {
                        fd.tris.push(mesh.triangle_vertices(t));
                    }
                }
                // each edge once, with the faces using it
                let mut index: HashMap<*const crate::topo::Edge, usize> = HashMap::new();
                let mut edges: Vec<(Curve, (f64, f64), Vec<usize>)> = Vec::new();
                for (fi, f) in part.faces.iter().enumerate() {
                    for l in &f.loops {
                        for ce in &l.coedges {
                            let key = std::sync::Arc::as_ptr(&ce.edge);
                            let k = *index.entry(key).or_insert_with(|| {
                                edges.push((ce.edge.curve.clone(), ce.edge.range(), Vec::new()));
                                edges.len() - 1
                            });
                            edges[k].2.push(fi);
                        }
                    }
                }
                // seams (one face on both sides) are no lines of a drawing
                edges.retain(|(_, _, fs)| !(fs.len() == 2 && fs[0] == fs[1]));
                out.push(Prepared {
                    part: Some(part),
                    faces,
                    edges,
                    polys: Vec::new(),
                    mesh: None,
                    defl: params.deflection,
                });
            }
            HlrBody::Mesh { mesh, edges } => {
                points.extend(mesh.vertices.iter().copied());
                let tris = (0..mesh.triangles.len())
                    .map(|t| mesh.triangle_vertices(t))
                    .collect();
                out.push(Prepared {
                    part: None,
                    faces: vec![FaceData {
                        outline: None,
                        tris,
                    }],
                    edges: Vec::new(),
                    polys: edges.to_vec(),
                    mesh: Some(mesh),
                    defl: 0.0,
                });
            }
        }
    }
    let (lo, hi) = points.iter().fold(
        (
            Vec3::new(f64::MAX, f64::MAX, f64::MAX),
            Vec3::new(f64::MIN, f64::MIN, f64::MIN),
        ),
        |(lo, hi), p| {
            (
                Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z)),
                Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z)),
            )
        },
    );
    let size = if points.is_empty() {
        1.0
    } else {
        (hi - lo).length().max(1e-9)
    };
    Scene {
        bodies: out,
        points,
        size,
    }
}

/// The view's axes: `right` and `up` on the sheet, `dir` away from the viewer.
#[derive(Clone, Copy)]
struct Axes {
    dir: Vec3,
    right: Vec3,
    up: Vec3,
}

impl Axes {
    fn new(spec: &ViewSpec) -> Axes {
        let dir = spec.dir * (1.0 / spec.dir.length());
        let right = dir.cross(spec.up);
        let right = right * (1.0 / right.length());
        Axes {
            dir,
            right,
            up: right.cross(dir),
        }
    }

    fn p2(&self, p: Vec3) -> [f64; 2] {
        [p.dot(self.right), p.dot(self.up)]
    }

    fn depth(&self, p: Vec3) -> f64 {
        p.dot(self.dir)
    }
}

/// A line's 3D geometry: an exact curve, or a polyline by point index.
enum Geo {
    Exact(Curve),
    Poly(Vec<Vec3>),
}

/// The exact shape of a line on the sheet.
#[derive(Clone, Copy, PartialEq)]
enum Shape {
    Line,
    Arc { c: [f64; 2], r: f64 },
    Other,
}

/// One line of the view before it is split: an edge or an outline.
struct Src {
    body: usize,
    /// The faces it lies on (their hits close to it do not hide it).
    own: Vec<usize>,
    geo: Geo,
    t: (f64, f64),
    /// A whole circle or ellipse: pieces may join round `t.0`.
    closed: bool,
    shape: Shape,
    /// Where its projection turns back (a circle seen edge on).
    turns: Vec<f64>,
    /// Its chords on the sheet: parameters and points.
    ts: Vec<f64>,
    p2: Vec<[f64; 2]>,
    /// An outline (edges come first where two lie on each other).
    outline: bool,
}

impl Src {
    fn point(&self, t: f64) -> Vec3 {
        match &self.geo {
            Geo::Exact(c) => c.point(t),
            Geo::Poly(p) => {
                let n = p.len() - 1;
                let t = t.clamp(0.0, n as f64);
                let i = (t.floor() as usize).min(n - 1);
                p[i] + (p[i + 1] - p[i]) * (t - i as f64)
            }
        }
    }

    fn deriv(&self, t: f64) -> Vec3 {
        match &self.geo {
            Geo::Exact(c) => c.tangent(t),
            Geo::Poly(p) => {
                let n = p.len() - 1;
                let i = (t.clamp(0.0, n as f64).floor() as usize).min(n - 1);
                p[i + 1] - p[i]
            }
        }
    }

    /// Parameters over `[a, b]` whose chords stay within `tol` of the curve (both ends in).
    fn params(&self, a: f64, b: f64, tol: f64) -> Vec<f64> {
        match &self.geo {
            Geo::Poly(_) => {
                let mut v = vec![a];
                let mut k = a.floor() + 1.0;
                while k < b - 1e-9 {
                    v.push(k);
                    k += 1.0;
                }
                v.push(b);
                v
            }
            Geo::Exact(Curve::Line { .. }) => vec![a, b],
            Geo::Exact(c) => {
                let mut out = vec![a];
                let n0 = match c {
                    Curve::Circle { .. } | Curve::Ellipse { .. } => {
                        (((b - a).abs() / 0.1).ceil() as usize).max(2)
                    }
                    _ => 8,
                };
                for k in 0..n0 {
                    let (x, y) = (
                        a + (b - a) * k as f64 / n0 as f64,
                        a + (b - a) * (k + 1) as f64 / n0 as f64,
                    );
                    self.split(x, y, tol, 0, &mut out);
                }
                out
            }
        }
    }

    /// Adds the parameters after `a` up to `b`, halving where a chord strays from the curve.
    fn split(&self, a: f64, b: f64, tol: f64, depth: usize, out: &mut Vec<f64>) {
        let m = 0.5 * (a + b);
        let (pa, pb, pm) = (self.point(a), self.point(b), self.point(m));
        let off = (pm - (pa + pb) * 0.5).length();
        if depth < 14 && off > tol {
            self.split(a, m, tol, depth + 1, out);
            self.split(m, b, tol, depth + 1, out);
        } else {
            out.push(b);
        }
    }
}

/// The shape of a curve on the sheet, and the parameters in `(t0, t1)` where its projection
/// turns back.
fn shape_of(ax: &Axes, c: &Curve, t0: f64, t1: f64) -> (Shape, Vec<f64>) {
    let edge_on = |n: Vec3, xa: Vec3, ya: Vec3| {
        let w = n.cross(ax.dir);
        let w = w * (1.0 / w.length());
        let ts = ya.dot(w).atan2(xa.dot(w));
        let mut turns: Vec<f64> = (-8..=8)
            .map(|k| ts + PI * k as f64)
            .filter(|t| *t > t0 + 1e-9 && *t < t1 - 1e-9)
            .collect();
        turns.sort_by(f64::total_cmp);
        (Shape::Line, turns)
    };
    match c {
        Curve::Line { .. } => (Shape::Line, Vec::new()),
        Curve::Circle { frame, radius } => {
            let nd = frame.z.dot(ax.dir);
            if nd.abs() > 1.0 - 1e-9 {
                (
                    Shape::Arc {
                        c: ax.p2(frame.o),
                        r: *radius,
                    },
                    Vec::new(),
                )
            } else if nd.abs() < 1e-9 {
                edge_on(frame.z, frame.x * *radius, frame.y * *radius)
            } else {
                (Shape::Other, Vec::new())
            }
        }
        Curve::Ellipse { frame, a, b } => {
            if frame.z.dot(ax.dir).abs() < 1e-9 {
                edge_on(frame.z, frame.x * *a, frame.y * *b)
            } else {
                (Shape::Other, Vec::new())
            }
        }
        _ => (Shape::Other, Vec::new()),
    }
}

/// A line of the view with its chords; `None` when it is seen end on (a point).
#[allow(clippy::too_many_arguments)]
fn make_src(
    ax: &Axes,
    body: usize,
    own: Vec<usize>,
    geo: Geo,
    t: (f64, f64),
    closed: bool,
    outline: bool,
    tol: f64,
) -> Option<Src> {
    let (shape, turns) = match &geo {
        Geo::Exact(c) => shape_of(ax, c, t.0, t.1),
        Geo::Poly(_) => (Shape::Other, Vec::new()),
    };
    let mut s = Src {
        body,
        own,
        geo,
        t,
        closed,
        shape,
        turns,
        ts: Vec::new(),
        p2: Vec::new(),
        outline,
    };
    let mut stops = vec![t.0];
    stops.extend(s.turns.iter().copied());
    stops.push(t.1);
    let mut ts: Vec<f64> = Vec::new();
    for w in stops.windows(2) {
        let p = s.params(w[0], w[1], tol);
        let skip = usize::from(!ts.is_empty());
        ts.extend(p.into_iter().skip(skip));
    }
    s.p2 = ts.iter().map(|&t| ax.p2(s.point(t))).collect();
    s.ts = ts;
    let (lo, hi) = bounds2(s.p2.iter().copied());
    ((hi[0] - lo[0]).hypot(hi[1] - lo[1]) > tol).then_some(s)
}

fn bounds2(pts: impl IntoIterator<Item = [f64; 2]>) -> ([f64; 2], [f64; 2]) {
    pts.into_iter()
        .fold(([f64::MAX; 2], [f64::MIN; 2]), |(lo, hi), p| {
            (
                [lo[0].min(p[0]), lo[1].min(p[1])],
                [hi[0].max(p[0]), hi[1].max(p[1])],
            )
        })
}

fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.length().max(1e-300))
}

/// The parameter ranges of `curve` over `[a, b]` that lie on the face (sampled, the changes
/// found by halving).
fn on_face(
    curve: &Curve,
    a: f64,
    b: f64,
    inside: &dyn Fn(Vec3) -> bool,
    n: usize,
) -> Vec<(f64, f64)> {
    let at = |k: usize| a + (b - a) * k as f64 / n as f64;
    let ins: Vec<bool> = (0..=n).map(|k| inside(curve.point(at(k)))).collect();
    let edge = |lo: f64, hi: f64, lo_in: bool| {
        let (mut lo, mut hi) = (lo, hi);
        for _ in 0..40 {
            let m = 0.5 * (lo + hi);
            if inside(curve.point(m)) == lo_in {
                lo = m;
            } else {
                hi = m;
            }
        }
        0.5 * (lo + hi)
    };
    let mut out = Vec::new();
    let mut start = ins[0].then_some(a);
    for k in 1..=n {
        if ins[k] != ins[k - 1] {
            let x = edge(at(k - 1), at(k), ins[k - 1]);
            match start.take() {
                Some(s) => out.push((s, x)),
                None => start = Some(x),
            }
        }
    }
    if let Some(s) = start {
        out.push((s, b));
    }
    out.retain(|(s, e)| e - s > 1e-12 * (b - a).abs().max(1e-300));
    out
}

/// The outlines of face `fi` of a B-Rep body seen along `ax.dir`.
fn face_outlines(ax: &Axes, bi: usize, b: &Prepared, fi: usize, tol: f64, out: &mut Vec<Src>) {
    let Some(part) = b.part else {
        return;
    };
    let face = &part.faces[fi];
    let fd = &b.faces[fi];
    let dir = ax.dir;
    let Some(outline) = &fd.outline else {
        triangle_outlines(ax, bi, fi, &fd.tris, tol, out);
        return;
    };
    let inside = |p: Vec3| outline_contains(face, outline, p);
    let vrange = || {
        let (lo, hi) = outline
            .iter()
            .flatten()
            .fold((f64::MAX, f64::MIN), |(lo, hi), q| {
                (lo.min(q[1]), hi.max(q[1]))
            });
        let pad = 1e-3 * (hi - lo).abs().max(1e-9);
        (lo - pad, hi + pad)
    };
    let mut add = |curve: Curve, a: f64, b0: f64, closed: bool, n: usize| {
        let ranges = on_face(&curve, a, b0, &inside, n);
        let whole = closed && ranges.len() == 1 && ranges[0] == (a, b0);
        for (s, e) in ranges {
            if let Some(src) = make_src(
                ax,
                bi,
                vec![fi],
                Geo::Exact(curve.clone()),
                (s, e),
                whole,
                true,
                tol,
            ) {
                out.push(src);
            }
        }
    };
    match &face.surface {
        Surface::Plane(_) => {}
        Surface::Cylinder { frame, radius } => {
            let w = frame.z.cross(dir);
            if w.length() < 1e-9 {
                return;
            }
            let w = unit(w);
            let (v0, v1) = vrange();
            for side in [1.0, -1.0] {
                let line = Curve::Line {
                    o: frame.o + w * (radius * side),
                    dir: frame.z,
                };
                add(line, v0, v1, false, 64);
            }
        }
        Surface::Cone {
            frame,
            radius,
            semi_angle,
        } => {
            let k = semi_angle.tan();
            let (dx, dy) = (frame.x.dot(dir), frame.y.dot(dir));
            let big = dx.hypot(dy);
            let c = k * frame.z.dot(dir);
            if big < 1e-9 || c.abs() > big {
                return;
            }
            let (base, spread) = (dy.atan2(dx), (c / big).clamp(-1.0, 1.0).acos());
            let (v0, v1) = vrange();
            for u in [base + spread, base - spread] {
                let radial = frame.x * u.cos() + frame.y * u.sin();
                let line = Curve::Line {
                    o: frame.o + radial * *radius,
                    dir: frame.z + radial * k,
                };
                add(line, v0, v1, false, 64);
            }
        }
        Surface::Sphere { frame, radius } => {
            let circle = Curve::Circle {
                frame: Frame::new(frame.o, dir, frame.x),
                radius: *radius,
            };
            add(circle, 0.0, TAU, true, 128);
        }
        Surface::Torus {
            frame,
            major,
            minor,
        } if frame.z.cross(dir).length() < 1e-9 => {
            for r in [major + minor, major - minor] {
                if r > 1e-12 {
                    let circle = Curve::Circle {
                        frame: Frame::new(frame.o, frame.z, frame.x),
                        radius: r,
                    };
                    add(circle, 0.0, TAU, true, 128);
                }
            }
        }
        _ => triangle_outlines(ax, bi, fi, &fd.tris, tol, out),
    }
}

/// The outline of a face's triangles as chained polylines.
fn triangle_outlines(
    ax: &Axes,
    bi: usize,
    fi: usize,
    tris: &[[Vec3; 3]],
    tol: f64,
    out: &mut Vec<Src>,
) {
    if tris.is_empty() {
        return;
    }
    let mesh = TriMesh {
        vertices: tris.iter().flatten().copied().collect(),
        normals: Vec::new(),
        triangles: (0..tris.len() as u32)
            .map(|t| [3 * t, 3 * t + 1, 3 * t + 2])
            .collect(),
    };
    let segs = mesh_silhouettes(&mesh, ax.dir, tol * 0.1);
    for poly in chain(&segs, tol * 0.1) {
        let n = (poly.len() - 1) as f64;
        if let Some(s) = make_src(
            ax,
            bi,
            vec![fi],
            Geo::Poly(poly),
            (0.0, n),
            false,
            true,
            tol,
        ) {
            out.push(s);
        }
    }
}

/// Segments joined end to end into polylines.
fn chain(segs: &[[Vec3; 2]], weld: f64) -> Vec<Vec<Vec3>> {
    let key = |p: Vec3| {
        (
            (p.x / weld).round() as i64,
            (p.y / weld).round() as i64,
            (p.z / weld).round() as i64,
        )
    };
    let mut at: HashMap<(i64, i64, i64), Vec<usize>> = HashMap::new();
    for (i, s) in segs.iter().enumerate() {
        for p in s {
            at.entry(key(*p)).or_default().push(i);
        }
    }
    let mut used = vec![false; segs.len()];
    let mut out = Vec::new();
    for i in 0..segs.len() {
        if used[i] {
            continue;
        }
        used[i] = true;
        let mut poly = vec![segs[i][0], segs[i][1]];
        // grow at the end, then at the start
        for _ in 0..2 {
            loop {
                let end = *poly.last().unwrap();
                let next = at
                    .get(&key(end))
                    .and_then(|v| v.iter().find(|&&j| !used[j]));
                let Some(&j) = next else { break };
                used[j] = true;
                let s = segs[j];
                poly.push(if key(s[0]) == key(end) { s[1] } else { s[0] });
            }
            poly.reverse();
        }
        out.push(poly);
    }
    out
}

/// A uniform grid over 2D boxes.
struct Grid {
    lo: [f64; 2],
    cell: f64,
    nx: usize,
    ny: usize,
    cells: Vec<Vec<u32>>,
}

impl Grid {
    fn new(lo: [f64; 2], hi: [f64; 2], items: usize) -> Grid {
        let n = ((items as f64).sqrt().ceil() as usize).clamp(1, 512);
        let span = (hi[0] - lo[0]).max(hi[1] - lo[1]).max(1e-12);
        let cell = span / n as f64;
        let nx = (((hi[0] - lo[0]) / cell).ceil() as usize).clamp(1, 512);
        let ny = (((hi[1] - lo[1]) / cell).ceil() as usize).clamp(1, 512);
        Grid {
            lo,
            cell,
            nx,
            ny,
            cells: vec![Vec::new(); nx * ny],
        }
    }

    fn ij(&self, p: [f64; 2]) -> (usize, usize) {
        let f =
            |v: f64, o: f64, n: usize| (((v - o) / self.cell).floor().max(0.0) as usize).min(n - 1);
        (f(p[0], self.lo[0], self.nx), f(p[1], self.lo[1], self.ny))
    }

    fn insert(&mut self, id: u32, lo: [f64; 2], hi: [f64; 2]) {
        let (i0, j0) = self.ij(lo);
        let (i1, j1) = self.ij(hi);
        for j in j0..=j1 {
            for i in i0..=i1 {
                self.cells[j * self.nx + i].push(id);
            }
        }
    }

    fn at(&self, p: [f64; 2]) -> &[u32] {
        let (i, j) = self.ij(p);
        &self.cells[j * self.nx + i]
    }
}

/// What can hide a line: a face tested exactly, or a triangle of a face.
enum Occ {
    Face,
    Tri([Vec3; 3]),
}

/// An occluder: its body and face, what it is, and its box on the sheet.
type OccItem = (usize, usize, Occ, [f64; 2], [f64; 2]);

struct Occluders<'s, 'a> {
    items: Vec<OccItem>,
    scene: &'s Scene<'a>,
    grid: Grid,
    ax: Axes,
    eps: f64,
}

impl<'s, 'a> Occluders<'s, 'a> {
    fn new(scene: &'s Scene<'a>, ax: &Axes) -> Self {
        let mut items = Vec::new();
        let dir = ax.dir;
        for (bi, b) in scene.bodies.iter().enumerate() {
            for (fi, fd) in b.faces.iter().enumerate() {
                if fd.tris.is_empty() {
                    continue;
                }
                let exact = b.part.is_some_and(|p| {
                    fd.outline.is_some()
                        && match &p.faces[fi].surface {
                            Surface::Plane(f) => f.z.dot(dir).abs() > 1e-9,
                            Surface::Cylinder { frame, .. } => frame.z.cross(dir).length() > 1e-9,
                            Surface::Cone { .. } | Surface::Sphere { .. } => true,
                            _ => false,
                        }
                });
                let edge_on_plane = b.part.is_some_and(|p| {
                    matches!(&p.faces[fi].surface, Surface::Plane(f) if f.z.dot(dir).abs() <= 1e-9)
                });
                if edge_on_plane {
                    continue;
                }
                if exact {
                    let (lo, hi) = bounds2(fd.tris.iter().flatten().map(|p| ax.p2(*p)));
                    let g = b.defl + 1e-6 * scene.size;
                    items.push((
                        bi,
                        fi,
                        Occ::Face,
                        [lo[0] - g, lo[1] - g],
                        [hi[0] + g, hi[1] + g],
                    ));
                } else {
                    for t in &fd.tris {
                        let n = (t[1] - t[0]).cross(t[2] - t[0]);
                        let l = n.length();
                        if l < 1e-300 || n.dot(dir).abs() < 1e-9 * l {
                            continue;
                        }
                        let (lo, hi) = bounds2(t.iter().map(|p| ax.p2(*p)));
                        items.push((bi, fi, Occ::Tri(*t), lo, hi));
                    }
                }
            }
        }
        let (lo, hi) = bounds2(items.iter().flat_map(|it| [it.3, it.4]));
        let (lo, hi) = if items.is_empty() {
            ([0.0; 2], [1.0; 2])
        } else {
            (lo, hi)
        };
        let mut grid = Grid::new(lo, hi, items.len());
        for (k, it) in items.iter().enumerate() {
            grid.insert(k as u32, it.3, it.4);
        }
        Occluders {
            items,
            scene,
            grid,
            ax: *ax,
            eps: 1e-6 * scene.size,
        }
    }

    /// Whether a ray from `p` (on faces `own` of body `body`) towards the viewer leaves
    /// without meeting a face.
    fn visible(&self, p: Vec3, body: usize, own: &[usize]) -> bool {
        let q = self.ax.p2(p);
        let rd = -self.ax.dir;
        let (glo, ghi) = (
            self.grid.lo,
            [
                self.grid.lo[0] + self.grid.cell * self.grid.nx as f64,
                self.grid.lo[1] + self.grid.cell * self.grid.ny as f64,
            ],
        );
        if q[0] < glo[0] || q[1] < glo[1] || q[0] > ghi[0] || q[1] > ghi[1] {
            return true;
        }
        for &k in self.grid.at(q) {
            let (bi, fi, occ, lo, hi) = &self.items[k as usize];
            if q[0] < lo[0] || q[1] < lo[1] || q[0] > hi[0] || q[1] > hi[1] {
                continue;
            }
            let b = &self.scene.bodies[*bi];
            let mine = *bi == body && own.contains(fi);
            match occ {
                Occ::Face => {
                    let Some(part) = b.part else { continue };
                    let face = &part.faces[*fi];
                    let Some(outline) = &self.scene.bodies[*bi].faces[*fi].outline else {
                        continue;
                    };
                    let skin = if mine { 1e3 * self.eps } else { self.eps };
                    for t in ray_surface(&face.surface, p, rd) {
                        if t > skin && outline_contains(face, outline, p + rd * t) {
                            return false;
                        }
                    }
                }
                Occ::Tri(t) => {
                    let skin = if mine {
                        20.0 * b.defl + self.eps
                    } else {
                        2.0 * b.defl + self.eps
                    };
                    let (e1, e2) = (t[1] - t[0], t[2] - t[0]);
                    let h = rd.cross(e2);
                    let det = e1.dot(h);
                    if det.abs() < 1e-300 {
                        continue;
                    }
                    let f = 1.0 / det;
                    let sv = p - t[0];
                    let u = f * sv.dot(h);
                    if !(-1e-9..=1.0 + 1e-9).contains(&u) {
                        continue;
                    }
                    let qv = sv.cross(e1);
                    let v = f * rd.dot(qv);
                    if v < -1e-9 || u + v > 1.0 + 1e-9 {
                        continue;
                    }
                    if f * e2.dot(qv) > skin {
                        return false;
                    }
                }
            }
        }
        true
    }
}

/// Where the ray `p + t·rd` (unit `rd`) meets the surface (planes, cylinders, cones, spheres).
fn ray_surface(s: &Surface, p: Vec3, rd: Vec3) -> Vec<f64> {
    let quad = |a: f64, b: f64, c: f64| -> Vec<f64> {
        if a.abs() < 1e-300 {
            return if b.abs() > 1e-300 {
                vec![-c / b]
            } else {
                Vec::new()
            };
        }
        let disc = b * b - 4.0 * a * c;
        if disc < 0.0 {
            return Vec::new();
        }
        let r = disc.sqrt();
        // the stable pair of roots
        let q = -0.5 * (b + b.signum() * r);
        let mut v = vec![q / a];
        if q.abs() > 1e-300 {
            v.push(c / q);
        }
        v
    };
    match s {
        Surface::Plane(f) => {
            let d = rd.dot(f.z);
            if d.abs() < 1e-12 {
                Vec::new()
            } else {
                vec![(f.o - p).dot(f.z) / d]
            }
        }
        Surface::Cylinder { frame, radius } => {
            let q = p - frame.o;
            let (qp, dp) = (q - frame.z * q.dot(frame.z), rd - frame.z * rd.dot(frame.z));
            quad(dp.dot(dp), 2.0 * qp.dot(dp), qp.dot(qp) - radius * radius)
        }
        Surface::Cone {
            frame,
            radius,
            semi_angle,
        } => {
            let k = semi_angle.tan();
            let q = p - frame.o;
            let (qz, dz) = (q.dot(frame.z), rd.dot(frame.z));
            let (qp, dp) = (q - frame.z * qz, rd - frame.z * dz);
            let r0 = radius + k * qz;
            quad(
                dp.dot(dp) - k * k * dz * dz,
                2.0 * (qp.dot(dp) - k * dz * r0),
                qp.dot(qp) - r0 * r0,
            )
        }
        Surface::Sphere { frame, radius } => {
            let q = p - frame.o;
            quad(rd.dot(rd), 2.0 * q.dot(rd), q.dot(q) - radius * radius)
        }
        _ => Vec::new(),
    }
}

fn cross2(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}

/// Where two segments meet: the fractions along each (`None` for the one only the other's
/// end splits, at an overlap along one line).
fn seg_meet(
    a0: [f64; 2],
    a1: [f64; 2],
    b0: [f64; 2],
    b1: [f64; 2],
    eps: f64,
) -> Vec<(Option<f64>, Option<f64>, bool)> {
    let (r, s) = (
        [a1[0] - a0[0], a1[1] - a0[1]],
        [b1[0] - b0[0], b1[1] - b0[1]],
    );
    let (rl, sl) = (r[0].hypot(r[1]), s[0].hypot(s[1]));
    if rl < 1e-300 || sl < 1e-300 {
        return Vec::new();
    }
    let den = cross2(r, s);
    let w = [b0[0] - a0[0], b0[1] - a0[1]];
    if den.abs() > 1e-9 * rl * sl {
        let (fa, fb) = (cross2(w, s) / den, cross2(w, r) / den);
        let (ea, eb) = (eps / rl, eps / sl);
        if fa >= -ea && fa <= 1.0 + ea && fb >= -eb && fb <= 1.0 + eb {
            return vec![(Some(fa.clamp(0.0, 1.0)), Some(fb.clamp(0.0, 1.0)), true)];
        }
        return Vec::new();
    }
    // along one line: each split at the other's ends
    if cross2(r, w).abs() / rl > eps {
        return Vec::new();
    }
    let mut out = Vec::new();
    for p in [b0, b1] {
        let f = ((p[0] - a0[0]) * r[0] + (p[1] - a0[1]) * r[1]) / (rl * rl);
        if f > 1e-9 && f < 1.0 - 1e-9 {
            out.push((Some(f), None, false));
        }
    }
    for p in [a0, a1] {
        let f = ((p[0] - b0[0]) * s[0] + (p[1] - b0[1]) * s[1]) / (sl * sl);
        if f > 1e-9 && f < 1.0 - 1e-9 {
            out.push((None, Some(f), false));
        }
    }
    out
}

/// Newton on `A(ta) = B(tb)` on the sheet, for a crossing of two exact curves.
fn refine(ax: &Axes, a: &Src, ta: f64, b: &Src, tb: f64, tol: f64) -> Option<(f64, f64)> {
    let (mut ta, mut tb) = (ta, tb);
    for _ in 0..8 {
        let (pa, pb) = (ax.p2(a.point(ta)), ax.p2(b.point(tb)));
        let f = [pa[0] - pb[0], pa[1] - pb[1]];
        if f[0].hypot(f[1]) < 1e-12 * tol.max(1e-300) {
            break;
        }
        let (ja, jb) = (ax.p2(a.deriv(ta)), ax.p2(b.deriv(tb)));
        // [ja, -jb] (dta, dtb) = -f
        let det = ja[0] * -jb[1] - -jb[0] * ja[1];
        if det.abs() < 1e-300 {
            return None;
        }
        let da = (-f[0] * -jb[1] - -jb[0] * -f[1]) / det;
        let db = (ja[0] * -f[1] - -f[0] * ja[1]) / det;
        ta += da;
        tb += db;
    }
    let (pa, pb) = (ax.p2(a.point(ta)), ax.p2(b.point(tb)));
    let ok = (pa[0] - pb[0]).hypot(pa[1] - pb[1]) < 1e-3 * tol
        && ta >= a.t.0
        && ta <= a.t.1
        && tb >= b.t.0
        && tb <= b.t.1;
    ok.then_some((ta, tb))
}

/// The parameters where each line meets another on the sheet.
fn crossings(ax: &Axes, srcs: &[Src], eps: f64, tol: f64) -> Vec<Vec<f64>> {
    let segs: Vec<(usize, usize)> = srcs
        .iter()
        .enumerate()
        .flat_map(|(s, src)| (0..src.p2.len() - 1).map(move |k| (s, k)))
        .collect();
    let mut out = vec![Vec::new(); srcs.len()];
    if segs.is_empty() {
        return out;
    }
    let seg = |&(s, k): &(usize, usize)| (srcs[s].p2[k], srcs[s].p2[k + 1]);
    let boxes: Vec<([f64; 2], [f64; 2])> = segs
        .iter()
        .map(|sk| {
            let (a, b) = seg(sk);
            (
                [a[0].min(b[0]) - eps, a[1].min(b[1]) - eps],
                [a[0].max(b[0]) + eps, a[1].max(b[1]) + eps],
            )
        })
        .collect();
    let (lo, hi) = bounds2(boxes.iter().flat_map(|b| [b.0, b.1]));
    let mut grid = Grid::new(lo, hi, segs.len());
    for (k, b) in boxes.iter().enumerate() {
        grid.insert(k as u32, b.0, b.1);
    }
    let param = |s: usize, k: usize, f: f64| {
        let ts = &srcs[s].ts;
        ts[k] + (ts[k + 1] - ts[k]) * f
    };
    for (c, cell) in grid.cells.iter().enumerate() {
        let (ci, cj) = (c % grid.nx, c / grid.nx);
        for x in 0..cell.len() {
            for y in x + 1..cell.len() {
                let (i, j) = (cell[x] as usize, cell[y] as usize);
                let ((si, ki), (sj, kj)) = (segs[i], segs[j]);
                if si == sj {
                    let n = srcs[si].p2.len() - 1;
                    let d = ki.abs_diff(kj);
                    if d <= 1 || (srcs[si].closed && d == n - 1) {
                        continue;
                    }
                }
                let (bi, bj) = (boxes[i], boxes[j]);
                if bi.0[0] > bj.1[0] || bj.0[0] > bi.1[0] || bi.0[1] > bj.1[1] || bj.0[1] > bi.1[1]
                {
                    continue;
                }
                // each pair once: in the cell of the low corner of the boxes' overlap
                if grid.ij([bi.0[0].max(bj.0[0]), bi.0[1].max(bj.0[1])]) != (ci, cj) {
                    continue;
                }
                let (a0, a1) = seg(&segs[i]);
                let (b0, b1) = seg(&segs[j]);
                for (fa, fb, proper) in seg_meet(a0, a1, b0, b1, eps) {
                    let (a, b) = (&srcs[si], &srcs[sj]);
                    let mut ta = fa.map(|f| param(si, ki, f));
                    let mut tb = fb.map(|f| param(sj, kj, f));
                    if let (true, Some(x), Some(y)) = (proper, ta, tb) {
                        let exact =
                            matches!(a.geo, Geo::Exact(_)) && matches!(b.geo, Geo::Exact(_));
                        let lines = a.shape == Shape::Line && b.shape == Shape::Line;
                        if exact && !lines {
                            if let Some((x, y)) = refine(ax, a, x, b, y, tol) {
                                ta = Some(x);
                                tb = Some(y);
                            }
                        }
                    }
                    if let Some(t) = ta {
                        out[si].push(t);
                    }
                    if let Some(t) = tb {
                        out[sj].push(t);
                    }
                }
            }
        }
    }
    out
}

/// A piece of a line and whether it is seen.
struct Piece {
    src: usize,
    a: f64,
    b: f64,
    visible: bool,
    /// The line turns back at `b`: not joined to the next piece.
    turn_end: bool,
}

/// Splits a piece where its visibility changes (three test points, then sixteen and halving).
fn piece_visibility(
    ax: &Axes,
    occ: &Occluders,
    s: &Src,
    a: f64,
    b: f64,
    tol: f64,
) -> Vec<(f64, f64, bool)> {
    let vis = |t: f64| occ.visible(s.point(t), s.body, &s.own);
    let at = |f: f64| a + (b - a) * f;
    let (pa, pb) = (ax.p2(s.point(a)), ax.p2(s.point(b)));
    let len = (pa[0] - pb[0]).hypot(pa[1] - pb[1]);
    let mid = vis(at(0.5));
    if len < 20.0 * tol || (vis(at(0.15)) == mid && vis(at(0.85)) == mid) {
        return vec![(a, b, mid)];
    }
    let n = 16;
    let fs: Vec<f64> = (0..n).map(|k| (k as f64 + 0.5) / n as f64).collect();
    let st: Vec<bool> = fs.iter().map(|&f| vis(at(f))).collect();
    let mut out = Vec::new();
    let mut start = a;
    for k in 1..n {
        if st[k] != st[k - 1] {
            let (mut lo, mut hi) = (at(fs[k - 1]), at(fs[k]));
            for _ in 0..30 {
                let m = 0.5 * (lo + hi);
                if vis(m) == st[k - 1] {
                    lo = m;
                } else {
                    hi = m;
                }
            }
            let c = 0.5 * (lo + hi);
            out.push((start, c, st[k - 1]));
            start = c;
        }
    }
    out.push((start, b, st[n - 1]));
    out
}

/// The view of the scene seen as `spec` says, its lines sorted into visible and hidden.
pub fn view(scene: &Scene, spec: &ViewSpec) -> View {
    view_of(scene, spec, &|_| true)
}

/// The same, with the lines of the bodies `which` names alone (the others hide them as ever).
pub fn view_of(scene: &Scene, spec: &ViewSpec, which: &dyn Fn(usize) -> bool) -> View {
    let ax = Axes::new(spec);
    let size = scene.size;
    let tol = 1e-4 * size;
    let eps = 1e-7 * size;
    let (lo, hi) = bounds2(scene.points.iter().map(|p| ax.p2(*p)));
    let mut v = View {
        name: spec.name.into(),
        right: ax.right,
        up: ax.up,
        dir: ax.dir,
        ..View::default()
    };
    if scene.points.is_empty() {
        return v;
    }
    v.min = lo;
    v.max = hi;
    // the lines: edges, then outlines
    let mut srcs: Vec<Src> = Vec::new();
    for (bi, b) in scene.bodies.iter().enumerate() {
        for (curve, (t0, t1), own) in &b.edges {
            let closed = curve.period().is_some_and(|p| (t1 - t0 - p).abs() < 1e-9);
            if let Some(s) = make_src(
                &ax,
                bi,
                own.clone(),
                Geo::Exact(curve.clone()),
                (*t0, *t1),
                closed,
                false,
                tol,
            ) {
                srcs.push(s);
            }
        }
        for poly in &b.polys {
            if poly.len() >= 2 {
                let n = (poly.len() - 1) as f64;
                if let Some(s) = make_src(
                    &ax,
                    bi,
                    vec![0],
                    Geo::Poly(poly.clone()),
                    (0.0, n),
                    false,
                    false,
                    tol,
                ) {
                    srcs.push(s);
                }
            }
        }
        if let Some(m) = b.mesh {
            for poly in chain(&mesh_silhouettes(m, ax.dir, size * 1e-7), size * 1e-7) {
                let n = (poly.len() - 1) as f64;
                if let Some(s) = make_src(
                    &ax,
                    bi,
                    vec![0],
                    Geo::Poly(poly),
                    (0.0, n),
                    false,
                    true,
                    tol,
                ) {
                    srcs.push(s);
                }
            }
        }
        if b.part.is_some() {
            for fi in 0..b.faces.len() {
                face_outlines(&ax, bi, b, fi, tol, &mut srcs);
            }
        }
    }
    if srcs.is_empty() {
        return v;
    }
    let occ = Occluders::new(scene, &ax);
    let splits = crossings(&ax, &srcs, eps, tol);
    let p2 = |s: &Src, t: f64| ax.p2(s.point(t));
    let close = |a: [f64; 2], b: [f64; 2]| (a[0] - b[0]).hypot(a[1] - b[1]) < 10.0 * eps;
    let mut pieces: Vec<Piece> = Vec::new();
    for (si, (s, sp)) in srcs.iter().zip(splits).enumerate() {
        let mut cuts: Vec<(f64, bool)> = sp
            .into_iter()
            .map(|t| (t, false))
            .chain(s.turns.iter().map(|&t| (t, true)))
            .collect();
        cuts.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut stops: Vec<(f64, bool)> = vec![(s.t.0, false)];
        let end = p2(s, s.t.1);
        for (t, turn) in cuts {
            let first = stops.len() == 1;
            let last = stops.last_mut().unwrap();
            let q = p2(s, t);
            if t <= last.0 || close(q, p2(s, last.0)) {
                last.1 |= turn && !first;
                continue;
            }
            if t >= s.t.1 || close(q, end) {
                continue;
            }
            stops.push((t, turn));
        }
        stops.push((s.t.1, false));
        for w in stops.windows(2) {
            let parts = piece_visibility(&ax, &occ, s, w[0].0, w[1].0, tol);
            let n = parts.len();
            for (k, (a, b, visible)) in parts.into_iter().enumerate() {
                pieces.push(Piece {
                    src: si,
                    a,
                    b,
                    visible,
                    turn_end: k + 1 == n && w[1].1,
                });
            }
        }
    }
    let dropped = covered(&ax, &srcs, &pieces, tol);
    // join consecutive kept pieces of a line that are seen alike
    let mut runs: Vec<(usize, f64, f64, bool, bool)> = Vec::new();
    let mut k = 0;
    while k < pieces.len() {
        let si = pieces[k].src;
        let s = &srcs[si];
        let first = runs.len();
        let mut prev: Option<usize> = None;
        while k < pieces.len() && pieces[k].src == si {
            let pc = &pieces[k];
            if !dropped[k] {
                let joins = prev.is_some_and(|p| {
                    !dropped[p]
                        && pieces[p].visible == pc.visible
                        && !pieces[p].turn_end
                        && k == p + 1
                });
                match runs.last_mut().filter(|_| joins) {
                    Some(run) => run.2 = pc.b,
                    None => runs.push((si, pc.a, pc.b, pc.visible, false)),
                }
            }
            prev = Some(k);
            k += 1;
        }
        if s.closed && runs.len() > first {
            let n = runs.len();
            let (r0, rl) = (runs[first], runs[n - 1]);
            let period = s.t.1 - s.t.0;
            if n - first == 1 {
                if r0.1 == s.t.0 && r0.2 == s.t.1 {
                    runs[first].4 = true;
                }
            } else if r0.1 == s.t.0 && rl.2 == s.t.1 && r0.3 == rl.3 {
                runs[first] = (si, rl.1, r0.2 + period, r0.3, false);
                runs.pop();
            }
        }
    }
    for (si, a, b, visible, full) in runs {
        let s = &srcs[si];
        if !which(s.body) {
            continue;
        }
        let kind = if visible { Kind::Visible } else { Kind::Hidden };
        match s.shape {
            Shape::Line => v.lines.push(Line {
                a: p2(s, a),
                b: p2(s, b),
                kind,
            }),
            Shape::Arc { c, r } => {
                let ang = |p: [f64; 2]| (p[1] - c[1]).atan2(p[0] - c[0]);
                if full {
                    v.arcs.push(CircArc {
                        c,
                        r,
                        a0: 0.0,
                        a1: TAU,
                        kind,
                    });
                    continue;
                }
                let (s0, e0, m) = (ang(p2(s, a)), ang(p2(s, b)), ang(p2(s, 0.5 * (a + b))));
                // counter-clockwise from one end to the other through the middle
                let ccw = |from: f64, to: f64| {
                    let span = (to - from).rem_euclid(TAU);
                    let mid = (m - from).rem_euclid(TAU);
                    (mid < span).then_some((from, from + span))
                };
                if let Some((a0, a1)) = ccw(s0, e0).or_else(|| ccw(e0, s0)) {
                    v.arcs.push(CircArc { c, r, a0, a1, kind });
                }
            }
            Shape::Other => {
                let pts: Vec<[f64; 2]> = s.params(a, b, tol).iter().map(|&t| p2(s, t)).collect();
                for w in pts.windows(2) {
                    v.lines.push(Line {
                        a: w[0],
                        b: w[1],
                        kind,
                    });
                }
            }
        }
    }
    v.lines
        .retain(|l| (l.a[0] - l.b[0]).hypot(l.a[1] - l.b[1]) > 10.0 * eps);
    v.arcs = merge_arcs(std::mem::take(&mut v.arcs), 10.0 * eps);
    // (the triangles of what is round fall short of it, not alike on both sides)
    let ends = v.lines.iter().flat_map(|l| [l.a, l.b]);
    let round = v.arcs.iter().map(CircArc::bounds);
    for p in ends.chain(round.flat_map(|(a, b)| [a, b])) {
        v.min = [v.min[0].min(p[0]), v.min[1].min(p[1])];
        v.max = [v.max[0].max(p[0]), v.max[1].max(p[1])];
    }
    v
}

/// Arcs of one circle seen alike that meet end to end joined into one (a whole circle when
/// they go all the way round).
fn merge_arcs(arcs: Vec<CircArc>, eps: f64) -> Vec<CircArc> {
    let mut groups: Vec<Vec<CircArc>> = Vec::new();
    for a in arcs {
        let same = |g: &Vec<CircArc>| {
            let b = &g[0];
            b.kind == a.kind
                && (b.r - a.r).abs() < eps
                && (b.c[0] - a.c[0]).hypot(b.c[1] - a.c[1]) < eps
        };
        match groups.iter_mut().find(|g| same(g)) {
            Some(g) => g.push(a),
            None => groups.push(vec![a]),
        }
    }
    let mut out = Vec::new();
    for mut g in groups {
        let gap = eps / g[0].r.max(1e-300);
        for a in &mut g {
            let shift = a.a0.div_euclid(TAU) * TAU;
            a.a0 -= shift;
            a.a1 -= shift;
        }
        g.sort_by(|a, b| a.a0.total_cmp(&b.a0));
        let mut merged: Vec<CircArc> = Vec::new();
        for a in g {
            match merged.last_mut() {
                Some(m) if a.a0 <= m.a1 + gap => m.a1 = m.a1.max(a.a1),
                _ => merged.push(a),
            }
        }
        // round the closing angle
        if merged.len() > 1 {
            let last = merged.len() - 1;
            if merged[last].a1 + gap >= merged[0].a0 + TAU {
                let first = merged.remove(0);
                let l = merged.last_mut().unwrap();
                l.a1 = l.a1.max(first.a1 + TAU);
            }
        }
        for mut m in merged {
            if m.a1 - m.a0 >= TAU - gap {
                m.a0 = 0.0;
                m.a1 = TAU;
            }
            out.push(m);
        }
    }
    out
}

/// The pieces left out: those lying along a visible piece while hidden, or along a nearer
/// piece seen alike (on a tie, an edge before an outline, the earlier before the later).
fn covered(ax: &Axes, srcs: &[Src], pieces: &[Piece], tol: f64) -> Vec<bool> {
    let polys: Vec<(Vec<[f64; 2]>, Vec<f64>)> = pieces
        .iter()
        .map(|pc| {
            let s = &srcs[pc.src];
            let ts = s.params(pc.a, pc.b, tol);
            let pts: Vec<Vec3> = ts.iter().map(|&t| s.point(t)).collect();
            (
                pts.iter().map(|p| ax.p2(*p)).collect(),
                pts.iter().map(|p| ax.depth(*p)).collect(),
            )
        })
        .collect();
    let cov = 2.0 * tol;
    let segs: Vec<(usize, usize)> = polys
        .iter()
        .enumerate()
        .flat_map(|(i, (p, _))| (0..p.len().saturating_sub(1)).map(move |k| (i, k)))
        .collect();
    let (lo, hi) = bounds2(polys.iter().flat_map(|(p, _)| p.iter().copied()));
    let mut grid = Grid::new(
        [lo[0] - cov, lo[1] - cov],
        [hi[0] + cov, hi[1] + cov],
        segs.len(),
    );
    for (k, &(i, j)) in segs.iter().enumerate() {
        let p = &polys[i].0;
        let (a, b) = (p[j], p[j + 1]);
        grid.insert(
            k as u32,
            [a[0].min(b[0]) - cov, a[1].min(b[1]) - cov],
            [a[0].max(b[0]) + cov, a[1].max(b[1]) + cov],
        );
    }
    let rank = |s: &Src| u8::from(s.outline);
    (0..pieces.len())
        .map(|pi| {
            let pc = &pieces[pi];
            let s = &srcs[pc.src];
            [0.25, 0.5, 0.75].iter().all(|f| {
                let t = pc.a + (pc.b - pc.a) * f;
                let p = s.point(t);
                let (q, d) = (ax.p2(p), ax.depth(p));
                let tg = ax.p2(s.deriv(t));
                let tl = tg[0].hypot(tg[1]);
                if tl < 1e-300 {
                    return false;
                }
                let tg = [tg[0] / tl, tg[1] / tl];
                grid.at(q).iter().any(|&k| {
                    let (oi, j) = segs[k as usize];
                    if oi == pi {
                        return false;
                    }
                    let (pts, dep) = &polys[oi];
                    let (a, b) = (pts[j], pts[j + 1]);
                    let ab = [b[0] - a[0], b[1] - a[1]];
                    let l = ab[0].hypot(ab[1]);
                    if l < 1e-300 || cross2(ab, tg).abs() > 0.15 * l {
                        return false;
                    }
                    let f = ((q[0] - a[0]) * ab[0] + (q[1] - a[1]) * ab[1]) / (l * l);
                    if !(-1e-9..=1.0 + 1e-9).contains(&f) {
                        return false;
                    }
                    let f = f.clamp(0.0, 1.0);
                    let foot = [a[0] + ab[0] * f, a[1] + ab[1] * f];
                    if (foot[0] - q[0]).hypot(foot[1] - q[1]) > cov {
                        return false;
                    }
                    let o = &pieces[oi];
                    let od = dep[j] + (dep[j + 1] - dep[j]) * f;
                    if !o.visible && pc.visible {
                        return false;
                    }
                    if o.visible && !pc.visible {
                        return true;
                    }
                    if (od - d).abs() > cov {
                        return od < d;
                    }
                    (rank(&srcs[o.src]), oi) < (rank(s), pi)
                })
            })
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::primitives::box_part;
    use crate::profile::{extrude, Profile};
    use nurbix_mesh::drawing::standard_views;

    fn front() -> ViewSpec {
        standard_views()[0]
    }

    fn count(v: &View, kind: Kind) -> usize {
        v.lines.iter().filter(|l| l.kind == kind).count()
            + v.arcs.iter().filter(|a| a.kind == kind).count()
    }

    #[test]
    fn a_box_seen_from_the_front_is_four_visible_lines_and_its_back_edges_are_covered() {
        let part = box_part(40.0, 30.0, 20.0);
        let scene = prepare(&[HlrBody::Brep(&part)]);
        let v = view(&scene, &front());
        assert_eq!(count(&v, Kind::Visible), 4, "{:?}", v.lines);
        assert_eq!(count(&v, Kind::Hidden), 0, "{:?}", v.lines);
        // in the isometric view nine edges show and three are hidden
        let v = view(&scene, &standard_views()[3]);
        assert_eq!(
            (count(&v, Kind::Visible), count(&v, Kind::Hidden)),
            (9, 3),
            "{:?}",
            v.lines
        );
    }

    #[test]
    fn a_plate_with_a_hole_draws_the_hole_as_an_arc_from_above_and_hidden_lines_from_the_front() {
        let plate = Profile::rectangle(60.0, 40.0).with_circular_hole([30.0, 20.0], 8.0);
        let part = extrude(&plate, &Frame::world(), 10.0).unwrap();
        let scene = prepare(&[HlrBody::Brep(&part)]);
        // from above (the top view looks down)
        let top = standard_views()[1];
        let v = view(&scene, &top);
        let circles: Vec<&CircArc> = v.arcs.iter().filter(|a| a.kind == Kind::Visible).collect();
        assert!(!circles.is_empty(), "{:?}", v.arcs);
        let turned: f64 = circles.iter().map(|a| a.a1 - a.a0).sum();
        // the top circle shows whole; the bottom one lies under it
        assert!((turned - TAU).abs() < 1e-6, "{turned}");
        for a in &circles {
            assert!((a.r - 8.0).abs() < 1e-12);
        }
        // from the front the hole is two hidden lines (its outlines) at x 22 and 38
        let v = view(&scene, &front());
        let hidden: Vec<&Line> = v.lines.iter().filter(|l| l.kind == Kind::Hidden).collect();
        assert_eq!(hidden.len(), 2, "{:?}", v.lines);
        let mut xs: Vec<f64> = hidden.iter().map(|l| l.a[0]).collect();
        xs.sort_by(f64::total_cmp);
        assert!(
            (xs[0] - 22.0).abs() < 1e-9 && (xs[1] - 38.0).abs() < 1e-9,
            "{xs:?}"
        );
        assert_eq!(count(&v, Kind::Visible), 4);
    }

    #[test]
    fn a_box_in_front_of_another_hides_the_middle_of_its_edge_exactly() {
        let back = box_part(100.0, 10.0, 10.0);
        let mut front_box = box_part(20.0, 10.0, 30.0).transformed(
            &crate::xform::Xform::translation(Vec3::new(40.0, -20.0, -10.0)),
        );
        front_box.name = "front".into();
        let scene = prepare(&[HlrBody::Brep(&back), HlrBody::Brep(&front_box)]);
        let v = view(&scene, &front());
        // the back box's top edge (z 10) is hidden from x 40 to 60
        let hidden: Vec<&Line> = v
            .lines
            .iter()
            .filter(|l| {
                l.kind == Kind::Hidden
                    && (l.a[1] - 10.0).abs() < 1e-9
                    && (l.b[1] - 10.0).abs() < 1e-9
            })
            .collect();
        assert_eq!(hidden.len(), 1, "{:?}", v.lines);
        let (x0, x1) = (
            hidden[0].a[0].min(hidden[0].b[0]),
            hidden[0].a[0].max(hidden[0].b[0]),
        );
        assert!(
            (x0 - 40.0).abs() < 1e-9 && (x1 - 60.0).abs() < 1e-9,
            "{x0} {x1}"
        );
    }

    #[test]
    fn a_cylinder_from_the_side_is_two_exact_rulings_and_its_end_circles_seen_edge_on() {
        // radius 5, height 20, standing on the origin along z
        let cyl = crate::primitives::cylinder_part(5.0, 20.0);
        let scene = prepare(&[HlrBody::Brep(&cyl)]);
        let v = view(&scene, &front());
        let vis: Vec<&Line> = v.lines.iter().filter(|l| l.kind == Kind::Visible).collect();
        // the outline at x ±5 from z 0 to 20, the end circles as lines at z 0 and 20
        let upright = |x: f64| {
            vis.iter().any(|l| {
                (l.a[0] - x).abs() < 1e-9
                    && (l.b[0] - x).abs() < 1e-9
                    && (l.a[1] - l.b[1]).abs() > 20.0 - 1e-6
            })
        };
        assert!(upright(-5.0) && upright(5.0), "{:?}", v.lines);
        let across = |z: f64| {
            vis.iter()
                .filter(|l| (l.a[1] - z).abs() < 1e-9 && (l.b[1] - z).abs() < 1e-9)
                .map(|l| (l.a[0] - l.b[0]).abs())
                .sum::<f64>()
        };
        assert!(
            (across(0.0) - 10.0).abs() < 1e-6 && (across(20.0) - 10.0).abs() < 1e-6,
            "{:?}",
            v.lines
        );
        assert_eq!(count(&v, Kind::Hidden), 0, "{:?}", v.lines);
        assert!(v.arcs.is_empty());
    }

    #[test]
    fn a_mesh_body_hides_an_exact_one_behind_it() {
        // a meshed box in front of the middle of a long B-Rep bar, as in the box test
        let back = box_part(100.0, 10.0, 10.0);
        let mut mesh = nurbix_mesh::shapes::cuboid(20.0, 10.0, 30.0);
        for p in &mut mesh.vertices {
            *p += Vec3::new(40.0, -20.0, -10.0);
        }
        let edges: Vec<Vec<Vec3>> = Vec::new();
        let scene = prepare(&[
            HlrBody::Brep(&back),
            HlrBody::Mesh {
                mesh: &mesh,
                edges: &edges,
            },
        ]);
        let v = view(&scene, &front());
        let hidden: Vec<&Line> = v
            .lines
            .iter()
            .filter(|l| l.kind == Kind::Hidden && (l.a[1] - 10.0).abs() < 1e-9)
            .collect();
        assert_eq!(hidden.len(), 1, "{:?}", v.lines);
        let x0 = hidden[0].a[0].min(hidden[0].b[0]);
        let x1 = hidden[0].a[0].max(hidden[0].b[0]);
        assert!(
            (x0 - 40.0).abs() < 1e-6 && (x1 - 60.0).abs() < 1e-6,
            "{x0} {x1}"
        );
    }

    #[test]
    fn a_ball_is_one_whole_circle_from_any_side() {
        let ball = crate::primitives::sphere_part(10.0);
        let scene = prepare(&[HlrBody::Brep(&ball)]);
        for spec in standard_views() {
            let v = view(&scene, &spec);
            let vis: Vec<&CircArc> = v.arcs.iter().filter(|a| a.kind == Kind::Visible).collect();
            // the ball's equator (an edge) touches the outline where it turns: a hair of the
            // outline there lies under it
            let turned: f64 = vis.iter().map(|a| a.a1 - a.a0).sum();
            assert!((turned - TAU).abs() < 1e-3, "{}: {:?}", spec.name, v.arcs);
            assert!(vis.len() <= 2, "{}: {:?}", spec.name, v.arcs);
            assert!(vis.iter().all(|a| (a.r - 10.0).abs() < 1e-12));
        }
    }
}
