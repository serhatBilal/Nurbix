//! Boolean operations on closed triangle meshes using BSP trees.
//!
//! Inputs must be closed and consistently oriented (outward normals). [`boolean`] and
//! [`boolean_tagged`] first try [`crate::corefine`] (exact predicates, a closed result without
//! T-junctions) and come here only where it declines: inputs touching in special position, or
//! not closed. The BSP's result may contain T-junctions (it is not edge-welded), but is
//! geometrically exact up to the tolerance. Vertex normals are interpolated through its splits
//! so curved surfaces keep smooth shading.

use crate::TriMesh;
use nurbix_nurbs::Vec3;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BoolOp {
    Union,
    Subtract,
    Intersect,
    /// The first solid as it is, its faces parted where the second crosses them.
    Imprint,
}

#[derive(Clone, Copy)]
struct Vertex {
    pos: Vec3,
    n: Vec3,
}

impl Vertex {
    fn lerp(self, o: Vertex, t: f64) -> Vertex {
        Vertex {
            pos: self.pos + (o.pos - self.pos) * t,
            n: self.n + (o.n - self.n) * t,
        }
    }
}

#[derive(Clone, Copy)]
struct Plane {
    n: Vec3,
    w: f64,
}

impl Plane {
    fn from_points(a: Vec3, b: Vec3, c: Vec3) -> Option<Plane> {
        let n = (b - a).cross(c - a);
        let l = n.length();
        (l > 0.0).then(|| {
            let n = n / l;
            Plane { n, w: n.dot(a) }
        })
    }
    fn flip(&mut self) {
        self.n = -self.n;
        self.w = -self.w;
    }
}

#[derive(Clone)]
struct Polygon {
    verts: Vec<Vertex>,
    plane: Plane,
    /// Caller-defined label that survives splitting (e.g. the source face id).
    tag: u32,
}

impl Polygon {
    fn new(verts: Vec<Vertex>, tag: u32) -> Option<Polygon> {
        let plane = Plane::from_points(verts[0].pos, verts[1].pos, verts[2].pos)?;
        Some(Polygon { verts, plane, tag })
    }
    fn flip(&mut self) {
        self.verts.reverse();
        for v in &mut self.verts {
            v.n = -v.n;
        }
        self.plane.flip();
    }
}

const COPLANAR: u8 = 0;
const FRONT: u8 = 1;
const BACK: u8 = 2;
const SPANNING: u8 = 3;

struct Splitter {
    eps: f64,
    /// Vertices classified so far, and how many may be: past that the boolean is given up
    /// (left to run, a crumpled operand may take minutes and gigabytes).
    work: std::cell::Cell<u64>,
    limit: u64,
}

impl Splitter {
    fn spent(&self) -> bool {
        self.work.get() > self.limit
    }
    fn split(
        &self,
        plane: &Plane,
        poly: &Polygon,
        cf: &mut Vec<Polygon>,
        cb: &mut Vec<Polygon>,
        f: &mut Vec<Polygon>,
        b: &mut Vec<Polygon>,
    ) {
        self.work.set(self.work.get() + poly.verts.len() as u64);
        let mut ptype = COPLANAR;
        let types: Vec<u8> = poly
            .verts
            .iter()
            .map(|v| {
                let t = plane.n.dot(v.pos) - plane.w;
                let ty = if t < -self.eps {
                    BACK
                } else if t > self.eps {
                    FRONT
                } else {
                    COPLANAR
                };
                ptype |= ty;
                ty
            })
            .collect();
        match ptype {
            COPLANAR => {
                if plane.n.dot(poly.plane.n) > 0.0 {
                    cf.push(poly.clone())
                } else {
                    cb.push(poly.clone())
                }
            }
            FRONT => f.push(poly.clone()),
            BACK => b.push(poly.clone()),
            _ => {
                let (mut fv, mut bv) = (Vec::new(), Vec::new());
                let n = poly.verts.len();
                for i in 0..n {
                    let j = (i + 1) % n;
                    let (ti, tj) = (types[i], types[j]);
                    let (vi, vj) = (poly.verts[i], poly.verts[j]);
                    if ti != BACK {
                        fv.push(vi);
                    }
                    if ti != FRONT {
                        bv.push(vi);
                    }
                    if (ti | tj) == SPANNING {
                        let t = (plane.w - plane.n.dot(vi.pos)) / plane.n.dot(vj.pos - vi.pos);
                        let v = vi.lerp(vj, t);
                        fv.push(v);
                        bv.push(v);
                    }
                }
                if fv.len() >= 3 {
                    if let Some(p) = Polygon::new(fv, poly.tag) {
                        f.push(p);
                    }
                }
                if bv.len() >= 3 {
                    if let Some(p) = Polygon::new(bv, poly.tag) {
                        b.push(p);
                    }
                }
            }
        }
    }
}

#[derive(Default)]
struct Node {
    plane: Option<Plane>,
    front: Option<Box<Node>>,
    back: Option<Box<Node>>,
    polygons: Vec<Polygon>,
}

impl Node {
    fn new(polys: Vec<Polygon>, sp: &Splitter) -> Node {
        let mut n = Node::default();
        n.build(polys, sp);
        n
    }

    fn invert(&mut self) {
        for p in &mut self.polygons {
            p.flip();
        }
        if let Some(pl) = &mut self.plane {
            pl.flip();
        }
        if let Some(f) = &mut self.front {
            f.invert();
        }
        if let Some(b) = &mut self.back {
            b.invert();
        }
        std::mem::swap(&mut self.front, &mut self.back);
    }

    fn clip_polygons(&self, polys: Vec<Polygon>, sp: &Splitter) -> Vec<Polygon> {
        let Some(plane) = &self.plane else {
            return polys;
        };
        if sp.spent() {
            return Vec::new();
        }
        let (mut front, mut back) = (Vec::new(), Vec::new());
        for p in &polys {
            let (mut cf, mut cb) = (Vec::new(), Vec::new());
            sp.split(plane, p, &mut cf, &mut cb, &mut front, &mut back);
            front.extend(cf);
            back.extend(cb);
        }
        let mut front = match &self.front {
            Some(f) => f.clip_polygons(front, sp),
            None => front,
        };
        let back = match &self.back {
            Some(b) => b.clip_polygons(back, sp),
            None => Vec::new(), // inside a solid leaf: discard
        };
        front.extend(back);
        front
    }

    fn clip_to(&mut self, other: &Node, sp: &Splitter) {
        self.polygons = other.clip_polygons(std::mem::take(&mut self.polygons), sp);
        if let Some(f) = &mut self.front {
            f.clip_to(other, sp);
        }
        if let Some(b) = &mut self.back {
            b.clip_to(other, sp);
        }
    }

    fn all_polygons(&self) -> Vec<Polygon> {
        let mut out = self.polygons.clone();
        if let Some(f) = &self.front {
            out.extend(f.all_polygons());
        }
        if let Some(b) = &self.back {
            out.extend(b.all_polygons());
        }
        out
    }

    fn build(&mut self, polys: Vec<Polygon>, sp: &Splitter) {
        nurbix_nurbs::work::checkpoint();
        if polys.is_empty() || sp.spent() {
            return;
        }
        // a new node takes its plane from its first polygon, and that polygon lies in it
        // (one so thin that its own plane does not hold it would otherwise be split by it
        // without end, each piece again the first of a new node)
        let mut rest = &polys[..];
        let plane = match self.plane {
            Some(plane) => plane,
            None => {
                self.plane = Some(polys[0].plane);
                self.polygons.push(polys[0].clone());
                rest = &polys[1..];
                polys[0].plane
            }
        };
        let (mut front, mut back) = (Vec::new(), Vec::new());
        for p in rest {
            let (mut cf, mut cb) = (Vec::new(), Vec::new());
            sp.split(&plane, p, &mut cf, &mut cb, &mut front, &mut back);
            self.polygons.extend(cf);
            self.polygons.extend(cb);
        }
        // (not held while the children are built: on a convex mesh every polygon lies in
        // front of every other's plane, the tree is a chain as long as the mesh, and each
        // level keeping its list would hold the square of its size)
        drop(polys);
        if !front.is_empty() {
            self.front
                .get_or_insert_with(Default::default)
                .build(front, sp);
        }
        if !back.is_empty() {
            self.back
                .get_or_insert_with(Default::default)
                .build(back, sp);
        }
    }
}

fn to_polygons(m: &TriMesh, tags: &[u32]) -> Vec<Polygon> {
    let smooth = m.normals.len() == m.vertices.len();
    m.triangles
        .iter()
        .enumerate()
        .filter_map(|(ti, t)| {
            let face = {
                let [a, b, c] = t.map(|i| m.vertices[i as usize]);
                let n = (b - a).cross(c - a);
                let l = n.length();
                if l > 0.0 {
                    n / l
                } else {
                    return None;
                }
            };
            let verts = t
                .iter()
                .map(|&i| Vertex {
                    pos: m.vertices[i as usize],
                    n: if smooth { m.normals[i as usize] } else { face },
                })
                .collect();
            Polygon::new(verts, tags.get(ti).copied().unwrap_or(0))
        })
        .collect()
}

fn to_mesh(polys: Vec<Polygon>) -> (TriMesh, Vec<u32>) {
    let mut out = TriMesh::default();
    let mut tags = Vec::new();
    for p in polys {
        let base = out.vertices.len() as u32;
        for v in &p.verts {
            out.vertices.push(v.pos);
            let l = v.n.length();
            out.normals.push(if l > 0.0 { v.n / l } else { p.plane.n });
        }
        for i in 1..p.verts.len() as u32 - 1 {
            out.triangles.push([base, base + i, base + i + 1]);
            tags.push(p.tag);
        }
    }
    (out, tags)
}

fn run(
    a: &TriMesh,
    ta: &[u32],
    b: &TriMesh,
    tb: &[u32],
    op: BoolOp,
    limit: u64,
) -> Option<(TriMesh, Vec<u32>)> {
    let diag = [a, b]
        .iter()
        .filter_map(|m| m.bounds())
        .map(|(lo, hi)| (hi - lo).length())
        .fold(0.0f64, f64::max)
        .max(1e-9);
    let sp = Splitter {
        eps: 1e-9 * diag.max(1.0) + 1e-7 * diag,
        work: std::cell::Cell::new(0),
        limit,
    };
    let mut a = Node::new(to_polygons(a, ta), &sp);
    let mut b = Node::new(to_polygons(b, tb), &sp);
    match op {
        BoolOp::Union => {
            a.clip_to(&b, &sp);
            b.clip_to(&a, &sp);
            b.invert();
            b.clip_to(&a, &sp);
            b.invert();
            let bp = b.all_polygons();
            a.build(bp, &sp);
        }
        BoolOp::Subtract => {
            a.invert();
            a.clip_to(&b, &sp);
            b.clip_to(&a, &sp);
            b.invert();
            b.clip_to(&a, &sp);
            b.invert();
            let bp = b.all_polygons();
            a.build(bp, &sp);
            a.invert();
        }
        BoolOp::Intersect => {
            a.invert();
            b.clip_to(&a, &sp);
            b.invert();
            a.clip_to(&b, &sp);
            b.clip_to(&a, &sp);
            let bp = b.all_polygons();
            a.build(bp, &sp);
            a.invert();
        }
        // (faces are what is parted: triangles stay as they are)
        BoolOp::Imprint => {}
    }
    (!sp.spent()).then(|| to_mesh(a.all_polygons()))
}

/// The triangles of `a` (any mesh, closed or not; `tags_a` one label per triangle) cut by the
/// closed mesh `b`: what lies outside `b`, or with `inside` what lies inside it. Every piece
/// keeps the label of the triangle it is cut from. `None` when the work passes `limit`.
pub fn clip_tagged(
    a: &TriMesh,
    tags_a: &[u32],
    b: &TriMesh,
    inside: bool,
    limit: u64,
) -> Option<(TriMesh, Vec<u32>)> {
    let (a, b, ta) = (a.clone(), b.clone(), tags_a.to_vec());
    std::thread::Builder::new()
        .stack_size(512 << 20)
        .spawn(move || {
            let diag = [&a, &b]
                .iter()
                .filter_map(|m| m.bounds())
                .map(|(lo, hi)| (hi - lo).length())
                .fold(0.0f64, f64::max)
                .max(1e-9);
            let sp = Splitter {
                eps: 1e-9 * diag.max(1.0) + 1e-7 * diag,
                work: std::cell::Cell::new(0),
                limit,
            };
            let mut solid = Node::new(to_polygons(&b, &[]), &sp);
            if inside {
                solid.invert();
            }
            let kept = solid.clip_polygons(to_polygons(&a, &ta), &sp);
            (!sp.spent()).then(|| to_mesh(kept))
        })
        .expect("spawn clip thread")
        .join()
        .ok()
        .flatten()
}

/// Boolean combination of two closed meshes. Runs on a worker thread with a large stack
/// because BSP recursion depth grows with mesh complexity.
pub fn boolean(a: &TriMesh, b: &TriMesh, op: BoolOp) -> TriMesh {
    boolean_tagged(a, &[], b, &[], op).0
}

/// Like [`boolean`], but every input triangle carries a label (`tags_a[i]` for triangle `i` of
/// `a`, likewise `tags_b`) that is inherited by all result triangles cut from it.
/// Returns the result and one tag per result triangle.
pub fn boolean_tagged(
    a: &TriMesh,
    tags_a: &[u32],
    b: &TriMesh,
    tags_b: &[u32],
    op: BoolOp,
) -> (TriMesh, Vec<u32>) {
    if let Ok(r) = crate::corefine::boolean_tagged(a, tags_a, b, tags_b, op) {
        return r;
    }
    boolean_tagged_within(a, tags_a, b, tags_b, op, u64::MAX).expect("no limit")
}

/// [`boolean_tagged`] that gives up (`None`) once its BSP has classified `limit` polygon
/// vertices: a crumpled operand (a self-intersecting sweep, its triangles splitting each other
/// again and again) can otherwise take minutes and gigabytes.
pub fn boolean_tagged_within(
    a: &TriMesh,
    tags_a: &[u32],
    b: &TriMesh,
    tags_b: &[u32],
    op: BoolOp,
    limit: u64,
) -> Option<(TriMesh, Vec<u32>)> {
    let (a, b, ta, tb) = (a.clone(), b.clone(), tags_a.to_vec(), tags_b.to_vec());
    std::thread::Builder::new()
        .stack_size(512 << 20)
        .spawn(move || run(&a, &ta, &b, &tb, op, limit))
        .expect("spawn boolean thread")
        .join()
        .expect("boolean thread panicked")
}
