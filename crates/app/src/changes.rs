//! What changed between two states of a model, face by face: which faces are new, which were cut
//! or reached further, which are gone, and by how much volume, area and mass changed. The faces
//! themselves are compared (points of each measured to the other solid's faces), so it does not
//! matter how a part was made or whether it came from another program.

use crate::model::{Body, Built, BuiltCache};
use nurbix_brep::{Edge, Part, Surface, Xform};
use nurbix_mesh::{csg::BoolOp, TriMesh};
use nurbix_nurbs::Vec3;
use rayon::prelude::*;
use std::sync::Arc;

/// What became of a face.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fate {
    Same,
    /// The same surface with another outline.
    Outline,
    /// Of the new solid: where no face was. Of the old one: where none is any more.
    Other,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Added,
    Removed,
    Reshaped,
    Same,
}

/// Two solids side by side, or one that has no other.
#[derive(Clone, Debug)]
pub struct Change {
    pub name: String,
    pub kind: Kind,
    pub moved: bool,
    /// Of the faces it has now, and of those it had.
    pub now: Vec<Fate>,
    pub was: Vec<Fate>,
    /// Before and after; none for the side that is not there.
    pub volume: [Option<f64>; 2],
    pub area: [Option<f64>; 2],
    pub mass: [Option<f64>; 2],
    /// The material added and the material taken away (mm³), where both are closed.
    pub material: Option<[f64; 2]>,
    /// Its faces as they are now, those gone, and its edges, in the world.
    pub drawn: Vec<(TriMesh, Fate)>,
    pub gone: TriMesh,
    pub lines: Vec<[Vec3; 2]>,
}

/// A body as it is compared.
#[derive(Clone)]
pub struct Side {
    pub body: Body,
    pub built: Arc<Built>,
    pub wx: Xform,
}

impl Side {
    pub fn all(bodies: &[Body], cache: &BuiltCache) -> Vec<Side> {
        let of = |b: &Body| {
            let built = cache.get(b.id)?.clone();
            let wx = b.world_xform();
            (!built.mesh.triangles.is_empty()).then(|| Side {
                body: b.clone(),
                built,
                wx,
            })
        };
        bodies.iter().filter_map(of).collect()
    }

    fn lines(&self) -> Vec<[Vec3; 2]> {
        let own = self.built.edges.iter();
        own.map(|l| l.map(|p| self.wx.point(p))).collect()
    }

    /// Its mass (g), once it has a material.
    fn mass(&self) -> Option<f64> {
        let m = self.built.measures().volume.abs() * self.wx.s.abs().powi(3) * self.body.density;
        (self.body.density != crate::model::NO_MATERIAL).then_some(m)
    }

    /// The triangles of the faces that `take` says, as they stand along `x`.
    fn faces(&self, x: &Xform, take: impl Fn(usize) -> bool) -> TriMesh {
        let m = &self.built.mesh;
        let mut out = TriMesh::default();
        for (t, tri) in m.triangles.iter().enumerate() {
            let face = self.built.tri_face.get(t).map_or(0, |f| *f as usize);
            if take(face) {
                let k = out.vertices.len() as u32;
                out.vertices
                    .extend(tri.map(|i| x.point(m.vertices[i as usize])));
                if m.normals.len() == m.vertices.len() {
                    out.normals
                        .extend(tri.map(|i| x.dir(m.normals[i as usize])));
                }
                out.triangles.push([k, k + 1, k + 2]);
            }
        }
        out
    }
}

/// How near two faces are the same one (mm).
const SAME: f64 = 1e-4;

/// Points spread over the triangles of every face, about as many on each, and those along its
/// outline.
struct Probe {
    inside: Vec<Vec<Vec3>>,
    border: Vec<Vec<Vec3>>,
    edges: Vec<(Arc<Edge>, Vec3, Vec3)>,
}

fn probe(part: &Part, m: &TriMesh, tri_face: &[u32]) -> Probe {
    let n = part.faces.len();
    let mut of: Vec<Vec<([Vec3; 3], f64)>> = vec![Vec::new(); n];
    for (t, f) in tri_face.iter().enumerate() {
        let [a, b, c] = m.triangle_vertices(t);
        if let Some(own) = of.get_mut(*f as usize) {
            own.push(([a, b, c], 0.5 * (b - a).cross(c - a).length()));
        }
    }
    const MANY: f64 = 40.0;
    let spread = of.into_iter().map(|own| {
        let whole: f64 = own.iter().map(|t| t.1).sum::<f64>().max(1e-300);
        let every = own.len().div_ceil(MANY as usize * 2).max(1);
        let mut out = Vec::new();
        for ([a, b, c], area) in own.into_iter().step_by(every) {
            // (a large triangle is cut into k² like it, one point in each that stands upright)
            let k = (MANY * area / whole).sqrt().ceil().clamp(1.0, 8.0);
            for i in 0..k as usize {
                for j in 0..k as usize - i {
                    let (u, v) = ((i as f64 + 1.0 / 3.0) / k, (j as f64 + 1.0 / 3.0) / k);
                    out.push(a + (b - a) * u + (c - a) * v);
                }
            }
        }
        out
    });
    let inside: Vec<Vec<Vec3>> = spread.collect();
    let border = part.faces.iter().map(|f| {
        let all: Vec<&Arc<Edge>> = f
            .loops
            .iter()
            .flat_map(|l| l.coedges.iter().map(|c| &c.edge))
            .collect();
        // (a seam is no outline)
        let once = |e: &&Arc<Edge>| {
            all.iter().filter(|o| Arc::ptr_eq(o, e)).count() == 1 && !e.is_degenerate()
        };
        let along = |e: &Arc<Edge>| {
            let (a, b) = e.range();
            [0.07, 0.29, 0.5, 0.71, 0.93].map(|t| e.curve.point(a + (b - a) * t))
        };
        all.iter().copied().filter(once).flat_map(along).collect()
    });
    let border = border.collect();
    let polys = part
        .edges()
        .into_iter()
        .filter(|e| !e.is_degenerate())
        .map(|e| {
            let (a, b) = e.range();
            let p: Vec<Vec3> = (0..=16)
                .map(|k| e.curve.point(a + (b - a) * k as f64 / 16.0))
                .collect();
            let (mut lo, mut hi) = (p[0], p[0]);
            for q in p {
                lo = Vec3::new(lo.x.min(q.x), lo.y.min(q.y), lo.z.min(q.z));
                hi = Vec3::new(hi.x.max(q.x), hi.y.max(q.y), hi.z.max(q.z));
            }
            // (a curve bulges past the points on it)
            let pad = 0.05 * (hi - lo).length() + 10.0 * SAME;
            let pad = Vec3::new(pad, pad, pad);
            (e, lo - pad, hi + pad)
        });
    Probe {
        inside,
        border,
        edges: polys.collect(),
    }
}

impl Probe {
    fn on_an_edge(&self, p: Vec3) -> bool {
        self.edges.iter().any(|(e, lo, hi)| {
            let in_box = p.x >= lo.x
                && p.y >= lo.y
                && p.z >= lo.z
                && p.x <= hi.x
                && p.y <= hi.y
                && p.z <= hi.z;
            in_box && {
                let (ta, tb) = e.range();
                let (lo, hi) = (ta.min(tb), ta.max(tb));
                let mut t = e.curve.inverse(p);
                if let Some(per) = e.curve.period() {
                    let mid = 0.5 * (lo + hi);
                    t = mid + (t - mid + 0.5 * per).rem_euclid(per) - 0.5 * per;
                }
                let off = |t: f64| (e.curve.point(t.clamp(lo, hi)) - p).length();
                off(t) < SAME || nearest(&off, lo, hi) < SAME
            }
        })
    }
}

/// The least of `off` between `lo` and `hi`: about the nearest of a row of places, closer and
/// closer (a spline's own nearest place may be one that is only the nearest round about).
fn nearest(off: &dyn Fn(f64) -> f64, lo: f64, hi: f64) -> f64 {
    let mut step = (hi - lo) / 24.0;
    let all = (0..=24).map(|k| lo + step * k as f64);
    let Some(mut t) = all.min_by(|a, b| off(*a).total_cmp(&off(*b))) else {
        return f64::INFINITY;
    };
    for _ in 0..40 {
        step *= 0.6;
        for s in [t - step, t + step] {
            if off(s) < off(t) {
                t = s;
            }
        }
    }
    off(t)
}

/// Which faces of the two are the very same: the same points along the outline, and between
/// them the same surface. They are most, and told far quicker than by measuring.
fn twins(a: &Part, pa: &Probe, b: &Part, pb: &Probe) -> (Vec<bool>, Vec<bool>) {
    let mean = |p: &Vec<Vec3>| {
        let sum = p.iter().fold(Vec3::ZERO, |s, q| s + *q);
        (!p.is_empty()).then(|| sum * (1.0 / p.len() as f64))
    };
    let mut others: Vec<(Vec3, usize)> = (pb.border.iter().enumerate())
        .filter_map(|(k, p)| Some((mean(p)?, k)))
        .collect();
    others.sort_by(|x, y| x.0.x.total_cmp(&y.0.x));
    let one = |f: usize| -> Option<usize> {
        let own = &pa.border[f];
        let m = mean(own)?;
        let from = others.partition_point(|o| o.0.x < m.x - SAME);
        let near = others[from..].iter().take_while(|o| o.0.x <= m.x + SAME);
        let mut near = near.filter(|o| (o.0 - m).length() < SAME);
        let same = |k: usize| {
            let there = &pb.border[k];
            let on = |p: &Vec3| there.iter().any(|q| (*q - *p).length() < SAME);
            let (s, t) = (&a.faces[f], &b.faces[k]);
            let foot = |f: &nurbix_brep::Face, p: Vec3| {
                let (u, v) = f.surface.inverse(p, None);
                let n = f.surface.normal(u, v) * if f.same_sense { 1.0 } else { -1.0 };
                (f.surface.point(u, v), n)
            };
            let plain = |f: &nurbix_brep::Face| !matches!(f.surface, Surface::Mesh(_));
            let every = pa.inside[f].len().div_ceil(12).max(1);
            plain(s)
                && plain(t)
                && there.len() == own.len()
                && own.iter().all(on)
                && pa.inside[f].iter().step_by(every).all(|p| {
                    let ((p, n), (q, m)) = (foot(s, *p), foot(t, *p));
                    (p - q).length() < SAME && n.dot(m) > 0.0
                })
        };
        near.find(|o| same(o.1)).map(|o| o.1)
    };
    let found: Vec<Option<usize>> = (0..a.faces.len()).into_par_iter().map(one).collect();
    let mut back = vec![false; b.faces.len()];
    found.iter().flatten().for_each(|k| back[*k] = true);
    (found.iter().map(Option::is_some).collect(), back)
}

/// What became of each face of `own` (probed as `of`), measured to `other`; `same` are known
/// to be there unchanged.
fn fates(own: &Part, of: &Probe, other: &Part, others: &Probe, same: &[bool]) -> Vec<Fate> {
    let open: Vec<usize> = (0..own.faces.len()).filter(|f| !same[*f]).collect();
    let flat = open.iter().flat_map(|f| of.inside[*f].iter().copied());
    // (taken from the flat triangles onto the faces)
    let out = nurbix_brep::deviation::feet(own, &flat.collect::<Vec<Vec3>>());
    let points: Vec<Vec3> = out.iter().map(|f| f.2).collect();
    let to = nurbix_brep::deviation::feet(other, &points);
    let mut near = to
        .iter()
        .zip(&out)
        .map(|(a, b)| a.0.abs() < SAME && a.1.dot(b.1) > 0.9);
    let mut hits = vec![0; own.faces.len()];
    for f in open {
        hits[f] = near
            .by_ref()
            .take(of.inside[f].len())
            .filter(|n| *n)
            .count();
    }
    (0..own.faces.len())
        .into_par_iter()
        .map(|f| match (hits[f], of.inside[f].len()) {
            _ if same[f] => Fate::Same,
            (0, n) if n > 0 => Fate::Other,
            (k, n) if k == n && of.border[f].iter().all(|p| others.on_an_edge(*p)) => Fate::Same,
            _ => Fate::Outline,
        })
        .collect()
}

/// The material added and taken away from `a` to `b`, both closed and in one place.
fn material(a: &TriMesh, b: &TriMesh, change: f64) -> Option<[f64; 2]> {
    let ready = |m: &TriMesh| {
        let mut m = TriMesh {
            vertices: m.vertices.clone(),
            normals: Vec::new(),
            triangles: m.triangles.clone(),
        };
        let (lo, hi) = m.bounds()?;
        m.weld((hi - lo).length().max(1e-9) * 1e-9);
        m.is_watertight().then_some((m, (hi - lo).length()))
    };
    let ((a, la), (b, lb)) = (ready(a)?, ready(b)?);
    let hair = 1e-7 * la.min(lb);
    let both =
        nurbix_mesh::corefine::boolean(&a, &crate::model::nudged(&b, hair), BoolOp::Intersect)
            .ok()?;
    let common = both.signed_volume();
    // (what the hair and the flats of the triangles make is nothing)
    let least =
        1e-5 * a.signed_volume().abs().min(b.signed_volume().abs()) + 2.0 * hair * a.surface_area();
    let less = |v: f64| if v < least { 0.0 } else { v };
    let (more, off) = (
        less(b.signed_volume() - common),
        less(a.signed_volume() - common),
    );
    // (it has to agree with the volumes themselves)
    let whole = a.signed_volume().abs().max(b.signed_volume().abs());
    ((more - off - change).abs() < 5e-3 * whole + 2.0 * least).then_some([more, off])
}

/// The old state of a solid beside its new one. `placed` compares them where they stand; else
/// each in its own place, which tells the shape alone.
pub fn between(old: &Side, new: &Side, placed: bool) -> Change {
    let there = old.wx.then(&new.wx.inverse());
    let mid = old.built.bounds;
    let moved = [mid.0, mid.1]
        .iter()
        .any(|p| (there.point(*p) - *p).length() > 1e-6);
    let mut out = Change {
        name: new.body.name.clone(),
        kind: Kind::Same,
        moved,
        now: Vec::new(),
        was: Vec::new(),
        volume: [&old.built, &new.built].map(|b| Some(b.measures().volume.abs())),
        area: [&old.built, &new.built].map(|b| Some(b.measures().area)),
        mass: [old, new].map(Side::mass),
        material: None,
        drawn: Vec::new(),
        gone: TriMesh::default(),
        lines: new.lines(),
    };
    let x = if placed { there } else { Xform::IDENTITY };
    let same = !(placed && moved) && Arc::ptr_eq(&old.built, &new.built);
    let (n, m) = (faces_of(new), faces_of(old));
    if same {
        out.now = vec![Fate::Same; n];
        out.was = vec![Fate::Same; m];
    } else if let (Some(a), Some(b)) = (&old.built.part, &new.built.part) {
        let a = a.transformed(&x);
        let mut stood = TriMesh {
            vertices: old.built.mesh.vertices.clone(),
            normals: Vec::new(),
            triangles: old.built.mesh.triangles.clone(),
        };
        stood.vertices.iter_mut().for_each(|v| *v = x.point(*v));
        let (pa, pb) = rayon::join(
            || probe(&a, &stood, &old.built.tri_face),
            || probe(b, &new.built.mesh, &new.built.tri_face),
        );
        let (sa, sb) = twins(&a, &pa, b, &pb);
        (out.was, out.now) = rayon::join(
            || fates(&a, &pa, b, &pb, &sa),
            || fates(b, &pb, &a, &pa, &sb),
        );
        if out.now.iter().chain(&out.was).any(|f| *f != Fate::Same) {
            let change = new.built.mesh.signed_volume() - stood.signed_volume();
            out.material = material(&stood, &new.built.mesh, change);
        }
    } else {
        // (a mesh has no faces to tell apart: it is another when its figures are)
        let [Some(v), Some(w)] = out.volume else {
            unreachable!()
        };
        let [Some(s), Some(t)] = out.area else {
            unreachable!()
        };
        let like = (v - w).abs() <= 1e-9 * v.max(w)
            && (s - t).abs() <= 1e-9 * s.max(t)
            && old.built.mesh.triangles.len() == new.built.mesh.triangles.len();
        let fate = if like { Fate::Same } else { Fate::Other };
        out.now = vec![fate; n];
        out.was = vec![fate; m];
    }
    if out.now.iter().chain(&out.was).any(|f| *f != Fate::Same) {
        out.kind = Kind::Reshaped;
    }
    for fate in [Fate::Same, Fate::Outline, Fate::Other] {
        out.drawn
            .push((new.faces(&new.wx, |f| out.now.get(f) == Some(&fate)), fate));
    }
    // (the old faces where the body stands now, unless the places are compared too)
    let stands = if placed { old.wx } else { new.wx };
    out.gone = old.faces(&stands, |f| out.was.get(f) == Some(&Fate::Other));
    out
}

fn faces_of(s: &Side) -> usize {
    s.built.part.as_ref().map_or(1, |p| p.faces.len().max(1))
}

fn alone(s: &Side, added: bool) -> Change {
    let own = [s.built.measures().volume.abs(), s.built.measures().area];
    let two = |v: Option<f64>| if added { [None, v] } else { [v, None] };
    let whole = s.faces(&s.wx, |_| true);
    let fates = vec![Fate::Other; faces_of(s)];
    let none = Vec::new();
    Change {
        name: s.body.name.clone(),
        kind: if added { Kind::Added } else { Kind::Removed },
        moved: false,
        now: if added { fates.clone() } else { none.clone() },
        was: if added { none } else { fates },
        volume: two(Some(own[0])),
        area: two(Some(own[1])),
        mass: two(s.mass()),
        material: None,
        drawn: if added {
            vec![(whole.clone(), Fate::Other)]
        } else {
            Vec::new()
        },
        gone: if added { TriMesh::default() } else { whole },
        lines: if added { s.lines() } else { Vec::new() },
    }
}

/// Whether the two stand where they may be compared as they are: in one place.
pub fn in_one_place(a: &Side, b: &Side) -> bool {
    let of = |s: &Side| {
        let v = s.built.mesh.vertices.iter().map(|v| s.wx.point(*v));
        let far = Vec3::new(f64::MAX, f64::MAX, f64::MAX);
        v.fold((far, far * -1.0), |(l, h), p| {
            (
                Vec3::new(l.x.min(p.x), l.y.min(p.y), l.z.min(p.z)),
                Vec3::new(h.x.max(p.x), h.y.max(p.y), h.z.max(p.z)),
            )
        })
    };
    let ((al, ah), (bl, bh)) = (of(a), of(b));
    let mid = |l: Vec3, h: Vec3| (l + h) * 0.5;
    let size = (ah - al).length().min((bh - bl).length());
    (mid(al, ah) - mid(bl, bh)).length() < 0.5 * size
}

/// Every body of the two states, those that changed first.
pub fn all(old: &[Side], new: &[Side]) -> Vec<Change> {
    let one = |n: &Side| match old.iter().find(|o| o.body.id == n.body.id) {
        Some(o) => between(o, n, false),
        None => alone(n, true),
    };
    let mut out: Vec<Change> = new.iter().map(one).collect();
    let gone = old
        .iter()
        .filter(|o| !new.iter().any(|n| n.body.id == o.body.id));
    out.extend(gone.map(|o| alone(o, false)));
    out.sort_by_key(|c| (c.kind == Kind::Same, !c.moved));
    out
}

/// Of the changes told alike (a part used many times) the first, and how many they are.
pub fn told_once(list: &[Change]) -> Vec<(usize, usize)> {
    let mut out: Vec<(usize, usize)> = Vec::new();
    let mut seen: Vec<(&str, Vec<(&'static str, String)>)> = Vec::new();
    for (k, c) in list.iter().enumerate() {
        let mut say = c.figures();
        say.push((c.kind.label(), c.moved.to_string()));
        match seen.iter().position(|(n, s)| *n == c.name && *s == say) {
            Some(i) => out[i].1 += 1,
            None => {
                seen.push((&c.name, say));
                out.push((k, 1));
            }
        }
    }
    out
}

/// The changes as a table.
pub fn csv(list: &[Change]) -> String {
    let mut out = String::from("body,what,value\n");
    for (k, times) in told_once(list) {
        let c = &list[k];
        out += &format!(
            "\"{}\",{},{times}\n",
            c.name.replace('"', "'"),
            c.kind.label()
        );
        for (n, v) in c.figures() {
            out += &format!("\"{}\",{n},\"{v}\"\n", c.name.replace('"', "'"));
        }
    }
    out
}

impl Kind {
    pub fn label(self) -> &'static str {
        match self {
            Kind::Added => "added",
            Kind::Removed => "removed",
            Kind::Reshaped => "shape changed",
            Kind::Same => "same shape",
        }
    }
}

impl Change {
    pub fn count(&self, now: bool, fate: Fate) -> usize {
        let of = if now { &self.now } else { &self.was };
        of.iter().filter(|f| **f == fate).count()
    }

    /// What is told of it, a name and a value each.
    pub fn figures(&self) -> Vec<(&'static str, String)> {
        let mut out = Vec::new();
        let step = |[a, b]: [Option<f64>; 2], show: &dyn Fn(f64) -> String| match (a, b) {
            (Some(a), Some(b)) if (a - b).abs() <= 1e-9 * a.max(b) => show(b),
            (Some(a), Some(b)) => {
                let by = 100.0 * (b - a) / a.max(1e-300);
                format!(
                    "{} → {} ({}{:.2} %)",
                    show(a),
                    show(b),
                    if by > 0.0 { "+" } else { "" },
                    by
                )
            }
            (a, b) => a.or(b).map_or(String::new(), show),
        };
        out.push(("volume", step(self.volume, &crate::units::volume)));
        out.push(("surface area", step(self.area, &crate::units::area)));
        if self.mass.iter().any(Option::is_some) {
            out.push(("mass", step(self.mass, &crate::units::mass)));
        }
        if let Some([more, off]) = self.material.filter(|_| self.kind == Kind::Reshaped) {
            out.push(("material added", crate::units::volume(more)));
            out.push(("material taken away", crate::units::volume(off)));
        }
        if self.kind == Kind::Reshaped {
            out.push(("new faces", self.count(true, Fate::Other).to_string()));
            out.push(("other outline", self.count(true, Fate::Outline).to_string()));
            out.push(("faces gone", self.count(false, Fate::Other).to_string()));
            out.push(("unchanged faces", self.count(true, Fate::Same).to_string()));
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{refresh_cache, Geometry, Operand};

    fn state(plate: [f64; 3], hole: Option<(f64, f64)>, boss: bool) -> Vec<Side> {
        let on = |geom, at: [f64; 3]| {
            Arc::new(Operand {
                geom,
                xf: Xform::translation(Vec3::new(at[0], at[1], at[2])),
            })
        };
        let mut g = Geometry::Box {
            sx: plate[0],
            sy: plate[1],
            sz: plate[2],
        };
        if boss {
            g = Geometry::Boolean {
                a: on(g, [0.0; 3]),
                b: on(
                    Geometry::Box {
                        sx: 10.0,
                        sy: 10.0,
                        sz: 5.0,
                    },
                    [5.0, 5.0, plate[2]],
                ),
                op: BoolOp::Union,
            };
        }
        if let Some((x, r)) = hole {
            g = Geometry::Boolean {
                a: on(g, [0.0; 3]),
                b: on(Geometry::Cylinder { r, h: 50.0 }, [x, 20.0, -10.0]),
                op: BoolOp::Subtract,
            };
        }
        let pin = crate::element::Element::Pin(crate::element::Pin {
            size: "6".into(),
            length: 24.0,
        });
        let mut b = crate::element::insert::held(&pin, &Xform::IDENTITY, None, 1);
        b.geom = g;
        let bodies = vec![b];
        let mut cache = BuiltCache::default();
        refresh_cache(&bodies, &mut cache);
        Side::all(&bodies, &cache)
    }

    fn counts(c: &Change) -> [usize; 4] {
        [
            c.count(true, Fate::Same),
            c.count(true, Fate::Outline),
            c.count(true, Fate::Other),
            c.count(false, Fate::Other),
        ]
    }

    #[test]
    fn faces_are_told_apart_by_where_they_lie() {
        let plate = [80.0, 40.0, 10.0];
        let old = state(plate, Some((50.0, 6.0)), false);
        // made anew the same way nothing changed
        let c = &all(&old, &state(plate, Some((50.0, 6.0)), false))[0];
        assert_eq!((c.kind, counts(c)), (Kind::Same, [7, 0, 0, 0]));
        // the hole wider: its wall another, top and bottom with another outline
        let c = &all(&old, &state(plate, Some((50.0, 7.0)), false))[0];
        assert_eq!(
            (c.kind, counts(c)),
            (Kind::Reshaped, [4, 2, 1, 1]),
            "{:?}",
            c.now
        );
        let ring = std::f64::consts::PI * (49.0 - 36.0) * 10.0;
        let [more, off] = c.material.unwrap();
        assert!(
            more == 0.0 && (off / ring - 1.0).abs() < 0.03,
            "{more} {off} {ring}"
        );
        // a boss on it: five new faces, the top with another outline
        let c = &all(&old, &state(plate, Some((50.0, 6.0)), true))[0];
        assert_eq!(counts(c), [6, 1, 5, 0], "{:?}", c.now);
        let [more, off] = c.material.unwrap();
        assert!((more - 500.0).abs() < 0.5 && off == 0.0, "{more} {off}");
        // three times as long: four faces reach further, the end is another
        let c = &all(&old, &state([240.0, 40.0, 10.0], Some((50.0, 6.0)), false))[0];
        assert_eq!(counts(c), [2, 4, 1, 1], "{:?}", c.now);
        assert!(!c.drawn[2].0.triangles.is_empty() && !c.gone.triangles.is_empty());
        // one body more, one less
        let c = all(&[], &old);
        assert_eq!((c.len(), c[0].kind), (1, Kind::Added));
        assert_eq!(all(&old, &[])[0].kind, Kind::Removed);
    }
}
