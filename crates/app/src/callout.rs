//! PMI given in the program: datums, sizes and distances with their tolerances, tolerance
//! frames, surface texture and notes on the faces of a body. They are kept with the body, hold
//! to its faces by name and are measured on it as it is now; they are drawn in space on planes
//! they are read on, and written to STEP as semantic PMI.

use crate::holding::{held, Piece};
use crate::model::{Body, Built, BuiltCache, FaceRef, PartPmi, Pmi};
use nurbix_brep::{Form, Part, Surface, Xform};
use nurbix_mesh::drawing::gdt::{self, Block, Characteristic, Frame, Kin, Material};
use nurbix_mesh::drawing::placed::{self, Held, Look, Measured, Placed, Way};
use nurbix_mesh::drawing::Given as Drawn;
use nurbix_mesh::drawing::{Removal, Sheet, View};
use nurbix_mesh::TriMesh;
use nurbix_nurbs::Vec3;
use nurbix_step::given::{Given, GivenKind, Value};
use nurbix_step::reader::{Annotation, Semantic, SemanticKind};
use std::collections::HashMap;
use std::sync::Arc;

/// How a size or a distance is written; its value is measured.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Size {
    /// A radius rather than a diameter; as is usual when not said.
    pub radius: Option<bool>,
    pub before: String,
    pub after: String,
    pub look: Look,
    /// The upper and the lower deviation.
    pub limits: Option<[f64; 2]>,
}

#[derive(Clone, Debug, PartialEq)]
pub enum Says {
    Datum(String),
    /// The size of a hole, a pin or a ball; with [`Callout::to`] the distance or angle to it.
    Size(Size),
    Frame(Frame),
    /// Surface texture: Ra, and how it is to be reached.
    Finish(f64, Removal),
    Note(String),
}

/// One thing said of faces of a body.
#[derive(Clone, Debug, PartialEq)]
pub struct Callout {
    /// The faces it is given to; none for a note on the whole part.
    pub on: Vec<FaceRef>,
    /// The face a distance goes to.
    pub to: Option<FaceRef>,
    pub says: Says,
    /// The plane it is read on, in the body's coordinates: the direction it is read in and its
    /// upward one.
    pub dir: Vec3,
    pub up: Vec3,
    /// Where it stands (see [`Block::place`] and [`Placed::place`]), in millimetres of a
    /// drawing whose letters are 3.5 mm high.
    pub place: [f64; 3],
}

/// The planes callouts are read on: the views of a drawing.
pub const PLANES: [(&str, [f64; 3], [f64; 3]); 6] = [
    ("Front", [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]),
    ("Top", [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]),
    ("Right", [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]),
    ("Back", [0.0, -1.0, 0.0], [0.0, 0.0, 1.0]),
    ("Bottom", [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]),
    ("Left", [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]),
];

fn v3(a: [f64; 3]) -> Vec3 {
    Vec3::new(a[0], a[1], a[2])
}

fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.length().max(1e-300))
}

/// Which of [`PLANES`] a callout is read on.
pub fn plane_of(c: &Callout) -> Option<usize> {
    PLANES
        .iter()
        .position(|(_, d, u)| (v3(*d) - c.dir).length() < 1e-6 && (v3(*u) - c.up).length() < 1e-6)
}

pub fn kin(part: &Part, face: usize) -> Kin {
    match part.faces.get(face).map(|f| f.surface.form()) {
        Some(Form::Plain(s, _)) => match s {
            Surface::Plane(_) => Kin::Plane,
            Surface::Cylinder { .. } => Kin::Cylinder,
            Surface::Cone { .. } => Kin::Cone,
            Surface::Sphere { .. } => Kin::Sphere,
            Surface::Torus { .. } => Kin::Torus,
            _ => Kin::Free,
        },
        Some(Form::Turned(_)) => Kin::Turned,
        Some(Form::Straight(_)) => Kin::Straight,
        _ => Kin::Free,
    }
}

/// The faces of the feature `face` is of: those that go on with it on one surface (a hole in
/// two halves is one feature).
pub fn feature(part: &Part, face: usize) -> Vec<usize> {
    let mut out = vec![face];
    let own = part.faces.get(face).and_then(|f| f.surface.plain());
    let Some((own, _)) = own.filter(|(s, _)| !matches!(**s, Surface::Plane(_))) else {
        return out;
    };
    let size = part.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
    let edges = |i: usize| -> Vec<*const nurbix_brep::Edge> {
        let f = &part.faces[i];
        f.loops
            .iter()
            .flat_map(|l| &l.coedges)
            .map(|c| Arc::as_ptr(&c.edge))
            .collect()
    };
    let same: Vec<(usize, Vec<_>)> = (0..part.faces.len())
        .filter(|i| {
            let same = |(s, _): (std::borrow::Cow<Surface>, bool)| {
                nurbix_brep::naming::same_surface(&own, &s, size)
            };
            *i != face && part.faces[*i].surface.plain().is_some_and(same)
        })
        .map(|i| (i, edges(i)))
        .collect();
    let mut k = 0;
    while k < out.len() {
        let mine = edges(out[k]);
        for (i, e) in &same {
            if !out.contains(i) && e.iter().any(|x| mine.contains(x)) {
                out.push(*i);
            }
        }
        k += 1;
    }
    out.sort_unstable();
    out
}

/// The features of `faces`, each once.
pub fn features(part: &Part, faces: &[usize]) -> Vec<Vec<usize>> {
    let mut out: Vec<Vec<usize>> = Vec::new();
    for f in faces {
        if !out.iter().any(|o| o.contains(f)) {
            out.push(feature(part, *f));
        }
    }
    out
}

/// The features a callout is given to that are there still, how many are gone, and the one a
/// distance goes to (`None` when that is gone).
struct Found {
    on: Vec<Vec<usize>>,
    gone: usize,
    to: Option<Option<usize>>,
}

fn found(part: &Part, c: &Callout) -> Found {
    let at: Vec<Option<usize>> = c.on.iter().map(|f| f.found(part)).collect();
    let here: Vec<usize> = at.iter().copied().flatten().collect();
    Found {
        gone: at.len() - here.len(),
        on: features(part, &here),
        to: c.to.map(|f| f.found(part)),
    }
}

/// The datum letters given on a body, each with whether its feature has a size.
pub fn letters(part: &Part, all: &[Callout]) -> Vec<(String, bool)> {
    all.iter()
        .filter_map(|c| match &c.says {
            Says::Datum(l) => {
                let f = c.on.iter().find_map(|f| f.found(part))?;
                Some((l.clone(), kin(part, f).is_sized()))
            }
            _ => None,
        })
        .collect()
}

/// The next datum letter free (I, O and Q are not used, ISO 5459).
pub fn next_letter(all: &[Callout]) -> String {
    let taken = |l: &str| {
        all.iter()
            .any(|c| matches!(&c.says, Says::Datum(d) if d == l))
    };
    ('A'..='Z')
        .filter(|c| !"IOQ".contains(*c))
        .map(String::from)
        .chain((1..).map(|n| format!("A{n}")))
        .find(|l| !taken(l))
        .unwrap_or_default()
}

/// What stands against the callout `c` among the others `all` of its body (`c` may be one of
/// them, at `at`).
pub fn check(
    part: &Part,
    all: &[Callout],
    at: Option<usize>,
    c: &Callout,
) -> Result<(), &'static str> {
    let f = found(part, c);
    let others = || {
        all.iter()
            .enumerate()
            .filter(|(i, _)| Some(*i) != at)
            .map(|(_, c)| c)
    };
    if matches!(c.says, Says::Note(_)) && c.on.is_empty() {
        // (of the whole part)
    } else if f.on.is_empty() {
        return Err("the face it was given to is gone");
    }
    if f.to == Some(None) {
        return Err("the face it goes to is gone");
    }
    match &c.says {
        Says::Datum(l) => {
            if l.is_empty() || l.len() > 3 || !l.starts_with(|c: char| c.is_ascii_uppercase()) {
                return Err("a datum is named by a capital letter");
            }
            if !l.chars().all(|c| c.is_ascii_alphanumeric()) {
                return Err("a datum is named by a capital letter");
            }
            if others().any(|o| matches!(&o.says, Says::Datum(d) if d == l)) {
                return Err("the part has a datum of that letter already");
            }
        }
        Says::Size(s) => {
            if let Some([up, low]) = s.limits {
                if !(up.is_finite() && low.is_finite()) || up < low {
                    return Err("the upper deviation is below the lower one");
                }
            }
            if let (Some(Some(to)), Some(from)) = (f.to, f.on.first()) {
                if f.on.len() > 1 {
                    return Err("a distance goes from one feature to one other");
                }
                if from.contains(&to) {
                    return Err("a distance goes from one feature to one other");
                }
                let (a, b) = (hold(part, from[0]), hold(part, to));
                let (Some(a), Some(b)) = (a, b) else {
                    return Err("nothing can be measured from this face");
                };
                measured(c, &[a, b]).ok_or("the two are neither side by side nor at an angle")?;
            } else if f.on.iter().any(|f| !kin(part, f[0]).is_sized()) {
                return Err(
                    "a size is one of a hole, a pin or a ball: pick a second face for a distance",
                );
            }
        }
        Says::Frame(frame) => {
            let known = letters(part, all);
            for one in &f.on {
                frame.check(kin(part, one[0]), &known)?;
            }
        }
        Says::Finish(ra, _) => {
            if !(ra.is_finite() && *ra > 0.0) {
                return Err("the roughness must be above 0");
            }
        }
        Says::Note(t) => {
            if t.trim().is_empty() {
                return Err("the note says nothing");
            }
        }
    }
    Ok(())
}

/// How many of a callout's faces are gone from the body.
pub fn gone(part: &Part, c: &Callout) -> usize {
    found(part, c).gone
}

fn hold(part: &Part, face: usize) -> Option<Held> {
    held(part, &[], &Xform::IDENTITY, Piece::Face(face))
}

/// A point on face `f` near its middle, and the way out of the material there.
fn spot(built: &Built, f: usize) -> Option<(Vec3, Vec3)> {
    let tris: Vec<(Vec3, Vec3)> = built
        .tri_face
        .iter()
        .enumerate()
        .filter(|(_, g)| **g as usize == f)
        .map(|(t, _)| {
            let [a, b, c] = built.mesh.triangle_vertices(t);
            ((a + b + c) * (1.0 / 3.0), (b - a).cross(c - a))
        })
        .collect();
    let area: f64 = tris.iter().map(|t| t.1.length()).sum();
    if area <= 0.0 {
        return None;
    }
    let mid = tris
        .iter()
        .fold(Vec3::ZERO, |m, t| m + t.0 * (t.1.length() / area));
    tris.iter()
        .min_by(|a, b| (a.0 - mid).length().total_cmp(&(b.0 - mid).length()))
        .map(|t| (t.0, unit(t.1)))
}

/// The height of the letters on a body of that size: a round number.
pub fn letter_height(bounds: (Vec3, Vec3)) -> f64 {
    let want = (bounds.1 - bounds.0).length().max(1e-6) / 45.0;
    let ten = 10f64.powf(want.log10().floor());
    let step = [1.0, 1.5, 2.0, 2.5, 3.5, 5.0, 7.0, 10.0]
        .into_iter()
        .min_by(|a, b| (a * ten - want).abs().total_cmp(&(b * ten - want).abs()));
    step.unwrap_or(1.0) * ten
}

/// Millimetres of a drawing to one of the model.
fn scale(bounds: (Vec3, Vec3)) -> f64 {
    3.5 / letter_height(bounds)
}

/// What a size or a distance measures: its value (degrees for an angle) and whether it is an
/// angle.
fn measured(c: &Callout, held: &[Held]) -> Option<(f64, bool)> {
    let v = gdt::plane(c.dir, c.up, 1.0);
    let way = Way::Along;
    Some(match placed::measure(&v, held, way).ok()? {
        Measured::Distance { value, .. } => (value, false),
        Measured::Round { radius, .. } => (2.0 * radius, false),
        Measured::Angle { dirs, .. } => {
            let which = (c.place[2].max(0.0) as usize).min(3);
            let side = |k: usize| if which & (1 << k) != 0 { -1.0 } else { 1.0 };
            let (a, b) = (dirs[0], dirs[1]);
            let cos = (a[0] * b[0] + a[1] * b[1]) * side(0) * side(1);
            (cos.clamp(-1.0, 1.0).acos().to_degrees(), true)
        }
    })
}

/// Whether `p` lies in the closed mesh.
fn within(mesh: &TriMesh, p: Vec3) -> bool {
    // (a direction no edge of a model is likely to lie along)
    let d = unit(Vec3::new(0.5123, 0.3717, 0.7741));
    let crossed = (0..mesh.triangles.len()).filter(|t| {
        let [a, b, c] = mesh.triangle_vertices(*t);
        let (e, f) = (b - a, c - a);
        let h = d.cross(f);
        let det = e.dot(h);
        if det.abs() < 1e-300 {
            return false;
        }
        let s = p - a;
        let u = s.dot(h) / det;
        let q = s.cross(e);
        let v = d.dot(q) / det;
        u >= 0.0 && v >= 0.0 && u + v <= 1.0 && f.dot(q) / det > 0.0
    });
    crossed.count() % 2 == 1
}

/// The planes `held` (with the outward direction `out` at its middle) can be read on, the best
/// first.
fn planes_for(held: &[Held], out: Vec3, mesh: &TriMesh) -> Vec<(Vec3, Vec3)> {
    let size = mesh.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
    let axis = |h: &Held| match h {
        Held::Cylinder { a, b, .. } | Held::Axis(a, b) => Some(unit(*b - *a)),
        _ => None,
    };
    let normal = |h: &Held| match h {
        Held::Plane { normal, .. } => Some(*normal),
        _ => None,
    };
    let known: Vec<(Vec3, Vec3)> = PLANES.iter().map(|(_, d, u)| (v3(*d), v3(*u))).collect();
    // reading along `d`, upwards the way that is most usual
    let along = |d: Vec3| -> (Vec3, Vec3) {
        if let Some(k) = known.iter().find(|(e, _)| (*e - d).length() < 1e-9) {
            return *k;
        }
        let up = if d.z.abs() > 0.9 {
            Vec3::new(0.0, 1.0, 0.0)
        } else {
            Vec3::new(0.0, 0.0, 1.0)
        };
        (d, unit(up - d * up.dot(d)))
    };
    // along the axis of a hole, from the end nearer to the outside
    if let Some(a) = held.iter().find_map(axis) {
        if held.iter().all(|h| {
            axis(h).is_none_or(|b| b.cross(a).length() < 1e-6)
                && normal(h).is_none_or(|n| n.dot(a).abs() < 1e-6)
        }) {
            // whether the end that is seen reading along `d` is closed by the material
            let shut = |d: Vec3| -> bool {
                held.iter().any(|h| match h {
                    Held::Cylinder { a, b, .. } => {
                        let end = if a.dot(d) < b.dot(d) { *a } else { *b };
                        within(mesh, end - d * (1e-4 * size))
                    }
                    _ => false,
                })
            };
            let both = [a, -a].map(|d| (along(d), shut(d)));
            let usual = |d: Vec3| {
                known
                    .iter()
                    .position(|(e, _)| (*e - d).length() < 1e-6)
                    .unwrap_or(9)
            };
            let [p, q] = both;
            let second = (q.1, usual(q.0 .0)) < (p.1, usual(p.0 .0));
            return if second {
                vec![q.0, p.0]
            } else {
                vec![p.0, q.0]
            };
        }
    }
    // faces from the side
    let normals: Vec<Vec3> = held
        .iter()
        .filter_map(normal)
        .chain(held.iter().filter_map(axis))
        .collect();
    if held.iter().all(|h| {
        matches!(
            h,
            Held::Plane { .. } | Held::Cylinder { .. } | Held::Axis(..)
        )
    }) && !normals.is_empty()
    {
        if let [a, b] = normals[..] {
            let d = a.cross(b);
            if d.length() > 1e-6 {
                let d = unit(d);
                let near = known.iter().find(|(e, _)| e.dot(d).abs() > 1.0 - 1e-9);
                return vec![near.copied().unwrap_or_else(|| along(d))];
            }
        }
        let mut out: Vec<(Vec3, Vec3)> = known
            .iter()
            .filter(|(d, _)| normals.iter().all(|n| n.dot(*d).abs() < 1e-6))
            .copied()
            .collect();
        if out.is_empty() {
            let n = normals[0];
            out = known[..3]
                .iter()
                .map(|(d, u)| {
                    let d = unit(*d - n * n.dot(*d));
                    (d, unit(*u - d * u.dot(d)))
                })
                .collect();
            let lean = |d: &Vec3| known.iter().map(|k| k.0.dot(*d)).fold(f64::MIN, f64::max);
            out.sort_by(|a, b| lean(&b.0).total_cmp(&lean(&a.0)));
        }
        return out;
    }
    // looked at from outside
    let mut out_first = known.clone();
    out_first.sort_by(|a, b| {
        let q = |d: Vec3| (d.dot(out) * 1e6).round();
        q(a.0).total_cmp(&q(b.0))
    });
    out_first
}

fn corners((lo, hi): (Vec3, Vec3)) -> [Vec3; 8] {
    std::array::from_fn(|k| {
        let pick = |bit: usize, a: f64, b: f64| if k & bit == 0 { a } else { b };
        Vec3::new(
            pick(1, lo.x, hi.x),
            pick(2, lo.y, hi.y),
            pick(4, lo.z, hi.z),
        )
    })
}

/// Callouts standing together at one feature.
pub struct Group {
    /// Their numbers in the body's list; the first decides where they stand.
    pub members: Vec<usize>,
    pub block: Block,
    pub held: Vec<Held>,
    pub spot: Vec3,
    pub dir: Vec3,
    pub up: Vec3,
    key: (Vec<Vec<usize>>, Option<usize>),
}

/// The callouts of a body put together: those given to the same feature on one plane; the ones
/// something stands against are left out.
pub fn groups(built: &Built, all: &[Callout]) -> Vec<Group> {
    let Some(part) = built.part.as_deref() else {
        return Vec::new();
    };
    let ok: Vec<usize> = (0..all.len())
        .filter(|&i| check(part, all, Some(i), &all[i]).is_ok())
        .collect();
    // sizes first: the rest stands under them
    let (sizes, others): (Vec<usize>, Vec<usize>) = ok
        .into_iter()
        .partition(|&i| matches!(all[i].says, Says::Size(_)));
    let mut out: Vec<Group> = Vec::new();
    for i in sizes.into_iter().chain(others) {
        let c = &all[i];
        let f = found(part, c);
        let key = (f.on.clone(), f.to.flatten());
        let sized = matches!(c.says, Says::Size(_));
        let loose = f.on.is_empty();
        let at = out.iter().position(|g| {
            g.key == key && !sized && !loose && key.1.is_none() && (g.dir - c.dir).length() < 1e-6
        });
        let datum = matches!(c.says, Says::Datum(_));
        let finish = matches!(c.says, Says::Finish(..));
        let at = at.filter(|&k| {
            !(datum && out[k].block.datum.is_some() || finish && out[k].block.finish.is_some())
        });
        let k = match at {
            Some(k) => k,
            None => {
                let at = f.on.first().and_then(|f| spot(built, f[0]));
                let Some((at, _)) = at.or_else(|| {
                    // over the upper left corner as it is read
                    let right = c.dir.cross(c.up);
                    let cs = corners(built.bounds);
                    cs.into_iter()
                        .max_by(|a, b| {
                            let q = |p: &Vec3| p.dot(c.up) - p.dot(right) - p.dot(c.dir) * 0.5;
                            q(a).total_cmp(&q(b))
                        })
                        .filter(|_| loose)
                        .map(|p| (p, c.up))
                }) else {
                    continue;
                };
                let held =
                    f.on.first()
                        .map(|f| f[0])
                        .into_iter()
                        .chain(key.1)
                        .filter_map(|f| hold(part, f))
                        .collect();
                out.push(Group {
                    members: Vec::new(),
                    block: Block {
                        place: c.place,
                        loose,
                        ..Block::default()
                    },
                    held,
                    spot: at,
                    dir: c.dir,
                    up: c.up,
                    key: key.clone(),
                });
                out.len() - 1
            }
        };
        let g = &mut out[k];
        g.members.push(i);
        match &c.says {
            Says::Datum(l) => g.block.datum = Some(l.clone()),
            Says::Frame(f) => g.block.frames.push(f.clone()),
            Says::Finish(ra, how) => g.block.finish = Some((*ra, *how)),
            Says::Note(t) => g.block.notes.push(t.clone()),
            Says::Size(s) => {
                let many = f.on.len();
                g.block.size = Some(Placed {
                    way: Way::Along,
                    radius: s.radius,
                    place: c.place,
                    before: if many > 1 && s.before.is_empty() {
                        format!("{many}× ")
                    } else {
                        s.before.clone()
                    },
                    after: s.after.clone(),
                    look: s.look,
                    limits: s.limits,
                    ..Placed::default()
                });
            }
        }
    }
    out
}

/// A group as it is drawn in space.
pub struct Shown {
    pub members: Vec<usize>,
    pub drawn: Annotation,
    /// The plane it stands on: its view, how many millimetres of it are one of the model and
    /// how deep along the view it lies.
    pub view: View,
    pub scale: f64,
    pub depth: f64,
    /// The box of what is written on it.
    pub area: [f64; 4],
    /// The point of it that is taken along when it is dragged; none: the pointer itself.
    pub anchor: Option<[f64; 2]>,
}

impl Shown {
    pub fn at(&self, p: [f64; 2]) -> Vec3 {
        let v = &self.view;
        v.right * (p[0] / self.scale) + v.up * (p[1] / self.scale) + v.dir * self.depth
    }

    /// Where the ray from `o` along `d` meets its plane, in the plane's millimetres.
    pub fn hit(&self, o: Vec3, d: Vec3) -> Option<[f64; 2]> {
        let along = d.dot(self.view.dir);
        if along.abs() < 1e-9 * d.length() {
            return None;
        }
        let p = o + d * ((self.depth - o.dot(self.view.dir)) / along);
        Some([
            p.dot(self.view.right) * self.scale,
            p.dot(self.view.up) * self.scale,
        ])
    }
}

/// How deep the plane of `g` lies along its direction.
fn depth(g: &Group, bounds: (Vec3, Vec3), dot: bool) -> f64 {
    let front =
        |pts: &mut dyn Iterator<Item = Vec3>| pts.map(|p| p.dot(g.dir)).fold(f64::MAX, f64::min);
    let end_on = |a: Vec3, b: Vec3| unit(b - a).cross(g.dir).length() < 1e-6;
    let eps = 1e-3 * (bounds.1 - bounds.0).length();
    let whole = front(&mut corners(bounds).into_iter());
    if dot || g.block.loose {
        return whole - eps;
    }
    let of = |h: &Held| match h {
        Held::Cylinder { a, b, .. } if end_on(*a, *b) => front(&mut [*a, *b].into_iter()) - eps,
        Held::Plane { rim, .. } if g.held.len() > 1 => front(&mut rim.iter().copied()),
        Held::Plane { .. } => g.spot.dot(g.dir),
        Held::Cylinder { a, .. } | Held::Axis(a, _) => a.dot(g.dir),
        Held::Sphere { centre, .. } => centre.dot(g.dir),
        _ => g.spot.dot(g.dir),
    };
    let d = g.held.iter().map(of).fold(f64::MAX, f64::min);
    if d == f64::MAX {
        g.spot.dot(g.dir)
    } else {
        d
    }
}

/// The colour of callouts given in the program.
const COLOR: [f32; 3] = [1.0, 0.78, 0.25];

/// Draw a group in space.
pub fn show(g: &Group, bounds: (Vec3, Vec3)) -> Option<Shown> {
    let view = gdt::plane(g.dir, g.up, (bounds.1 - bounds.0).length());
    let s = scale(bounds);
    let mut sh = Sheet::default();
    let (area, dot) = gdt::draw(&mut sh, &view, s, &g.block, &g.held, g.spot).ok()?;
    let mut out = Shown {
        members: g.members.clone(),
        drawn: Annotation::default(),
        depth: depth(g, bounds, dot),
        anchor: gdt::anchor(&view, s, &g.block, &g.held, g.spot),
        view,
        scale: s,
        area,
    };
    let (mut lines, mut fills) = (Vec::new(), Vec::new());
    for l in &sh.lines {
        lines.push(vec![out.at(l.a), out.at(l.b)]);
    }
    for a in &sh.arcs {
        let n = ((a.a1 - a.a0).abs() / std::f64::consts::TAU * 32.0)
            .ceil()
            .max(2.0) as usize;
        let p = |i: usize| {
            let t = a.a0 + (a.a1 - a.a0) * i as f64 / n as f64;
            out.at([a.c[0] + a.r * t.cos(), a.c[1] + a.r * t.sin()])
        };
        lines.push((0..=n).map(p).collect());
    }
    if dot {
        // from the face to the plane before the body
        let foot = g.spot + out.view.dir * (out.depth - g.spot.dot(out.view.dir));
        if (foot - g.spot).length() > 1e-9 {
            lines.push(vec![g.spot, foot]);
        }
    }
    fills.extend(sh.solids.iter().map(|t| t.map(|p| out.at(p))));
    for t in &sh.texts {
        let (tris, long) = crate::text::filled(&t.text, t.height);
        let (y, x) = t.angle.to_radians().sin_cos();
        let from = if t.centred { -0.5 * long } else { 0.0 };
        fills.extend(tris.iter().map(|t3| {
            t3.map(|p| {
                let q = [p[0] + from, p[1]];
                out.at([t.at[0] + q[0] * x - q[1] * y, t.at[1] + q[0] * y + q[1] * x])
            })
        }));
    }
    out.drawn = Annotation {
        part: 0,
        name: String::new(),
        lines,
        fills,
        color: Some(COLOR),
    };
    Some(out)
}

/// Choose the plane and the place of a new callout among those of its body: read from where
/// its faces are seen best, off the body and clear of the others. Joining others at the same
/// feature it stands with them.
pub fn settle(built: &Built, all: &mut Vec<Callout>, mut c: Callout) -> usize {
    let at = all.len();
    let Some(part) = built.part.as_deref() else {
        all.push(c);
        return at;
    };
    let f = found(part, &c);
    let held: Vec<Held> =
        f.on.first()
            .map(|f| f[0])
            .into_iter()
            .chain(f.to.flatten())
            .filter_map(|f| hold(part, f))
            .collect();
    let out =
        f.on.first()
            .and_then(|f| spot(built, f[0]))
            .map_or(Vec3::new(0.0, -1.0, 0.0), |s| s.1);
    let mut planes = planes_for(&held, out, &built.mesh);
    planes.truncate(1);
    // with those of the feature, where it has some
    let mates = |o: &&Callout| {
        c.to.is_none() && !c.on.is_empty() && o.to.is_none() && found(part, o).on == f.on
    };
    if let Some(o) = all.iter().find(mates) {
        planes = vec![(o.dir, o.up)];
    }
    let (dir, up) = planes
        .first()
        .copied()
        .unwrap_or((v3(PLANES[0].1), v3(PLANES[0].2)));
    (c.dir, c.up) = (dir, up);
    all.push(c);
    place(built, all, at);
    at
}

/// Find a clear place for the callout `at` and those it stands with.
pub fn place(built: &Built, all: &mut [Callout], at: usize) {
    let bounds = built.bounds;
    let s = scale(bounds);
    let gs = groups(built, all);
    let Some(g) = gs.iter().find(|g| g.members.contains(&at)) else {
        return;
    };
    let boxes: Vec<[f64; 4]> = gs
        .iter()
        .filter(|o| !o.members.contains(&at) && (o.dir - g.dir).length() < 1e-6)
        .filter_map(|o| Some(show(o, bounds)?.area))
        .collect();
    let view = gdt::plane(g.dir, g.up, (bounds.1 - bounds.0).length());
    let body = corners(bounds).map(|q| [q.dot(view.right) * s, q.dot(view.up) * s]);
    let least = |i: usize| body.iter().map(|p| p[i]).fold(f64::MAX, f64::min);
    let most = |i: usize| body.iter().map(|p| p[i]).fold(f64::MIN, f64::max);
    let room = gdt::Room {
        body: [least(0), least(1), most(0), most(1)],
        boxes: &boxes,
        lines: &[],
        centre: (bounds.0 + bounds.1) * 0.5,
    };
    let p = gdt::clear_place(&view, s, &g.block, &g.held, g.spot, &room);
    for m in &g.members {
        all[*m].place = p;
    }
}

/// The callouts of a body as they go on a drawing, where the body stands (`x`), each with the
/// numbers of those that stand together. Notes on the whole part have no feature.
pub fn for_drawing(built: &Built, all: &[Callout], x: &Xform) -> Vec<(Vec<usize>, Drawn)> {
    let Some(part) = built.part.as_deref() else {
        return Vec::new();
    };
    let mut out: Vec<(Vec<usize>, Drawn)> = Vec::new();
    for g in groups(built, all) {
        let hold = |f: usize| held(part, &[], x, Piece::Face(f));
        let first = g.key.0.first().map(|f| f[0]);
        let at = first.and_then(|f| spot(built, f));
        let c = &all[g.members[0]];
        let name = |f: &FaceRef| match f.name {
            Some(n) => format!("{n:x}"),
            None => format!("f{}", f.index),
        };
        let mut key: String = match (&g.block.size, g.block.loose) {
            (Some(_), _) => "s",
            (_, true) => "n",
            _ => "t",
        }
        .into();
        key += &c
            .on
            .iter()
            .take(1)
            .chain(&c.to)
            .map(name)
            .collect::<Vec<_>>()
            .join("-");
        let like = |o: &str| o.split('.').next() == Some(key.as_str());
        let n = out.iter().filter(|o| like(&o.1.key)).count();
        if n > 0 {
            key += &format!(".{n}");
        }
        let given = Drawn {
            key,
            view: String::new(),
            held: first.into_iter().chain(g.key.1).filter_map(hold).collect(),
            all: g.key.0.iter().filter_map(|f| hold(f[0])).collect(),
            spot: x.point(g.spot),
            out: at.map_or(Vec3::ZERO, |a| unit(x.dir(a.1))),
            dir: unit(x.dir(g.dir)),
            up: unit(x.dir(g.up)),
            place: None,
            block: g.block,
        };
        out.push((g.members, given));
    }
    out
}

/// Take the callouts of group `g` to `p` (millimetres of their plane).
pub fn take_to(built: &Built, all: &mut [Callout], member: usize, p: [f64; 2]) {
    let gs = groups(built, all);
    let Some(g) = gs.iter().find(|g| g.members.contains(&member)) else {
        return;
    };
    let v = gdt::plane(g.dir, g.up, (built.bounds.1 - built.bounds.0).length());
    let to = gdt::place_at(&v, scale(built.bounds), &g.block, &g.held, g.spot, p);
    for m in &g.members {
        all[*m].place = to;
    }
}

/// Have callout `member` and those it stands with read on the `plane`-th of [`PLANES`].
pub fn turn_to(built: &Built, all: &mut [Callout], member: usize, plane: usize) {
    let gs = groups(built, all);
    let members = gs
        .iter()
        .find(|g| g.members.contains(&member))
        .map_or(vec![member], |g| g.members.clone());
    let (_, dir, up) = PLANES[plane];
    for m in members {
        (all[m].dir, all[m].up) = (v3(dir), v3(up));
    }
    place(built, all, member);
}

/// `H7`, `g6` from the words after a value.
pub fn fit_of(after: &str) -> Option<String> {
    let w = after.split_whitespace().next()?;
    let digits = w.find(|c: char| c.is_ascii_digit())?;
    let (form, grade) = w.split_at(digits);
    let ok = (1..=2).contains(&form.len())
        && form.chars().all(|c| c.is_ascii_alphabetic())
        && (1..=2).contains(&grade.len())
        && grade.chars().all(|c| c.is_ascii_digit());
    ok.then(|| w.to_string())
}

fn number(v: f64) -> String {
    let s = format!("{v:.6}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s == "-0" {
        "0".into()
    } else {
        s.into()
    }
}

/// A callout as one line of text, its value as measured on `part`.
pub fn text(part: &Part, c: &Callout) -> String {
    let f = found(part, c);
    match &c.says {
        Says::Datum(l) => format!("Datum {l}"),
        Says::Frame(fr) => fr.text(),
        Says::Finish(ra, _) => format!("Ra {}", number(*ra)),
        Says::Note(t) => t.clone(),
        Says::Size(s) => {
            let held: Vec<Held> =
                f.on.first()
                    .map(|f| f[0])
                    .into_iter()
                    .chain(f.to.flatten())
                    .filter_map(|f| hold(part, f))
                    .collect();
            let value = match (measured(c, &held), c.to) {
                (None, _) => "?".to_string(),
                (Some((v, true)), _) => format!("{}°", number(v)),
                (Some((v, false)), Some(_)) => number(v),
                (Some((d, false)), None) => {
                    let ball = matches!(held.first(), Some(Held::Sphere { .. }));
                    let (l, v) = if as_radius(s, &held) {
                        ("R", 0.5 * d)
                    } else {
                        ("Ø", d)
                    };
                    format!("{}{l}{}", if ball { "S" } else { "" }, number(v))
                }
            };
            let many = if f.on.len() > 1 && s.before.is_empty() {
                format!("{}× ", f.on.len())
            } else {
                s.before.clone()
            };
            let mut t = format!("{many}{value}{}", s.after);
            t = match s.look {
                Look::Basic => format!("[{t}]"),
                Look::Reference => format!("({t})"),
                Look::Plain => t,
            };
            match s.limits {
                Some([u, l]) if (u + l).abs() < 1e-9 && u > 0.0 => t + &format!(" ±{}", number(u)),
                Some([u, l]) => {
                    let sign = |v: f64| if v > 0.0 { "+" } else { "" };
                    t + &format!(" {}{}/{}{}", sign(u), number(u), sign(l), number(l))
                }
                None => t,
            }
        }
    }
}

fn as_radius(s: &Size, held: &[Held]) -> bool {
    let small = matches!(held.first(), Some(Held::Cylinder { arc: Some((_, sweep)), .. })
        if *sweep <= std::f64::consts::PI + 1e-6);
    s.radius.unwrap_or(small)
}

/// The STEP entity of a characteristic.
fn entity(c: Characteristic) -> &'static str {
    use Characteristic as C;
    match c {
        C::Straightness => "STRAIGHTNESS_TOLERANCE",
        C::Flatness => "FLATNESS_TOLERANCE",
        C::Circularity => "ROUNDNESS_TOLERANCE",
        C::Cylindricity => "CYLINDRICITY_TOLERANCE",
        C::LineProfile => "LINE_PROFILE_TOLERANCE",
        C::SurfaceProfile => "SURFACE_PROFILE_TOLERANCE",
        C::Angularity => "ANGULARITY_TOLERANCE",
        C::Perpendicularity => "PERPENDICULARITY_TOLERANCE",
        C::Parallelism => "PARALLELISM_TOLERANCE",
        C::Position => "POSITION_TOLERANCE",
        C::Coaxiality => "COAXIALITY_TOLERANCE",
        C::Symmetry => "SYMMETRY_TOLERANCE",
        C::CircularRunout => "CIRCULAR_RUNOUT_TOLERANCE",
        C::TotalRunout => "TOTAL_RUNOUT_TOLERANCE",
    }
}

fn material(m: Material) -> Option<&'static str> {
    match m {
        Material::Any => None,
        Material::Maximum => Some("MAXIMUM_MATERIAL_REQUIREMENT"),
        Material::Least => Some("LEAST_MATERIAL_REQUIREMENT"),
    }
}

/// The callout `c` as an item for STEP, shown by the callout numbered `callout`.
fn given(part: &Part, c: &Callout, callout: Option<usize>) -> Option<Given> {
    let f = found(part, c);
    let held: Vec<Held> =
        f.on.first()
            .map(|f| f[0])
            .into_iter()
            .chain(f.to.flatten())
            .filter_map(|f| hold(part, f))
            .collect();
    let mut to = Vec::new();
    let (name, kind) = match &c.says {
        Says::Datum(l) => (format!("Datum {l}"), GivenKind::Datum(l.clone())),
        Says::Note(t) => ("Note".into(), GivenKind::Note(t.clone())),
        Says::Finish(ra, how) => (
            "Surface texture".into(),
            GivenKind::Note(format!(
                "Ra {}{}",
                number(*ra),
                match how {
                    Removal::Any => "",
                    Removal::Required => ", material removal required",
                    Removal::Prohibited => ", material removal not permitted",
                }
            )),
        ),
        Says::Frame(fr) => (
            fr.what.name().to_string(),
            GivenKind::Tolerance {
                entity: entity(fr.what),
                zone: fr.zone,
                form: fr
                    .round
                    .then_some(if matches!(held.first(), Some(Held::Sphere { .. })) {
                        "spherical"
                    } else {
                        "cylindrical or circular"
                    }),
                material: material(fr.material),
                datums: fr
                    .datums
                    .iter()
                    .map(|(d, m)| (d.clone(), material(*m)))
                    .collect(),
            },
        ),
        Says::Size(s) => {
            let (v, angle) = measured(c, &held)?;
            let value = |nominal: f64| Value {
                nominal,
                limits: s.limits,
                fit: fit_of(&s.after).filter(|_| s.limits.is_none()),
                note: match s.look {
                    Look::Plain => None,
                    Look::Basic => Some("theoretical"),
                    Look::Reference => Some("auxiliary"),
                },
            };
            if let Some(t) = f.to.flatten() {
                to = feature(part, t);
                (
                    "Distance".into(),
                    GivenKind::Distance {
                        value: value(v),
                        angle,
                    },
                )
            } else {
                let ball = matches!(held.first(), Some(Held::Sphere { .. }));
                let what = match (as_radius(s, &held), ball) {
                    (true, false) => "radius",
                    (true, true) => "spherical radius",
                    (false, false) => "diameter",
                    (false, true) => "spherical diameter",
                };
                let v = if as_radius(s, &held) { 0.5 * v } else { v };
                ("Size".into(), GivenKind::Size(what, value(v)))
            }
        }
    };
    Some(Given {
        part: 0,
        name,
        kind,
        features: f.on,
        to,
        callout,
    })
}

/// The PMI of the callouts `all` of a body as it is built now.
fn pmi_of(built: &Built, all: &[Callout]) -> (PartPmi, Vec<Shown>) {
    let mut out = PartPmi {
        part: built.part.clone(),
        ..PartPmi::default()
    };
    let mut stand = Vec::new();
    let Some(part) = built.part.as_deref() else {
        return (out, stand);
    };
    let mut by = HashMap::new();
    for g in groups(built, all) {
        let Some(mut s) = show(&g, built.bounds) else {
            continue;
        };
        let first = &all[g.members[0]];
        s.drawn.name = text(part, first);
        for m in &g.members {
            by.insert(*m, out.callouts.len());
        }
        out.callouts.push(std::mem::take(&mut s.drawn));
        stand.push(s);
    }
    for (i, c) in all.iter().enumerate() {
        if check(part, all, Some(i), c).is_err() {
            continue;
        }
        let shown = by.get(&i).copied();
        let Some(g) = given(part, c, shown) else {
            continue;
        };
        out.items.push(Semantic {
            kind: match c.says {
                Says::Datum(_) => SemanticKind::Datum,
                Says::Size(_) => SemanticKind::Dimension,
                Says::Frame(_) => SemanticKind::Tolerance,
                Says::Finish(..) | Says::Note(_) => SemanticKind::Note,
            },
            name: g.name.clone(),
            text: text(part, c),
            faces: g.features.iter().flatten().chain(&g.to).copied().collect(),
            callouts: shown.into_iter().collect(),
            ..Semantic::default()
        });
        out.given.push(g);
    }
    (out, stand)
}

/// The PMI read with a body and that given to it, as one; and how what was given stands.
pub fn joined(
    read: Option<&Arc<PartPmi>>,
    built: &Built,
    all: &[Callout],
) -> (Arc<PartPmi>, Vec<Shown>) {
    let (own, stand) = pmi_of(built, all);
    let Some(read) = read else {
        return (Arc::new(own), stand);
    };
    let mut p = PartPmi::clone(read);
    let same = matches!((&p.part, &built.part), (Some(a), Some(b)) if Arc::ptr_eq(a, b));
    if !same {
        // the faces its items name are not this body's any more
        for i in &mut p.items {
            i.faces.clear();
        }
        p.stale = true;
        p.source = None;
        p.part = built.part.clone();
    }
    let first = p.callouts.len();
    let shift = |c: &usize| c + first;
    p.callouts.extend(own.callouts);
    p.items.extend(own.items.into_iter().map(|i| Semantic {
        callouts: i.callouts.iter().map(shift).collect(),
        ..i
    }));
    p.given.extend(own.given.into_iter().map(|g| Given {
        callout: g.callout.as_ref().map(shift),
        ..g
    }));
    (Arc::new(p), stand)
}

/// The PMI of the bodies: what was read with them and what was given to them.
pub fn with_given(bodies: &[Body], cache: &BuiltCache, read: &Pmi) -> Pmi {
    let mut out = read.clone();
    for b in bodies.iter().filter(|b| !b.callouts.is_empty()) {
        if let Some(built) = cache.get(b.id) {
            out.insert(b.id, joined(read.get(&b.id), built, &b.callouts).0);
        }
    }
    out
}

/// The callouts of a body whose shape was moved by `x`.
pub fn moved(all: &[Callout], x: &Xform) -> Vec<Callout> {
    let face = |f: &FaceRef| {
        let p = x.point(v3(f.at));
        FaceRef {
            at: [p.x, p.y, p.z],
            ..*f
        }
    };
    all.iter()
        .map(|c| Callout {
            on: c.on.iter().map(face).collect(),
            to: c.to.as_ref().map(face),
            dir: unit(x.dir(c.dir)),
            up: unit(x.dir(c.up)),
            ..c.clone()
        })
        .collect()
}

/// The callouts of `from` for a body made from it whose coordinates are those of the world.
pub fn carried(from: &Body) -> Vec<Callout> {
    moved(&from.callouts, &from.world_xform())
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::holding::body;
    use crate::model::{refresh_cache, Geometry, Operand};
    use nurbix_mesh::csg::BoolOp;

    /// A plate `x` long, 30 deep and 10 high with two holes of 8 through it.
    pub(crate) fn plate(x: f64) -> Geometry {
        let mut geom = Geometry::Box {
            sx: x,
            sy: 30.0,
            sz: 10.0,
        };
        for at in [15.0, 45.0] {
            geom = Geometry::Boolean {
                a: Arc::new(Operand {
                    geom,
                    xf: Xform::IDENTITY,
                }),
                b: Arc::new(Operand {
                    geom: Geometry::Cylinder { r: 4.0, h: 30.0 },
                    xf: Xform::translation(Vec3::new(at, 15.0, -5.0)),
                }),
                op: BoolOp::Subtract,
            };
        }
        geom
    }

    pub(crate) struct Bench {
        pub(crate) bodies: Vec<Body>,
        pub(crate) cache: BuiltCache,
    }

    impl Bench {
        pub(crate) fn new(geom: Geometry) -> Bench {
            let mut b = Bench {
                bodies: vec![body(1, geom)],
                cache: BuiltCache::default(),
            };
            refresh_cache(&b.bodies, &mut b.cache);
            b
        }

        pub(crate) fn built(&self) -> Arc<Built> {
            self.cache.get(1).unwrap().clone()
        }

        pub(crate) fn part(&self) -> Arc<Part> {
            self.built().part.clone().unwrap()
        }

        /// The flat face looking along `n`.
        pub(crate) fn flat(&self, n: Vec3) -> FaceRef {
            let part = self.part();
            let i = (0..part.faces.len())
                .find(|i| {
                    matches!(hold(&part, *i), Some(Held::Plane { normal, .. })
                        if (normal - n).length() < 1e-9)
                })
                .unwrap();
            FaceRef::of(&part, i).unwrap()
        }

        pub(crate) fn holes(&self) -> Vec<FaceRef> {
            let part = self.part();
            (0..part.faces.len())
                .filter(|i| kin(&part, *i) == Kin::Cylinder)
                .map(|i| FaceRef::of(&part, i).unwrap())
                .collect()
        }

        pub(crate) fn give(&mut self, on: Vec<FaceRef>, to: Option<FaceRef>, says: Says) -> usize {
            let c = Callout {
                on,
                to,
                says,
                dir: Vec3::ZERO,
                up: Vec3::ZERO,
                place: [0.0; 3],
            };
            let built = self.built();
            settle(&built, &mut self.bodies[0].callouts, c)
        }

        fn wrong(&self, i: usize) -> Option<&'static str> {
            let all = &self.bodies[0].callouts;
            check(&self.part(), all, Some(i), &all[i]).err()
        }
    }

    const X: Vec3 = Vec3 {
        x: 1.0,
        y: 0.0,
        z: 0.0,
    };
    const Z: Vec3 = Vec3 {
        x: 0.0,
        y: 0.0,
        z: 1.0,
    };

    fn frame(what: Characteristic, zone: f64, datums: &[&str]) -> Frame {
        Frame {
            what,
            zone,
            datums: datums
                .iter()
                .map(|d| (d.to_string(), Material::Any))
                .collect(),
            ..Frame::default()
        }
    }

    /// `part` as some systems write it: every curved face and edge a B-spline.
    fn in_free_form(part: &Part) -> Part {
        use nurbix_brep::{Curve, Edge};
        use nurbix_nurbs::{primitives, NurbsCurve};
        let mut out = part.clone();
        let mut made: HashMap<*const Edge, Arc<Edge>> = HashMap::new();
        for f in &mut out.faces {
            if let Surface::Cylinder { frame, radius } = &f.surface {
                let ends = [-20.0, 40.0].map(|z| frame.o + frame.x * *radius + frame.z * z);
                let line = NurbsCurve::new_bspline(1, vec![0.0, 0.0, 1.0, 1.0], &ends).unwrap();
                let turn = std::f64::consts::TAU;
                let s = primitives::make_revolved_surface(&line, frame.o, frame.z, turn).unwrap();
                let s = Surface::nurbs(s);
                let p = f.loops[0].coedges[0].edge.start;
                let [a, b] = [&f.surface, &s].map(|s| {
                    let (u, v) = s.inverse(p, None);
                    s.normal(u, v)
                });
                f.same_sense ^= a.dot(b) < 0.0;
                f.surface = s;
            }
            for c in f.loops.iter_mut().flat_map(|l| &mut l.coedges) {
                let old = c.edge.clone();
                let edge = made.entry(Arc::as_ptr(&old)).or_insert_with(|| {
                    let n = Curve::Nurbs(Arc::new(old.to_nurbs().unwrap()));
                    Arc::new(Edge::new(n, old.start, old.end, true))
                });
                c.edge = edge.clone();
            }
        }
        out
    }

    #[test]
    fn a_hole_given_in_free_form_is_a_hole() {
        let b = Bench::new(plate(60.0));
        let (part, mesh) = (b.part(), b.built().mesh.clone());
        let free = in_free_form(&part);
        let bore = (0..free.faces.len())
            .find(|i| matches!(free.faces[*i].surface, Surface::Nurbs(_)))
            .unwrap();
        assert_eq!(kin(&free, bore), Kin::Cylinder);
        assert_eq!(feature(&free, bore), feature(&part, bore));
        let Some(Held::Cylinder {
            a,
            b: end,
            radius,
            arc: None,
        }) = hold(&free, bore)
        else {
            panic!("{:?}", hold(&free, bore))
        };
        assert!((radius - 4.0).abs() < 1e-9 && ((end - a).length() - 10.0).abs() < 1e-9);
        // its rim is a circle, whole or in two halves
        let (edges, x) = (free.edges(), Xform::IDENTITY);
        let round = |i: &usize| {
            matches!(held(&free, &edges, &x, Piece::Edge(*i)),
                Some(Held::Circle { radius, arc: None, .. }) if (radius - 4.0).abs() < 1e-9)
        };
        assert!((0..edges.len()).filter(round).count() >= 4);
        // the drawing calls out what it does of the part as it was
        let found = |p: &Part| nurbix_brep::drawing_features(p, &mesh, &Xform::IDENTITY).len();
        assert_eq!(found(&free), found(&part));
        // a size is given to it, roundness too, and none of that to a wavy face
        let frame = frame(Characteristic::Cylindricity, 0.02, &[]);
        assert!(frame.check(kin(&free, bore), &[]).is_ok());
        assert!(frame.check(Kin::Free, &[]).is_err());
    }

    /// The plate toleranced as a shop would have it.
    fn toleranced() -> Bench {
        let mut b = Bench::new(plate(60.0));
        let (top, end, start) = (b.flat(Z), b.flat(X), b.flat(-X));
        let holes = b.holes();
        b.give(
            vec![top],
            None,
            Says::Frame(frame(Characteristic::Flatness, 0.05, &[])),
        );
        b.give(vec![top], None, Says::Datum("A".into()));
        b.give(vec![end], None, Says::Datum("B".into()));
        b.give(
            vec![end],
            None,
            Says::Frame(frame(Characteristic::Perpendicularity, 0.1, &["A"])),
        );
        b.give(
            holes.clone(),
            None,
            Says::Size(Size {
                after: " H7".into(),
                ..Size::default()
            }),
        );
        b.give(
            holes,
            None,
            Says::Frame(Frame {
                round: true,
                material: Material::Maximum,
                ..frame(Characteristic::Position, 0.2, &["A", "B"])
            }),
        );
        b.give(
            vec![start],
            Some(end),
            Says::Size(Size {
                limits: Some([0.1, -0.1]),
                ..Size::default()
            }),
        );
        b.give(Vec::new(), None, Says::Note("Break sharp edges".into()));
        b
    }

    #[test]
    fn what_is_given_to_faces_follows_the_model() {
        let mut b = toleranced();
        for i in 0..b.bodies[0].callouts.len() {
            assert_eq!(b.wrong(i), None, "{i}");
        }
        let said = |b: &Bench| -> Vec<String> {
            let part = b.part();
            let all = &b.bodies[0].callouts;
            all.iter().map(|c| text(&part, c)).collect()
        };
        assert_eq!(
            said(&b),
            [
                "Flatness 0.05",
                "Datum A",
                "Datum B",
                "Perpendicularity 0.1 | A",
                "2× Ø8 H7",
                "Position Ø0.2 (M) | A | B",
                "60 ±0.1",
                "Break sharp edges"
            ]
        );
        // through holes are read from above, a blind one from where it is open
        assert_eq!(plane_of(&b.bodies[0].callouts[4]), Some(1));
        let built = b.built();
        let blind = Held::Cylinder {
            a: Vec3::new(30.0, 15.0, 0.0),
            b: Vec3::new(30.0, 15.0, 6.0),
            radius: 3.0,
            arc: None,
        };
        let read = planes_for(&[blind], Z, &built.mesh)[0].0;
        assert_eq!(read, Z, "from below");
        // those of one feature stand together
        let together: Vec<Vec<usize>> = groups(&b.built(), &b.bodies[0].callouts)
            .into_iter()
            .map(|g| g.members)
            .collect();
        assert_eq!(
            together,
            [vec![4, 5], vec![6], vec![0, 1], vec![2, 3], vec![7]]
        );
        // the plate longer: the distance is measured anew, the rest holds to its faces
        b.bodies[0].geom = plate(85.0);
        b.bodies[0].rev += 1;
        refresh_cache(&b.bodies, &mut b.cache);
        assert_eq!(said(&b)[6], "85 ±0.1");
        assert!((0..8).all(|i| b.wrong(i).is_none()));
        // the holes gone: what was said of them is not said of another face
        b.bodies[0].geom = Geometry::Box {
            sx: 85.0,
            sy: 30.0,
            sz: 10.0,
        };
        b.bodies[0].rev += 1;
        refresh_cache(&b.bodies, &mut b.cache);
        assert!(b.wrong(4).is_some() && b.wrong(5).is_some());
        assert!(b.wrong(0).is_none() && b.wrong(6).is_none());
        let pmi = with_given(&b.bodies, &b.cache, &Pmi::default());
        assert_eq!(pmi[&1].items.len(), 6);
    }

    #[test]
    fn callouts_stand_clear_of_the_body_and_of_one_another() {
        let mut b = toleranced();
        let shown = |b: &Bench| -> Vec<Shown> {
            let built = b.built();
            groups(&built, &b.bodies[0].callouts)
                .iter()
                .map(|g| show(g, built.bounds).unwrap())
                .collect()
        };
        let all = shown(&b);
        for (i, s) in all.iter().enumerate() {
            let corner = |p: [f64; 2]| s.at(p);
            let (lo, hi) = b.built().bounds;
            let r = |v: Vec3| [v.dot(s.view.right) * s.scale, v.dot(s.view.up) * s.scale];
            let body = corners((lo, hi)).map(r);
            let over = |k: usize| {
                let c = body.iter().map(|p| p[k]);
                let (a, z) = (
                    c.clone().fold(f64::MAX, f64::min),
                    c.fold(f64::MIN, f64::max),
                );
                s.area[k] < z && s.area[k + 2] > a
            };
            assert!(!(over(0) && over(1)), "{i} covers the body: {:?}", s.area);
            // what is drawn lies on its plane, but for a leader to the face
            let p = corner([s.area[0], s.area[1]]);
            assert!((p.dot(s.view.dir) - s.depth).abs() < 1e-9);
            for t in &all[..i] {
                let apart = (s.view.dir - t.view.dir).length() > 1e-6
                    || s.area[0] > t.area[2]
                    || t.area[0] > s.area[2]
                    || s.area[1] > t.area[3]
                    || t.area[1] > s.area[3];
                assert!(apart, "{i}: {:?} {:?}", s.area, t.area);
            }
        }
        // the holes' group dragged: it stands where it was taken, its leader from the hole
        let built = b.built();
        take_to(&built, &mut b.bodies[0].callouts, 5, [200.0, 100.0]);
        let s = &shown(&b)[0];
        assert!((s.area[0] - 200.0).abs() < 2.0, "{:?}", s.area);
        assert_eq!(b.bodies[0].callouts[4].place, b.bodies[0].callouts[5].place);
    }

    #[test]
    fn what_cannot_be_said_is_refused() {
        let mut b = toleranced();
        let (top, end) = (b.flat(Z), b.flat(X));
        let holes = b.holes();
        let part = b.part();
        let mut no = |on: Vec<FaceRef>, to, says| {
            let i = b.give(on, to, says);
            let e = b.wrong(i);
            b.bodies[0].callouts.truncate(i);
            assert!(e.is_some());
        };
        no(vec![top], None, Says::Datum("A".into()));
        no(vec![top], None, Says::Datum("a".into()));
        no(vec![top], None, Says::Size(Size::default()));
        no(vec![top], Some(top), Says::Size(Size::default()));
        no(
            vec![end],
            None,
            Says::Frame(frame(Characteristic::Cylindricity, 0.1, &[])),
        );
        no(
            holes,
            None,
            Says::Frame(frame(Characteristic::Position, 0.1, &["C"])),
        );
        no(vec![top], None, Says::Finish(0.0, Removal::Any));
        assert_eq!(next_letter(&b.bodies[0].callouts), "C");
        // an angle between two faces
        let i = b.give(vec![top], Some(end), Says::Size(Size::default()));
        assert_eq!(text(&part, &b.bodies[0].callouts[i]), "90°");
        assert_eq!(b.wrong(i), None);
        assert_eq!(fit_of(" H7 THRU").as_deref(), Some("H7"));
        assert_eq!(fit_of(" THRU"), None);
    }

    /// Written to STEP and read back: every callout is there as semantic PMI that says the
    /// same, on faces that are the same, each shown by its drawing.
    #[test]
    fn a_step_file_carries_what_was_given() {
        let mut b = toleranced();
        b.bodies[0].pos = [5.0, 0.0, 100.0];
        refresh_cache(&b.bodies, &mut b.cache);
        let file = crate::files::cad_file(
            &b.bodies,
            &Default::default(),
            &b.cache,
            &Pmi::default(),
            "plate",
            crate::files::Cad::Step,
        )
        .unwrap();
        let back = nurbix_step::read_step(&file.text).unwrap();
        let mut said: Vec<&str> = back.semantic.iter().map(|s| s.text.as_str()).collect();
        said.sort_unstable();
        assert_eq!(
            said,
            [
                "2X Ø8 H7",
                "60 ±0.1",
                "Break sharp edges",
                "Datum A",
                "Datum B",
                "Flatness 0.05",
                "Perpendicularity 0.1 | A",
                "Position Ø0.2 (M) | A | B"
            ]
        );
        assert_eq!(back.annotations.len(), 5);
        assert!(back.semantic.iter().all(|s| s.callouts.len() == 1));
        let holes = back.semantic.iter().find(|s| s.text == "2X Ø8 H7").unwrap();
        assert!(holes.faces.iter().all(|f| matches!(
            &back.parts[0].faces[*f].surface,
            Surface::Cylinder { radius, .. } if (radius - 4.0).abs() < 1e-9
        )));
        let flat = back.semantic.iter().find(|s| s.kind == SemanticKind::Datum);
        assert!(matches!(
            &back.parts[0].faces[flat.unwrap().faces[0]].surface,
            Surface::Plane(_)
        ));
    }
}
