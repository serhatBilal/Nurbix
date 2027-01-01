//! The model as a web page: one file of HTML that shows it in any browser, without a server,
//! a network or anything to install. Whoever gets it turns the model, looks at its tree and
//! its figures, cuts it open, measures it, takes it apart and lets it move.
//!
//! The page is `viewer/` (HTML, style and script) with the model in it: triangles, edges and
//! what the faces and edges are, deflated and written as text. The exact surfaces and how the
//! model is made are not in it. What of it is there is told by [`With`].
//!
//! The bytes, in order: how long the heading is (u32), the heading (JSON), the shapes one
//! after the other, the looks (f32), the pictures of the looks ([`SIDE`]² points of RGBA each)
//! and the motion. Whole numbers are written seven bits a byte, the last one without the high
//! bit; those with a sign as 0, -1, 1, -2, …, each as what it is more than the one before.

use crate::assembly::Model;
use crate::camera::Camera;
use crate::look::{dressed, layer, texels, usual, Dressed, Looks, Shelf, TEXELS};
use crate::mechanism::Outcome;
use crate::model::{Body, Built, BuiltCache, NO_MATERIAL};
use nurbix_brep::{Edge, EdgeForm, Part, Surface, Xform};
use nurbix_mesh::drawing::{Blast, Exploded};
use nurbix_mesh::look::{light_of, Mapping, Skin};
use nurbix_mesh::render::Material;
use nurbix_nurbs::Vec3;
use serde_json::{json, Value};
use std::collections::HashMap;
use std::sync::Arc;

/// What of the model goes into the page.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct With {
    /// What its faces and edges are, to measure it by.
    pub facts: bool,
    /// Volumes, masses, materials and what is written on the parts.
    pub masses: bool,
    /// How it comes apart: the steps of the exploded view, or those it finds by itself.
    pub apart: bool,
    /// Its motion.
    pub moves: bool,
}

impl Default for With {
    fn default() -> Self {
        With {
            facts: true,
            masses: true,
            apart: true,
            moves: true,
        }
    }
}

pub struct Cast<'a> {
    pub model: &'a Model,
    /// Up to date.
    pub cache: &'a BuiltCache,
    pub title: &'a str,
    /// A few words of its maker's.
    pub note: &'a str,
    pub with: With,
    pub exploded: &'a Exploded,
    pub motion: Option<&'a Outcome>,
    /// From where it is seen at first.
    pub camera: Option<&'a Camera>,
    /// A light or a dark page; the reader's own way when `None`.
    pub dark: Option<bool>,
}

/// How many points a side a picture has in the page.
const SIDE: u32 = 512;
/// Above this many bodies nothing finds by itself how they come apart.
const MOST_APART: usize = 400;
/// The most moments a motion has in the page.
const MOMENTS: usize = 900;

const HTML: &str = include_str!("viewer/page.html");
const STYLE: &str = include_str!("viewer/page.css");
const SCRIPT: &str = include_str!("viewer/page.js");

#[derive(Default)]
struct Bytes(Vec<u8>);

impl Bytes {
    fn whole(&mut self, mut v: u32) {
        while v > 127 {
            self.0.push(v as u8 | 128);
            v >>= 7;
        }
        self.0.push(v as u8);
    }

    fn signed(&mut self, v: i32) {
        self.whole(((v << 1) ^ (v >> 31)) as u32);
    }

    fn real(&mut self, v: f64) {
        self.0.extend(v.to_le_bytes());
    }

    fn spot(&mut self, v: Vec3) {
        [v.x, v.y, v.z].into_iter().for_each(|c| self.real(c));
    }
}

/// Places in space as whole steps from a corner, each as how far it is from the one before.
struct Steps {
    from: Vec3,
    unit: f64,
    last: [i32; 3],
}

impl Steps {
    fn put(&mut self, p: Vec3, out: &mut Bytes) {
        let d = (p - self.from) * (1.0 / self.unit);
        let now = [d.x, d.y, d.z].map(|v| v.round().clamp(-1e9, 1e9) as i32);
        for (new, old) in now.iter().zip(&mut self.last) {
            out.signed(new.wrapping_sub(*old));
            *old = *new;
        }
    }
}

/// A direction as two numbers, the eight sides of an octahedron folded out.
fn folded(n: Vec3) -> [i32; 2] {
    let sum = n.x.abs() + n.y.abs() + n.z.abs();
    if sum < 1e-12 {
        return [0, 0];
    }
    let (x, y) = (n.x / sum, n.y / sum);
    let (x, y) = match n.z < 0.0 {
        true => (
            (1.0 - y.abs()) * if x < 0.0 { -1.0 } else { 1.0 },
            (1.0 - x.abs()) * if y < 0.0 { -1.0 } else { 1.0 },
        ),
        false => (x, y),
    };
    [x, y].map(|v| (v * 2047.0).round() as i32)
}

fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.length().max(1e-300))
}

/// The triangles of each face, in the order of the faces.
fn by_face(b: &Built) -> Vec<Vec<[u32; 3]>> {
    let t = &b.mesh.triangles;
    let n = b.part.as_ref().map_or(1, |p| p.faces.len()).max(1);
    let told = b.tri_face.len() == t.len() && b.tri_face.iter().all(|f| (*f as usize) < n);
    if !told || b.part.is_none() {
        return vec![t.clone()];
    }
    let mut out = vec![Vec::new(); n];
    for (t, f) in t.iter().zip(&b.tri_face) {
        out[*f as usize].push(*t);
    }
    out
}

fn triangles_area(b: &Built, of: &[[u32; 3]]) -> f64 {
    let p = |i: u32| b.mesh.vertices[i as usize];
    let one = |t: &[u32; 3]| (p(t[1]) - p(t[0])).cross(p(t[2]) - p(t[0])).length() * 0.5;
    of.iter().map(one).sum()
}

/// What the faces and the edges are, for measuring.
fn facts(b: &Built, faces: &[Vec<[u32; 3]>], out: &mut Bytes) {
    let whole = b.part.as_deref().filter(|p| p.faces.len() == faces.len());
    if whole.is_none() {
        // (triangles alone, or curves)
        for of in faces {
            out.0.push(128);
            out.real(triangles_area(b, of));
        }
    }
    let Some(part) = b.part.as_deref() else {
        return;
    };
    let areas = nurbix_brep::massprops::face_areas(part, &b.mesh, &b.tri_face);
    let known = whole.map_or(&[][..], |p| &p.faces[..]);
    for (i, (f, of)) in known.iter().zip(faces).enumerate() {
        let seen = triangles_area(b, of);
        let straight = |e: &Edge| e.form() == Some(EdgeForm::Line);
        let plain = f.surface.plain();
        let plain = plain
            .as_ref()
            .map(|(s, turned)| (&**s, *turned != f.same_sense));
        // (where the surface could not be followed its triangles' word stands)
        let exact = areas.get(i).filter(|a| (*a - seen).abs() <= 0.05 * seen);
        let area = exact.copied().unwrap_or(seen);
        let cornered = matches!(plain, Some((Surface::Plane(_), _)))
            && (f.loops.iter().flat_map(|l| &l.coedges)).all(|c| straight(&c.edge));
        // 32: its triangles are all of it, 64: what it is round is outside it, a hole, 128: its
        // area is that of the triangles, near but not exact
        let code = |k: u8, outside: bool| {
            let marks = [(cornered, 32), (!outside, 64), (exact.is_none(), 128)];
            marks.iter().filter(|m| m.0).fold(k, |k, m| k | m.1)
        };
        match plain {
            Some((Surface::Plane(fr), outside)) => {
                out.0.push(code(1, outside));
                out.real(area);
                out.spot(fr.o);
                out.spot(unit(fr.z) * if outside { 1.0 } else { -1.0 });
            }
            Some((Surface::Cylinder { frame, radius }, outside)) => {
                out.0.push(code(2, outside));
                out.real(area);
                out.spot(frame.o);
                out.spot(unit(frame.z));
                out.real(*radius);
            }
            Some((
                Surface::Cone {
                    frame,
                    radius,
                    semi_angle,
                },
                outside,
            )) => {
                out.0.push(code(3, outside));
                out.real(area);
                out.spot(frame.o);
                out.spot(unit(frame.z));
                out.real(*radius);
                out.real(semi_angle.to_degrees().abs());
            }
            Some((Surface::Sphere { frame, radius }, outside)) => {
                out.0.push(code(4, outside));
                out.real(area);
                out.spot(frame.o);
                out.real(*radius);
            }
            Some((
                Surface::Torus {
                    frame,
                    major,
                    minor,
                },
                outside,
            )) => {
                out.0.push(code(5, outside));
                out.real(area);
                out.spot(frame.o);
                out.spot(unit(frame.z));
                out.real(*major);
                out.real(*minor);
            }
            _ => {
                out.0.push(code(0, true));
                out.real(area);
            }
        }
    }
    for e in &edges_of(part, b) {
        let form = e.form();
        out.0.push(match form {
            None => 0,
            Some(EdgeForm::Line) => 1,
            Some(EdgeForm::Arc { .. }) => 2,
        });
        out.real(nurbix_brep::wire::length(std::slice::from_ref(e)));
        if let Some(EdgeForm::Arc {
            centre,
            axis,
            radius,
            sweep,
            ..
        }) = form
        {
            out.spot(centre);
            out.spot(axis);
            out.real(radius);
            out.real(sweep.abs());
        }
    }
}

/// The edges whose lines are in the page with what they are.
fn edges_of(part: &Part, b: &Built) -> Vec<Arc<Edge>> {
    let e = part.edges();
    match e.len() == b.edge_polys.len() {
        true => e,
        false => Vec::new(),
    }
}

/// A shape in its own coordinates; `scale` is how large one of its units stands in the world.
fn shape(b: &Built, scale: f64, with: &With, out: &mut Bytes) -> Value {
    let m = &b.mesh;
    let at = out.0.len();
    let (lo, hi) = b.bounds;
    let size = (hi - lo).length();
    // (a thousandth of a millimetre, finer for what is smaller than a centimetre)
    let unit = (1e-3 / scale.max(1e-12))
        .min(size * 1e-4)
        .max(size * 1e-9)
        .max(1e-12);
    let mut steps = Steps {
        from: lo,
        unit,
        last: [0; 3],
    };
    let faces = by_face(b);
    let bent = !b.flat && m.normals.len() == m.vertices.len();
    // each face has its own corners, in the order its triangles come to them
    let mut stamp = vec![(u32::MAX, 0u32); m.vertices.len()];
    let (mut corners, mut ways, mut counts) = (Vec::new(), Bytes::default(), Bytes::default());
    for (f, of) in faces.iter().enumerate() {
        let mut next = 0u32;
        for i in of.iter().flatten() {
            let s = &mut stamp[*i as usize];
            if s.0 != f as u32 {
                *s = (f as u32, next);
                next += 1;
                corners.push(*i);
                ways.whole(0);
            } else {
                ways.whole(next - s.1);
            }
        }
        counts.whole(next);
        counts.whole(of.len() as u32);
    }
    out.0.extend(counts.0);
    for i in &corners {
        steps.put(m.vertices[*i as usize], out);
    }
    if bent {
        let mut last = [0i32; 2];
        for i in &corners {
            let now = folded(m.normals[*i as usize]);
            (0..2).for_each(|k| out.signed(now[k] - last[k]));
            last = now;
        }
    }
    out.0.extend(ways.0);
    // the edges: those of the surfaces as they run, those of triangles each by itself
    let known = b.part.as_ref().is_some_and(|p| !edges_of(p, b).is_empty());
    let lines: Vec<&[Vec3]> = match b.edge_polys.is_empty() {
        true => b.edges.iter().map(|e| &e[..]).collect(),
        false => b.edge_polys.iter().map(|e| &e[..]).collect(),
    };
    for l in &lines {
        out.whole(l.len() as u32);
        l.iter().for_each(|p| steps.put(*p, out));
    }
    let told = with.facts.then_some(out.0.len());
    if with.facts {
        facts(b, &faces, out);
    }
    let solid = match &b.part {
        Some(p) => !p.is_sheet() && b.failed_faces == 0,
        None => m.is_closed(),
    };
    json!({
        "at": at, "told": told, "faces": faces.len(), "corners": corners.len(),
        "triangles": m.triangles.len(), "lines": lines.len(), "known": known, "bent": bent,
        "solid": solid && !m.triangles.is_empty(), "unit": unit,
        "lo": [lo.x, lo.y, lo.z], "hi": [hi.x, hi.y, hi.z],
    })
}

/// A placement as the rows of a matrix.
fn rows(x: &Xform) -> [f64; 12] {
    let o = x.point(Vec3::ZERO);
    let [a, b, c] = [
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
        Vec3::new(0.0, 0.0, 1.0),
    ]
    .map(|e| x.point(e) - o);
    [a.x, b.x, c.x, o.x, a.y, b.y, c.y, o.y, a.z, b.z, c.z, o.z]
}

/// A turn as a quaternion (x, y, z, w).
fn quaternion(r: &[[f64; 3]; 3]) -> [f64; 4] {
    let t = [
        1.0 + r[0][0] - r[1][1] - r[2][2],
        1.0 - r[0][0] + r[1][1] - r[2][2],
        1.0 - r[0][0] - r[1][1] + r[2][2],
        1.0 + r[0][0] + r[1][1] + r[2][2],
    ];
    let k = (0..4).max_by(|a, b| t[*a].total_cmp(&t[*b])).unwrap_or(3);
    let s = 0.5 / t[k].max(1e-300).sqrt();
    let (x, y, z) = (r[2][1] - r[1][2], r[0][2] - r[2][0], r[1][0] - r[0][1]);
    let (xy, xz, yz) = (r[0][1] + r[1][0], r[0][2] + r[2][0], r[1][2] + r[2][1]);
    let q = match k {
        0 => [t[0], xy, xz, x],
        1 => [xy, t[1], yz, y],
        2 => [xz, yz, t[2], z],
        _ => [x, y, z, t[3]],
    };
    q.map(|v| v * s)
}

/// The motion: for each way bodies go, where that is at every moment against where they stand;
/// which way each body goes, and how long it lasts.
fn motion(m: &Outcome, bodies: &[&Body], out: &mut Bytes) -> Option<Value> {
    let secs = m.seconds();
    let n = ((secs * 30.0).ceil() as usize).clamp(2, MOMENTS);
    let rest: Vec<Xform> = bodies.iter().map(|b| b.world_xform()).collect();
    let mut now: Vec<Body> = bodies.iter().map(|b| (*b).clone()).collect();
    let mut told: Vec<(Vec<[i32; 7]>, [f64; 4])> =
        vec![(Vec::new(), [0.0, 0.0, 0.0, 1.0]); rest.len()];
    for k in 0..n {
        nurbix_nurbs::work::checkpoint();
        now.iter_mut()
            .zip(bodies)
            .for_each(|(a, b)| a.clone_from(b));
        m.pose(&mut now, secs * k as f64 / (n - 1) as f64);
        for ((b, was), (told, last)) in now.iter().zip(&rest).zip(&mut told) {
            let to = b.world_xform();
            let turn: [[f64; 3]; 3] = std::array::from_fn(|i| {
                std::array::from_fn(|j| (0..3).map(|l| to.r[i][l] * was.r[j][l]).sum())
            });
            let mut q = quaternion(&turn);
            // (the same turn has two; the one nearer to the last goes on from it)
            if (0..4).map(|i| q[i] * last[i]).sum::<f64>() < 0.0 {
                q = q.map(|v| -v);
            }
            *last = q;
            let p = was.point(Vec3::ZERO);
            let by = to.point(Vec3::ZERO)
                - Vec3::new(
                    turn[0][0] * p.x + turn[0][1] * p.y + turn[0][2] * p.z,
                    turn[1][0] * p.x + turn[1][1] * p.y + turn[1][2] * p.z,
                    turn[2][0] * p.x + turn[2][1] * p.y + turn[2][2] * p.z,
                );
            let t = [by.x, by.y, by.z].map(|v| (v * 1e3).round().clamp(-1e9, 1e9) as i32);
            let q = q.map(|v| (v * 1048576.0).round() as i32);
            told.push([t[0], t[1], t[2], q[0], q[1], q[2], q[3]]);
        }
    }
    let still = [0, 0, 0, 0, 0, 0, 1048576];
    let (mut ways, mut goes) = (Vec::<&Vec<[i32; 7]>>::new(), Vec::new());
    for (t, _) in &told {
        if t.iter()
            .all(|m| m.iter().zip(&still).all(|(a, b)| (a - b).abs() <= 2))
        {
            goes.push(-1);
            continue;
        }
        let k = ways.iter().position(|w| *w == t).unwrap_or_else(|| {
            ways.push(t);
            ways.len() - 1
        });
        goes.push(k as i64);
    }
    if ways.is_empty() {
        return None;
    }
    let at = out.0.len();
    for w in &ways {
        for c in 0..7 {
            let mut last = 0i32;
            for m in *w {
                out.signed(m[c].wrapping_sub(last));
                last = m[c];
            }
        }
    }
    Some(json!({"at": at, "ways": ways.len(), "moments": n, "seconds": secs, "goes": goes}))
}

/// What a body's faces look like, where that is more than its colour.
fn skins(b: &Body, built: &Built) -> Option<Dressed> {
    let plain = usual();
    if let Some(d) = dressed(b, built, &plain) {
        return Some(d);
    }
    // (the colours its faces came with)
    let part = built.part.as_deref()?;
    if part.face_colors.iter().all(Option::is_none) {
        return None;
    }
    let of = |c: &Option<[f32; 3]>| Skin {
        material: Material {
            color: c.unwrap_or(b.color).map(|c| light_of(c as f64)),
            ..Material::default()
        },
        map: Mapping::boxed(),
        texture: None,
        decals: Vec::new(),
    };
    Some(Dressed {
        skins: part.face_colors.iter().map(of).collect(),
        painted: vec![false; part.face_colors.len()],
    })
}

/// The steps that take the bodies apart, as which of them go how far.
fn steps(c: &Cast, index: &HashMap<u64, usize>) -> Vec<Value> {
    let mut all = c.exploded.clone();
    if all.steps.is_empty() && (2..=MOST_APART).contains(&index.len()) {
        all.steps = crate::explode::by_itself(c.model, c.cache);
    }
    crate::explode::refresh(c.model, &mut all);
    let of = |s: &Blast| {
        let ids = s.bodies.iter().chain(s.within.iter().flatten());
        let mut who: Vec<usize> = ids.filter_map(|b| index.get(b).copied()).collect();
        who.sort_unstable();
        who.dedup();
        json!({"bodies": who, "by": s.by})
    };
    all.steps.iter().map(of).collect()
}

/// The page of a project where there is no window, its motion worked out where it has one; what
/// is to be said of that where it could not be.
pub fn without_window(
    model: &Model,
    cache: &BuiltCache,
    set: &crate::doc::Settings,
    title: &str,
    note: &str,
    with: With,
) -> Option<(Vec<u8>, usize, Option<String>)> {
    let vars = crate::family::values(set, set.active).unwrap_or_default();
    let study = set.motion.as_ref().filter(|_| with.moves);
    let made = study.map(|s| crate::mechanism::work(s, model, cache, &vars, &|_| {}));
    let (motion, why) = match made {
        Some(Ok(m)) => (Some(m), None),
        Some(Err(e)) => (None, Some(e)),
        None => (None, None),
    };
    let (bytes, n) = write(&Cast {
        model,
        cache,
        title,
        note,
        with,
        exploded: &set.drawing.exploded,
        motion: motion.as_ref(),
        camera: None,
        dark: None,
    })?;
    Some((bytes, n, why))
}

/// The page and how many bodies it shows; `None` where nothing is to be seen.
pub fn write(c: &Cast) -> Option<(Vec<u8>, usize)> {
    let seen: Vec<(&Body, &Arc<Built>)> = (c.model.iter().filter(|b| b.visible))
        .filter_map(|b| Some((b, c.cache.get(b.id)?)))
        .filter(|(_, built)| !built.is_empty())
        .collect();
    if seen.is_empty() {
        return None;
    }
    let mut out = Bytes::default();
    // each shape once, however many bodies have it
    let mut shapes: Vec<Value> = Vec::new();
    let mut known: HashMap<*const Built, usize> = HashMap::new();
    let mut shelf = Shelf::default();
    let mut looks: Vec<[f32; 4]> = Vec::new();
    type Worn = (*const Looks, *const Built, [u32; 3]);
    let mut worn: HashMap<Worn, [usize; 2]> = HashMap::new();
    let index: HashMap<u64, usize> = (seen.iter().enumerate())
        .map(|(k, (b, _))| (b.id, k))
        .collect();
    // the components with something in them
    let asm = &c.model.assembly;
    let mut comps: Vec<Value> = Vec::new();
    let mut numbers: HashMap<u64, usize> = HashMap::new();
    let mut bodies: Vec<Value> = Vec::new();
    for (b, built) in &seen {
        nurbix_nurbs::work::checkpoint();
        let wx = b.world_xform();
        let of = *known.entry(Arc::as_ptr(built)).or_insert_with(|| {
            shapes.push(shape(built, wx.s, &c.with, &mut out));
            shapes.len() - 1
        });
        let key = (
            Arc::as_ptr(&b.looks),
            Arc::as_ptr(built),
            b.color.map(f32::to_bits),
        );
        let skin = *worn.entry(key).or_insert_with(|| match skins(b, built) {
            None => [0, 0],
            Some(d) => {
                let first = looks.len() / TEXELS + 1;
                texels(&d, &mut shelf, &mut looks);
                [first, usize::from(!d.single())]
            }
        });
        // (from the outermost in)
        let mut of_comp = None;
        for id in b
            .member
            .map_or(Vec::new(), |m| asm.way_out(m.comp))
            .iter()
            .rev()
        {
            let parent = of_comp;
            of_comp = Some(*numbers.entry(*id).or_insert_with(|| {
                let name = asm.comp(*id).map_or("", |c| &c.name);
                comps.push(json!({"name": name, "in": parent}));
                comps.len() - 1
            }));
        }
        let mut v = json!({
            "name": b.name, "shape": of, "at": rows(&wx), "color": b.color, "skin": skin,
            "in": of_comp,
        });
        if c.with.masses {
            let (m, k) = (built.measures(), wx.s);
            let holds = !built.part.as_ref().is_some_and(|p| p.is_sheet());
            v["area"] = json!(m.area * k * k);
            if holds && m.volume > 0.0 {
                let volume = m.volume * k * k * k;
                v["volume"] = json!(volume);
                if b.density != NO_MATERIAL {
                    v["mass"] = json!(volume * b.density);
                    let name = crate::app::material_name(b.density);
                    v["material"] = json!(crate::i18n::tr(name));
                }
            }
            let card = &b.card;
            let mut told = vec![
                (crate::card::NUMBER, &card.number),
                (crate::card::DESCRIPTION, &card.description),
            ];
            told.retain(|(_, t)| !t.trim().is_empty());
            let own = card.more.iter().filter(|(_, t)| !t.trim().is_empty());
            let card: Vec<[&str; 2]> = (told.iter().map(|(n, t)| [*n, t.as_str()]))
                .chain(own.map(|(n, t)| [n.as_str(), t.as_str()]))
                .collect();
            if !card.is_empty() {
                v["card"] = json!(card);
            }
        }
        bodies.push(v);
    }
    while out.0.len() % 4 != 0 {
        out.0.push(0);
    }
    let looks_at = out.0.len();
    (looks.iter().flatten()).for_each(|v| out.0.extend(v.to_le_bytes()));
    let pictures_at = out.0.len();
    for p in &shelf.pictures {
        out.0.extend(layer(p, SIDE).into_iter().next()?);
    }
    let apart = match c.with.apart {
        true => steps(c, &index),
        false => Vec::new(),
    };
    let list: Vec<&Body> = seen.iter().map(|(b, _)| *b).collect();
    let moves = (c.motion.filter(|_| c.with.moves)).and_then(|m| motion(m, &list, &mut out));
    let camera = c.camera.map(|c| {
        json!({"yaw": c.yaw, "pitch": c.pitch, "roll": c.roll, "ortho": c.ortho,
            "fov": c.fov_y, "dist": c.dist, "target": [c.target.x, c.target.y, c.target.z]})
    });
    let head = json!({
        "title": c.title, "note": c.note, "program": env!("CARGO_PKG_VERSION"),
        "inches": crate::units::inches(), "dark": c.dark, "camera": camera,
        "facts": c.with.facts, "masses": c.with.masses,
        "shapes": shapes, "bodies": bodies, "comps": comps, "apart": apart, "motion": moves,
        "looks": {"at": looks_at, "many": looks.len(), "pictures": pictures_at,
            "layers": shelf.pictures.len(), "side": SIDE},
    });
    let head = head.to_string();
    let mut all = (head.len() as u32).to_le_bytes().to_vec();
    all.extend(head.into_bytes());
    // (the rest begins at a multiple of four)
    all.resize(all.len().next_multiple_of(4), b' ');
    let long = (all.len() - 4) as u32;
    all[..4].copy_from_slice(&long.to_le_bytes());
    all.extend(out.0);
    nurbix_nurbs::work::checkpoint();
    let data = crate::mcp::base64(&miniz_oxide::deflate::compress_to_vec(&all, 7));
    Some((filled(c.title, &data).into_bytes(), seen.len()))
}

/// The page with a title and its data put in.
fn filled(title: &str, data: &str) -> String {
    let mut safe = String::new();
    for ch in title.chars() {
        match ch {
            '&' => safe += "&amp;",
            '<' => safe += "&lt;",
            '>' => safe += "&gt;",
            c => safe.push(c),
        }
    }
    let mut out = String::with_capacity(HTML.len() + STYLE.len() + SCRIPT.len() + data.len());
    let mut rest = HTML;
    for (mark, with) in [
        ("{{title}}", safe.as_str()),
        ("{{style}}", STYLE),
        ("{{data}}", data),
        ("{{script}}", SCRIPT),
    ] {
        if let Some((before, after)) = rest.split_once(mark) {
            out += before;
            out += with;
            rest = after;
        }
    }
    out + rest
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{refresh_cache, Geometry};
    use nurbix_brep::primitives::{box_part, cylinder_part};
    use nurbix_mesh::csg::BoolOp;

    /// A page taken apart again as its script does it.
    struct Read {
        head: Value,
        data: Vec<u8>,
        at: usize,
    }

    fn text_of(b: &[u8]) -> Vec<u8> {
        let of = |c: u8| match c {
            b'A'..=b'Z' => c - b'A',
            b'a'..=b'z' => c - b'a' + 26,
            b'0'..=b'9' => c - b'0' + 52,
            b'+' => 62,
            _ => 63,
        };
        let mut out = Vec::new();
        for four in b.chunks(4) {
            let n = four.iter().filter(|c| **c != b'=').count();
            let v = four[..n].iter().fold(0u32, |v, c| v << 6 | of(*c) as u32);
            let v = v << (6 * (4 - n));
            out.extend(&v.to_be_bytes()[1..n]);
        }
        out
    }

    impl Read {
        fn new(page: &[u8]) -> Read {
            let page = std::str::from_utf8(page).unwrap();
            let (_, rest) = page.split_once("id=\"model\">").unwrap();
            let (data, _) = rest.split_once("</script>").unwrap();
            let raw = text_of(data.as_bytes());
            let all = miniz_oxide::inflate::decompress_to_vec(&raw).unwrap();
            let long = u32::from_le_bytes(all[..4].try_into().unwrap()) as usize;
            assert_eq!((4 + long) % 4, 0);
            Read {
                head: serde_json::from_slice(&all[4..4 + long]).unwrap(),
                data: all[4 + long..].to_vec(),
                at: 0,
            }
        }

        fn whole(&mut self) -> u32 {
            let (mut v, mut s) = (0, 0);
            loop {
                let b = self.data[self.at];
                self.at += 1;
                v |= (b as u32 & 127) << s;
                s += 7;
                if b < 128 {
                    return v;
                }
            }
        }

        fn signed(&mut self) -> i32 {
            let v = self.whole();
            (v >> 1) as i32 ^ -((v & 1) as i32)
        }

        fn real(&mut self) -> f64 {
            self.at += 8;
            f64::from_le_bytes(self.data[self.at - 8..self.at].try_into().unwrap())
        }

        fn number(&self, shape: usize, name: &str) -> usize {
            self.head["shapes"][shape][name].as_u64().unwrap() as usize
        }

        /// The corners, the triangles and the lines of a shape, in its own coordinates.
        fn shape(&mut self, k: usize) -> (Vec<Vec3>, Vec<[usize; 3]>, Vec<Vec<Vec3>>) {
            self.at = self.number(k, "at");
            let faces = self.number(k, "faces");
            let counts: Vec<[u32; 2]> = (0..faces).map(|_| [self.whole(), self.whole()]).collect();
            let h = self.head["shapes"][k].clone();
            let (unit, lo) = (h["unit"].as_f64().unwrap(), &h["lo"]);
            let lo = [0, 1, 2].map(|i| lo[i].as_f64().unwrap());
            let mut last = [0i32; 3];
            let spot = |r: &mut Read, last: &mut [i32; 3]| {
                let p: [f64; 3] = std::array::from_fn(|i| {
                    last[i] += r.signed();
                    lo[i] + last[i] as f64 * unit
                });
                Vec3::new(p[0], p[1], p[2])
            };
            let corners: Vec<Vec3> = (0..self.number(k, "corners"))
                .map(|_| spot(self, &mut last))
                .collect();
            if h["bent"].as_bool().unwrap() {
                (0..2 * corners.len()).for_each(|_| {
                    self.signed();
                });
            }
            let (mut tris, mut first) = (Vec::new(), 0);
            for [v, n] in counts {
                let mut next = 0;
                for _ in 0..n {
                    tris.push(std::array::from_fn(|_| {
                        let c = self.whole();
                        next += u32::from(c == 0);
                        (first + next - c.max(1)) as usize
                    }));
                }
                first += v;
            }
            let lines = (0..self.number(k, "lines"))
                .map(|_| {
                    let n = self.whole();
                    (0..n).map(|_| spot(self, &mut last)).collect()
                })
                .collect();
            (corners, tris, lines)
        }
    }

    fn body(id: u64, part: Part, pos: [f64; 3]) -> Body {
        crate::assembly::tests::body(id, Geometry::Brep(Arc::new(part)), pos)
    }

    fn page(bodies: Vec<Body>, with: With, title: &str) -> Read {
        let model: Model = bodies.into();
        let mut cache = BuiltCache::default();
        refresh_cache(&model, &mut cache);
        let (bytes, _) = write(&Cast {
            model: &model,
            cache: &cache,
            title,
            note: "",
            with,
            exploded: &Exploded::default(),
            motion: None,
            camera: None,
            dark: None,
        })
        .unwrap();
        let text = String::from_utf8(bytes.clone()).unwrap();
        // (nothing is asked of any other place)
        assert!(text.contains("default-src 'none'"));
        assert!(!text.contains("{{") && !text.contains("src=\"http") && !text.contains("@import"));
        assert_eq!(text.matches("<title>").count(), 1);
        Read::new(&bytes)
    }

    fn drilled() -> Part {
        let pin =
            cylinder_part(3.0, 30.0).transformed(&Xform::translation(Vec3::new(10.0, 10.0, -5.0)));
        nurbix_brep::boolean(&box_part(40.0, 30.0, 20.0), &pin, BoolOp::Subtract).unwrap()
    }

    #[test]
    fn a_page_holds_the_shape_to_a_thousandth_and_what_its_faces_are() {
        let mut r = page(
            vec![body(1, drilled(), [5.0, 0.0, 0.0])],
            With::default(),
            "a",
        );
        let (corners, tris, lines) = r.shape(0);
        // (the triangles enclose what they did)
        let volume: f64 = (tris.iter())
            .map(|t| t.map(|i| corners[i]))
            .map(|[a, b, c]| a.dot(b.cross(c)) / 6.0)
            .sum();
        let exact = 24000.0 - std::f64::consts::PI * 9.0 * 20.0;
        assert!((volume - exact).abs() < 0.002 * exact, "{volume}");
        for p in &corners {
            let on = |v: f64, w: f64| (v - w).abs() < 1.1e-3;
            let hole = on((*p - Vec3::new(10.0, 10.0, p.z)).length(), 3.0);
            let side = on(p.x, 0.0) || on(p.x, 40.0) || on(p.y, 0.0) || on(p.y, 30.0);
            assert!(hole || side || on(p.z, 0.0) || on(p.z, 20.0), "{p:?}");
        }
        assert_eq!(lines.len(), drilled().edges().len());
        // what they are, to the last byte of the shape
        assert_eq!(r.at, r.number(0, "told"));
        let (mut holes, mut area) = (0, 0.0);
        for _ in 0..r.number(0, "faces") {
            let k = r.data[r.at];
            r.at += 1;
            area += r.real();
            assert_eq!(k & 128, 0);
            match k & 31 {
                1 => r.at += 48,
                2 => {
                    r.at += 48;
                    assert!((r.real() - 3.0).abs() < 1e-9);
                    assert_eq!(k & 64, 64);
                    holes += 1;
                }
                k => panic!("{k}"),
            }
        }
        let pi = std::f64::consts::PI;
        let whole = 2.0 * (1200.0 + 800.0 + 600.0) - 2.0 * pi * 9.0 + 2.0 * pi * 3.0 * 20.0;
        assert!((area - whole).abs() < 1e-4 * whole, "{area} {whole}");
        assert!(holes >= 1);
        for _ in 0..lines.len() {
            let k = r.data[r.at];
            r.at += 1;
            assert!(r.real() > 0.0);
            if k == 2 {
                r.at += 48;
                assert!((r.real() - 3.0).abs() < 1e-9 && r.real() > 0.0);
            } else {
                assert_eq!(k, 1);
            }
        }
        assert!(r.data.len() - r.at < 4);
        assert_eq!(r.head["bodies"][0]["at"][3], json!(5.0));
    }

    #[test]
    fn copies_share_a_shape_and_what_is_left_out_is_not_there() {
        let part = box_part(10.0, 10.0, 10.0);
        let mut all: Vec<Body> = (0..3)
            .map(|k| body(k + 1, part.clone(), [20.0 * k as f64, 0.0, 0.0]))
            .collect();
        let geom = all[0].geom.clone();
        all.iter_mut().for_each(|b| b.geom = geom.clone());
        all[2].visible = false;
        all[0].card.number = "N-17".into();
        let bare = With {
            facts: false,
            masses: false,
            apart: false,
            moves: false,
        };
        let r = page(all.clone(), bare, "</script><b>");
        assert_eq!(r.head["bodies"].as_array().unwrap().len(), 2);
        assert_eq!(r.head["shapes"].as_array().unwrap().len(), 1);
        assert!(r.head["shapes"][0]["told"].is_null());
        assert!(r.head["bodies"][0]["volume"].is_null() && r.head["bodies"][0]["card"].is_null());
        assert_eq!(r.head["title"], json!("</script><b>"));
        let r = page(all, With::default(), "b");
        assert!((r.head["bodies"][0]["volume"].as_f64().unwrap() - 1000.0).abs() < 1e-6);
        assert_eq!(
            r.head["bodies"][0]["card"][0],
            json!(["Part number", "N-17"])
        );
    }

    #[test]
    fn a_turn_is_told_by_four_numbers() {
        for (axis, a) in [
            (Vec3::new(0.0, 0.0, 1.0), 0.3),
            (Vec3::new(1.0, 0.0, 0.0), 3.1),
            (unit(Vec3::new(1.0, -2.0, 0.5)), 2.9),
            (Vec3::new(0.0, 1.0, 0.0), -1.2),
        ] {
            let [x, y, z, w] = quaternion(&Xform::rotation_about(axis, a).r);
            let s = (0.5 * a).sin();
            let want = [axis.x * s, axis.y * s, axis.z * s, (0.5 * a).cos()];
            let same: f64 = [x, y, z, w].iter().zip(want).map(|(p, q)| p * q).sum();
            assert!((same.abs() - 1.0).abs() < 1e-12, "{axis:?} {a}");
        }
    }

    #[test]
    fn a_direction_folds_out_again() {
        for n in [
            Vec3::new(0.0, 0.0, -1.0),
            unit(Vec3::new(0.3, -0.8, -0.2)),
            unit(Vec3::new(-0.5, 0.1, 0.9)),
        ] {
            let [x, y] = folded(n).map(|v| v as f64 / 2047.0);
            let z = 1.0 - x.abs() - y.abs();
            let sign = |v: f64| if v < 0.0 { -1.0 } else { 1.0 };
            let (x, y) = match z < 0.0 {
                true => ((1.0 - y.abs()) * sign(x), (1.0 - x.abs()) * sign(y)),
                false => (x, y),
            };
            assert!((unit(Vec3::new(x, y, z)) - n).length() < 1e-3);
        }
    }
}
