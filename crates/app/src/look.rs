//! How a body looks beyond its colour: paints on all of it or on faces of their own (colour,
//! metal, roughness, see-through, light, a pattern or a picture in its true size) and pictures
//! stuck on faces. They hold to the faces by name, as callouts do, and are worked out into
//! [`nurbix_mesh::look::Skin`]s, a face each, for the view, the renderer and the exports.

use crate::model::{Body, Built, FaceRef};
use nurbix_brep::{Part, Surface, Xform};
use nurbix_mesh::look::{light_of, Decal, Lay, Mapping, Pattern, Picture, Skin, Texture};
use nurbix_mesh::render::{Material, Object};
use nurbix_mesh::TriMesh;
use nurbix_nurbs::Vec3;
use std::sync::{Arc, OnceLock};

/// A picture file kept in the project; many faces may show it, it is there once.
#[derive(Clone)]
pub struct Pic(Arc<PicFile>);

struct PicFile {
    bytes: Arc<[u8]>,
    size: [u32; 2],
    /// A number made of its bytes.
    mark: u64,
    points: OnceLock<Arc<Picture>>,
}

impl PartialEq for Pic {
    fn eq(&self, o: &Pic) -> bool {
        Arc::ptr_eq(&self.0, &o.0) || self.0.bytes == o.0.bytes
    }
}

impl std::fmt::Debug for Pic {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let PicFile { size, mark, .. } = &*self.0;
        f.debug_tuple("Pic").field(size).field(mark).finish()
    }
}

impl Pic {
    /// From a PNG or JPEG file, made smaller where it is very large.
    pub fn new(file: Vec<u8>) -> Result<Pic, String> {
        let p = crate::picture::Picture::new(file, 1.0)?;
        Ok(Pic::kept(p.bytes, p.size))
    }

    /// As a project has it.
    pub fn kept(bytes: Arc<[u8]>, size: [u32; 2]) -> Pic {
        let mark = bytes.chunks(8).fold(bytes.len() as u64, |h, c| {
            let word = c.iter().fold(0u64, |w, b| w << 8 | *b as u64);
            (h ^ word)
                .wrapping_mul(0x9E37_79B9_7F4A_7C15)
                .rotate_left(23)
        });
        Pic(Arc::new(PicFile {
            mark,
            bytes,
            size,
            points: OnceLock::new(),
        }))
    }

    pub fn bytes(&self) -> &Arc<[u8]> {
        &self.0.bytes
    }

    pub fn size(&self) -> [u32; 2] {
        self.0.size
    }

    /// How high it is for its width.
    pub fn slim(&self) -> f64 {
        self.0.size[1] as f64 / self.0.size[0].max(1) as f64
    }

    /// Its points (one of no colour where the file cannot be read).
    pub fn points(&self) -> Arc<Picture> {
        let read = || {
            let img = image::load_from_memory(&self.0.bytes).ok()?.to_rgba8();
            let size = [img.width() as usize, img.height() as usize];
            (size[0] > 0 && size[1] > 0).then(|| {
                Arc::new(Picture {
                    size,
                    rgba: img.into_raw(),
                })
            })
        };
        let none = || {
            Arc::new(Picture {
                size: [1, 1],
                rgba: vec![128, 128, 128, 0],
            })
        };
        let made = || read().unwrap_or_else(none);
        self.0.points.get_or_init(made).clone()
    }
}

/// What is laid over a surface.
#[derive(Clone, Debug, PartialEq)]
pub enum What {
    Pattern(Pattern),
    Picture(Pic),
}

#[derive(Clone, Debug, PartialEq)]
pub struct Cover {
    pub what: What,
    /// How far apart the marks of a pattern are, or how wide a picture is (mm).
    pub size: f64,
    /// Degrees against the clock.
    pub turn: f64,
    /// How high a pattern stands (mm).
    pub depth: f64,
}

impl Cover {
    pub fn of(p: Pattern) -> Cover {
        let (size, depth) = p.usual();
        Cover {
            what: What::Pattern(p),
            size,
            turn: 0.0,
            depth,
        }
    }

    pub fn texture(&self) -> Texture {
        let (picture, size, own) = match &self.what {
            What::Pattern(p) => (p.tile(), [self.size * p.marks(); 2], false),
            What::Picture(p) => (p.points(), [self.size, self.size * p.slim()], true),
        };
        Texture {
            picture,
            size: size.map(|s| s.max(1e-3)),
            turn: self.turn,
            depth: if own { 0.0 } else { self.depth },
            own,
        }
    }
}

/// The looks a surface can have, without where.
#[derive(Clone, Debug, PartialEq)]
pub struct Finish {
    /// Its own colour; the body's when `None`.
    pub color: Option<[f32; 3]>,
    pub metallic: f32,
    pub roughness: f32,
    /// How much is seen through it, 0 to 1.
    pub clear: f32,
    /// How strongly it gives light of its colour.
    pub glow: f32,
    pub cover: Option<Cover>,
}

impl Default for Finish {
    fn default() -> Self {
        Finish {
            color: None,
            metallic: 0.0,
            roughness: 0.45,
            clear: 0.0,
            glow: 0.0,
            cover: None,
        }
    }
}

impl Finish {
    fn material(&self, body: [f32; 3]) -> Material {
        Material {
            color: self.color.unwrap_or(body).map(|c| light_of(c as f64)),
            metallic: self.metallic.clamp(0.0, 1.0) as f64,
            roughness: self.roughness.clamp(0.0, 1.0) as f64,
            clear: self.clear.clamp(0.0, 1.0) as f64,
            glow: self.glow.max(0.0) as f64,
        }
    }
}

/// A finish on faces, or on the whole body.
#[derive(Clone, Debug, PartialEq)]
pub struct Paint {
    /// None: the whole body.
    pub on: Vec<FaceRef>,
    /// The ready-made look it came from ([`READY`]), or nothing.
    pub name: String,
    pub finish: Finish,
}

/// A picture stuck on a face.
#[derive(Clone, Debug, PartialEq)]
pub struct Sticker {
    pub picture: Pic,
    pub on: FaceRef,
    /// Its middle, and the way the face looks there, in the body's coordinates.
    pub at: [f64; 3],
    pub facing: [f64; 3],
    pub width: f64,
    pub turn: f64,
    /// How strongly it covers, 0 to 1.
    pub strength: f32,
    /// On the faces round it too, as far as it reaches.
    pub beyond: bool,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Looks {
    /// One after another: what comes later covers what was there.
    pub paints: Vec<Paint>,
    pub stickers: Vec<Sticker>,
}

fn v3(a: [f64; 3]) -> Vec3 {
    Vec3::new(a[0], a[1], a[2])
}

fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.length().max(1e-300))
}

/// The faces of `part` that `on` means: the face, and where a later step cut it into several,
/// all of them.
pub fn faces_of(part: &Part, on: &FaceRef) -> Vec<usize> {
    let hash = nurbix_brep::naming::name_hash;
    let mut out: Vec<usize> = on.found(part).into_iter().collect();
    if let Some(name) = on.name {
        for (i, n) in part.names.iter().enumerate() {
            let base = match n.rsplit_once('#') {
                Some((b, k)) if k.bytes().all(|c| c.is_ascii_digit()) => b,
                _ => continue,
            };
            if !out.contains(&i) && hash(base) == name {
                out.push(i);
            }
        }
    }
    out
}

/// A face's outward direction at the middle of what its outline spans.
pub fn outward(part: &Part, face: usize, at: Vec3) -> Option<Vec3> {
    let f = part.faces.get(face)?;
    let (u, v) = f.surface.inverse(at, None);
    let n = f.surface.normal(u, v);
    (n.length() > 1e-12).then(|| unit(n) * if f.same_sense { 1.0 } else { -1.0 })
}

fn upward(n: Vec3) -> Vec3 {
    match n.z.abs() > 0.99 {
        true => Vec3::new(0.0, 1.0, 0.0),
        false => Vec3::new(0.0, 0.0, 1.0),
    }
}

/// How pictures lie on a face: upright and read from outside, rolled on a cylinder or a cone,
/// from the side it faces on anything else.
pub fn mapping(part: &Part, face: usize) -> Mapping {
    let Some(f) = part.faces.get(face) else {
        return Mapping::boxed();
    };
    let round = |frame: &nurbix_brep::Frame, r: f64, outside: bool| {
        // (upright as the body stands; seen from within a hole it goes the other way round)
        let (x, mut y, mut z) = (unit(frame.x), unit(frame.y), unit(frame.z));
        let down = [z.z, z.y, z.x].into_iter().find(|c| c.abs() > 1e-9);
        if down.is_some_and(|c| c < 0.0) {
            (y, z) = (y * -1.0, z * -1.0);
        }
        Mapping {
            lay: Lay::Round(r.max(1e-6)),
            o: frame.o,
            x,
            y: if outside { y } else { y * -1.0 },
            z,
        }
    };
    let Some((plain, turned)) = f.surface.plain() else {
        return Mapping::boxed();
    };
    let outside = turned != f.same_sense;
    match &*plain {
        Surface::Plane(frame) => {
            let n = unit(frame.z) * if outside { 1.0 } else { -1.0 };
            Mapping::flat(Vec3::ZERO, n, upward(n))
        }
        Surface::Cylinder { frame, radius } => round(frame, *radius, outside),
        Surface::Cone { frame, .. } => {
            let z = unit(frame.z);
            let (mut sum, mut n) = (0.0, 0.0);
            for c in f.loops.iter().flat_map(|l| &l.coedges) {
                for p in [
                    c.edge.start,
                    c.edge.end,
                    c.edge.curve.point(c.edge.range().1),
                ] {
                    let d = p - frame.o;
                    sum += (d - z * d.dot(z)).length();
                    n += 1.0;
                }
            }
            round(frame, sum / f64::max(n, 1.0), outside)
        }
        _ => Mapping::boxed(),
    }
}

/// The looks of a body's faces as it is built, in its own coordinates.
#[derive(Clone, Debug)]
pub struct Dressed {
    /// One for each face, or a single one for all.
    pub skins: Vec<Skin>,
    /// Which of them a paint gave its look to (the others have the body's own, with stickers).
    pub painted: Vec<bool>,
}

impl Dressed {
    pub fn single(&self) -> bool {
        self.skins.len() == 1
    }

    /// Whether anything of it is seen through.
    pub fn clear(&self) -> bool {
        self.skins.iter().any(|s| s.material.clear > 0.0)
    }

    /// As the body stands in the world.
    pub fn placed(mut self, x: &Xform) -> Dressed {
        let map = |m: &Mapping| Mapping {
            lay: match m.lay {
                Lay::Round(r) => Lay::Round(r * x.s),
                l => l,
            },
            o: x.point(m.o),
            x: x.dir(m.x),
            y: x.dir(m.y),
            z: x.dir(m.z),
        };
        for s in &mut self.skins {
            s.map = map(&s.map);
            if let Some(t) = &mut s.texture {
                t.size = t.size.map(|v| v * x.s);
                t.depth *= x.s;
            }
            for d in &mut s.decals {
                d.map = map(&d.map);
                d.at = d.at.map(|v| v * x.s);
                d.size = d.size.map(|v| v * x.s);
                d.reach *= x.s;
            }
        }
        self
    }
}

impl Looks {
    pub fn is_empty(&self) -> bool {
        self.paints.is_empty() && self.stickers.is_empty()
    }

    /// The finish of each face of `part`, where a paint gives one; the last one wins.
    fn finishes<'a>(&'a self, part: Option<&Part>, n: usize) -> Vec<Option<&'a Finish>> {
        let mut out = vec![None; n];
        // (what is on the whole body lies under what is on its faces)
        for p in self.paints.iter().filter(|p| p.on.is_empty()) {
            out.fill(Some(&p.finish));
        }
        if let Some(part) = part {
            for p in self.paints.iter().filter(|p| !p.on.is_empty()) {
                for f in p.on.iter().flat_map(|f| faces_of(part, f)) {
                    if let Some(o) = out.get_mut(f) {
                        *o = Some(&p.finish);
                    }
                }
            }
        }
        out
    }

    /// The colour each face of `part` is given; `None` where that is the body's.
    pub fn colors(&self, part: &Part) -> Vec<Option<[f32; 3]>> {
        let all = self.finishes(Some(part), part.faces.len());
        all.iter().map(|f| f.and_then(|f| f.color)).collect()
    }

    /// Whether sticker `k` lies over the point `p` of face `f`, which faces `n` there.
    pub fn covers(&self, k: usize, part: &Part, f: usize, p: Vec3, n: Vec3) -> bool {
        let stuck = self.stickers.get(k).and_then(|s| self.stuck(s, part));
        stuck.is_some_and(|(faces, d)| faces.contains(&f) && d.covers(p, n))
    }

    /// The outline of sticker `k` on `part`.
    pub fn rim(&self, k: usize, part: &Part) -> Option<Vec<Vec3>> {
        let (_, d) = self.stuck(self.stickers.get(k)?, part)?;
        Some(d.rim())
    }

    /// Where a sticker lies on `part`: its faces and what it is there.
    fn stuck(&self, s: &Sticker, part: &Part) -> Option<(Vec<usize>, Decal)> {
        let face = s.on.found(part)?;
        let at = v3(s.at);
        let own = mapping(part, face);
        let mut faces = faces_of(part, &s.on);
        let map = match own.lay {
            Lay::Box => {
                let n = unit(v3(s.facing));
                Mapping::flat(at, n, upward(n))
            }
            _ => {
                let same = crate::callout::feature(part, face);
                faces.extend(same.into_iter().filter(|f| *f != face));
                own
            }
        };
        let size = [s.width, s.width * s.picture.slim()].map(|v| v.max(1e-3));
        let mut reach = 0.0;
        if s.beyond && map.lay == Lay::Flat {
            faces = (0..part.faces.len()).collect();
            reach = 0.5 * size[0].max(size[1]);
        }
        faces.sort_unstable();
        faces.dedup();
        // (flat pictures are laid through the sticker's own place, so that `reach` counts from it)
        let map = match map.lay {
            Lay::Flat => Mapping { o: at, ..map },
            _ => map,
        };
        let (q, _, _) = map.place(at, map.z);
        Some((
            faces,
            Decal {
                picture: s.picture.points(),
                map,
                at: q,
                size,
                turn: s.turn,
                strength: s.strength.clamp(0.0, 1.0) as f64,
                reach,
            },
        ))
    }
}

/// The looks of `b` as it is built; `None` for a body with nothing but its colour. `plain` is
/// what the faces without a look of their own are of, but for their colour.
pub fn dressed(b: &Body, built: &Built, plain: &Finish) -> Option<Dressed> {
    if b.looks.is_empty() {
        return None;
    }
    let part = built.part.as_deref();
    let n = part.map_or(1, |p| p.faces.len()).max(1);
    let looks = &b.looks;
    let all = looks.finishes(part, n);
    // the same everywhere, with nothing laid over it: one for all faces
    let single = |f: &Finish| Skin {
        material: f.material(b.color),
        map: Mapping::boxed(),
        texture: f.cover.as_ref().map(Cover::texture),
        decals: Vec::new(),
    };
    if looks.stickers.is_empty() && looks.paints.iter().all(|p| p.on.is_empty()) {
        if let Some(f) = all[0].filter(|f| f.cover.is_none() || part.is_none()) {
            return Some(Dressed {
                skins: vec![single(f)],
                painted: vec![true],
            });
        }
    }
    let part = part?;
    let mut out = Dressed {
        skins: Vec::with_capacity(n),
        painted: all.iter().map(Option::is_some).collect(),
    };
    for (i, f) in all.iter().enumerate() {
        let own = part.face_colors.get(i).copied().flatten();
        let mut skin = single(f.unwrap_or(plain));
        if let (None, Some(c)) = (f, own) {
            skin.material.color = c.map(|c| light_of(c as f64));
        }
        if skin.texture.is_some() {
            skin.map = mapping(part, i);
        }
        out.skins.push(skin);
    }
    for s in &looks.stickers {
        let Some((faces, decal)) = looks.stuck(s, part) else {
            continue;
        };
        for f in faces {
            if let Some(s) = out.skins.get_mut(f) {
                s.decals.push(decal.clone());
            }
        }
    }
    Some(out)
}

/// The visible bodies for the renderer, in the world; `plain` is what those without a look of
/// their own are of.
pub fn objects(
    bodies: &[Body],
    cache: &crate::model::BuiltCache,
    plain: &Finish,
) -> Vec<(u64, Object)> {
    let mut out = Vec::new();
    for b in bodies.iter().filter(|b| b.visible) {
        let Some(built) = cache.get(b.id) else {
            continue;
        };
        if built.mesh.triangles.is_empty() {
            continue;
        }
        let wx = b.world_xform();
        let m = &built.mesh;
        let mut mesh = TriMesh {
            vertices: m.vertices.iter().map(|v| wx.point(*v)).collect(),
            normals: m.normals.iter().map(|n| wx.dir(*n)).collect(),
            triangles: m.triangles.clone(),
        };
        if mesh.normals.len() != mesh.vertices.len() || built.flat {
            mesh.normals.clear();
        }
        // (a mirrored placement turns the triangles inside out)
        if wx
            .dir(Vec3::new(1.0, 0.0, 0.0))
            .cross(wx.dir(Vec3::new(0.0, 1.0, 0.0)))
            .dot(wx.dir(Vec3::new(0.0, 0.0, 1.0)))
            < 0.0
        {
            mesh.triangles.iter_mut().for_each(|t| t.swap(1, 2));
        }
        let mut o = Object {
            mesh,
            material: plain.material(b.color),
            ..Object::default()
        };
        match dressed(b, built, plain).map(|d| d.placed(&wx)) {
            Some(d) if d.single() => {
                o.of = vec![0; m.triangles.len()];
                o.skins = d.skins;
            }
            Some(d) => {
                o.of = built.tri_face.clone();
                o.skins = d.skins;
            }
            None => {
                // the colours faces came with
                let own = built.part.as_ref().map_or(&[][..], |p| &p.face_colors[..]);
                if own.iter().any(Option::is_some) {
                    let skin = |c: &Option<[f32; 3]>| Skin {
                        material: plain.material(c.unwrap_or(b.color)),
                        map: Mapping::boxed(),
                        texture: None,
                        decals: Vec::new(),
                    };
                    o.skins = own.iter().map(skin).collect();
                    o.of = built.tri_face.clone();
                }
            }
        }
        out.push((b.id, o));
    }
    out
}

impl Looks {
    /// The paint that is on just these faces of a body.
    pub fn paint_on(&self, part: Option<&Part>, on: &[usize]) -> Option<usize> {
        self.paints
            .iter()
            .position(|p| match (part, on.is_empty()) {
                (_, true) => p.on.is_empty(),
                (None, _) => false,
                (Some(part), _) => {
                    let mut has: Vec<usize> =
                        (p.on.iter()).flat_map(|f| faces_of(part, f)).collect();
                    has.sort_unstable();
                    has.dedup();
                    let mut want = on.to_vec();
                    want.sort_unstable();
                    !p.on.is_empty() && has == want
                }
            })
    }
}

/// `picture` stuck on face `f` at `at` (both of the body): a third of the face wide, or so, in
/// a round number.
pub fn sticker_on(part: &Part, f: usize, at: Vec3, picture: Pic) -> Option<Sticker> {
    let (Some(on), Some(n)) = (FaceRef::of(part, f), outward(part, f, at)) else {
        return None;
    };
    // a third of the face wide, in a round number
    let pts: Vec<Vec3> = (part.faces[f].loops.iter())
        .flat_map(|l| &l.coedges)
        .flat_map(|c| {
            [
                c.edge.start,
                c.edge.end,
                c.edge.curve.point(c.edge.range().1 * 0.5),
            ]
        })
        .collect();
    let map = mapping(part, f);
    let along = pts.iter().map(|q| match map.lay {
        Lay::Round(r) => {
            let d = (*q - map.o).dot(map.z);
            (d, d, 2.0 * r)
        }
        _ => {
            let ([u, w], ..) = map.place(*q, n);
            (u, w, f64::MAX)
        }
    });
    let (mut lo, mut hi, mut most) = ([f64::MAX; 2], [f64::MIN; 2], f64::MAX);
    for (u, w, r) in along {
        (lo, hi) = ([lo[0].min(u), lo[1].min(w)], [hi[0].max(u), hi[1].max(w)]);
        most = most.min(r);
    }
    let room = (hi[0] - lo[0])
        .min((hi[1] - lo[1]) / picture.slim().max(1e-6))
        .min(most);
    let width = crate::app::mover::round_step((0.5 * room).max(1e-3), 1.0);
    Some(Sticker {
        picture,
        on,
        at: [at.x, at.y, at.z],
        facing: [n.x, n.y, n.z],
        width,
        turn: 0.0,
        strength: 1.0,
        beyond: false,
    })
}

/// A ready-made look.
pub struct Ready {
    pub group: &'static str,
    pub name: &'static str,
    pub color: Option<[f32; 3]>,
    /// Metallic, roughness, see-through, light.
    pub of: [f32; 4],
    /// A pattern, how far its marks are apart and how high they stand; the usual where 0.
    pub cover: Option<(Pattern, f64, f64)>,
}

impl Ready {
    pub fn finish(&self) -> Finish {
        let [metallic, roughness, clear, glow] = self.of;
        Finish {
            color: self.color,
            metallic,
            roughness,
            clear,
            glow,
            cover: self.cover.map(|(p, size, depth)| {
                let usual = Cover::of(p);
                Cover {
                    size: if size > 0.0 { size } else { usual.size },
                    depth: if depth > 0.0 { depth } else { usual.depth },
                    ..usual
                }
            }),
        }
    }

    pub fn named(name: &str) -> Option<&'static Ready> {
        READY.iter().find(|r| r.name.eq_ignore_ascii_case(name))
    }
}

const fn ready(
    group: &'static str,
    name: &'static str,
    color: Option<[f32; 3]>,
    of: [f32; 4],
    cover: Option<(Pattern, f64, f64)>,
) -> Ready {
    Ready {
        group,
        name,
        color,
        of,
        cover,
    }
}

pub const METAL: &str = "Metal";
pub const PLASTIC: &str = "Plastic";
pub const PAINT: &str = "Paint";
pub const GLASS: &str = "Glass";
pub const NATURE: &str = "Wood and stone";
pub const LIGHT: &str = "Lights";

pub const GROUPS: [&str; 6] = [METAL, PLASTIC, PAINT, GLASS, NATURE, LIGHT];

pub static READY: [Ready; 43] = [
    ready(
        METAL,
        "Steel",
        Some([0.60, 0.61, 0.63]),
        [1.0, 0.35, 0.0, 0.0],
        None,
    ),
    ready(
        METAL,
        "Brushed stainless steel",
        Some([0.72, 0.72, 0.71]),
        [1.0, 0.3, 0.0, 0.0],
        Some((Pattern::Brushed, 0.0, 0.0)),
    ),
    ready(
        METAL,
        "Polished stainless steel",
        Some([0.78, 0.78, 0.77]),
        [1.0, 0.08, 0.0, 0.0],
        None,
    ),
    ready(
        METAL,
        "Aluminium",
        Some([0.82, 0.83, 0.84]),
        [1.0, 0.35, 0.0, 0.0],
        None,
    ),
    ready(
        METAL,
        "Blasted aluminium",
        Some([0.80, 0.81, 0.82]),
        [1.0, 0.55, 0.0, 0.0],
        Some((Pattern::Grained, 4.0, 0.03)),
    ),
    ready(
        METAL,
        "Black anodized",
        Some([0.13, 0.13, 0.14]),
        [0.8, 0.38, 0.0, 0.0],
        None,
    ),
    ready(
        METAL,
        "Red anodized",
        Some([0.75, 0.13, 0.12]),
        [0.9, 0.3, 0.0, 0.0],
        None,
    ),
    ready(
        METAL,
        "Blue anodized",
        Some([0.13, 0.32, 0.75]),
        [0.9, 0.3, 0.0, 0.0],
        None,
    ),
    ready(
        METAL,
        "Gold anodized",
        Some([0.85, 0.66, 0.28]),
        [0.9, 0.3, 0.0, 0.0],
        None,
    ),
    ready(
        METAL,
        "Brass",
        Some([0.88, 0.74, 0.42]),
        [1.0, 0.2, 0.0, 0.0],
        None,
    ),
    ready(
        METAL,
        "Copper",
        Some([0.86, 0.54, 0.41]),
        [1.0, 0.22, 0.0, 0.0],
        None,
    ),
    ready(
        METAL,
        "Bronze",
        Some([0.64, 0.47, 0.30]),
        [1.0, 0.3, 0.0, 0.0],
        None,
    ),
    ready(
        METAL,
        "Gold",
        Some([0.96, 0.78, 0.36]),
        [1.0, 0.12, 0.0, 0.0],
        None,
    ),
    ready(
        METAL,
        "Chrome",
        Some([0.84, 0.86, 0.88]),
        [1.0, 0.03, 0.0, 0.0],
        None,
    ),
    ready(
        METAL,
        "Zinc plated",
        Some([0.72, 0.74, 0.77]),
        [1.0, 0.45, 0.0, 0.0],
        None,
    ),
    ready(
        METAL,
        "Cast iron",
        Some([0.34, 0.34, 0.35]),
        [0.9, 0.6, 0.0, 0.0],
        Some((Pattern::Grained, 0.0, 0.0)),
    ),
    ready(
        METAL,
        "Knurled steel",
        Some([0.62, 0.63, 0.65]),
        [1.0, 0.35, 0.0, 0.0],
        Some((Pattern::Knurled, 0.0, 0.0)),
    ),
    ready(
        METAL,
        "Tread plate",
        Some([0.74, 0.75, 0.76]),
        [1.0, 0.4, 0.0, 0.0],
        Some((Pattern::Tread, 0.0, 0.0)),
    ),
    ready(PLASTIC, "Glossy plastic", None, [0.0, 0.12, 0.0, 0.0], None),
    ready(PLASTIC, "Satin plastic", None, [0.0, 0.45, 0.0, 0.0], None),
    ready(
        PLASTIC,
        "Textured plastic",
        None,
        [0.0, 0.6, 0.0, 0.0],
        Some((Pattern::Grained, 6.0, 0.06)),
    ),
    ready(
        PLASTIC,
        "Rubber",
        Some([0.10, 0.10, 0.105]),
        [0.0, 0.85, 0.0, 0.0],
        None,
    ),
    ready(
        PLASTIC,
        "Nylon",
        Some([0.92, 0.91, 0.86]),
        [0.0, 0.5, 0.0, 0.0],
        None,
    ),
    ready(
        PLASTIC,
        "Carbon fibre",
        Some([0.20, 0.20, 0.21]),
        [0.3, 0.15, 0.0, 0.0],
        Some((Pattern::Cloth, 0.0, 0.0)),
    ),
    ready(PAINT, "Glossy paint", None, [0.0, 0.07, 0.0, 0.0], None),
    ready(PAINT, "Matte paint", None, [0.0, 0.9, 0.0, 0.0], None),
    ready(PAINT, "Metallic paint", None, [0.65, 0.25, 0.0, 0.0], None),
    ready(
        PAINT,
        "Powder coat",
        None,
        [0.0, 0.5, 0.0, 0.0],
        Some((Pattern::Grained, 8.0, 0.04)),
    ),
    ready(
        GLASS,
        "Clear glass",
        Some([0.96, 0.985, 0.975]),
        [0.0, 0.0, 1.0, 0.0],
        None,
    ),
    ready(
        GLASS,
        "Tinted glass",
        Some([0.45, 0.52, 0.55]),
        [0.0, 0.0, 1.0, 0.0],
        None,
    ),
    ready(
        GLASS,
        "Frosted glass",
        Some([0.95, 0.97, 0.97]),
        [0.0, 0.45, 0.95, 0.0],
        None,
    ),
    ready(
        GLASS,
        "Clear acrylic",
        Some([0.98, 0.98, 0.98]),
        [0.0, 0.04, 0.97, 0.0],
        None,
    ),
    ready(
        GLASS,
        "Red lens",
        Some([0.90, 0.12, 0.10]),
        [0.0, 0.05, 0.85, 0.0],
        None,
    ),
    ready(
        NATURE,
        "Oak",
        Some([0.74, 0.57, 0.38]),
        [0.0, 0.55, 0.0, 0.0],
        Some((Pattern::Wood, 0.0, 0.0)),
    ),
    ready(
        NATURE,
        "Walnut",
        Some([0.43, 0.30, 0.21]),
        [0.0, 0.5, 0.0, 0.0],
        Some((Pattern::Wood, 0.0, 0.0)),
    ),
    ready(
        NATURE,
        "Pine",
        Some([0.90, 0.75, 0.53]),
        [0.0, 0.6, 0.0, 0.0],
        Some((Pattern::Wood, 320.0, 0.0)),
    ),
    ready(
        NATURE,
        "Concrete",
        Some([0.64, 0.64, 0.62]),
        [0.0, 0.9, 0.0, 0.0],
        Some((Pattern::Concrete, 0.0, 0.0)),
    ),
    ready(
        NATURE,
        "Floor slabs",
        Some([0.72, 0.70, 0.66]),
        [0.0, 0.5, 0.0, 0.0],
        Some((Pattern::Slabs, 0.0, 0.0)),
    ),
    ready(
        LIGHT,
        "White light",
        Some([1.0, 0.98, 0.94]),
        [0.0, 0.5, 0.0, 4.0],
        None,
    ),
    ready(
        LIGHT,
        "Green light",
        Some([0.25, 0.95, 0.35]),
        [0.0, 0.3, 0.0, 3.0],
        None,
    ),
    ready(
        LIGHT,
        "Red light",
        Some([1.0, 0.18, 0.12]),
        [0.0, 0.3, 0.0, 3.0],
        None,
    ),
    ready(
        LIGHT,
        "Blue light",
        Some([0.25, 0.50, 1.0]),
        [0.0, 0.3, 0.0, 3.0],
        None,
    ),
    ready(
        LIGHT,
        "Amber light",
        Some([1.0, 0.68, 0.15]),
        [0.0, 0.3, 0.0, 3.0],
        None,
    ),
];

/// What [`texels`] takes for a skin or a decal.
pub const TEXELS: usize = 8;

/// The pictures a scene shows, each once.
#[derive(Clone, Default)]
pub struct Shelf {
    pub pictures: Vec<Arc<Picture>>,
}

/// As many different pictures as the view shows at once.
const MOST: usize = 48;

impl Shelf {
    fn place(&mut self, p: &Arc<Picture>) -> f32 {
        if let Some(i) = self.pictures.iter().position(|q| Arc::ptr_eq(p, q)) {
            return i as f32;
        }
        if self.pictures.len() >= MOST {
            return -1.0;
        }
        self.pictures.push(p.clone());
        (self.pictures.len() - 1) as f32
    }
}

fn lay_code(l: Lay) -> [f32; 2] {
    match l {
        Lay::Flat => [0.0, 0.0],
        Lay::Round(r) => [1.0, r as f32],
        Lay::Box => [2.0, 0.0],
    }
}

fn four(v: Vec3, w: f64) -> [f32; 4] {
    [v.x as f32, v.y as f32, v.z as f32, w as f32]
}

/// A body's looks for the view's shader, put to the end of `out`: [`TEXELS`] for each skin,
/// then those of the decals (see `shader.wgsl`).
pub fn texels(d: &Dressed, shelf: &mut Shelf, out: &mut Vec<[f32; 4]>) {
    let mut decal = out.len() / TEXELS + d.skins.len();
    let mut decals: Vec<&Decal> = Vec::new();
    for (s, painted) in d.skins.iter().zip(&d.painted) {
        let m = &s.material;
        let c = m.color.map(|c| c.powf(1.0 / 2.2) as f32);
        let layer = s.texture.as_ref().map_or(-1.0, |t| shelf.place(&t.picture));
        let own = s.texture.as_ref().is_some_and(|t| t.own);
        let flags = *painted as u32 + if own { 2 } else { 0 };
        let [lay, radius] = lay_code(s.map.lay);
        let [w, h] = s.tile().unwrap_or([1.0; 2]);
        let turn = s.texture.as_ref().map_or(0.0, |t| t.turn).to_radians();
        let depth = s.texture.as_ref().map_or(0.0, |t| t.depth);
        out.push([c[0], c[1], c[2], flags as f32]);
        out.push([m.metallic, m.roughness, m.clear, m.glow].map(|v| v as f32));
        out.push([lay, radius, layer, depth as f32]);
        out.push(four(s.map.o, 1.0 / w));
        out.push(four(s.map.x, 1.0 / h));
        out.push(four(s.map.y, turn.cos()));
        out.push(four(s.map.z, turn.sin()));
        out.push([decal as f32, s.decals.len() as f32, 0.0, 0.0]);
        decal += s.decals.len();
        decals.extend(&s.decals);
    }
    for d in decals {
        let [lay, radius] = lay_code(d.map.lay);
        let turn = d.turn.to_radians();
        let round = d.map.round().unwrap_or(0.0);
        let layer = shelf.place(&d.picture);
        out.push([lay, radius, layer, d.strength as f32]);
        out.push(four(d.map.o, 1.0 / d.size[0]));
        out.push(four(d.map.x, 1.0 / d.size[1]));
        out.push(four(d.map.y, turn.cos()));
        out.push(four(d.map.z, turn.sin()));
        out.push([d.at[0] as f32, d.at[1] as f32, round as f32, d.reach as f32]);
        out.extend([[0.0; 4]; 2]);
    }
}

/// A picture as a layer of the graphics card's stack, `side` points each way, and its smaller
/// copies down to one point.
pub fn layer(p: &Picture, side: u32) -> Vec<Vec<u8>> {
    use image::imageops::{resize, FilterType};
    let [w, h] = p.size.map(|s| s as u32);
    let Some(img) = image::RgbaImage::from_raw(w, h, p.rgba.clone()) else {
        return Vec::new();
    };
    let mut now = match (w, h) == (side, side) {
        true => img,
        false => resize(&img, side, side, FilterType::Triangle),
    };
    let mut out = vec![now.as_raw().clone()];
    let mut n = side;
    while n > 1 {
        n /= 2;
        now = image::RgbaImage::from_fn(n, n, |x, y| {
            let mut sum = [0u32; 4];
            for (dx, dy) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
                let q = now.get_pixel(2 * x + dx, 2 * y + dy).0;
                (0..4).for_each(|i| sum[i] += q[i] as u32);
            }
            image::Rgba(sum.map(|s| ((s + 2) / 4) as u8))
        });
        out.push(now.as_raw().clone());
    }
    out
}

/// The finish of the bodies without one in pictures taken in passing.
pub fn usual() -> Finish {
    Finish {
        roughness: 0.5,
        ..Finish::default()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{refresh_cache, BuiltCache, Geometry, Operand};
    use nurbix_brep::primitives::{box_part, cylinder_part};
    use nurbix_mesh::csg::BoolOp;

    fn v(x: f64, y: f64, z: f64) -> Vec3 {
        Vec3::new(x, y, z)
    }

    fn body(g: Geometry) -> (Body, BuiltCache) {
        let mut b = crate::holding::body(1, g);
        b.color = [0.5, 0.5, 0.5];
        let mut cache = BuiltCache::default();
        refresh_cache(std::slice::from_ref(&b), &mut cache);
        (b, cache)
    }

    /// The face whose middle is nearest to `p`.
    fn face_at(part: &Part, p: Vec3) -> usize {
        let off = |i: usize| (nurbix_brep::naming::face_middle(&part.faces[i]) - p).length();
        (0..part.faces.len())
            .min_by(|a, b| off(*a).total_cmp(&off(*b)))
            .unwrap()
    }

    /// A plate of 40 × 30 × 10 with a hole of 8 in its middle.
    fn plate() -> Part {
        let pin = cylinder_part(4.0, 30.0).transformed(&Xform::translation(v(20.0, 15.0, -5.0)));
        nurbix_brep::boolean(&box_part(40.0, 30.0, 10.0), &pin, BoolOp::Subtract).unwrap()
    }

    #[test]
    fn pictures_lie_outside_upright_and_the_right_way_round() {
        let p = plate();
        for f in 0..p.faces.len() {
            let m = mapping(&p, f);
            let on = nurbix_brep::naming::face_middle(&p.faces[f]);
            let on = match m.lay {
                Lay::Round(r) => {
                    assert!((r - 4.0).abs() < 1e-9);
                    v(24.0, 15.0, 5.0)
                }
                _ => on,
            };
            let out = outward(&p, f, on).unwrap();
            let (_, right, up) = m.place(on, out);
            assert!((right.cross(up) - out).length() < 1e-9, "face {f}");
            let most = if out.z.abs() > 0.5 { up.y } else { up.z };
            assert!(most > 0.99, "face {f}");
        }
    }

    #[test]
    fn faces_take_their_paint_and_the_rest_the_bodys() {
        let (mut b, cache) = body(Geometry::Brep(Arc::new(plate())));
        let built = cache.get(1).unwrap().clone();
        assert!(dressed(&b, &built, &usual()).is_none());
        let part = built.part.clone().unwrap();
        let top = face_at(&part, v(20.0, 15.0, 10.0));
        let of = |name: &str, on: Vec<FaceRef>| Paint {
            on,
            name: name.into(),
            finish: Ready::named(name).unwrap().finish(),
        };
        let mut l = Looks::default();
        // (the whole body's comes first whenever it was given)
        l.paints
            .push(of("Brass", vec![FaceRef::of(&part, top).unwrap()]));
        l.paints.push(of("Satin plastic", Vec::new()));
        b.looks = Arc::new(l);
        let d = dressed(&b, &built, &usual()).unwrap();
        assert_eq!(d.skins.len(), part.faces.len());
        for (i, s) in d.skins.iter().enumerate() {
            assert_eq!(s.material.metallic, if i == top { 1.0 } else { 0.0 });
            let red = if i == top {
                light_of(0.88)
            } else {
                light_of(0.5)
            };
            assert!((s.material.color[0] - red).abs() < 1e-6);
        }
        let colors = b.looks.colors(&part);
        assert_eq!(colors[top], Some([0.88, 0.74, 0.42]));
        assert!(colors
            .iter()
            .enumerate()
            .all(|(i, c)| i == top || c.is_none()));
        // one paint on all of it is one look for all its faces
        Arc::make_mut(&mut b.looks).paints.remove(0);
        assert!(dressed(&b, &built, &usual()).unwrap().single());
    }

    #[test]
    fn a_painted_face_cut_in_two_stays_painted() {
        let base = Geometry::Brep(Arc::new(box_part(40.0, 30.0, 10.0)));
        let (_, cache) = body(base.clone());
        let part = cache.get(1).unwrap().part.clone().unwrap();
        let top = FaceRef::of(&part, face_at(&part, v(20.0, 15.0, 10.0))).unwrap();
        // a groove across the top parts it
        let groove = box_part(6.0, 50.0, 10.0).transformed(&Xform::translation(v(17.0, -5.0, 6.0)));
        let operand = |geom: Geometry| {
            Arc::new(Operand {
                geom,
                xf: Xform::IDENTITY,
            })
        };
        let g = Geometry::Boolean {
            a: operand(base),
            b: operand(Geometry::Brep(Arc::new(groove))),
            op: BoolOp::Subtract,
        };
        let (_, cache) = body(g);
        let cut = cache.get(1).unwrap().part.clone().unwrap();
        let faces = faces_of(&cut, &top);
        let mids: Vec<Vec3> = faces
            .iter()
            .map(|f| nurbix_brep::naming::face_middle(&cut.faces[*f]))
            .collect();
        assert_eq!(mids.len(), 2, "{mids:?}");
        assert!(mids.iter().all(|m| (m.z - 10.0).abs() < 1e-9));
    }

    #[test]
    fn a_sticker_goes_over_the_halves_of_a_pin_and_scales_with_its_body() {
        let (mut b, cache) = body(Geometry::Brep(Arc::new(cylinder_part(10.0, 40.0))));
        let built = cache.get(1).unwrap().clone();
        let part = built.part.clone().unwrap();
        let side = (0..part.faces.len())
            .find(|f| matches!(mapping(&part, *f).lay, Lay::Round(_)))
            .unwrap();
        let white = Pic::kept(Arc::from(Vec::new()), [200, 100]);
        b.looks = Arc::new(Looks {
            paints: Vec::new(),
            stickers: vec![Sticker {
                picture: white,
                on: FaceRef::of(&part, side).unwrap(),
                at: [0.0, -10.0, 20.0],
                facing: [0.0, -1.0, 0.0],
                width: 12.0,
                turn: 0.0,
                strength: 1.0,
                beyond: false,
            }],
        });
        let d = dressed(&b, &built, &usual()).unwrap();
        assert!(d.painted.iter().all(|p| !p));
        let with: Vec<&Decal> = d.skins.iter().flat_map(|s| &s.decals).collect();
        assert!(!with.is_empty());
        assert_eq!(
            (with[0].size, with[0].map.lay),
            ([12.0, 6.0], Lay::Round(10.0))
        );
        let x = Xform {
            s: 2.0,
            ..Xform::translation(v(5.0, 0.0, 0.0))
        };
        let big = d.clone().placed(&x);
        let decal = big.skins.iter().flat_map(|s| &s.decals).next().unwrap();
        let p = x.point(v(0.0, -10.0, 20.0));
        let (q, ..) = decal.map.place(p, v(0.0, -1.0, 0.0));
        assert!((q[0] - decal.at[0]).abs() < 1e-9 && (q[1] - decal.at[1]).abs() < 1e-9);
        assert_eq!(decal.size, [24.0, 12.0]);
        // eight texels for each face's look and each decal
        let (mut shelf, mut out) = (Shelf::default(), Vec::new());
        texels(&d, &mut shelf, &mut out);
        assert_eq!(out.len(), TEXELS * (d.skins.len() + with.len()));
        assert_eq!(shelf.pictures.len(), 1);
    }

    #[test]
    fn ready_looks_have_names_of_their_own() {
        for (i, r) in READY.iter().enumerate() {
            assert!(GROUPS.contains(&r.group), "{}", r.name);
            assert!(READY[..i].iter().all(|q| q.name != r.name), "{}", r.name);
            assert!(std::ptr::eq(
                Ready::named(&r.name.to_lowercase()).unwrap(),
                r
            ));
        }
    }

    #[test]
    fn looks_and_patterns_have_their_turkish() {
        let names = READY.iter().map(|r| r.name).chain(GROUPS);
        let missing: Vec<&str> = names
            .chain(Pattern::ALL.map(Pattern::name))
            .filter(|n| !crate::i18n::has_turkish(n))
            .collect();
        assert!(missing.is_empty(), "no Turkish for {missing:?}");
    }
}
