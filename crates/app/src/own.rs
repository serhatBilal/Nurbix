//! Features of one's own: a project whose bodies are added to a part, or cut out of it,
//! wherever it is placed. The part's face lies in the project's XY plane, Z pointing out of
//! the part; the project's parameters are the feature's values, its family their ready sizes,
//! its rules what the values have to meet.

mod curved;

use crate::assembly::Model;
use crate::doc::{Configuration, Settings};
use crate::i18n::tf;
use crate::seat::On;
use nurbix_brep::{naming, Frame, Part, TessParams, Xform};
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;
use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, OnceLock, Weak};

/// What a body of a feature does to the part it is placed on.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Role {
    Add,
    Cut,
}

/// What makes a project a feature: which of its bodies are added and which cut, and a word
/// about it.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Recipe {
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub about: String,
    pub roles: Vec<(u64, Role)>,
}

/// The parameter that is given how thick the part is under the feature.
pub const MATERIAL: &str = "material";

/// The values of a feature, by name.
pub type Values = Vec<(String, f64)>;

/// The bodies of a feature, each a solid in the feature's frame.
type Made = Result<Vec<(Role, Part)>, String>;

/// What the bodies were made with: the size, the values, the thickness beneath.
type Asked = (Option<String>, Values, Option<f64>);

pub struct Feature {
    pub name: String,
    /// The project, as it is saved.
    pub text: String,
    opened: OnceLock<Result<(Model, Settings), String>>,
    made: Mutex<Vec<(Asked, Arc<Made>)>>,
}

impl PartialEq for Feature {
    fn eq(&self, o: &Feature) -> bool {
        self.name == o.name && self.text == o.text
    }
}

impl std::fmt::Debug for Feature {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "Feature({})", self.name)
    }
}

impl Feature {
    /// The feature of a project's text: one and the same for all places it is used.
    pub fn of(name: &str, text: &str) -> Arc<Feature> {
        static KNOWN: Mutex<Vec<Weak<Feature>>> = Mutex::new(Vec::new());
        let mut known = KNOWN.lock().unwrap_or_else(|e| e.into_inner());
        known.retain(|w| w.strong_count() > 0);
        let same = known.iter().filter_map(Weak::upgrade);
        if let Some(f) = same.into_iter().find(|f| f.name == name && f.text == text) {
            return f;
        }
        let f = Arc::new(Feature {
            name: name.into(),
            text: text.into(),
            opened: OnceLock::new(),
            made: Mutex::default(),
        });
        known.push(Arc::downgrade(&f));
        f
    }

    /// The feature in the project file `path`.
    pub fn read(path: &Path) -> Result<Arc<Feature>, String> {
        let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
        let name = path.file_stem().unwrap_or_default().to_string_lossy();
        let f = Feature::of(&name, &text);
        f.opened()?;
        Ok(f)
    }

    fn opened(&self) -> Result<&(Model, Settings), String> {
        let open = || {
            let (m, s) = crate::doc::load_project(&self.text, 1)?;
            let some = s.feature.as_ref().is_some_and(|r| {
                let there = |id: u64| m.iter().any(|b| b.id == id);
                r.roles.iter().any(|(id, _)| there(*id))
            });
            if !some {
                return Err(tf!(
                    "{} is no feature: none of its bodies is said to be added or cut",
                    self.name
                ));
            }
            Ok((m, s))
        };
        self.opened.get_or_init(open).as_ref().map_err(Clone::clone)
    }

    pub fn about(&self) -> String {
        let recipe = self.opened().ok().and_then(|o| o.1.feature.as_ref());
        recipe.map_or(String::new(), |r| r.about.clone())
    }

    /// The names of its ready sizes.
    pub fn sizes(&self) -> Vec<String> {
        self.opened().map_or(Vec::new(), |(_, s)| {
            s.configurations.iter().map(|c| c.name.clone()).collect()
        })
    }

    fn size(&self, name: Option<&str>) -> Result<(&(Model, Settings), Configuration), String> {
        let o = self.opened()?;
        let c = match name {
            None => Configuration::default(),
            Some(n) => {
                let all = &o.1.configurations;
                let c = all.iter().find(|c| c.name == n);
                c.cloned()
                    .ok_or_else(|| tf!("{} has no size '{}'", self.name, n))?
            }
        };
        Ok((o, c))
    }

    /// What can be set of it, as it is in the size: the parameters given as numbers (those
    /// that are worked out from them follow).
    pub fn values(&self, size: Option<&str>) -> Result<Values, String> {
        let ((_, s), c) = self.size(size)?;
        let own = |n: &str| c.values.iter().find(|(m, _)| m == n).map(|(_, e)| e);
        let none = Default::default();
        Ok(s.parameters
            .iter()
            .filter(|(n, _)| n != MATERIAL)
            .filter_map(|(n, e)| {
                let v = crate::expr::eval(own(n).unwrap_or(e), &none).ok()?;
                Some((n.clone(), v))
            })
            .collect())
    }

    /// Whether it asks how thick the part is under it.
    pub fn asks_material(&self) -> bool {
        self.opened()
            .is_ok_and(|(_, s)| s.parameters.iter().any(|(n, _)| n == MATERIAL))
    }

    /// Its bodies with these values.
    pub fn made(&self, asked: &Asked) -> Arc<Made> {
        let lock = || self.made.lock().unwrap_or_else(|e| e.into_inner());
        if let Some((_, m)) = lock().iter().find(|(a, _)| a == asked) {
            return m.clone();
        }
        // (worked out with the store open: nobody waits)
        let m = Arc::new(self.make(asked));
        let mut store = lock();
        if store.len() >= 24 {
            store.remove(0);
        }
        store.push((asked.clone(), m.clone()));
        m
    }

    fn make(&self, (size, values, material): &Asked) -> Made {
        let ((m, s), mut c) = self.size(size.as_deref())?;
        let material = material.map(|v| (MATERIAL.to_string(), v));
        for (n, v) in values.iter().chain(&material) {
            if s.parameters.iter().all(|(m, _)| m != n) {
                return Err(tf!("{} has no value '{}'", self.name, n));
            }
            c.values.retain(|(m, _)| m != n);
            c.values.push((n.clone(), format!("{v:?}")));
        }
        let mut s = s.clone();
        s.configurations = vec![c];
        s.active = None;
        let mut m = m.clone();
        let roles = s.feature.clone().unwrap_or_default().roles;
        for b in m.iter_mut() {
            b.visible |= roles.iter().any(|r| r.0 == b.id);
        }
        let (m, s, cache, wrong) = crate::family::as_member(&m, &s, 0);
        if let Some(why) = wrong.first() {
            return Err(why.clone());
        }
        let told = crate::rules::look(&m, &s, &cache, &mut Default::default());
        if let Some(why) = crate::rules::against(&s, &told) {
            return Err(why);
        }
        let mut out = Vec::new();
        for (id, role) in roles {
            let Some(b) = m.iter().find(|b| b.id == id) else {
                continue;
            };
            let part = cache.get(id).and_then(|c| c.part.as_ref());
            let part = part.filter(|p| !p.faces.is_empty() && !p.is_sheet());
            let part = part.ok_or_else(|| tf!("{} is not a closed solid", b.name))?;
            out.push((role, part.transformed(&b.world_xform())));
        }
        // what is added first: the cuts go through it too
        out.sort_by_key(|(r, _)| *r == Role::Cut);
        Ok(out)
    }
}

/// A feature placed on a body, in the body's coordinates.
#[derive(Clone, Debug, PartialEq)]
pub struct Placed {
    pub feature: Arc<Feature>,
    /// The ready size it was begun from.
    pub size: Option<String>,
    pub values: Values,
    /// The face it stands on: a flat one's plane, or the plane that touches a curved one at
    /// its place.
    pub on: On,
    pub at: [f64; 3],
    /// Where its X points.
    pub x: [f64; 3],
}

fn v3(a: [f64; 3]) -> Vec3 {
    Vec3::new(a[0], a[1], a[2])
}

/// The plane that touches the curved face `face` of `part` at its point nearest `at`.
fn touching(part: &Part, face: usize, at: Vec3) -> Option<On> {
    let (q, n) = crate::seat::touching(part, face, at)?;
    Some(On {
        face: crate::seat::face_ref(part, face)?,
        origin: [q.x, q.y, q.z],
        normal: [n.x, n.y, n.z],
    })
}

impl Placed {
    /// On the face `face` of `part` at the point of it nearest `at`.
    pub fn on(
        feature: Arc<Feature>,
        size: Option<String>,
        part: &Part,
        face: usize,
        at: Vec3,
        x: Option<Vec3>,
    ) -> Result<Placed, String> {
        let on = match crate::seat::on_face(part, face, &Xform::IDENTITY) {
            Some(on) => on,
            None => touching(part, face, at).ok_or("nothing can stand on this face")?,
        };
        let values = feature.values(size.as_deref())?;
        let n = v3(on.normal);
        let at = at - n * (at - v3(on.origin)).dot(n);
        let x = x.unwrap_or_else(|| {
            // along the model's X where the face has it, else level
            let ex = Vec3::new(1.0, 0.0, 0.0);
            match n.dot(ex).abs() < 0.9 {
                true => ex,
                false => Vec3::new(0.0, 1.0, 0.0),
            }
        });
        let x = x - n * x.dot(n);
        if x.length() < 1e-9 {
            return Err("its X direction stands on the face".into());
        }
        let x = x * (1.0 / x.length());
        Ok(Placed {
            feature,
            size,
            values,
            on,
            at: [at.x, at.y, at.z],
            x: [x.x, x.y, x.z],
        })
    }

    /// Begun again from the ready size `size` (none: the values the feature has itself).
    pub fn resize(&mut self, size: Option<String>) -> Result<(), String> {
        self.values = self.feature.values(size.as_deref())?;
        self.size = size;
        Ok(())
    }

    /// The curved face of `part` it stands on; none when that is flat, or not there.
    fn curved(&self, part: &Part) -> Option<usize> {
        let i = self.on.face.found(part)?;
        crate::seat::on_face(part, i, &Xform::IDENTITY)
            .is_none()
            .then_some(i)
    }

    /// How its face has moved on `part` since (see [`crate::seat::motion`]); on a curved one it
    /// goes to the nearest point, turned the least that lays it there.
    fn motion(&self, part: &Part) -> Option<(Xform, Vec3, Vec3)> {
        let at = v3(self.at);
        let Some(i) = self.curved(part) else {
            return crate::seat::motion(&self.on, at, &Xform::IDENTITY, part);
        };
        let (q, n) = crate::seat::touching(part, i, at)?;
        self.moved(q, n)
    }

    /// The motion that takes its place to `q`, where the normal is `n`; none when it is there.
    fn moved(&self, q: Vec3, n: Vec3) -> Option<(Xform, Vec3, Vec3)> {
        let (at, up) = (v3(self.at), v3(self.on.normal));
        let (turn, axis) = (n.dot(up), up.cross(n));
        if (q - at).length() < 1e-9 * (1.0 + at.length()) && axis.length() < 1e-9 {
            return None;
        }
        let spin = match axis.length() > 1e-12 {
            true => {
                let by = axis.length().atan2(turn);
                Xform::rotation_about(axis * (1.0 / axis.length()), by)
            }
            false => Xform::IDENTITY,
        };
        let m = Xform::translation(-at)
            .then(&spin)
            .then(&Xform::translation(q));
        Some((m, q, n))
    }

    /// Moved to the point of its face on `part` nearest `p`.
    pub fn put_at(&mut self, part: &Part, p: Vec3) {
        if let Some((q, n)) = (self.curved(part)).and_then(|i| crate::seat::touching(part, i, p)) {
            if let Some(moved) = self.moved(q, n) {
                self.take(moved);
            }
            return;
        }
        let n = v3(self.on.normal);
        let p = p - n * (p - v3(self.on.origin)).dot(n);
        self.at = [p.x, p.y, p.z];
    }

    /// Its place written down anew where its face is on `part` now.
    pub fn settle(&mut self, part: &Part) {
        if let Some(moved) = self.motion(part) {
            self.take(moved);
        }
    }

    fn take(&mut self, (m, o, n): (Xform, Vec3, Vec3)) {
        let (at, x) = (m.point(v3(self.at)), m.dir(v3(self.x)));
        self.at = [at.x, at.y, at.z];
        self.x = [x.x, x.y, x.z];
        self.on.origin = [o.x, o.y, o.z];
        self.on.normal = [n.x, n.y, n.z];
    }

    /// Turned by `degrees` about the face's normal.
    pub fn turn(&mut self, degrees: f64) {
        let n = v3(self.on.normal);
        let x = Xform::rotation_about(n, degrees.to_radians()).dir(v3(self.x));
        self.x = [x.x, x.y, x.z];
    }

    /// Its frame on the face as that is on `part` now.
    pub fn frame(&self, part: &Part) -> Frame {
        let (at, x, n) = (v3(self.at), v3(self.x), v3(self.on.normal));
        match self.motion(part) {
            Some((m, _, n)) => Frame::new(m.point(at), n, m.dir(x)),
            None => Frame::new(at, n, x),
        }
    }

    /// How far it is from its place through the part to the other side.
    fn beneath(&self, part: &Part, f: &Frame) -> Result<f64, String> {
        let (mesh, _) = nurbix_brep::tessellate_part(part, &TessParams::for_part(part));
        let size = mesh.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
        let tree = nurbix_mesh::tree::Tree::new(&mesh);
        let skin = 1e-6 * size;
        tree.first(f.o - f.z * skin, f.z * -1.0, 2.0 * size)
            .map(|(d, _)| d + skin)
            .ok_or_else(|| "there is nothing of the part under it".into())
    }

    /// Its solids where they go on `part`.
    pub fn solids(&self, part: &Part) -> Result<Vec<(Role, Part)>, String> {
        let f = self.frame(part);
        let material = match self.feature.asks_material() {
            true => Some(self.beneath(part, &f)?),
            false => None,
        };
        let asked = (self.size.clone(), self.values.clone(), material);
        let made = self.feature.made(&asked);
        let made = made.as_ref().as_ref().map_err(Clone::clone)?;
        let to = Xform::from_frames(&Frame::world(), &f);
        // (on a flat face they fit as they are made)
        let ground = self.curved(part).map(|_| curved::Ground::new(part, &f));
        let mut out = Vec::with_capacity(made.len());
        for (role, tool) in made {
            let tool = match &ground {
                Some(g) => g.reached(*role, tool)?.transformed(&to),
                None => tool.transformed(&to),
            };
            out.push((*role, tool));
        }
        Ok(out)
    }

    /// `part` with the feature on it; its new faces are named by the step `place` of the
    /// body's history and by the feature's own.
    pub fn apply(&self, part: &Part, place: usize) -> Result<Part, String> {
        let mut out = part.clone();
        for (k, (role, mut tool)) in self.solids(part)?.into_iter().enumerate() {
            naming::name_base(&mut tool);
            for n in &mut tool.names {
                *n = format!("u{k}.{n}");
            }
            let op = match role {
                Role::Add => BoolOp::Union,
                Role::Cut => BoolOp::Subtract,
            };
            let made = nurbix_brep::boolean(&out, &tool, op).map_err(|e| e.to_string())?;
            let mut made = nurbix_brep::unify(&made);
            naming::inherit(&mut made, &out, Some(&tool), place);
            out = made;
        }
        Ok(out)
    }
}

/// The features that come with the program: name and project.
pub const SAMPLES: [(&str, &str); 3] = [
    (
        "standoff",
        include_str!("../../../assets/features/standoff.nbx"),
    ),
    (
        "keyhole",
        include_str!("../../../assets/features/keyhole.nbx"),
    ),
    (
        "o-ring-groove",
        include_str!("../../../assets/features/o-ring-groove.nbx"),
    ),
];

/// Where one's own features are kept.
pub fn folder() -> Option<PathBuf> {
    crate::plugins::folder().map(|p| p.with_file_name("features"))
}

/// Every feature at hand: one's own (a file is read when it is asked for), then those that
/// come with the program.
pub fn library() -> Vec<(String, Option<PathBuf>)> {
    let mut out: Vec<(String, Option<PathBuf>)> = Vec::new();
    let files = folder().and_then(|d| std::fs::read_dir(d).ok());
    for f in files.into_iter().flatten().flatten() {
        let path = f.path();
        if path
            .extension()
            .is_some_and(|e| e.eq_ignore_ascii_case("nbx"))
        {
            let name = path.file_stem().unwrap_or_default().to_string_lossy();
            out.push((name.into_owned(), Some(path)));
        }
    }
    out.sort();
    for (n, _) in SAMPLES {
        if out.iter().all(|(m, _)| m != n) {
            out.push((n.into(), None));
        }
    }
    out
}

/// The feature called `name` in the library, or in the file `name`.
pub fn find(name: &str) -> Result<Arc<Feature>, String> {
    match library().into_iter().find(|(n, _)| n == name) {
        Some((_, Some(path))) => Feature::read(&path),
        Some((n, None)) => {
            let text = SAMPLES.iter().find(|s| s.0 == n).map_or("", |s| s.1);
            Ok(Feature::of(&n, text))
        }
        None if name.to_lowercase().ends_with(".nbx") => Feature::read(Path::new(name)),
        None => Err(tf!("there is no feature '{}'", name)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use nurbix_brep::primitives::{cylinder_part, sphere_part};
    use nurbix_brep::Surface;
    use nurbix_mesh::tree::Tree;

    fn named(mut part: Part) -> Part {
        naming::name_base(&mut part);
        part
    }

    /// `name` on the curved face of `part` nearest `at`, and the part with it.
    fn put(name: &str, part: &Part, at: Vec3) -> Result<(Placed, Part), String> {
        let round = |f: &nurbix_brep::Face| !matches!(f.surface, Surface::Plane(_));
        let off = |i: usize| {
            crate::seat::touching(part, i, at).map_or(f64::MAX, |(q, _)| (q - at).length())
        };
        let face = (0..part.faces.len())
            .filter(|i| round(&part.faces[*i]))
            .min_by(|a, b| off(*a).total_cmp(&off(*b)))
            .unwrap();
        let p = Placed::on(find(name).unwrap(), None, part, face, at, None)?;
        let made = p.apply(part, 1)?;
        Ok((p, made))
    }

    fn inside(part: &Part) -> impl Fn(Vec3) -> bool {
        let (mut mesh, _) = nurbix_brep::tessellate_part(part, &TessParams::for_part(part));
        mesh.weld(1e-7);
        assert!(mesh.is_watertight(), "open");
        let tree = Tree::new(&mesh);
        move |p| tree.inside(p)
    }

    #[test]
    fn a_standoff_on_a_shaft_stands_on_it_all_round() {
        let shaft = named(cylinder_part(12.0, 60.0));
        let (c, s) = (40f64.to_radians().cos(), 40f64.to_radians().sin());
        let out = Vec3::new(c, s, 0.0);
        let side = Vec3::new(-s, c, 0.0);
        let (p, made) = put("standoff", &shaft, out * 15.0 + Vec3::new(0.0, 0.0, 30.0)).unwrap();
        let at = v3(p.at);
        assert!((at - (out * 12.0 + Vec3::new(0.0, 0.0, 30.0))).length() < 1e-9);
        assert!((v3(p.on.normal) - out).length() < 1e-9);
        let within = inside(&made);
        // under the rim of its foot (3.5 round), where the shaft has fallen away by 0.52
        for (a, z) in [(3.3, 0.0), (-3.3, 0.0), (2.4, 2.4), (-2.4, -2.4)] {
            let q = at + side * a + Vec3::new(0.0, 0.0, z) - out * 0.1;
            assert!(within(q), "a gap at {a}, {z}");
        }
        assert!(!within(at + side * 3.8 - out * 0.1));
        // the bore goes through it, and its face is one of the shaft's own still
        assert!(!within(at + out * 4.0) && within(at + out * 4.0 + side * 2.5));
        // the shaft grown and the face with it: the standoff goes out along
        let more = named(cylinder_part(14.0, 60.0));
        let made = p.apply(&more, 1).unwrap();
        let within = inside(&made);
        assert!(within(out * 21.0 + side * 2.5 + Vec3::new(0.0, 0.0, 30.0)));
        // moved along, it turns with the face
        let mut q = p.clone();
        q.put_at(&shaft, Vec3::new(0.0, 20.0, 10.0));
        assert!((v3(q.at) - Vec3::new(0.0, 12.0, 10.0)).length() < 1e-9);
        assert!((v3(q.on.normal) - Vec3::new(0.0, 1.0, 0.0)).length() < 1e-9);
        assert!(v3(q.x).dot(v3(q.on.normal)).abs() < 1e-9);
    }

    #[test]
    fn what_a_curved_face_cannot_carry_is_refused() {
        // a pipe with a wall of 0.4: the foot would come out inside
        let pipe = nurbix_brep::boolean(
            &cylinder_part(12.0, 60.0),
            &cylinder_part(11.6, 60.0),
            BoolOp::Subtract,
        );
        let pipe = named(pipe.unwrap());
        let at = Vec3::new(13.0, 0.0, 30.0);
        let e = put("standoff", &pipe, at).unwrap_err();
        assert!(e.contains("too thin"), "{e}");
        // and at the end of a shaft it would stand out over the edge
        let shaft = named(cylinder_part(12.0, 60.0));
        let e = put("standoff", &shaft, Vec3::new(13.0, 0.0, 59.0)).unwrap_err();
        assert!(e.contains("over the edge") || e.contains("too thin"), "{e}");
        for e in [
            "it stands out over the edge of the curved face",
            "the curved face closes over it",
        ] {
            assert!(crate::i18n::known().contains(e), "{e}");
        }
    }

    #[test]
    fn a_cut_opens_out_of_a_hollow() {
        // the keyhole in the wall of a round hollow: nothing of the wall is left over it
        let block = nurbix_brep::boolean(
            &nurbix_brep::primitives::box_part(80.0, 80.0, 60.0),
            &cylinder_part(20.0, 80.0)
                .transformed(&Xform::translation(Vec3::new(40.0, 40.0, -10.0))),
            BoolOp::Subtract,
        );
        let block = named(block.unwrap());
        let at = Vec3::new(58.0, 40.0, 25.0);
        let (p, made) = put("keyhole", &block, at).unwrap();
        assert!((v3(p.on.normal) - Vec3::new(-1.0, 0.0, 0.0)).length() < 1e-9);
        let within = inside(&made);
        // beside the middle of its round head (4.5), where the wall is 0.4 nearer the axis
        for y in [-4.0, 0.0, 4.0] {
            for x in [0.05, -0.3] {
                assert!(!within(Vec3::new(60.0 + x, 40.0 + y, 25.0)), "{x} {y}");
            }
        }
        // on a ball too, both ways up
        let ball = named(sphere_part(30.0));
        for d in [Vec3::new(0.3, 0.5, 0.8), Vec3::new(-0.6, 0.1, -0.7)] {
            let d = d * (1.0 / d.length());
            let (_, made) = put("standoff", &ball, d * 30.0).unwrap();
            assert!(inside(&made)(
                d * 35.0 + d.cross(Vec3::new(0.0, 1.0, 0.0)) * 2.5
            ));
        }
    }

    #[test]
    fn what_the_features_are_for_has_its_turkish() {
        for (name, text) in super::SAMPLES {
            let about = super::Feature::of(name, text).about();
            assert!(crate::i18n::known().contains(about.as_str()), "{about}");
        }
    }
}
