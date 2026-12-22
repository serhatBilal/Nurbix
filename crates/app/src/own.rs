//! Features of one's own: a project whose bodies are added to a part, or cut out of it,
//! wherever it is placed. The part's face lies in the project's XY plane, Z pointing out of
//! the part; the project's parameters are the feature's values, its family their ready sizes,
//! its rules what the values have to meet.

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
    /// The flat face it stands on.
    pub on: On,
    pub at: [f64; 3],
    /// Where its X points.
    pub x: [f64; 3],
}

fn v3(a: [f64; 3]) -> Vec3 {
    Vec3::new(a[0], a[1], a[2])
}

impl Placed {
    /// On the flat face `face` of `part` at the point of it nearest `at`; none when the face
    /// is not flat.
    pub fn on(
        feature: Arc<Feature>,
        size: Option<String>,
        part: &Part,
        face: usize,
        at: Vec3,
        x: Option<Vec3>,
    ) -> Result<Placed, String> {
        let on =
            crate::seat::on_face(part, face, &Xform::IDENTITY).ok_or("the face has to be flat")?;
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

    /// Moved to the point of the face nearest `p`.
    pub fn put_at(&mut self, p: Vec3) {
        let n = v3(self.on.normal);
        let p = p - n * (p - v3(self.on.origin)).dot(n);
        self.at = [p.x, p.y, p.z];
    }

    /// Its place written down anew where its face is on `part` now.
    pub fn settle(&mut self, part: &Part) {
        let to = Xform::IDENTITY;
        if let Some((m, o, n)) = crate::seat::motion(&self.on, v3(self.at), &to, part) {
            let (at, x) = (m.point(v3(self.at)), m.dir(v3(self.x)));
            self.at = [at.x, at.y, at.z];
            self.x = [x.x, x.y, x.z];
            self.on.origin = [o.x, o.y, o.z];
            self.on.normal = [n.x, n.y, n.z];
        }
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
        match crate::seat::motion(&self.on, at, &Xform::IDENTITY, part) {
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
        Ok(made.iter().map(|(r, p)| (*r, p.transformed(&to))).collect())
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
    #[test]
    fn what_the_features_are_for_has_its_turkish() {
        for (name, text) in super::SAMPLES {
            let about = super::Feature::of(name, text).about();
            assert!(crate::i18n::known().contains(about.as_str()), "{about}");
        }
    }
}
