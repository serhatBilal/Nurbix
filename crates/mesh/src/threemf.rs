//! 3MF packages: meshes with names and colours, in millimetres.
//!
//! The reader follows the build items through components (also across the model files of the
//! production extension) and bakes every transform into the vertices, so each placed mesh comes
//! out as one [`Object`]. Colours come from base materials or colour groups, by the object's
//! property or, failing that, its first triangle's.

use crate::xml::{self, Event};
use crate::zip::{read_zip, write_zip};
use crate::{Error, TriMesh};
use nurbix_nurbs::Vec3;
use std::collections::HashMap;
use std::fmt::Write as _;

/// One named mesh of a package.
#[derive(Debug, Clone, Default)]
pub struct Object {
    pub name: String,
    pub mesh: TriMesh,
    /// sRGB colour, 0..1.
    pub color: Option<[f32; 3]>,
}

const MODEL_PATH: &str = "3D/3dmodel.model";
const MODEL_REL: &str = "http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel";

fn hex_color(c: [f32; 3]) -> String {
    let b = c.map(|v| (v.clamp(0.0, 1.0) * 255.0).round() as u8);
    format!("#{:02X}{:02X}{:02X}FF", b[0], b[1], b[2])
}

fn parse_color(s: &str) -> Option<[f32; 3]> {
    let h = s.strip_prefix('#')?;
    if h.len() != 6 && h.len() != 8 {
        return None;
    }
    let byte = |i: usize| u8::from_str_radix(h.get(i..i + 2)?, 16).ok();
    Some([byte(0)?, byte(2)?, byte(4)?].map(|b| b as f32 / 255.0))
}

/// A 3MF package of `objects`, each its own object and build item, coloured through one base
/// material group.
pub fn write_3mf(objects: &[Object]) -> Vec<u8> {
    let mut m = String::from(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n\
         <model unit=\"millimeter\" xml:lang=\"en-US\" \
         xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\">\n\
         <metadata name=\"Application\">Nurbix</metadata>\n<resources>\n",
    );
    let colored: Vec<usize> = (0..objects.len())
        .filter(|&i| objects[i].color.is_some())
        .collect();
    let material_id = objects.len() + 1;
    if !colored.is_empty() {
        let _ = writeln!(m, "<basematerials id=\"{material_id}\">");
        for &i in &colored {
            let _ = writeln!(
                m,
                "<base name=\"{}\" displaycolor=\"{}\"/>",
                xml::escape(&objects[i].name),
                hex_color(objects[i].color.unwrap_or_default())
            );
        }
        m.push_str("</basematerials>\n");
    }
    for (i, o) in objects.iter().enumerate() {
        let _ = write!(
            m,
            "<object id=\"{}\" type=\"model\" name=\"{}\"",
            i + 1,
            xml::escape(&o.name)
        );
        if let Some(k) = colored.iter().position(|&c| c == i) {
            let _ = write!(m, " pid=\"{material_id}\" pindex=\"{k}\"");
        }
        m.push_str(">\n<mesh>\n<vertices>\n");
        for v in &o.mesh.vertices {
            let _ = writeln!(m, "<vertex x=\"{}\" y=\"{}\" z=\"{}\"/>", v.x, v.y, v.z);
        }
        m.push_str("</vertices>\n<triangles>\n");
        for [a, b, c] in &o.mesh.triangles {
            let _ = writeln!(m, "<triangle v1=\"{a}\" v2=\"{b}\" v3=\"{c}\"/>");
        }
        m.push_str("</triangles>\n</mesh>\n</object>\n");
    }
    m.push_str("</resources>\n<build>\n");
    for i in 0..objects.len() {
        let _ = writeln!(m, "<item objectid=\"{}\"/>", i + 1);
    }
    m.push_str("</build>\n</model>\n");
    let types = "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n\
        <Types xmlns=\"http://schemas.openxmlformats.org/package/2006/content-types\">\
        <Default Extension=\"rels\" \
        ContentType=\"application/vnd.openxmlformats-package.relationships+xml\"/>\
        <Default Extension=\"model\" \
        ContentType=\"application/vnd.ms-package.3dmanufacturing-3dmodel+xml\"/></Types>\n";
    let rels = format!(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n\
         <Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\">\
         <Relationship Target=\"/{MODEL_PATH}\" Id=\"rel0\" Type=\"{MODEL_REL}\"/>\
         </Relationships>\n"
    );
    write_zip(&[
        ("[Content_Types].xml", types.as_bytes()),
        ("_rels/.rels", rels.as_bytes()),
        (MODEL_PATH, m.as_bytes()),
    ])
}

/// Row-vector affine map as 3MF writes it: `p' = [x y z 1] · M`, stored as 12 numbers.
type Affine = [f64; 12];

const IDENTITY: Affine = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0];

fn apply(m: &Affine, p: Vec3) -> Vec3 {
    Vec3::new(
        p.x * m[0] + p.y * m[3] + p.z * m[6] + m[9],
        p.x * m[1] + p.y * m[4] + p.z * m[7] + m[10],
        p.x * m[2] + p.y * m[5] + p.z * m[8] + m[11],
    )
}

/// `a` first, then `b`.
fn then(a: &Affine, b: &Affine) -> Affine {
    let mut r = [0.0; 12];
    for row in 0..4 {
        for col in 0..3 {
            let mut s = if row == 3 { b[9 + col] } else { 0.0 };
            for k in 0..3 {
                s += a[row * 3 + k] * b[k * 3 + col];
            }
            r[row * 3 + col] = s;
        }
    }
    r
}

fn parse_transform(s: Option<&str>) -> Result<Affine, Error> {
    let Some(s) = s else {
        return Ok(IDENTITY);
    };
    let v: Vec<f64> = s
        .split_whitespace()
        .map(|t| t.parse())
        .collect::<Result<_, _>>()
        .map_err(|_| Error::Parse(format!("3MF: bad transform '{s}'")))?;
    v.try_into()
        .map_err(|_| Error::Parse(format!("3MF: transform needs 12 numbers: '{s}'")))
}

fn num<T: std::str::FromStr>(e: &Event, key: &str) -> Result<T, Error> {
    let v = e
        .attr(key)
        .ok_or_else(|| Error::Parse(format!("3MF: missing attribute '{key}'")))?;
    v.trim()
        .parse()
        .map_err(|_| Error::Parse(format!("3MF: bad value '{v}' for '{key}'")))
}

/// A reference to an object: the model file it lives in and its id there.
type ObjRef = (String, u32);

struct Component {
    target: ObjRef,
    xf: Affine,
}

#[derive(Default)]
struct RawObject {
    name: String,
    /// property group and index of the object, or of its first triangle
    prop: Option<(u32, usize)>,
    mesh: TriMesh,
    components: Vec<Component>,
}

#[derive(Default)]
struct ModelFile {
    scale: f64,
    objects: HashMap<u32, RawObject>,
    colors: HashMap<u32, Vec<[f32; 3]>>,
    build: Vec<(u32, Affine)>,
}

/// The path a reference names, made absolute and without the leading slash.
fn norm_path(p: &str) -> String {
    p.trim_start_matches('/').to_string()
}

fn parse_model(text: &str, path: &str) -> Result<ModelFile, Error> {
    let mut f = ModelFile {
        scale: 1.0,
        ..ModelFile::default()
    };
    let mut current: Option<(u32, RawObject)> = None;
    let mut group: Option<u32> = None;
    for e in xml::events(text)? {
        let (name, empty) = match &e {
            Event::Start { name, empty, .. } => (name.as_str(), *empty),
            Event::End(name) => {
                match name.as_str() {
                    "object" => {
                        if let Some((id, o)) = current.take() {
                            f.objects.insert(id, o);
                        }
                    }
                    "basematerials" | "colorgroup" => group = None,
                    _ => {}
                }
                continue;
            }
        };
        match name {
            "model" => {
                f.scale = match e.attr("unit").unwrap_or("millimeter") {
                    "micron" => 0.001,
                    "millimeter" => 1.0,
                    "centimeter" => 10.0,
                    "inch" => 25.4,
                    "foot" => 304.8,
                    "meter" => 1000.0,
                    u => return Err(Error::Parse(format!("3MF: unknown unit '{u}'"))),
                }
            }
            "basematerials" | "colorgroup" if !empty => {
                let id = num(&e, "id")?;
                f.colors.insert(id, Vec::new());
                group = Some(id);
            }
            "base" | "color" => {
                if let Some(list) = group.and_then(|g| f.colors.get_mut(&g)) {
                    let key = if name == "base" {
                        "displaycolor"
                    } else {
                        "color"
                    };
                    list.push(e.attr(key).and_then(parse_color).unwrap_or([0.7; 3]));
                }
            }
            "object" => {
                let id = num(&e, "id")?;
                let prop = match e.attr("pid") {
                    Some(_) => Some((num(&e, "pid")?, num(&e, "pindex").unwrap_or(0))),
                    None => None,
                };
                let o = RawObject {
                    name: e.attr("name").unwrap_or_default().to_string(),
                    prop,
                    ..RawObject::default()
                };
                if empty {
                    f.objects.insert(id, o);
                } else {
                    current = Some((id, o));
                }
            }
            "vertex" => {
                if let Some((_, o)) = &mut current {
                    let p = Vec3::new(num(&e, "x")?, num(&e, "y")?, num(&e, "z")?);
                    o.mesh.vertices.push(p);
                }
            }
            "triangle" => {
                if let Some((_, o)) = &mut current {
                    let t: [u32; 3] = [num(&e, "v1")?, num(&e, "v2")?, num(&e, "v3")?];
                    let n = o.mesh.vertices.len() as u32;
                    if t.iter().any(|&i| i >= n) {
                        return Err(Error::Parse(format!(
                            "3MF: triangle {t:?} outside the {n} vertices"
                        )));
                    }
                    o.mesh.triangles.push(t);
                    if o.prop.is_none() {
                        if let Some(pid) = e.attr("pid") {
                            let pid = pid.trim().parse().ok();
                            let k = num(&e, "p1").unwrap_or(0);
                            o.prop = pid.map(|g| (g, k));
                        }
                    }
                }
            }
            "component" => {
                if let Some((_, o)) = &mut current {
                    let file = e.attr("path").map_or_else(|| path.to_string(), norm_path);
                    o.components.push(Component {
                        target: (file, num(&e, "objectid")?),
                        xf: parse_transform(e.attr("transform"))?,
                    });
                }
            }
            "item" => f
                .build
                .push((num(&e, "objectid")?, parse_transform(e.attr("transform"))?)),
            _ => {}
        }
    }
    Ok(f)
}

/// The placed objects of a 3MF package, in millimetres.
pub fn read_3mf(data: &[u8]) -> Result<Vec<Object>, Error> {
    let entries = read_zip(data)?;
    let text = |name: &str| {
        entries
            .iter()
            .find(|(n, _)| n.eq_ignore_ascii_case(name))
            .map(|(_, d)| String::from_utf8_lossy(d).into_owned())
    };
    // the root model is the target of the package's 3D model relationship
    let root = text("_rels/.rels")
        .and_then(|rels| {
            xml::events(&rels).ok()?.into_iter().find_map(|e| {
                (e.attr("Type") == Some(MODEL_REL))
                    .then(|| e.attr("Target").map(norm_path))
                    .flatten()
            })
        })
        .unwrap_or_else(|| MODEL_PATH.to_string());
    let mut files: HashMap<String, ModelFile> = HashMap::new();
    for (name, body) in &entries {
        if name.to_ascii_lowercase().ends_with(".model") {
            let path = norm_path(name);
            let model = parse_model(&String::from_utf8_lossy(body), &path)?;
            files.insert(path, model);
        }
    }
    let (root, main) = files
        .iter()
        .find(|(p, _)| p.eq_ignore_ascii_case(&root))
        .ok_or_else(|| Error::Parse(format!("3MF: no model file '{root}'")))?;
    // all files share the root's unit
    let unit = main.scale;
    let unit_xf: Affine = [
        unit, 0.0, 0.0, 0.0, unit, 0.0, 0.0, 0.0, unit, 0.0, 0.0, 0.0,
    ];

    struct Walk<'a> {
        files: &'a HashMap<String, ModelFile>,
        root: &'a str,
        out: Vec<Object>,
    }
    impl Walk<'_> {
        fn color(&self, file: &str, prop: Option<(u32, usize)>) -> Option<[f32; 3]> {
            let (g, k) = prop?;
            self.files.get(file)?.colors.get(&g)?.get(k).copied()
        }
        fn visit(
            &mut self,
            r: &ObjRef,
            xf: &Affine,
            name: &str,
            color: Option<[f32; 3]>,
            depth: usize,
        ) -> Result<(), Error> {
            if depth > 32 {
                return Err(Error::Parse("3MF: components nested too deep".into()));
            }
            let o = self
                .files
                .get(&r.0)
                .and_then(|f| f.objects.get(&r.1))
                .ok_or_else(|| Error::Parse(format!("3MF: no object {} in {}", r.1, r.0)))?;
            // an unnamed object of its own model file (slicer projects) takes the file's name
            let stem = (r.0 != self.root)
                .then(|| r.0.rsplit('/').next()?.split('.').next())
                .flatten()
                .filter(|s| !s.is_empty());
            let name = match (o.name.as_str(), stem) {
                ("", Some(s)) => s,
                ("", None) => name,
                (n, _) => n,
            };
            let color = self.color(&r.0, o.prop).or(color);
            if !o.mesh.triangles.is_empty() {
                let mut mesh = o.mesh.clone();
                for v in &mut mesh.vertices {
                    *v = apply(xf, *v);
                }
                // a mirroring transform turns the triangles inside out
                let det = xf[0] * (xf[4] * xf[8] - xf[5] * xf[7])
                    - xf[1] * (xf[3] * xf[8] - xf[5] * xf[6])
                    + xf[2] * (xf[3] * xf[7] - xf[4] * xf[6]);
                if det < 0.0 {
                    mesh.flip();
                }
                self.out.push(Object {
                    name: name.to_string(),
                    mesh,
                    color,
                });
            }
            for c in &o.components {
                self.visit(&c.target, &then(&c.xf, xf), name, color, depth + 1)?;
            }
            Ok(())
        }
    }
    let mut walk = Walk {
        files: &files,
        root,
        out: Vec::new(),
    };
    for (i, (id, xf)) in main.build.iter().enumerate() {
        let fallback = format!("Object {}", i + 1);
        walk.visit(
            &(root.clone(), *id),
            &then(xf, &unit_xf),
            &fallback,
            None,
            0,
        )?;
    }
    if walk.out.is_empty() {
        return Err(Error::Parse("3MF: the build holds no triangles".into()));
    }
    Ok(walk.out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::zip::write_zip;

    fn tetra() -> TriMesh {
        TriMesh {
            vertices: vec![
                Vec3::ZERO,
                Vec3::new(1.0, 0.0, 0.0),
                Vec3::new(0.0, 1.0, 0.0),
                Vec3::new(0.0, 0.0, 1.0),
            ],
            normals: Vec::new(),
            triangles: vec![[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]],
        }
    }

    #[test]
    fn round_trip_keeps_names_colors_and_volume() {
        let objects = vec![
            Object {
                name: "A & B".into(),
                mesh: tetra(),
                color: Some([1.0, 0.5, 0.0]),
            },
            Object {
                name: "plain".into(),
                mesh: tetra(),
                color: None,
            },
        ];
        let back = read_3mf(&write_3mf(&objects)).unwrap();
        assert_eq!(back.len(), 2);
        assert_eq!(back[0].name, "A & B");
        let c = back[0].color.unwrap();
        assert!((c[0] - 1.0).abs() < 1e-6 && (c[1] - 128.0 / 255.0).abs() < 1e-6);
        assert_eq!(back[1].color, None);
        assert_eq!(back[1].mesh.triangles, tetra().triangles);
        assert!((back[0].mesh.signed_volume() - 1.0 / 6.0).abs() < 1e-12);
    }

    #[test]
    fn components_transforms_units_and_external_files() {
        // a part in its own model file (production extension), placed twice through an assembly
        // object: once moved, once mirrored; the root is in centimetres
        let part = r##"<model unit="centimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">
<resources><colorgroup id="7"><color color="#00FF00"/><color color="#0000FFFF"/></colorgroup>
<object id="1"><mesh><vertices>
<vertex x="0" y="0" z="0"/><vertex x="1" y="0" z="0"/><vertex x="0" y="1" z="0"/><vertex x="0" y="0" z="1"/>
</vertices><triangles>
<triangle v1="0" v2="2" v3="1" pid="7" p1="1"/><triangle v1="0" v2="1" v3="3"/><triangle v1="0" v2="3" v3="2"/><triangle v1="1" v2="2" v3="3"/>
</triangles></mesh></object></resources><build/></model>"##;
        let root = r#"<?xml version="1.0"?>
<model unit="centimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02" xmlns:p="http://schemas.microsoft.com/3dmanufacturing/production/2015/06">
<resources><object id="3" name="table">
<components>
<component p:path="/3D/Objects/leg.model" objectid="1" transform="1 0 0 0 1 0 0 0 1 5 0 0"/>
<component p:path="/3D/Objects/leg.model" objectid="1" transform="-1 0 0 0 1 0 0 0 1 0 0 0"/>
</components></object></resources>
<build><item objectid="3" transform="1 0 0 0 1 0 0 0 1 0 0 2"/></build></model>"#;
        let rels = format!(
            r#"<Relationships><Relationship Target="/3D/root.model" Id="r" Type="{MODEL_REL}"/></Relationships>"#
        );
        let pkg = write_zip(&[
            ("_rels/.rels", rels.as_bytes()),
            ("3D/root.model", root.as_bytes()),
            ("3D/Objects/leg.model", part.as_bytes()),
        ]);
        let objs = read_3mf(&pkg).unwrap();
        assert_eq!(objs.len(), 2);
        assert!(objs.iter().all(|o| o.name == "leg"));
        assert_eq!(objs[0].color, Some([0.0, 0.0, 1.0]));
        // moved 5 cm in x and 2 cm in z, then given in mm
        let (lo, hi) = objs[0].mesh.bounds().unwrap();
        assert!((lo - Vec3::new(50.0, 0.0, 20.0)).length() < 1e-9);
        assert!((hi - Vec3::new(60.0, 10.0, 30.0)).length() < 1e-9);
        // the mirrored copy still faces outwards
        for o in &objs {
            assert!((o.mesh.signed_volume() - 1000.0 / 6.0).abs() < 1e-6);
        }
        let (lo, _) = objs[1].mesh.bounds().unwrap();
        assert!((lo.x + 10.0).abs() < 1e-9);
    }

    #[test]
    fn broken_packages_are_refused() {
        assert!(read_3mf(b"not a zip").is_err());
        let bad = r#"<model><resources><object id="1"><mesh><vertices><vertex x="0" y="0" z="0"/></vertices>
<triangles><triangle v1="0" v2="1" v3="2"/></triangles></mesh></object></resources></model>"#;
        assert!(read_3mf(&write_zip(&[(MODEL_PATH, bad.as_bytes())])).is_err());
        let empty = r#"<model><resources/><build/></model>"#;
        assert!(read_3mf(&write_zip(&[(MODEL_PATH, empty.as_bytes())])).is_err());
    }
}
