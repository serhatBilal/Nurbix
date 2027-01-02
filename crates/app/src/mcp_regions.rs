//! The MCP server's tool for the faces of a scanned part: found with their sizes, the scan put
//! on the axes by them, its section drawn and a solid made of it, as the program's window does.

use crate::mcp::{string, text, Session};
use crate::model::{euler_from_matrix, Geometry};
use crate::regions;
use nurbix_brep::recognize::scan::{Piece, Regions, Seek};
use nurbix_brep::recognize::Kind;
use nurbix_brep::Xform;
use nurbix_nurbs::Vec3;
use serde_json::{json, Value};
use std::sync::Arc;

pub(crate) fn tools() -> Vec<Value> {
    let number = json!({"type": "number"});
    let whole = json!({"type": "integer"});
    vec![
        json!({"name": "scan_faces", "description": "The faces of a scanned part: the planes, cylinders, cones, spheres and tori a mesh body made of a scan (`scan`) shows, found from its noisy triangles with their sizes, places and how far its points lie from them (`rms`); what is none of these is told as `freeform`. By them the scan can be put on the axes (`place`), cut into a sketch of lines, arcs and circles (`section`), and made a solid of exact faces (`solid`). `freeform` lays a freeform body over it instead, for shapes that are no row of planes and cylinders: a cage of quads whose smooth surface lies on the scan, which the tool `freeform` edits. Lengths are mm in the model's coordinates. For a mesh a CAD system wrote `mesh_to_solid` is the better tool.",
        "inputSchema": {"type": "object", "required": ["body"], "properties": {
            "body": {"type": "string", "description": "the mesh of the scan"},
            "tolerance": {"type": "number", "description": "how far a point may lie from the surface it was measured on; by the mesh's noise without it"},
            "smallest": {"type": "number", "description": "the width of the smallest face looked for; about three triangles without it"},
            "exact": {"type": "boolean", "description": "faces all but parallel, square, level or on one axis, and radii all but equal, made so where the points allow it (default true)"},
            "round": {"type": "number", "description": "diameters and radii near a multiple of this become it, such as 0.5"},
            "place": {"description": "true: the scan put on the axes by its largest faces; or the numbers of the faces to put it on", "anyOf": [{"type": "boolean"}, {"type": "object", "properties": {
                "bottom": whole, "side": whole, "origin": whole}}]},
            "section": {"type": "object", "description": "the plane square to an axis at a place on it", "required": ["axis", "at"], "properties": {
                "axis": {"type": "string", "enum": ["x", "y", "z"]}, "at": number,
                "name": {"type": "string", "description": "makes a sketch of its outlines by this name"}}},
            "solid": {"type": "string", "description": "makes a solid by this name; its freeform faces stay triangles. The scan must be closed"},
            "roundings": {"description": "edges of the solid that the scan shows rounded by too little to be faces, measured on it: true makes them fillets as measured (sizes by `round`); a list of `size` and `chamfer` in the order they are told changes them, a size of 0 leaves them sharp; without it they are only told", "anyOf": [{"type": "boolean"}, {"type": "array", "items": {"type": "object", "properties": {"size": number, "chamfer": {"type": "boolean"}}}}]},
            "freeform": {"type": "object", "description": "a freeform body laid over the scan", "required": ["name"], "properties": {
                "name": {"type": "string"},
                "faces": {"type": "integer", "description": "about how many faces its cage has (default 600, at most 8000)"},
                "within": {"type": "number", "description": "how near 95 of 100 points are to lie: the faces are doubled until they do"},
                "sharp": {"type": "number", "description": "edges that turn by this many degrees or more stay sharp (default 35); 0 for none"}}},
            "most": {"type": "integer", "description": "how many faces to tell of, the largest first (default 100)"}}}}),
    ]
}

fn flag(args: &Value, key: &str, usual: bool) -> bool {
    args.get(key).and_then(Value::as_bool).unwrap_or(usual)
}

fn round(v: f64) -> f64 {
    (v * 1e5).round() / 1e5
}

/// What is told of a face that stands at `at`.
fn told(r: &Regions, i: usize, at: &Xform) -> Value {
    let (f, s) = (&r.faces[i], at.s.abs());
    let point = |p: Vec3| {
        let p = at.point(p);
        json!([round(p.x), round(p.y), round(p.z)])
    };
    let way = |v: Vec3| {
        let v = at.dir(v);
        let v = v * (1.0 / v.length().max(1e-300));
        json!([round(v.x), round(v.y), round(v.z)])
    };
    let mut out = json!({"face": i, "area": round(f.area * s * s)});
    let more = match f.shape {
        None => json!({"kind": "freeform"}),
        Some(Kind::Plane { n, o }) => {
            json!({"kind": "plane", "normal": way(n), "point": point(o)})
        }
        Some(Kind::Cylinder { o, axis, r }) => {
            json!({"kind": "cylinder", "diameter": round(2.0 * r * s),
            "axis": way(axis), "point": point(o)})
        }
        Some(Kind::Cone { o, axis, r, semi }) => {
            json!({"kind": "cone", "angle": round(2.0 * semi.to_degrees()),
            "diameter": round(2.0 * r * s), "axis": way(axis), "point": point(o)})
        }
        Some(Kind::Sphere { c, r }) => {
            json!({"kind": "sphere", "diameter": round(2.0 * r * s), "centre": point(c)})
        }
        Some(Kind::Torus {
            c,
            axis,
            major,
            minor,
        }) => {
            json!({"kind": "torus", "major_radius": round(major * s), "minor_radius": round(minor * s),
            "axis": way(axis), "centre": point(c)})
        }
    };
    if let (Value::Object(out), Value::Object(more)) = (&mut out, more) {
        out.extend(more);
        if f.shape.is_some() {
            out.insert("rms".into(), json!(round(f.rms * s)));
        }
        if f.hollow {
            out.insert("hollow".into(), json!(true));
        }
        if f.shape.is_some() && f.bias > 0.2 * r.tol {
            out.insert("doubtful".into(), json!(true));
        }
    }
    out
}

fn piece(p: &Piece) -> Value {
    let at = |p: &[f64; 2]| json!([round(p[0]), round(p[1])]);
    match p {
        Piece::Line(a, b) => json!({"line": [at(a), at(b)]}),
        Piece::Arc { c, r, from, to, .. } if from == to => {
            json!({"circle": {"centre": at(c), "diameter": round(2.0 * r)}})
        }
        Piece::Arc {
            c,
            r,
            from,
            to,
            left,
        } => {
            json!({"arc": {"centre": at(c), "radius": round(*r), "from": at(from), "to": at(to), "counterclockwise": left}})
        }
        Piece::Free(all) => {
            let step = all.len().div_ceil(40).max(1);
            let mut few: Vec<Value> = all.iter().step_by(step).map(at).collect();
            few.push(at(&all[all.len() - 1]));
            json!({"curve": few})
        }
    }
}

impl Session {
    pub(crate) fn scan_faces(&mut self, args: &Value) -> Result<Value, String> {
        let name = string(args, "body")?.to_string();
        let i = self.index(&name)?;
        self.refresh();
        let Geometry::Mesh(mesh) = &self.bodies[i].geom else {
            return Err(format!("{name} is no mesh: a scan's mesh shows its faces"));
        };
        let mesh = mesh.clone();
        let mut at = self.bodies[i].world_xform();
        let scale = at.s.abs();
        let number = |k: &str| -> Result<Option<f64>, String> {
            match args.get(k) {
                None | Some(Value::Null) => Ok(None),
                Some(v) => (v.as_f64().filter(|v| v.is_finite() && *v > 0.0))
                    .map(|v| Some(v / scale))
                    .ok_or(format!("'{k}' is a number above 0")),
            }
        };
        let how = Seek {
            tol: number("tolerance")?,
            least: number("smallest")?,
        };
        let step = number("round")?;
        let mut r = regions::find(&mesh, how)?;
        let mut out = json!({"noise": round(r.noise * scale), "tolerance": round(r.tol * scale)});
        if flag(args, "exact", true) || step.is_some() {
            let (even, t) = r.evened(step);
            r = even;
            out["made_exact"] = json!({"parallel": t.parallel, "square": t.square, "level": t.level,
                "on_shared_axes": t.coaxial, "equal_size": t.equal, "round_size": t.round});
        }
        let place = args.get("place");
        let wanted = match place {
            None | Some(Value::Null | Value::Bool(false)) => None,
            Some(Value::Bool(true)) => {
                let usual = r.usual_seat().ok_or("no flat or round face to put it on")?;
                Some((usual.0, usual.1, None))
            }
            Some(p) => {
                let face = |k: &str| -> Result<Option<usize>, String> {
                    match p.get(k) {
                        None | Some(Value::Null) => Ok(None),
                        Some(v) => (v.as_u64().map(|v| v as usize))
                            .filter(|v| *v < r.faces.len())
                            .map(Some)
                            .ok_or(format!("'{k}' is the number of a face")),
                    }
                };
                let bottom = face("bottom")?.ok_or("'bottom' is the face it stands on")?;
                Some((bottom, face("side")?, face("origin")?))
            }
        };
        if let Some((bottom, side, origin)) = wanted {
            let (o, x, z) =
                (r.seat(bottom, side, origin)).ok_or("it cannot be put on these faces")?;
            let mut to = regions::seated(o, x, z);
            (to.s, to.t) = (scale, to.t * scale);
            let b = &mut self.bodies[i];
            let rest = b.xf.inverse().then(&to);
            b.rot = euler_from_matrix(&rest.r);
            b.pos = [rest.t.x, rest.t.y, rest.t.z];
            at = b.world_xform();
            out["placed"] = json!({"bottom": bottom, "side": side, "origin": origin});
            self.refresh();
        }
        let most = args.get("most").and_then(Value::as_u64).unwrap_or(100) as usize;
        let all: Vec<Value> = (0..r.faces.len().min(most))
            .map(|i| told(&r, i, &at))
            .collect();
        out["count"] = json!(r.faces.len());
        out["faces"] = json!(all);
        if let Some(s) = args.get("section").filter(|s| !s.is_null()) {
            let axis = match s.get("axis").and_then(Value::as_str) {
                Some("x") => 0,
                Some("y") => 1,
                Some("z") => 2,
                _ => return Err("a section's 'axis' is x, y or z".into()),
            };
            let offset =
                (s.get("at").and_then(Value::as_f64)).ok_or("a section is 'at' a number")?;
            let cut = regions::outlines(&r, &at, axis, offset);
            let told: Vec<Value> = (cut.iter())
                .map(|o| json!({"closed": o.closed, "pieces": o.pieces.iter().map(piece).collect::<Vec<_>>()}))
                .collect();
            out["section"] = json!({"outlines": told});
            if let (Some(name), false) = (s.get("name").and_then(Value::as_str), cut.is_empty()) {
                let data = regions::sketch(&cut, axis, offset, 4.0 * r.side * scale);
                let geom = Geometry::Sketch {
                    data: Arc::new(data),
                    op: crate::sketch::SketchOp::Curves,
                };
                let name = self.push(name, geom, Xform::IDENTITY, None);
                out["section"]["body"] = json!(name);
            }
        }
        if let Some(name) = args.get("solid").and_then(Value::as_str) {
            let m = r.solid(name)?;
            let n = &m.count;
            out["solid"] = json!({"planes": n.planes, "cylinders": n.cylinders, "cones": n.cones,
                "spheres": n.spheres, "tori": n.tori, "of_triangles": n.facets,
                "given_up": m.given_up, "scan_off": {"rms": round(m.off[0] * scale),
                "at_95_percent": round(m.off[1] * scale), "most": round(m.off[2] * scale)}});
            let part = Arc::new(m.part);
            let all = r.roundings(&part, step);
            let mut groups = regions::by_size(&all);
            let told: Vec<Value> = (groups.iter())
                .map(|g| {
                    json!({"size": round(g.size * scale), "edges": g.edges,
                        "length": round(g.long * scale), "chamfer": g.chamfer})
                })
                .collect();
            out["solid"]["roundings"] = json!(told);
            let wanted = match args.get("roundings") {
                Some(Value::Array(list)) => {
                    for (i, g) in groups.iter_mut().enumerate() {
                        let Some(w) = list.get(i) else {
                            continue;
                        };
                        if let Some(size) = w.get("size").and_then(Value::as_f64) {
                            g.size = size / scale;
                        }
                        g.chamfer = flag(w, "chamfer", g.chamfer);
                    }
                    true
                }
                _ => flag(args, "roundings", false),
            };
            let mut geom = Geometry::Brep(part.clone());
            if wanted && !groups.is_empty() {
                let r = regions::rounded(&part, &all, &groups, &|_| {});
                out["solid"]["rounded"] =
                    json!({"edges": r.edges, "features": r.steps, "left_sharp": r.left});
                geom = r.geom;
            }
            let body = self.push(name, geom, at, None);
            out["solid"]["body"] = json!(body);
        }
        if let Some(f) = args.get("freeform").filter(|f| !f.is_null()) {
            let name = string(f, "name")?;
            let number = |k: &str, usual: f64| match f.get(k) {
                None | Some(Value::Null) => Ok(usual),
                Some(v) => (v.as_f64().filter(|v| v.is_finite() && *v >= 0.0))
                    .ok_or(format!("'{k}' is a number, not below 0")),
            };
            let (within, sharp) = (number("within", 0.0)?, number("sharp", 35.0)?);
            let how = nurbix_brep::drape::Drape {
                faces: number("faces", 600.0)? as usize,
                even: 0.001,
                within: (within > 0.0).then_some(within / scale),
                sharp: (sharp > 0.0).then(|| sharp.to_radians()),
            };
            let d = nurbix_brep::drape::draped(&mesh, &how)?;
            out["freeform"] = json!({"faces": d.cage.faces.len(), "sharp_edges": d.cage.sharp.len(),
                "scan_off": {"rms": round(d.off[0] * scale),
                "at_95_percent": round(d.off[1] * scale), "most": round(d.off[2] * scale)}});
            let geom = Geometry::Freeform {
                cage: Arc::new(d.cage),
                rough: false,
            };
            let body = self.push(name, geom, at, None);
            out["freeform"]["body"] = json!(body);
        }
        self.refresh();
        Ok(text(out.to_string()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mcp::tests::tool;

    #[test]
    fn a_scanned_block_becomes_a_solid_on_its_axes() {
        let mut s = Session::default();
        let mesh = crate::regions::tests::scanned(0.6);
        s.push(
            "scan",
            Geometry::Mesh(Arc::new(mesh)),
            Xform::IDENTITY,
            None,
        );
        let (t, e) = tool(
            &mut s,
            "scan_faces",
            json!({"body": "scan", "round": 0.5, "place": true,
                   "section": {"axis": "z", "at": 3.0, "name": "outline"}, "solid": "block"}),
        );
        assert!(!e, "{t}");
        let v: Value = serde_json::from_str(&t).unwrap();
        let faces = v["faces"].as_array().unwrap();
        let of = |kind: &str| faces.iter().filter(|f| f["kind"] == kind).count();
        assert_eq!(
            (of("plane"), of("cylinder"), of("freeform")),
            (9, 6, 0),
            "{t}"
        );
        let mut wide: Vec<f64> = (faces.iter())
            .filter(|f| f["kind"] == "cylinder")
            .filter_map(|f| f["diameter"].as_f64())
            .collect();
        wide.sort_by(f64::total_cmp);
        assert_eq!(wide, [7.0, 7.0, 7.0, 7.0, 22.0, 38.0], "{t}");
        assert_eq!(v["section"]["body"], "outline");
        let rings = v["section"]["outlines"].as_array().unwrap();
        assert!(rings.iter().all(|o| o["closed"] == true), "{t}");
        assert_eq!(
            (
                v["solid"]["of_triangles"].as_u64(),
                v["solid"]["planes"].as_u64()
            ),
            (Some(0), Some(9)),
            "{t}"
        );
        assert!(
            v["solid"]["scan_off"]["at_95_percent"].as_f64().unwrap() < 0.25,
            "{t}"
        );
        // it stands on its foot at the origin, and holds what the block does
        let (t, e) = tool(&mut s, "list", json!({}));
        assert!(!e && t.contains("block"), "{t}");
        let made = s.world_mesh("block").unwrap();
        let (lo, hi) = made.bounds().unwrap();
        assert!(lo.length() < 0.3 && hi.z > 14.0, "{lo:?} {hi:?}");
        let part = crate::scans::tests::block();
        let want = nurbix_brep::tessellate_part(&part, &nurbix_brep::TessParams::for_part(&part));
        let off = made.signed_volume() / want.0.signed_volume() - 1.0;
        assert!(off.abs() < 3e-3, "{off}");

        // edges rounded by less than shows as a face come back as a fillet
        let cube = nurbix_brep::primitives::box_part(30.0, 24.0, 15.0);
        let up = |i: &usize| {
            let e = &cube.edges()[*i];
            (e.start - e.end).z.abs() > 1.0
        };
        let up: Vec<usize> = (0..cube.edges().len()).filter(up).collect();
        let part = nurbix_brep::fillet::fillet_edges(&cube, &up, 1.0).unwrap();
        let fine = nurbix_brep::TessParams {
            deflection: 0.01,
            ..nurbix_brep::TessParams::for_part(&part)
        };
        let mut mesh = nurbix_brep::tessellate_part(&part, &fine).0;
        mesh.weld(1e-6);
        let mesh = crate::regions::tests::scan_of(&mesh, 0.5);
        s.push(
            "other",
            Geometry::Mesh(Arc::new(mesh)),
            Xform::IDENTITY,
            None,
        );
        let (t, e) = tool(
            &mut s,
            "scan_faces",
            json!({"body": "other", "round": 0.5, "solid": "cube", "roundings": true}),
        );
        assert!(!e, "{t}");
        let v: Value = serde_json::from_str(&t).unwrap();
        assert_eq!(
            (&v["solid"]["roundings"][0]["size"], &v["solid"]["rounded"]),
            (
                &json!(1.0),
                &json!({"edges": 4, "features": 1, "left_sharp": 0})
            ),
            "{t}"
        );
        let i = s.index("cube").unwrap();
        assert!(
            matches!(&s.bodies[i].geom, Geometry::Fillet { size, more, .. } if *size == 1.0 && more.len() == 3)
        );
        let volume = s.world_mesh("cube").unwrap().signed_volume();
        let full = (30.0 * 24.0 - (4.0 - std::f64::consts::PI)) * 15.0;
        assert!((volume / full - 1.0).abs() < 3e-3, "{volume} for {full}");

        // a freeform body over it, its edges sharp
        let (t, e) = tool(
            &mut s,
            "scan_faces",
            json!({"body": "scan", "freeform": {"name": "draped", "faces": 900, "sharp": 40}}),
        );
        assert!(!e, "{t}");
        let v: Value = serde_json::from_str(&t).unwrap();
        assert!(v["freeform"]["sharp_edges"].as_u64() > Some(60), "{t}");
        let near = v["freeform"]["scan_off"]["at_95_percent"].as_f64().unwrap();
        assert!(near < 0.25, "{t}");
        let over = s.world_mesh("draped").unwrap();
        let off = over.signed_volume() / want.0.signed_volume() - 1.0;
        assert!(off.abs() < 0.01, "{off}");

        let (t, e) = tool(&mut s, "scan_faces", json!({"body": "block"}));
        assert!(e && t.contains("no mesh"), "{t}");
        let (t, e) = tool(&mut s, "scan_faces", json!({"body": "scan", "round": -1}));
        assert!(e, "{t}");
    }
}
