//! The MCP server's tools for curves in space and what is made through them (`curve`,
//! `surface`, `loft`). Split from `mcp.rs`, whose `Session` they extend.

use crate::derived::{Curve, Make, Net, Source, Wires};
use crate::mcp::{num, plane_xform, profile, string, text, vec3, Session};
use crate::model::{FaceRef, Geometry, Operand};
use nurbix_brep::sections::{flat_face, LoftHow};
use nurbix_brep::{wire, EdgeRef, Frame, Part, Xform};
use nurbix_nurbs::Vec3;
use serde_json::{json, Value};
use std::sync::Arc;

/// The tools for curves, as `tools/list` lists them.
pub(crate) fn tools() -> Vec<Value> {
    let point = json!({"type": "array", "items": {"type": "number"}, "description": "[x, y, z]"});
    let points = json!({"type": "array", "items": point});
    let name = json!({"type": "string"});
    let names =
        json!({"type": "array", "items": {"type": "string"}, "description": "bodies' names"});
    vec![
        json!({"name": "curve", "description": "A body of curves in space (a guide for `loft`, a border for `surface`), one of: `through` points, a smooth spline (`closed`, or leaving along `start` and arriving along `end`); `project`, the curves of a curve body laid onto the body `onto` along `direction` (default square to their plane; `all`: on every face, not only the first); `intersect` [a, b], where two bodies meet; `combine` [a, b], the curve that looks like flat curves a from their side and like b from theirs; `profile`, an outline (as extrude takes it) on `plane` at `at`. All but a profile follow the bodies they are made from.",
            "inputSchema": {"type": "object", "properties": {
                "through": points, "closed": {"type": "boolean"}, "start": point, "end": point,
                "project": {"type": "string"}, "onto": {"type": "string"}, "direction": point,
                "all": {"type": "boolean"}, "intersect": names, "combine": names,
                "profile": {"type": "object"},
                "plane": {"type": "string", "enum": ["xy", "xz", "yz"]}, "at": point,
                "name": name}, "required": []}}),
        json!({"name": "surface", "description": "A surface body from the curves of the curve bodies `curves`, in order: skin (through 2 or more), coons (4 that close a loop), gordon (a net running two ways), fill (a closed loop of any number), extrude (drawn out along `direction`, default square to their plane, `from` .. `to` mm).",
            "inputSchema": {"type": "object", "properties": {
                "kind": {"type": "string", "enum": ["skin", "coons", "gordon", "fill", "extrude"]},
                "curves": names, "direction": point, "from": {"type": "number"},
                "to": {"type": "number"}, "name": name}, "required": ["kind", "curves"]}}),
        json!({"name": "loft", "description": "A solid through flat sections one after another, each {\"profile\": ..., \"at\": [x, y, z], \"plane\": \"xy\" or \"normal\": [x, y, z]} or {\"body\": name, \"face\": number}. `guides`: curve bodies, every one of whose curves meets each section's outline and leads the sides between them. `ring`: from the last on to the first again. `ruled`: straight between sections. `square` [first, last]: how strongly the sides leave the end sections square to them (0: free).",
            "inputSchema": {"type": "object", "properties": {
                "sections": {"type": "array", "items": {"type": "object"}}, "guides": names,
                "ring": {"type": "boolean"}, "ruled": {"type": "boolean"},
                "square": {"type": "array", "items": {"type": "number"}}, "name": name},
                "required": ["sections"]}}),
    ]
}

fn arr(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn list<'a>(args: &'a Value, key: &str) -> Result<Vec<&'a str>, String> {
    let Some(v) = args.get(key) else {
        return Ok(Vec::new());
    };
    let of = v.as_array().ok_or(format!("'{key}' is a list of names"))?;
    of.iter()
        .map(|n| n.as_str().ok_or(format!("'{key}' is a list of names")))
        .collect()
}

fn flag(args: &Value, key: &str) -> bool {
    args.get(key).and_then(Value::as_bool).unwrap_or(false)
}

/// The profile `v` as a flat face on the ground.
fn sheet_of(v: &Value) -> Result<Part, String> {
    let face = flat_face(&profile(v)?, &Frame::world()).map_err(|e| e.to_string())?;
    Ok(Part {
        name: "profile".into(),
        faces: vec![face],
        ..Default::default()
    })
}

/// The frame a section's profile is drawn on.
fn placed(v: &Value) -> Result<Xform, String> {
    let at = vec3(v.get("at"), "at")?.unwrap_or(Vec3::ZERO);
    match vec3(v.get("normal"), "normal")? {
        Some(n) if n.length() > 1e-9 => {
            let x = if n.x.abs() < 0.9 * n.length() {
                Vec3::new(1.0, 0.0, 0.0)
            } else {
                Vec3::new(0.0, 1.0, 0.0)
            };
            Ok(Xform::from_frames(&Frame::world(), &Frame::new(at, n, x)))
        }
        Some(_) => Err("the normal needs a direction".into()),
        None => {
            let plane = v.get("plane").and_then(Value::as_str).unwrap_or("xy");
            plane_xform(plane, at)
        }
    }
}

impl Session {
    /// The body `name` as something made of it holds it, and its shape in the world.
    fn source(&self, name: &str) -> Result<(Source, Part), String> {
        let b = &self.bodies[self.index(name)?];
        let s = Source::new(b, Xform::IDENTITY);
        let part = s
            .part()
            .map_err(|_| format!("'{name}' has no exact faces"))?;
        Ok((s, part))
    }

    /// Every curve of the curve bodies `names`; `runs`: of those that run smoothly on into
    /// one another one alone.
    fn curves(&self, names: &[&str], runs: bool) -> Result<(Vec<Source>, Vec<Curve>), String> {
        let (mut from, mut curves) = (Vec::new(), Vec::new());
        for n in names {
            let (s, part) = self.source(n)?;
            if !part.is_wire() {
                return Err(format!("'{n}' is not a body of curves (see `curve`)"));
            }
            let mut done: Vec<Vec3> = Vec::new();
            for (i, e) in part.wires.iter().enumerate() {
                let middle = |e: &nurbix_brep::Edge| {
                    let (a, b) = e.range();
                    e.curve.point(0.5 * (a + b))
                };
                if runs {
                    if done.iter().any(|m| (*m - middle(e)).length() < 1e-9) {
                        continue;
                    }
                    done.extend(wire::smooth_run(&part.wires, i).iter().map(middle));
                }
                curves.push(Curve::Edge {
                    from: from.len(),
                    edge: EdgeRef::of(&part, i),
                });
            }
            from.push(s);
        }
        Ok((from, curves))
    }

    /// Puts what `make` makes of `from` into the session.
    fn linked(
        &mut self,
        args: &Value,
        kind: &str,
        from: Vec<Source>,
        make: Make,
    ) -> Result<Value, String> {
        make.part(&from)
            .map_err(|e| format!("{kind} failed: {e}"))?;
        let want = args.get("name").and_then(Value::as_str).unwrap_or(kind);
        let geom = Geometry::Linked { from, make };
        let name = self.push(want, geom, Xform::IDENTITY, None);
        self.refresh();
        Ok(text(self.summary(&name)))
    }

    pub(crate) fn curve(&mut self, args: &Value) -> Result<Value, String> {
        let two = |key: &str| -> Result<Option<Vec<Source>>, String> {
            match list(args, key)?[..] {
                [] => Ok(None),
                [a, b] => Ok(Some(vec![self.source(a)?.0, self.source(b)?.0])),
                _ => Err(format!("'{key}' takes two bodies")),
            }
        };
        if let Some(v) = args.get("through") {
            let points = v.as_array().ok_or("'through' is a list of points")?;
            let points: Vec<[f64; 3]> = points
                .iter()
                .map(|p| vec3(Some(p), "through").map(|p| arr(p.unwrap_or(Vec3::ZERO))))
                .collect::<Result<_, _>>()?;
            let make = Wires::Through {
                points,
                closed: flag(args, "closed"),
                ends: [
                    vec3(args.get("start"), "start")?.map(arr),
                    vec3(args.get("end"), "end")?.map(arr),
                ],
            };
            return self.linked(args, "curve", Vec::new(), Make::Wires(make));
        }
        if args.get("project").is_some() {
            let (mut from, curves) = self.curves(&[string(args, "project")?], false)?;
            from.push(self.source(string(args, "onto")?)?.0);
            let make = Wires::Project {
                curves,
                onto: from.len() - 1,
                dir: vec3(args.get("direction"), "direction")?.map(arr),
                all: flag(args, "all"),
            };
            return self.linked(args, "curve", from, Make::Wires(make));
        }
        if let Some(from) = two("intersect")? {
            return self.linked(args, "curve", from, Make::Wires(Wires::Intersect));
        }
        if let Some(from) = two("combine")? {
            return self.linked(args, "curve", from, Make::Wires(Wires::Combine));
        }
        let Some(p) = args.get("profile") else {
            return Err("one of through, project, intersect, combine or profile is needed".into());
        };
        let part = sheet_of(p)?;
        let edges = part.edges().iter().map(|e| (**e).clone()).collect();
        let part = wire::wire_part(edges, "curves").transformed(&placed(args)?);
        let want = args.get("name").and_then(Value::as_str).unwrap_or("curve");
        let name = self.push(want, Geometry::Brep(Arc::new(part)), Xform::IDENTITY, None);
        self.refresh();
        Ok(text(self.summary(&name)))
    }

    pub(crate) fn surface(&mut self, args: &Value) -> Result<Value, String> {
        let (from, curves) = self.curves(&list(args, "curves")?, false)?;
        let kind = string(args, "kind")?;
        let make = match kind {
            "skin" | "coons" | "gordon" => Make::Net {
                kind: match kind {
                    "skin" => Net::Skin,
                    "coons" => Net::Coons,
                    _ => Net::Gordon,
                },
                curves,
            },
            "fill" => Make::Fill { curves, bulge: 0.0 },
            "extrude" => Make::Sheet {
                curves,
                dir: vec3(args.get("direction"), "direction")?.map(arr),
                from: args.get("from").and_then(Value::as_f64).unwrap_or(0.0),
                to: num(args, "to")?,
            },
            other => return Err(format!("no surface kind '{other}'")),
        };
        self.linked(args, "surface", from, make)
    }

    pub(crate) fn loft(&mut self, args: &Value) -> Result<Value, String> {
        let sections = args.get("sections").and_then(Value::as_array);
        let sections = sections.ok_or("'sections' is needed")?;
        // (the guides' bodies first: their numbers among the sources stay)
        let (mut from, guides) = self.curves(&list(args, "guides")?, true)?;
        let mut faces = Vec::with_capacity(sections.len());
        for s in sections {
            let (source, part, face) = match s.get("body").and_then(Value::as_str) {
                Some(body) => {
                    let (source, part) = self.source(body)?;
                    let face = s.get("face").and_then(Value::as_u64).unwrap_or(0) as usize;
                    (source, part, face)
                }
                None => {
                    let p = s
                        .get("profile")
                        .ok_or("a section needs a profile or a body")?;
                    let part = sheet_of(p)?.transformed(&placed(s)?);
                    let of = Arc::new(Operand {
                        geom: Geometry::Brep(Arc::new(part.clone())),
                        xf: Xform::IDENTITY,
                    });
                    (Source::saved(None, Some(of), Xform::IDENTITY), part, 0)
                }
            };
            let face = FaceRef::of(&part, face).ok_or("a section's face is not there")?;
            faces.push((from.len(), face));
            from.push(source);
        }
        let square = args.get("square").and_then(Value::as_array);
        let weight = |k: usize| square?.get(k)?.as_f64().filter(|w| *w > 0.0);
        let how = LoftHow {
            ruled: flag(args, "ruled"),
            square: [weight(0), weight(1)],
            ring: flag(args, "ring"),
        };
        self.linked(args, "loft", from, Make::Loft { faces, how, guides })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(s: &mut Session, name: &str, args: Value) -> String {
        let msg = json!({"jsonrpc": "2.0", "id": 1, "method": "tools/call",
            "params": {"name": name, "arguments": args}});
        let out: Value = serde_json::from_str(&s.handle(&msg.to_string()).unwrap()).unwrap();
        let said = out["result"]["content"][0]["text"].as_str().unwrap_or("");
        let failed = out["result"]["isError"].as_bool().unwrap_or(false);
        format!("{}{said}", if failed { "error: " } else { "" })
    }

    #[test]
    fn a_guided_loft_is_made_of_curves_and_written() {
        let mut s = Session::default();
        for (x, name) in [(10.0, "right"), (-10.0, "left")] {
            let out = 1.4 * x;
            let points = [[x, 0.0, 0.0], [out, 0.0, 15.0], [x, 0.0, 30.0]];
            let said = run(&mut s, "curve", json!({"through": points, "name": name}));
            assert!(said.starts_with(&format!("{name}: 1 curves")), "{said}");
        }
        let section = |z: f64| json!({"profile": {"circle": 10}, "at": [0, 0, z]});
        let said = run(
            &mut s,
            "loft",
            json!({"sections": [section(0.0), section(30.0)], "guides": ["left", "right"], "name": "vase"}),
        );
        assert!(said.contains("to [14.0, 10.0, 30.0]"), "{said}");
        let box_ =
            json!({"shape": "box", "size": [60, 60, 12], "at": [-30, -30, 0], "name": "slab"});
        run(&mut s, "create", box_);
        let said = run(
            &mut s,
            "curve",
            json!({"intersect": ["vase", "slab"], "name": "waist"}),
        );
        assert!(said.contains("curves"), "{said}");
        let ring = json!({"profile": {"circle": 5}, "at": [0, 0, 40], "name": "ring"});
        run(&mut s, "curve", ring);
        let said = run(
            &mut s,
            "curve",
            json!({"project": "ring", "onto": "slab", "name": "mark"}),
        );
        assert!(said.contains("12.0]"), "{said}");
        let said = run(
            &mut s,
            "surface",
            json!({"kind": "extrude", "curves": ["ring"], "to": 6}),
        );
        assert!(said.contains("1 faces"), "{said}");
        let said = run(
            &mut s,
            "surface",
            json!({"kind": "skin", "curves": ["vase", "ring"]}),
        );
        assert!(
            said.starts_with("error: 'vase' is not a body of curves"),
            "{said}"
        );
        // curves go out to STEP with the solids and come back
        let dir = std::env::temp_dir().join(format!("nurbix-wires-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("a.step");
        let said = run(
            &mut s,
            "export",
            json!({"path": path, "bodies": ["vase", "mark", "left"]}),
        );
        assert!(!said.starts_with("error"), "{said}");
        let mut t = Session::default();
        run(&mut t, "open", json!({"path": path}));
        let said = run(&mut t, "list", json!({}));
        assert!(
            said.contains("vase") && said.contains("mark") && said.contains("left"),
            "{said}"
        );
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
