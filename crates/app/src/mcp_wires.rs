//! The MCP server's tools for curves in space and what is made through them (`curve`,
//! `surface`, `loft`), and for how surfaces meet (`blend`, `match_edge`, `joins`). Split from `mcp.rs`, whose `Session` they extend.

use crate::derived::{Carried, Curve, Make, Net, Source, Sweep, Wires};
use crate::law::{Driven, Law};
use crate::mcp::{num, plane_xform, profile, string, text, vec3, Session};
use crate::model::{FaceEdit, FaceRef, Geometry, Operand};
use nurbix_brep::continuity::{self, Continuity, ContinuityReport, Rail};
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
    let edge = json!({"type": "object", "properties": {"body": {"type": "string"}, "edge": {"type": "integer"}, "continuity": {"type": "integer", "minimum": 0, "maximum": 3}, "tension": {"type": "number"}}, "required": ["body", "edge"], "description": "an edge of a body (its number from `edges`)"});
    vec![
        json!({"name": "blend", "description": "A surface body bridging two edges `a` and `b`, meeting the face at each with `continuity` 0 (position), 1 (tangent), 2 (curvature, the default) or 3 (its rate too); `tension` (default 1): how far it goes on straight. `ring` (default: where both edges are part of one): all round the smooth closed borders the edges belong to. It follows both bodies. Says how well it meets them.",
            "inputSchema": {"type": "object", "properties": {"a": edge, "b": edge,
                "ring": {"type": "boolean"}, "name": name},
                "required": ["a", "b"]}}),
        json!({"name": "match_edge", "description": "Moves a side of a one-face B-spline surface body (`a`) onto the edge `b` of another body, meeting its face with `a`'s `continuity` (0 to 3, default 2); `keep_far` (default true): the opposite side stays as it is.",
            "inputSchema": {"type": "object", "properties": {"a": edge, "b": edge,
                "keep_far": {"type": "boolean"}}, "required": ["a", "b"]}}),
        json!({"name": "joins", "description": "How faces meet: at every edge of `body` where they meet at less than `angle` degrees (default 5), or at the edges `a` and `b` of two bodies. For each: the continuity reached (G0 to G3), the largest gap (mm), angle (degrees), and difference of the curvature across the edge and of its rate (1 = all of it).",
            "inputSchema": {"type": "object", "properties": {"body": {"type": "string"},
                "angle": {"type": "number"}, "a": edge, "b": edge}, "required": []}}),
        json!({"name": "curve", "description": "A body of curves in space (a guide for `loft`, a border for `surface`), one of: `equation`, formulas in t; `through` points, a smooth spline (`closed`, or leaving along `start` and arriving along `end`); `project`, the curves of a curve body laid onto the body `onto` along `direction` (default square to their plane; `all`: on every face, not only the first); `intersect` [a, b], where two bodies meet; `combine` [a, b], the curve that looks like flat curves a from their side and like b from theirs; `profile`, an outline (as extrude takes it) on `plane` at `at`. All but a profile follow the bodies they are made from.",
            "inputSchema": {"type": "object", "properties": {
                "equation": {"type": "object", "description": "{\"x\", \"y\", \"z\"} or {\"radius\", \"angle\", \"z\"}: formulas in t (angles in degrees; sin cos tan sqrt exp ln cosh atan2 if ...), run from `from` (default 0) to `to` (default 1); other names in them are taken from `values` {name: number or expression over the parameters}, else from the parameters"},
                "through": points, "closed": {"type": "boolean"}, "start": point, "end": point,
                "project": {"type": "string"}, "onto": {"type": "string"}, "direction": point,
                "all": {"type": "boolean"}, "intersect": names, "combine": names,
                "profile": {"type": "object"},
                "plane": {"type": "string", "enum": ["xy", "xz", "yz"]}, "at": point,
                "name": name}, "required": []}}),
        json!({"name": "surface", "description": "A surface body from the curves of the curve bodies `curves`, in order: skin (through 2 or more), coons (4 that close a loop), gordon (a net running two ways), fill (a closed loop of any number), extrude (drawn out along `direction`, default square to their plane, `from` .. `to` mm; with `solid` what closed flat curves enclose, those inside others as holes, made a solid).",
            "inputSchema": {"type": "object", "properties": {
                "kind": {"type": "string", "enum": ["skin", "coons", "gordon", "fill", "extrude"]},
                "curves": names, "direction": point, "from": {"type": "number"},
                "to": {"type": "number"}, "solid": {"type": "boolean"}, "name": name},
                "required": ["kind", "curves"]}}),
        json!({"name": "sweep", "description": "A section carried along the curves of the curve bodies `path` (one smooth run, open or closed; also {\"body\", \"edges\": [numbers]} for edges of a body). `section`: {\"profile\", \"at\", \"plane\" or \"normal\"} or {\"body\", \"face\"} for a solid, {\"curves\": name} for a surface; drawn where the path starts, square to it. It turns with the path as little as it can, or keeps `up` up, or looks at the curves `guide` (`grows`: and grows with how far they are). `size` (1: as drawn) and `turn` (degrees) are a number or a law along the path: {\"linear\": [from, to]}, {\"smooth\": [from, to]}, {\"through\": [[share 0..1, value], ...]} or {\"formula\": \"1 + 0.5*s^2\"} with s the share run. `dims`: dimensions of the sketch the section's body is made of that change along the way, [{\"dimension\": number, \"value\": number or law}, ...].",
            "inputSchema": {"type": "object", "properties": {
                "section": {"type": "object"}, "path": {"type": ["array", "object"]}, "up": point,
                "guide": names, "grows": {"type": "boolean"},
                "size": {"type": ["number", "object"]}, "turn": {"type": ["number", "object"]},
                "dims": {"type": "array", "items": {"type": "object"}},
                "name": name}, "required": ["section", "path"]}}),
        json!({"name": "trim", "description": "The surface `body` cut by the body `by` (a surface, a solid, or curves laid on it with `curve` project) with one side kept, as a new body; the cut is the exact curve in which the two meet. `keep`: ahead (default: the side the cutting surface faces, outside a solid, left of a curve) or behind. `join` (ahead or behind): the cutting surface is cut by the first as well, that side of it kept, and the two joined along the cut.",
            "inputSchema": {"type": "object", "properties": {
                "body": {"type": "string"}, "by": {"type": "string"},
                "keep": {"type": "string", "enum": ["ahead", "behind"]},
                "join": {"type": "string", "enum": ["ahead", "behind"]}, "name": name},
                "required": ["body", "by"]}}),
        json!({"name": "shape", "description": "Face `face` of `body` (its number; not needed where there is one) shaped by its control points. `points` [u, v]: at least so many each way (default 6, 6). `shared`: what edges shared with other faces keep, 0 position, 1 tangent plane (default), 2 curvature, 3 its change; `free`: the same for free edges (left out: they move). `moves`: each pulls the control point nearest `at` ([x, y, z] in the body's own coordinates), or number `point` [i, j], by the vector `by`, those within `reach` mm along with it, less the further off. `mirror` (x, y or z): the same across that plane through the body's origin. Called again it adds to the shape. Without `moves` it lists the points. The control points draw the surface near, not through them. Says how far the surface moved at the most.",
            "inputSchema": {"type": "object", "properties": {
                "body": {"type": "string"}, "face": {"type": "integer"},
                "points": {"type": "array", "items": {"type": "integer"}},
                "shared": {"type": "integer"}, "free": {"type": "integer"},
                "moves": {"type": "array", "items": {"type": "object", "properties": {
                    "at": {"type": "array", "items": {"type": "number"}},
                    "point": {"type": "array", "items": {"type": "integer"}},
                    "by": {"type": "array", "items": {"type": "number"}},
                    "reach": {"type": "number"}}, "required": ["by"]}},
                "mirror": {"type": "string", "enum": ["x", "y", "z"]}}, "required": ["body"]}}),
        json!({"name": "knit", "description": "The faces of the bodies `bodies` sewn where their borders lie within `tolerance` mm (default a ten-thousandth of their size), as one new body for each connected piece, a solid where it closes. `heal` (default true) also makes the faces meet exactly: edges become the curve the two surfaces cross in, surfaces that run on into each other are bent to meet, faces narrower than the tolerance go; `holes`: holes with a border up to that many mm are closed. Says the largest gap before and after and the free edges left.",
            "inputSchema": {"type": "object", "properties": {
                "bodies": names, "tolerance": {"type": "number"}, "heal": {"type": "boolean"},
                "holes": {"type": "number"}, "name": name}, "required": ["bodies"]}}),
        json!({"name": "loft", "description": "A solid through flat sections one after another, each {\"profile\": ..., \"at\": [x, y, z], \"plane\": \"xy\" or \"normal\": [x, y, z]} or {\"body\": name, \"face\": number}. `guides`: curve bodies, every one of whose curves meets each section's outline and leads the sides between them. `ring`: from the last on to the first again. `ruled`: straight between sections. `square` [first, last]: how strongly the sides leave the end sections square to them (0: free). `beside` [first, last]: true: they run on tangent to the faces of the section's body that meet it there (not with guides).",
            "inputSchema": {"type": "object", "properties": {
                "sections": {"type": "array", "items": {"type": "object"}}, "guides": names,
                "ring": {"type": "boolean"}, "ruled": {"type": "boolean"},
                "square": {"type": "array", "items": {"type": "number"}},
                "beside": {"type": "array", "items": {"type": "boolean"}}, "name": name},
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

/// The continuity an edge argument asks for (G2 unless it says).
fn asked(v: &Value) -> Continuity {
    let order = v.get("continuity").and_then(Value::as_u64);
    Continuity::of_order(order.unwrap_or(2) as usize)
}

fn told(r: &ContinuityReport) -> Value {
    let reached = r.reached(1e-4).map_or("a gap".into(), |c| format!("{c:?}"));
    // (four digits are plenty)
    let few = |x: f64| format!("{x:.3e}").parse::<f64>().unwrap_or(x);
    json!({"reached": reached, "gap": few(r.gap), "angle": few(r.angle_deg),
           "curvature": few(r.curvature), "rate": few(r.rate)})
}

/// A law an argument gives: a number, or an object of one kind.
fn law(args: &Value, key: &str, plain: f64) -> Result<Law, String> {
    let Some(v) = args.get(key) else {
        return Ok(Law::Constant(plain));
    };
    let bad = || format!("'{key}' is a number, or one of linear, smooth, through, formula");
    if let Some(v) = v.as_f64() {
        return Ok(Law::Constant(v));
    }
    let two = |v: &Value| -> Option<[f64; 2]> {
        let a = v.as_array().filter(|a| a.len() == 2)?;
        Some([a[0].as_f64()?, a[1].as_f64()?])
    };
    let of = v.as_object().filter(|o| o.len() == 1).ok_or_else(bad)?;
    let (kind, v) = of.iter().next().ok_or_else(bad)?;
    let law = match kind.as_str() {
        "linear" => two(v).map(|[a, b]| Law::Linear(a, b)),
        "smooth" => two(v).map(|[a, b]| Law::Smooth(a, b)),
        "through" => {
            let points = v.as_array().map(|a| a.iter().map(two).collect());
            points.and_then(|p: Option<Vec<_>>| p).map(Law::Through)
        }
        "formula" => v.as_str().map(|f| Law::Formula(f.into())),
        _ => None,
    };
    let law = law.ok_or_else(bad)?;
    law.check()?;
    Ok(law)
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
pub(crate) fn placed(v: &Value) -> Result<Xform, String> {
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
    pub(crate) fn source(&self, name: &str) -> Result<(Source, Part), String> {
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
    pub(crate) fn linked(
        &mut self,
        args: &Value,
        kind: &str,
        from: Vec<Source>,
        make: Make,
    ) -> Result<Value, String> {
        let want = args.get("name").and_then(Value::as_str).unwrap_or(kind);
        let geom = Geometry::Linked {
            from: from.clone(),
            make: make.clone(),
        };
        let name = self.push(want, geom, Xform::IDENTITY, None);
        let id = self.next_id;
        self.refresh();
        if self.cache.get(id).is_none_or(|b| b.error.is_some()) {
            // (made once where it goes well; again only to say why not)
            self.bodies.retain(|b| b.id != id);
            self.refresh();
            let why = make.part(&from).err();
            let why = why.unwrap_or("nothing comes of it".into());
            return Err(format!("{kind} failed: {why}"));
        }
        Ok(text(self.summary(&name)))
    }

    /// The edge an argument names: its body as a source, that body's shape and the number.
    fn edge_arg(&self, args: &Value, key: &str) -> Result<(Source, Part, usize), String> {
        let v = args.get(key).ok_or(format!("'{key}' is needed"))?;
        let name = string(v, "body")?;
        let (s, part) = self.source(name)?;
        let i = v.get("edge").and_then(Value::as_u64);
        let i = i.ok_or(format!("'{key}' needs an edge"))? as usize;
        let n = part.edges().len();
        if i >= n {
            return Err(format!("no edge {i}: '{name}' has {n}"));
        }
        Ok((s, part, i))
    }

    pub(crate) fn blend(&mut self, args: &Value) -> Result<Value, String> {
        let ((sa, pa, ea), (sb, pb, eb)) = (self.edge_arg(args, "a")?, self.edge_arg(args, "b")?);
        let edges = [(0, EdgeRef::of(&pa, ea)), (1, EdgeRef::of(&pb, eb))];
        let end = |key: &str| {
            let tension = args[key].get("tension").and_then(Value::as_f64);
            (asked(&args[key]), tension.unwrap_or(1.0).clamp(0.05, 5.0))
        };
        let ends = [end("a"), end("b")];
        let from = vec![sa, sb];
        // (asked for, or where both are part of one)
        let rings = [(&pa, ea), (&pb, eb)].map(|(p, e)| {
            let edges = p.edges();
            edges.get(e).is_some_and(|e| Rail::ring(p, e).is_some())
        });
        let ring = args.get("ring").and_then(Value::as_bool);
        let ring = ring.unwrap_or(rings == [true; 2]);
        let (_, fit) = crate::derived::blended(&from, &edges, &ends, ring)?;
        let out = self.linked(args, "blend", from, Make::Blend { edges, ends, ring })?;
        let said = out["content"][0]["text"].as_str().unwrap_or("").to_string();
        let [a, b] = [&fit[0], &fit[1]].map(|r| told(r).to_string());
        Ok(text(format!("{said}\nat a: {a}\nat b: {b}")))
    }

    pub(crate) fn match_edge(&mut self, args: &Value) -> Result<Value, String> {
        let ((_, pa, ea), (_, pb, eb)) = (self.edge_arg(args, "a")?, self.edge_arg(args, "b")?);
        let (edge, onto) = (EdgeRef::of(&pa, ea), EdgeRef::of(&pb, eb));
        let keep = args.get("keep_far").and_then(Value::as_bool);
        let how = asked(&args["a"]);
        let (part, fit) =
            crate::derived::matched(&pa, &edge, &pb, &onto, how, keep.unwrap_or(true))?;
        let out = self.replace(string(&args["a"], "body")?, part)?;
        let said = out["content"][0]["text"].as_str().unwrap_or("").to_string();
        Ok(text(format!("{said}\nat the edge: {}", told(&fit))))
    }

    pub(crate) fn joins(&self, args: &Value) -> Result<Value, String> {
        if args.get("a").is_some() {
            let ((_, pa, ea), (_, pb, eb)) = (self.edge_arg(args, "a")?, self.edge_arg(args, "b")?);
            let j = crate::app::between((Arc::new(pa), ea), (Arc::new(pb), eb))
                .ok_or("the two edges do not run along each other")?;
            return Ok(text(told(&j.report).to_string()));
        }
        let (_, part) = self.source(string(args, "body")?)?;
        let angle = args.get("angle").and_then(Value::as_f64).unwrap_or(5.0);
        let list: Vec<Value> = continuity::joins(&part, angle)
            .iter()
            .map(|(e, j)| {
                let mut v = told(&j.report);
                v["edge"] = json!(e);
                v
            })
            .collect();
        Ok(text(Value::from(list).to_string()))
    }

    fn equation(&mut self, args: &Value, v: &Value) -> Result<Value, String> {
        use crate::equation::{Equation, RANGE};
        let round = v.get("radius").is_some();
        let keys = Equation::axes(round);
        let mut says: [String; 3] = Default::default();
        for (key, says) in keys.into_iter().zip(&mut says) {
            *says = match v.get(key) {
                Some(Value::String(f)) => f.clone(),
                Some(Value::Number(n)) => n.to_string(),
                None if key == "z" => "0".into(),
                _ => return Err(format!("the equation needs a formula '{key}'")),
            };
        }
        let mut bound: Vec<(String, crate::mcp_steps::Amount)> = Vec::new();
        for (key, name, or) in [("from", RANGE[0], 0.0), ("to", RANGE[1], 1.0)] {
            let or = json!(or);
            let v = v.get(key).or(Some(&or));
            bound.push((name.into(), self.amount(v, key)?));
        }
        let mut eq = Equation {
            round,
            says,
            from: bound[0].1.v,
            to: bound[1].1.v,
            values: Vec::new(),
        };
        let given = v.get("values");
        for name in eq.names() {
            // (a name without a value is a parameter's)
            let own = json!(name);
            let v = given.and_then(|g| g.get(&name)).or(Some(&own));
            let amount = self.amount(v, &name)?;
            eq.values.push((name.clone(), amount.v));
            bound.push((name, amount));
        }
        let made = Make::Wires(Wires::Equation(Box::new(eq)));
        let out = self.linked(args, "curve", Vec::new(), made)?;
        let id = self.bodies.last().map_or(0, |b| b.id);
        let bound = bound.into_iter().map(|(n, a)| (vec![0], n, a.expr));
        self.bind_all(id, bound.collect());
        Ok(out)
    }

    pub(crate) fn curve(&mut self, args: &Value) -> Result<Value, String> {
        let two = |key: &str| -> Result<Option<Vec<Source>>, String> {
            match list(args, key)?[..] {
                [] => Ok(None),
                [a, b] => Ok(Some(vec![self.source(a)?.0, self.source(b)?.0])),
                _ => Err(format!("'{key}' takes two bodies")),
            }
        };
        if let Some(v) = args.get("equation") {
            return self.equation(args, v);
        }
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
            return Err(
                "one of equation, through, project, intersect, combine or profile is needed".into(),
            );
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
                solid: args.get("solid").and_then(Value::as_bool).unwrap_or(false),
            },
            other => return Err(format!("no surface kind '{other}'")),
        };
        self.linked(args, "surface", from, make)
    }

    /// A flat face as an argument names it: of a body, or a profile where it is drawn.
    fn flat_of(&self, s: &Value) -> Result<(Source, FaceRef), String> {
        let (source, part, face) = match s.get("body").and_then(Value::as_str) {
            Some(body) => {
                let (source, part) = self.source(body)?;
                let face = s.get("face").and_then(Value::as_u64).unwrap_or(0) as usize;
                (source, part, face)
            }
            None => {
                let p = s.get("profile");
                let p = p.ok_or("a section needs a profile or a body")?;
                let part = sheet_of(p)?.transformed(&placed(s)?);
                let of = Arc::new(Operand {
                    geom: Geometry::Brep(Arc::new(part.clone())),
                    xf: Xform::IDENTITY,
                });
                (Source::saved(None, Some(of), Xform::IDENTITY), part, 0)
            }
        };
        let face = FaceRef::of(&part, face).ok_or("a section's face is not there")?;
        Ok((source, face))
    }

    pub(crate) fn sweep(&mut self, args: &Value) -> Result<Value, String> {
        let (mut from, path) = match args.get("path") {
            Some(v) if v.is_object() => {
                let (s, part) = self.source(string(v, "body")?)?;
                let edges = crate::mcp::indices(v, "edges")?;
                let n = part.edges().len();
                if let Some(bad) = edges.iter().find(|e| **e >= n) {
                    return Err(format!("no edge {bad}: the body has {n}"));
                }
                let of = |e: &usize| Curve::Edge {
                    from: 0,
                    edge: EdgeRef::of(&part, *e),
                };
                (vec![s], edges.iter().map(of).collect())
            }
            _ => self.curves(&list(args, "path")?, false)?,
        };
        let mut more = |(s, c): (Vec<Source>, Vec<Curve>)| {
            let first = from.len();
            from.extend(s);
            let on = |c: Curve| match c {
                Curve::Edge { from, edge } => Curve::Edge {
                    from: first + from,
                    edge,
                },
                fixed => fixed,
            };
            c.into_iter().map(on).collect::<Vec<Curve>>()
        };
        let guide = more(self.curves(&list(args, "guide")?, false)?);
        let section = args.get("section").ok_or("'section' is needed")?;
        let section = if section.get("curves").is_some() {
            Carried::Curves(more(self.curves(&[string(section, "curves")?], false)?))
        } else {
            let (s, face) = self.flat_of(section)?;
            from.push(s);
            Carried::Face(from.len() - 1, face)
        };
        let mut dims = Vec::new();
        if let Some(asked) = args.get("dims").and_then(Value::as_array) {
            let sketch = match &section {
                Carried::Face(k, _) => match &from[*k].of.geom {
                    Geometry::Sketch { data, .. } => Some(data.clone()),
                    _ => None,
                },
                Carried::Curves(_) => None,
            };
            let sketch = sketch.ok_or("'dims': the section is not the face of a sketch's body")?;
            let all = || {
                let one = |k: usize| {
                    let (what, v) = crate::law::dimension(&sketch.sk, k)?;
                    Some(format!("{k}: {what} {v:.3}"))
                };
                let all: Vec<String> = (0..sketch.sk.constraints().len()).filter_map(one).collect();
                all.join(", ")
            };
            for d in asked {
                let at = d
                    .get("dimension")
                    .and_then(Value::as_u64)
                    .map(|k| k as usize);
                let found = at.and_then(|k| Some((k, crate::law::dimension(&sketch.sk, k)?)));
                let (at, (what, now)) = found
                    .ok_or_else(|| format!("'dimension' is one of the sketch's: {}", all()))?;
                dims.push(Driven {
                    at,
                    what: what.to_string(),
                    law: law(d, "value", now)?,
                });
            }
        }
        let sweep = Sweep {
            section,
            path,
            back: false,
            up: vec3(args.get("up"), "up")?.map(arr),
            guide,
            grows: flag(args, "grows"),
            size: law(args, "size", 1.0)?,
            turn: law(args, "turn", 0.0)?,
            dims,
        };
        self.linked(args, "sweep", from, Make::Sweep(Box::new(sweep)))
    }

    pub(crate) fn shape(&mut self, args: &Value) -> Result<Value, String> {
        use nurbix_brep::sculpt;
        let index = self.index(string(args, "body")?)?;
        let part = |g: &Geometry| {
            g.part()
                .filter(|p| !p.is_wire())
                .ok_or("the body has no exact faces")
        };
        let geom = self.bodies[index].geom.clone();
        let whole = part(&geom)?;
        let asked = args.get("face").and_then(Value::as_u64).map(|f| f as usize);
        let fi = match (asked, whole.faces.len()) {
            (Some(f), n) if f < n => f,
            (None, 1) => 0,
            (None, n) => return Err(format!("'face' is needed: a number below {n}")),
            (_, n) => return Err(format!("'face' is a number below {n}")),
        };
        // (a shaping that is the last step goes on)
        let (under, face, mut shaping) = match &geom {
            Geometry::FaceEdit {
                base,
                edit: FaceEdit::Sculpt { face, shaping },
            } if face.resolve(&whole) == Some(fi) => (base.geom.clone(), *face, shaping.clone()),
            g => {
                let face = FaceRef::of(&whole, fi).ok_or("no such face")?;
                (g.clone(), face, sculpt::Shaping::default())
            }
        };
        let base = part(&under)?;
        let fi = face.resolve(&base).ok_or("a face is no longer found")?;
        let level = |key: &str| {
            let v = args.get(key).and_then(Value::as_u64);
            v.map(|k| Continuity::of_order(k as usize))
        };
        shaping.shared = level("shared").unwrap_or(shaping.shared);
        shaping.free = level("free").or(shaping.free);
        if let Some(p) = args.get("points").and_then(Value::as_array) {
            let n = |k: usize| p.get(k).and_then(Value::as_u64).map(|n| n as usize);
            let (Some(u), Some(v)) = (n(0), n(1)) else {
                return Err("'points' is [u, v]".into());
            };
            shaping = match shaping.moves.is_empty() {
                true => sculpt::Shaping {
                    least: [u, v],
                    ..shaping
                },
                false => sculpt::refined(&base, fi, &shaping, [u, v])?,
            };
        }
        let net = sculpt::net(&base, fi, &shaping)?;
        let (nu, nv) = net.size();
        let moves = args.get("moves").and_then(Value::as_array);
        let Some(moves) = moves.filter(|m| !m.is_empty()) else {
            let now = net.moved(&shaping.moves);
            let held = |k: usize| if net.locked[k] { " held" } else { "" };
            let points = now.control_points().iter().enumerate().map(|(k, h)| {
                let p = h.project();
                let (i, j) = (k / nv, k % nv);
                format!("[{i}, {j}] {:.3}, {:.3}, {:.3}{}", p.x, p.y, p.z, held(k))
            });
            let points: Vec<String> = points.collect();
            return Ok(text(format!(
                "{nu} x {nv} control points\n{}",
                points.join("\n")
            )));
        };
        let mirror = match args.get("mirror").and_then(Value::as_str) {
            None => None,
            Some(a) => Some(
                ["x", "y", "z"]
                    .iter()
                    .position(|n| *n == a)
                    .ok_or("'mirror' is x, y or z")?,
            ),
        };
        for m in moves {
            let vector = |key: &str| {
                let v: Vec<f64> = m
                    .get(key)?
                    .as_array()?
                    .iter()
                    .filter_map(Value::as_f64)
                    .collect();
                (v.len() == 3).then(|| Vec3::new(v[0], v[1], v[2]))
            };
            let by = vector("by").ok_or("'by' is [x, y, z]")?;
            let place = m.get("point").and_then(Value::as_array);
            let k = match (vector("at"), place) {
                (Some(p), _) => net.nearest(p).ok_or("every control point holds an edge: ask for more points, or for less to be kept")?,
                (None, Some(p)) => {
                    let n = |k: usize| p.get(k).and_then(Value::as_u64).map(|n| n as usize);
                    match (n(0), n(1)) {
                        (Some(i), Some(j)) if i < nu && j < nv => i * nv + j,
                        _ => return Err(format!("'point' is [i, j] below [{nu}, {nv}]")),
                    }
                }
                _ => return Err("a move needs 'at' or 'point'".into()),
            };
            if net.locked[k] {
                return Err(format!(
                    "control point [{}, {}] holds an edge",
                    k / nv,
                    k % nv
                ));
            }
            let reach = m.get("reach").and_then(Value::as_f64).unwrap_or(0.0);
            shaping.moves = sculpt::added(&shaping.moves, &net.pull(&[k], by, reach, mirror));
        }
        sculpt::sculpt(&base, fi, &shaping)?;
        let now = net.moved(&shaping.moves);
        let ((u0, u1), (v0, v1)) = (now.domain_u(), now.domain_v());
        let far = (0..=900).map(|k| {
            let (a, b) = ((k / 31) as f64 / 29.0, (k % 31) as f64 / 30.0);
            let (u, v) = (u0 + (u1 - u0) * a.min(1.0), v0 + (v1 - v0) * b);
            (now.point_at(u, v) - net.surface.point_at(u, v)).length()
        });
        let far = far.fold(0.0, f64::max);
        let b = &mut self.bodies[index];
        b.geom = Geometry::FaceEdit {
            base: Arc::new(Operand {
                geom: under,
                xf: Xform::IDENTITY,
            }),
            edit: FaceEdit::Sculpt { face, shaping },
        };
        self.next_id += 1;
        self.bodies[index].rev = self.next_id;
        self.refresh();
        let name = string(args, "body")?;
        Ok(text(format!(
            "{}; {nu} x {nv} control points, the surface moved {far:.3} mm at the most",
            self.summary(name)
        )))
    }

    pub(crate) fn knit(&mut self, args: &Value) -> Result<Value, String> {
        let list = list(args, "bodies")?;
        if list.is_empty() {
            return Err("'bodies' names no body".into());
        }
        let found: Result<Vec<_>, String> = list.iter().map(|n| self.source(n)).collect();
        let (from, parts): (Vec<Source>, Vec<Part>) = found?.into_iter().unzip();
        let number = |key: &str| args.get(key).and_then(Value::as_f64);
        let bounds = parts.iter().filter_map(Part::bounds);
        let size = bounds
            .map(|(lo, hi)| (hi - lo).length())
            .fold(0.0, f64::max);
        let tol = number("tolerance").unwrap_or(1e-4 * size);
        if tol.is_nan() || tol <= 0.0 {
            return Err("'tolerance' is above zero".into());
        }
        let on = args.get("heal").and_then(Value::as_bool).unwrap_or(true);
        let heal = on.then(|| number("holes").unwrap_or(0.0));
        let knit = crate::derived::knitted(&from, tol, heal)?;
        let (pieces, said) = (&knit.0, knit.1);
        let want = args.get("name").and_then(Value::as_str).unwrap_or("knit");
        let mut out = Vec::new();
        for (piece, (_, free, _)) in pieces.iter().enumerate() {
            let (from, make) = (from.clone(), Make::Knit { tol, piece, heal });
            let geom = Geometry::Linked { from, make };
            let name = self.push(want, geom, Xform::IDENTITY, None);
            self.refresh();
            out.push(format!("{}; {free} free edges", self.summary(&name)));
        }
        if let Some(h) = said {
            out.push(format!(
                "largest gap {:.3e} mm, now {:.3e} mm; {} edges made exact, {} surfaces bent, {} slivers removed, {} holes closed",
                h.gap, h.left, h.crossed, h.bent, h.slivers, h.filled
            ));
        }
        Ok(text(out.join("\n")))
    }

    pub(crate) fn trim(&mut self, args: &Value) -> Result<Value, String> {
        let side = |key: &str| match args.get(key).and_then(Value::as_str) {
            None => Ok(None),
            Some("ahead") => Ok(Some(true)),
            Some("behind") => Ok(Some(false)),
            Some(_) => Err(format!("'{key}' is ahead or behind")),
        };
        let make = Make::Trim {
            ahead: side("keep")?.unwrap_or(true),
            other: side("join")?,
        };
        let from = ["body", "by"].map(|k| Ok(self.source(string(args, k)?)?.0));
        let from: Vec<Source> = from.into_iter().collect::<Result<_, String>>()?;
        self.linked(args, "trim", from, make)
    }

    pub(crate) fn loft(&mut self, args: &Value) -> Result<Value, String> {
        let sections = args.get("sections").and_then(Value::as_array);
        let sections = sections.ok_or("'sections' is needed")?;
        // (the guides' bodies first: their numbers among the sources stay)
        let (mut from, guides) = self.curves(&list(args, "guides")?, true)?;
        let mut faces = Vec::with_capacity(sections.len());
        for s in sections {
            let (source, face) = self.flat_of(s)?;
            faces.push((from.len(), face));
            from.push(source);
        }
        let square = args.get("square").and_then(Value::as_array);
        let beside = args.get("beside").and_then(Value::as_array);
        let beside = |k: usize| beside?.get(k)?.as_bool();
        let weight = |k: usize| square?.get(k)?.as_f64().filter(|w| *w > 0.0);
        let how = LoftHow {
            ruled: flag(args, "ruled"),
            beside: [0, 1].map(|k| beside(k).unwrap_or(false)),
            square: [weight(0), weight(1)],
            ring: flag(args, "ring"),
        };
        let make = Make::Loft { faces, how, guides };
        let made = make.part(&from).ok();
        let off = made.and_then(|p| crate::derived::off_guides(&make, &from, &p));
        let mut out = self.linked(args, "loft", from, make)?;
        let said = out.pointer_mut("/content/0/text");
        if let (Some(off), Some(Value::String(said))) = (off, said) {
            *said += &format!("; at the most {off:.2e} mm off its guides");
        }
        Ok(out)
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
    fn a_cut_leaves_a_closed_curves_sheet_by_its_border_and_a_blend_goes_all_round() {
        let mut s = Session::default();
        let ring = |r: f64| -> Value {
            let at = |k: usize| std::f64::consts::TAU * k as f64 / 12.0;
            let p = |k: usize| json!([1.4 * r * at(k).cos(), r * at(k).sin(), 0]);
            (0..12).map(p).collect::<Vec<_>>().into()
        };
        let flat = |s: &mut Session, name: &str, z: [f64; 2]| {
            let points = json!([[-60, 0, z[0]], [60, 0, z[1]]]);
            run(s, "curve", json!({"through": points, "name": "line"}));
            let args = json!({"kind": "extrude", "curves": ["line"], "direction": [0, 1, 0],
                "from": -60, "to": 60, "name": name});
            run(s, "surface", args);
            run(s, "delete", json!({"body": "line"}));
        };
        for (name, r) in [("wide", 30.0), ("tight", 20.0)] {
            run(
                &mut s,
                "curve",
                json!({"through": ring(r), "closed": true, "name": "ring"}),
            );
            let args = json!({"kind": "extrude", "curves": ["ring"], "to": 40, "name": name});
            run(&mut s, "surface", args);
            run(&mut s, "delete", json!({"body": "ring"}));
        }
        // out over the bottom border, which is one closed spline
        flat(&mut s, "steep", [-20.0, 20.0]);
        for keep in ["ahead", "behind"] {
            let said = run(
                &mut s,
                "trim",
                json!({"body": "wide", "by": "steep", "keep": keep}),
            );
            assert!(said.contains("open surface"), "{said}");
        }
        // clear of it: that border stays the one edge it was
        flat(&mut s, "level", [14.0, 18.0]);
        flat(&mut s, "lid", [28.0, 30.0]);
        let args = json!({"body": "wide", "by": "level", "keep": "behind", "name": "wall"});
        let said = run(&mut s, "trim", args.clone());
        assert!(said.contains("open surface"), "{said}");
        let edges = |s: &mut Session, name: &str| -> Vec<Value> {
            serde_json::from_str(&run(s, "edges", json!({"body": name}))).unwrap()
        };
        let mut low = edges(&mut s, "wall");
        if low.iter().all(|e| e["middle"][2] != json!(0.0)) {
            // (the plane faces the other way)
            run(&mut s, "delete", json!({"body": "wall"}));
            let args = json!({"body": "wide", "by": "level", "keep": "ahead", "name": "wall"});
            run(&mut s, "trim", args);
            low = edges(&mut s, "wall");
        }
        let bottom = low.iter().filter(|e| e["middle"][2] == json!(0.0)).count();
        assert_eq!(bottom, 1, "{low:?}");
        let mut cap = Vec::new();
        for keep in ["ahead", "behind"] {
            let args = json!({"body": "lid", "by": "tight", "keep": keep, "name": "cap"});
            run(&mut s, "trim", args);
            cap = edges(&mut s, "cap");
            if cap
                .iter()
                .all(|e| e["middle"][1].as_f64().unwrap().abs() < 30.0)
            {
                break;
            }
            run(&mut s, "delete", json!({"body": "cap"}));
        }
        let top = low.iter().find(|e| e["middle"][2].as_f64().unwrap() > 1.0);
        let args = json!({"a": {"body": "cap", "edge": cap[0]["index"]},
            "b": {"body": "wall", "edge": top.unwrap()["index"]}, "name": "round"});
        let said = run(&mut s, "blend", args);
        assert!(said.contains("2 faces"), "{said}");
        let args = json!({"bodies": ["cap", "round", "wall"], "tolerance": 0.01,
            "holes": 500, "name": "whole"});
        let said = run(&mut s, "knit", args);
        assert!(
            said.contains("volume") && said.contains("0 free edges"),
            "{said}"
        );
        let said = run(&mut s, "joins", json!({"body": "whole", "angle": 30}));
        let joins: Vec<Value> = serde_json::from_str(&said).unwrap();
        assert!(joins.len() >= 6, "{said}");
        for j in &joins {
            assert!(j["reached"] == "G2" || j["reached"] == "G3", "{j}");
        }
        // the work is done once: a body that cannot be made leaves none behind
        let n = s.bodies.len();
        let said = run(&mut s, "trim", json!({"body": "cap", "by": "wall"}));
        assert!(said.starts_with("error: trim failed"), "{said}");
        assert_eq!(s.bodies.len(), n);
    }

    #[test]
    fn an_equation_curve_follows_the_parameters_and_leads_a_sweep() {
        let mut s = Session::default();
        run(&mut s, "parameters", json!({"set": {"r": 10, "h": 30}}));
        let helix = json!({"radius": "r", "angle": "360*turns*t", "z": "h*t",
            "values": {"turns": "h / 10"}});
        run(&mut s, "curve", json!({"equation": helix, "name": "helix"}));
        let long = |s: &Session| {
            let b = s.bodies.iter().find(|b| b.name == "helix").unwrap();
            nurbix_brep::wire::length(&b.geom.part().unwrap().wires)
        };
        let of = |r: f64, turns: f64, h: f64| (std::f64::consts::TAU * r * turns).hypot(h);
        assert!((long(&s) - of(10.0, 3.0, 30.0)).abs() < 1e-3);
        run(&mut s, "parameters", json!({"set": {"r": 12, "h": 20}}));
        assert!((long(&s) - of(12.0, 2.0, 20.0)).abs() < 1e-3);
        // a wire of a round section wound along it
        let section = json!({"profile": {"circle": 1}, "at": [12, 0, 0], "plane": "xz"});
        let args = json!({"section": section, "path": ["helix"], "name": "spring"});
        run(&mut s, "sweep", args);
        let spring = s.bodies.iter().find(|b| b.name == "spring").unwrap();
        let volume = s.cache.get(spring.id).unwrap().volume;
        let want = std::f64::consts::PI * of(12.0, 2.0, 20.0);
        assert!((volume / want - 1.0).abs() < 0.02, "{volume} {want}");
        let bad = |s: &mut Session, e: Value| {
            let (said, wrong) = crate::mcp::tests::tool(s, "curve", json!({"equation": e}));
            assert!(wrong, "{said}");
            said
        };
        let said = bad(&mut s, json!({"x": "t", "y": "k*t"}));
        assert!(said.contains("no parameter 'k'"), "{said}");
        assert!(bad(&mut s, json!({"x": "t"})).contains("formula 'y'"));
    }

    #[test]
    fn surfaces_are_cut_by_each_other_and_by_curves() {
        let mut s = Session::default();
        let line = |s: &mut Session, name: &str, pts: Value| {
            run(s, "curve", json!({"through": pts, "name": name}));
        };
        line(&mut s, "a", json!([[0, 0, 0], [20, 0, 0]]));
        line(&mut s, "b", json!([[5, 0, -5], [5, 10, -5]]));
        let sheet = |s: &mut Session, of: &str, dir: Value, name: &str| {
            let args = json!({"kind": "extrude", "curves": [of], "direction": dir, "to": 10, "name": name});
            run(s, "surface", args)
        };
        sheet(&mut s, "a", json!([0, 1, 0]), "floor");
        sheet(&mut s, "b", json!([0, 0, 1]), "wall");
        let mut left = 0.0;
        for keep in ["ahead", "behind"] {
            let args = json!({"body": "floor", "by": "wall", "keep": keep, "name": keep});
            let said = run(&mut s, "trim", args);
            let area = said.split("area ").nth(1).and_then(|a| a.split(' ').next());
            left += area.expect(&said).parse::<f64>().expect(&said);
        }
        assert!((left - 200.0).abs() < 1e-6, "{left}");
        let args = json!({"body": "floor", "by": "wall", "join": "behind", "name": "step"});
        let said = run(&mut s, "trim", args);
        assert!(said.starts_with("step: 2 faces"), "{said}");
        // by a curve laid on it
        line(&mut s, "c", json!([[-5, 2, 9], [10, 6, 9], [25, 3, 9]]));
        let args =
            json!({"project": "c", "onto": "floor", "direction": [0, 0, -1], "name": "laid"});
        run(&mut s, "curve", args);
        let said = run(
            &mut s,
            "trim",
            json!({"body": "floor", "by": "laid", "name": "cut"}),
        );
        assert!(said.starts_with("cut: 1 faces"), "{said}");
        let args = json!({"body": "floor", "by": "a", "name": "none"});
        assert!(run(&mut s, "trim", args).starts_with("error"));
    }

    #[test]
    fn a_lid_is_shaped_by_its_control_points() {
        let mut s = Session::default();
        run(
            &mut s,
            "create",
            json!({"shape": "box", "size": [40, 40, 10], "name": "block"}),
        );
        let part = s.bodies[0].geom.part().unwrap();
        let up = |f: &nurbix_brep::Face| f.loops[0].coedges.iter().all(|c| c.edge.start.z > 9.9);
        let lid = part.faces.iter().position(up).unwrap();
        let listed = run(
            &mut s,
            "shape",
            json!({"body": "block", "face": lid, "points": [9, 9]}),
        );
        assert!(
            listed.starts_with("9 x 9 control points") && listed.contains(" held"),
            "{listed}"
        );
        let volume = |s: &Session| s.cache.get(s.bodies[0].id).unwrap().measures().volume;
        let args = json!({"body": "block", "face": lid, "points": [9, 9], "mirror": "x",
            "moves": [{"at": [20, 20, 10], "by": [0, 0, 6], "reach": 18}]});
        let said = run(&mut s, "shape", args);
        assert!(
            said.contains("9 x 9 control points, the surface moved"),
            "{said}"
        );
        let first = volume(&s);
        assert!(first > 16500.0, "{first}");
        // once more on the same step
        let more = json!({"body": "block", "face": lid,
            "moves": [{"point": [4, 4], "by": [0, 0, 2]}]});
        run(&mut s, "shape", more);
        assert!(volume(&s) > first);
        let Geometry::FaceEdit { base, .. } = &s.bodies[0].geom else {
            panic!()
        };
        assert!(!matches!(base.geom, Geometry::FaceEdit { .. }));
    }

    #[test]
    fn loose_sheets_are_sewn_and_healed() {
        let mut s = Session::default();
        let mut names = Vec::new();
        // the walls of a box, each a hundredth out of place, and no lid
        for (i, (a, b)) in [
            ([0, 0], [20, 0]),
            ([20, 0], [20, 20]),
            ([20, 20], [0, 20]),
            ([0, 20], [0, 0]),
        ]
        .into_iter()
        .enumerate()
        {
            let d = 0.01 * i as f64;
            let at = |p: [i32; 2]| json!([p[0] as f64 + d, p[1] as f64 - d, 0]);
            let (line, wall) = (format!("line{i}"), format!("wall{i}"));
            run(
                &mut s,
                "curve",
                json!({"through": [at(a), at(b)], "name": line}),
            );
            run(
                &mut s,
                "surface",
                json!({"kind": "extrude", "curves": [line],
                "direction": [0, 0, 1], "to": 10, "name": wall}),
            );
            names.push(wall);
        }
        let args = json!({"bodies": names, "tolerance": 0.1, "holes": 90, "name": "box"});
        let said = run(&mut s, "knit", args);
        assert!(
            said.starts_with("box: 6 faces, volume") && said.contains("; 0 free edges"),
            "{said}"
        );
        assert!(said.contains("2 holes closed"), "{said}");
        let now = said.split("now ").nth(1).and_then(|t| t.split(' ').next());
        assert!(now.unwrap().parse::<f64>().unwrap() < 1e-4, "{said}");
        let args = json!({"bodies": names, "tolerance": 0.1, "heal": false, "name": "tube"});
        let said = run(&mut s, "knit", args);
        assert!(said.starts_with("tube: 4 faces, open surface"), "{said}");
    }

    #[test]
    fn a_section_is_swept_by_laws() {
        let mut s = Session::default();
        let points = [[0, 0, 0], [0, 0, 15], [0, 0, 30]];
        run(&mut s, "curve", json!({"through": points, "name": "way"}));
        let args = json!({"section": {"profile": {"circle": 5}}, "path": ["way"],
            "size": {"linear": [1, 2]}, "name": "horn"});
        let said = run(&mut s, "sweep", args);
        assert!(said.starts_with("horn: 3 faces, volume 54"), "{said}");
        let args = json!({"section": {"profile": {"circle": 5}}, "path": ["way"],
            "turn": {"formula": "360 * t"}});
        let said = run(&mut s, "sweep", args);
        assert!(said.starts_with("error"), "{said}");
        // along edges of a body: round the rim of a cylinder
        run(
            &mut s,
            "create",
            json!({"shape": "cylinder", "size": [20, 10], "name": "can"}),
        );
        let list: Value =
            serde_json::from_str(&run(&mut s, "edges", json!({"body": "can"}))).unwrap();
        let rim = list
            .as_array()
            .unwrap()
            .iter()
            .find(|e| e["kind"] == "circle" && e["start"][2].as_f64() == Some(10.0));
        let rim = rim.unwrap();
        let start = &rim["start"];
        let args = json!({"section": {"profile": {"circle": 2}, "at": start, "plane": "xz"},
            "path": {"body": "can", "edges": [rim["index"]]}, "name": "bead"});
        let said = run(&mut s, "sweep", args);
        assert!(said.starts_with("bead: 2 faces, volume"), "{said}");
    }

    #[test]
    fn surfaces_are_blended_and_their_joins_measured() {
        let mut s = Session::default();
        // two walls, one leaning, a blend over from top edge to top edge
        for (name, x) in [("left", 0.0), ("right", 30.0)] {
            let points = [[x, 0.0, 0.0], [x + 2.0, 20.0, 0.0], [x, 40.0, 0.0]];
            run(&mut s, "curve", json!({"through": points, "name": "foot"}));
            let up = json!({"kind": "extrude", "curves": ["foot"], "direction": [0.1 * x, 0, 10],
                "to": 10, "name": name});
            let said = run(&mut s, "surface", up);
            assert!(said.contains("open surface"), "{said}");
            run(&mut s, "delete", json!({"body": "foot"}));
        }
        let top = |s: &mut Session, body: &str| {
            let list: Value =
                serde_json::from_str(&run(s, "edges", json!({"body": body}))).unwrap();
            let high =
                |e: &&Value| e["start"][2].as_f64() > Some(9.0) && e["end"][2].as_f64() > Some(9.0);
            let e = list.as_array().unwrap().iter().find(high).unwrap();
            e["index"].as_u64().unwrap()
        };
        let (a, b) = (top(&mut s, "left"), top(&mut s, "right"));
        let args = json!({"a": {"body": "left", "edge": a, "continuity": 3},
            "b": {"body": "right", "edge": b, "continuity": 1}, "name": "over"});
        let said = run(&mut s, "blend", args);
        assert!(said.starts_with("over: 1 faces, open surface"), "{said}");
        // measured again as two bodies side by side
        let list: Value =
            serde_json::from_str(&run(&mut s, "edges", json!({"body": "over"}))).unwrap();
        let mut reached = Vec::new();
        for (body, e) in [("left", a), ("right", b)] {
            for k in 0..list.as_array().unwrap().len() {
                let args =
                    json!({"a": {"body": body, "edge": e}, "b": {"body": "over", "edge": k}});
                let said = run(&mut s, "joins", args);
                if let Ok(v) = serde_json::from_str::<Value>(&said) {
                    if v["gap"].as_f64() < Some(1e-4) {
                        reached.push(v["reached"].as_str().unwrap().to_string());
                    }
                }
            }
        }
        assert_eq!(reached, ["G3", "G1"]);
        run(
            &mut s,
            "create",
            json!({"shape": "box", "size": [20, 20, 20], "name": "block"}),
        );
        run(
            &mut s,
            "fillet",
            json!({"body": "block", "radius": 3, "edges": [0]}),
        );
        let said = run(&mut s, "joins", json!({"body": "block"}));
        assert_eq!(said.matches("\"reached\":\"G1\"").count(), 2, "{said}");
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
        // (the faces' own size: the triangles shown end a few hundredths short of it)
        let size = "[-14.0, -10.0, 0.0] to [14.0, 10.0, 30.0]";
        assert!(said.contains(size), "{said}");
        let off = said
            .split("at the most ")
            .nth(1)
            .and_then(|t| t.split(' ').next());
        assert!(off.unwrap().parse::<f64>().unwrap() < 1e-4, "{said}");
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

    #[test]
    fn a_closed_curve_by_a_formula_is_extruded_to_a_solid() {
        let mut s = Session::default();
        let cam = json!({"equation": {"radius": "r + lift*((1 + cos(360*t))/2)^3",
            "angle": "360*t", "z": "0", "values": {"r": 20, "lift": 12}}, "name": "cam"});
        let said = run(&mut s, "curve", cam);
        assert!(!said.starts_with("error"), "{said}");
        let args =
            json!({"kind": "extrude", "curves": ["cam"], "to": 8, "solid": true, "name": "disc"});
        let said = run(&mut s, "surface", args);
        assert!(!said.starts_with("error"), "{said}");
        let m: Value =
            serde_json::from_str(&run(&mut s, "measure", json!({"body": "disc"}))).unwrap();
        assert_eq!(m["closed"], true);
        // half the integral of the radius squared: the means of c^3 and c^6, c = cos²(180° t)
        let (r, lift) = (20.0f64, 12.0f64);
        let square = r * r + 2.0 * r * lift * 5.0 / 16.0 + lift * lift * 231.0 / 1024.0;
        let want = std::f64::consts::PI * square * 8.0;
        let got = m["volume"].as_f64().unwrap();
        assert!((got - want).abs() < 1e-5 * want, "{got} {want}");
        // an open one encloses nothing
        let arc = json!({"equation": {"x": "10*t", "y": "t^2", "z": "0"}, "name": "arc"});
        run(&mut s, "curve", arc);
        let args = json!({"kind": "extrude", "curves": ["arc"], "to": 8, "solid": true});
        let said = run(&mut s, "surface", args);
        assert!(said.contains("only closed curves"), "{said}");
    }
}
