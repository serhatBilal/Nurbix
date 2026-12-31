//! The MCP tools that model a body step by step: what each makes stays a step of the body's
//! history, its values open to change and to go by the project's parameters (tool `steps`).

use crate::doc::Binding;
use crate::hole::{Fit, HoleKind, HoleSpec, SIZES};
use crate::mcp::{indices, string, text, vec3, Session};
use crate::model::{Geometry, Operand, PlaneRef};
use crate::params;
use crate::sketch::{SketchData, SketchOp, SketchPlane};
use nurbix_brep::{EdgeRef, Part, Xform};
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;
use nurbix_solver::{Constraint as K, Geo, Pt, Sketch};
use serde_json::{json, Value};
use std::sync::Arc;

pub(crate) fn tools() -> Vec<Value> {
    let amount = crate::mcp::amount_schema();
    let place = json!({"type": "array", "items": {"type": "integer"}});
    vec![
        json!({"name": "steps", "description": "The history of a body: its steps in order, each with its values (also the dimensions of its sketch, `dimension 0` and on) and the place `at` of each. `set`: values changed, to a number or to an expression over the project's parameters, which it then goes by; `remove`: a step taken out (its number), the later ones made again without it.",
        "inputSchema": {"type": "object", "properties": {
            "body": {"type": "string"},
            "set": {"type": "array", "items": {"type": "object", "properties": {
                "at": place, "field": {"type": "string"}, "value": amount},
                "required": ["field", "value"]}},
            "remove": {"type": "integer", "minimum": 1}}, "required": ["body"]}}),
    ]
}

/// A value as an argument gives it, with the expression it goes by when it is one.
#[derive(Clone, Debug)]
pub(crate) struct Amount {
    pub v: f64,
    pub expr: Option<String>,
}

impl Amount {
    fn plain(v: f64) -> Amount {
        Amount { v, expr: None }
    }

    /// Another value worked out from this one: `f` of it, `text` with `@` for its expression.
    fn made(&self, f: impl Fn(f64) -> f64, text: &str) -> Amount {
        let expr = self.expr.as_ref();
        Amount {
            v: f(self.v),
            expr: expr.map(|e| text.replace('@', &format!("({e})"))),
        }
    }
}

/// The values of a step that go by expressions: where, which, by what.
pub(crate) type Bound = Vec<(Vec<u32>, String, Option<String>)>;

/// A profile being drawn as a sketch with the dimensions it was given by.
struct Drawing {
    sk: Sketch,
    origin: Option<Pt>,
}

impl Drawing {
    fn dim(&mut self, k: K, by: &Amount) {
        let i = self.sk.add_constraint(k);
        self.sk.set_expr(i, by.expr.clone());
    }

    /// `p` held at `at`, measured from the origin where that goes by an expression.
    fn hold(&mut self, p: Pt, at: &[Amount; 2]) {
        if at.iter().all(|a| a.expr.is_none()) {
            self.sk.add_constraint(K::Fixed(p, [at[0].v, at[1].v]));
            return;
        }
        let o = match self.origin {
            Some(o) => o,
            None => {
                let o = self.sk.add_point(0.0, 0.0);
                self.sk.add_constraint(K::Fixed(o, [0.0, 0.0]));
                *self.origin.insert(o)
            }
        };
        self.dim(K::HorizontalDistance(o, p, at[0].v), &at[0]);
        self.dim(K::VerticalDistance(o, p, at[1].v), &at[1]);
    }

    /// The middle between `a` and `b` held at `at`.
    fn hold_middle(&mut self, a: Pt, b: Pt, at: &[Amount; 2]) {
        let l = self.sk.add_line(a, b);
        self.sk.set_construction(Geo::Line(l), true);
        let c = self.sk.add_point(at[0].v, at[1].v);
        self.sk.add_constraint(K::Midpoint(c, l));
        self.hold(c, at);
    }

    fn rectangle(&mut self, w: &Amount, h: &Amount, centre: Option<&[Amount; 2]>) {
        let o = centre.map_or([0.0; 2], |c| [c[0].v - w.v / 2.0, c[1].v - h.v / 2.0]);
        let corners = [[0.0, 0.0], [w.v, 0.0], [w.v, h.v], [0.0, h.v]];
        let p = corners.map(|c| self.sk.add_point(o[0] + c[0], o[1] + c[1]));
        for k in 0..4 {
            self.sk.add_line(p[k], p[(k + 1) % 4]);
        }
        self.sk.add_constraint(K::Horizontal(p[0], p[1]));
        self.sk.add_constraint(K::Vertical(p[1], p[2]));
        self.sk.add_constraint(K::Horizontal(p[3], p[2]));
        self.sk.add_constraint(K::Vertical(p[0], p[3]));
        self.dim(K::HorizontalDistance(p[0], p[1], w.v), w);
        self.dim(K::VerticalDistance(p[1], p[2], h.v), h);
        match centre {
            Some(c) => self.hold_middle(p[0], p[2], c),
            None => self.hold(p[0], &[Amount::plain(0.0), Amount::plain(0.0)]),
        }
    }

    fn rounded(&mut self, w: &Amount, h: &Amount, r: &Amount, centre: Option<&[Amount; 2]>) {
        let o = centre.map_or([0.0; 2], |c| [c[0].v - w.v / 2.0, c[1].v - h.v / 2.0]);
        let mut at = |x: f64, y: f64| self.sk.add_point(o[0] + x, o[1] + y);
        let (w_, h_, r_) = (w.v, h.v, r.v);
        // the ends of the sides, counter-clockwise from the bottom one's left
        let p = [
            at(r_, 0.0),
            at(w_ - r_, 0.0),
            at(w_, r_),
            at(w_, h_ - r_),
            at(w_ - r_, h_),
            at(r_, h_),
            at(0.0, h_ - r_),
            at(0.0, r_),
        ];
        let c = [
            at(w_ - r_, r_),
            at(w_ - r_, h_ - r_),
            at(r_, h_ - r_),
            at(r_, r_),
        ];
        let sides = [0, 1, 2, 3].map(|k| self.sk.add_line(p[2 * k], p[2 * k + 1]));
        for k in 0..4 {
            let arc = self.sk.add_arc(c[k], p[2 * k + 1], p[(2 * k + 2) % 8]);
            self.sk.add_constraint(K::TangentArcLine(sides[k], arc));
            self.sk
                .add_constraint(K::TangentArcLine(sides[(k + 1) % 4], arc));
            self.dim(K::ArcRadius(arc, r_), r);
        }
        self.sk.add_constraint(K::Horizontal(p[0], p[1]));
        self.sk.add_constraint(K::Vertical(p[2], p[3]));
        self.sk.add_constraint(K::Horizontal(p[4], p[5]));
        self.sk.add_constraint(K::Vertical(p[6], p[7]));
        self.dim(K::HorizontalDistance(p[7], p[2], w_), w);
        self.dim(K::VerticalDistance(p[1], p[4], h_), h);
        match centre {
            Some(at) => self.hold_middle(c[3], c[1], at),
            None => self.hold(c[3], &[r.clone(), r.clone()]),
        }
    }

    fn circle(&mut self, r: &Amount, centre: Option<&[Amount; 2]>) {
        let zero = [Amount::plain(0.0), Amount::plain(0.0)];
        let at = centre.unwrap_or(&zero);
        let c = self.sk.add_point(at[0].v, at[1].v);
        let ring = self.sk.add_circle(c, r.v);
        self.dim(K::Radius(ring, r.v), r);
        self.hold(c, at);
    }

    fn regular(&mut self, n: usize, r: &Amount, centre: Option<&[Amount; 2]>) {
        let zero = [Amount::plain(0.0), Amount::plain(0.0)];
        let at = centre.unwrap_or(&zero);
        let c = self.sk.add_point(at[0].v, at[1].v);
        let ring = self.sk.add_circle(c, r.v);
        self.sk.set_construction(Geo::Circle(ring), true);
        self.dim(K::Radius(ring, r.v), r);
        self.hold(c, at);
        let p: Vec<Pt> = (0..n)
            .map(|k| {
                let t = std::f64::consts::TAU * k as f64 / n as f64;
                self.sk
                    .add_point(at[0].v + r.v * t.cos(), at[1].v + r.v * t.sin())
            })
            .collect();
        let sides: Vec<_> = (0..n)
            .map(|k| self.sk.add_line(p[k], p[(k + 1) % n]))
            .collect();
        for q in &p {
            self.sk.add_constraint(K::PointOnCircle(*q, ring));
        }
        for s in &sides[1..] {
            self.sk.add_constraint(K::EqualLength(sides[0], *s));
        }
        self.sk.add_constraint(K::Horizontal(c, p[0]));
    }

    fn slot(&mut self, l: &Amount, w: &Amount, centre: Option<&[Amount; 2]>) -> Result<(), String> {
        let h = w.v / 2.0;
        let o = centre.map_or([0.0; 2], |c| [c[0].v - l.v / 2.0, c[1].v - h]);
        let points = self.sk.num_points();
        let first = self.sk.constraints().len();
        let (a, b) = ([o[0] + h, o[1] + h], [o[0] + l.v - h, o[1] + h]);
        crate::sketch::add_slot(&mut self.sk, a, b, h)?;
        // (its first two points are the caps' centres; its first three constraints the distance
        // between them and the caps' radii)
        let (a, b) = (Pt(points), Pt(points + 1));
        let apart = match (&l.expr, &w.expr) {
            (None, None) => None,
            _ => {
                let say = |a: &Amount| a.expr.clone().unwrap_or(crate::expr::show(a.v));
                Some(format!("({}) - ({})", say(l), say(w)))
            }
        };
        let half = w.made(|w| w / 2.0, "@ / 2");
        self.sk.set_expr(first, apart);
        self.sk.set_expr(first + 1, half.expr.clone());
        self.sk.set_expr(first + 2, half.expr.clone());
        self.sk.add_constraint(K::Horizontal(a, b));
        match centre {
            Some(c) => self.hold_middle(a, b, c),
            None => self.hold(a, &[half.clone(), half]),
        }
        Ok(())
    }

    /// `via`: the point a round side after each corner goes through.
    fn polygon(&mut self, at: &[[Amount; 2]], via: &[Option<[Amount; 2]>]) {
        let n = at.len();
        let p: Vec<Pt> = at
            .iter()
            .map(|a| self.sk.add_point(a[0].v, a[1].v))
            .collect();
        let to = |a: &[Amount; 2]| [a[0].v, a[1].v];
        for (a, round) in via.iter().enumerate() {
            let b = (a + 1) % n;
            match round
                .as_ref()
                .and_then(|m| crate::mcp::round_through(to(&at[a]), to(m), to(&at[b])))
            {
                Some((c, turn)) => {
                    let c = self.sk.add_point(c[0], c[1]);
                    // (an arc runs counter-clockwise from its first end)
                    let (from, on) = if turn { (a, b) } else { (b, a) };
                    self.sk.add_arc(c, p[from], p[on]);
                }
                None => {
                    self.sk.add_line(p[a], p[b]);
                }
            }
        }
        // points that go by expressions leave the others where they are
        if at.iter().flatten().any(|a| a.expr.is_some()) {
            for (p, a) in p.iter().zip(at) {
                self.hold(*p, a);
            }
            return;
        }
        for (k, _) in via.iter().enumerate().filter(|(_, v)| v.is_none()) {
            let (a, b) = (&at[k], &at[(k + 1) % n]);
            if a[1].v == b[1].v {
                self.sk.add_constraint(K::Horizontal(p[k], p[(k + 1) % n]));
            } else if a[0].v == b[0].v {
                self.sk.add_constraint(K::Vertical(p[k], p[(k + 1) % n]));
            }
        }
    }
}

/// How a body's place in the answer reads: `[2, 0]`.
fn placed(at: &[u32]) -> String {
    format!("{at:?}")
}

/// What a sketch's dimension measures and its value; none for the other constraints.
fn dimension(sk: &Sketch, i: usize) -> Option<(&'static str, f64)> {
    if !sk.is_dimension(i) || sk.is_reference(i) {
        return None;
    }
    Some(match sk.constraints()[i] {
        K::Distance(_, _, d) => ("distance", d),
        K::HorizontalDistance(_, _, d) => ("horizontal distance", d),
        K::VerticalDistance(_, _, d) => ("vertical distance", d),
        K::PointLineDistance(_, _, d) => ("distance from a line", d),
        K::Radius(_, r) | K::ArcRadius(_, r) => ("radius", r),
        K::ArcLength(_, l) => ("length of an arc", l),
        K::Angle(_, _, a) => ("angle (°)", a.to_degrees()),
        _ => return None,
    })
}

impl Session {
    /// The value an argument gives: a number, or an expression over the parameters.
    pub(crate) fn amount(&self, v: Option<&Value>, what: &str) -> Result<Amount, String> {
        let bad = || format!("'{what}' must be a number or an expression");
        match v {
            Some(Value::String(e)) => {
                let e = e.trim();
                let vars = crate::expr::eval_table(&self.settings.effective_parameters());
                let vars = vars.map_err(|(k, e)| format!("parameter {}: {e}", k + 1))?;
                let v = crate::expr::eval(e, &vars).map_err(|why| format!("'{what}': {why}"))?;
                if !v.is_finite() {
                    return Err(bad());
                }
                Ok(Amount {
                    v,
                    expr: e.parse::<f64>().is_err().then(|| e.to_string()),
                })
            }
            Some(v) => v
                .as_f64()
                .filter(|v| v.is_finite())
                .map(Amount::plain)
                .ok_or_else(bad),
            None => Err(bad()),
        }
    }

    fn amounts(&self, v: &Value, what: &str) -> Result<Vec<Amount>, String> {
        let all = v
            .as_array()
            .ok_or_else(|| format!("'{what}' must be a list"))?;
        all.iter().map(|x| self.amount(Some(x), what)).collect()
    }

    /// `v` with its expressions worked out.
    fn worked_out(&self, v: &Value) -> Result<Value, String> {
        Ok(match v {
            Value::String(_) => json!(self.amount(Some(v), "profile")?.v),
            Value::Array(a) => {
                let all: Result<Vec<Value>, String> =
                    a.iter().map(|x| self.worked_out(x)).collect();
                Value::Array(all?)
            }
            Value::Object(o) => {
                let mut out = serde_json::Map::new();
                for (k, x) in o {
                    out.insert(k.clone(), self.worked_out(x)?);
                }
                Value::Object(out)
            }
            _ => v.clone(),
        })
    }

    fn draw(&self, v: &Value, on: &mut Drawing) -> Result<(), String> {
        let centre = match v.get("center").filter(|c| !c.is_null()) {
            Some(c) => <[Amount; 2]>::try_from(self.amounts(c, "center")?).ok(),
            None => None,
        };
        let c = centre.as_ref();
        let of = |key: &str| v.get(key).map(|x| self.amounts(x, key)).transpose();
        if let Some([w, h]) = of("rectangle")?.as_deref() {
            on.rectangle(w, h, c);
        } else if let Some([w, h, r]) = of("rounded_rectangle")?.as_deref() {
            on.rounded(w, h, r, c);
        } else if let Some(r) = v.get("circle") {
            on.circle(&self.amount(Some(r), "circle")?, c);
        } else if let Some([n, r]) = of("regular")?.as_deref() {
            on.regular(n.v as usize, r, c);
        } else if let Some([l, w]) = of("slot")?.as_deref() {
            on.slot(l, w, c)?;
        } else if let Some(points) = v.get("polygon").and_then(Value::as_array) {
            let read = |p: &Value| <[Amount; 2]>::try_from(self.amounts(p, "polygon").ok()?).ok();
            let same = |a: &[Amount; 2], b: &[Amount; 2]| a[0].v == b[0].v && a[1].v == b[1].v;
            let (at, via) = crate::mcp::corners(points, &read, &same)?;
            on.polygon(&at, &via);
        }
        Ok(())
    }

    /// The profile an argument gives as a sketch, its sizes dimensions of it.
    pub(crate) fn sketched(&self, v: &Value) -> Result<Sketch, String> {
        // (judged as numbers first)
        let plain = crate::mcp::profile(&self.worked_out(v)?)?;
        let mut on = Drawing {
            sk: Sketch::new(),
            origin: None,
        };
        self.draw(v, &mut on)?;
        let holes = v.get("holes").and_then(Value::as_array);
        for h in holes.into_iter().flatten() {
            self.draw(h, &mut on)?;
        }
        let (made, open) = nurbix_brep::sketch2d::profiles(&on.sk);
        if made.len() != 1 || open > 0 || made[0].holes.len() != plain.holes.len() {
            return Err(
                "the holes of a profile lie inside its outline, clear of one another".into(),
            );
        }
        Ok(on.sk)
    }

    /// `geom` in place of body `i`, `bound` of its values going by expressions.
    pub(crate) fn change(
        &mut self,
        i: usize,
        geom: Geometry,
        bound: Bound,
    ) -> Result<Value, String> {
        self.next_id += 1;
        let b = &mut self.bodies[i];
        b.geom = geom;
        b.rev = self.next_id;
        b.tail = Default::default();
        let id = b.id;
        self.pmi.remove(&id);
        self.bind_all(id, bound);
        self.refresh();
        let i = self.bodies.iter().position(|b| b.id == id);
        let i = i.ok_or("the body is gone")?;
        if let Some(e) = self.cache.get(id).and_then(|c| c.error.clone()) {
            return Err(e);
        }
        let mut said = self.summary_at(i, &self.label(i));
        let alike = crate::assembly::alike(&self.bodies, id).len();
        if alike > 1 {
            said += &format!("\nchanged in all {alike} components of its part");
        }
        Ok(text(said))
    }

    pub(crate) fn bind_all(&mut self, body: u64, bound: Bound) {
        for (at, field, expr) in bound {
            let same = |x: &Binding| x.body == body && x.at == at && x.field == field;
            self.settings.bindings.retain(|x| !same(x));
            if let Some(expr) = expr {
                self.settings.bindings.push(Binding {
                    body,
                    at,
                    field,
                    expr,
                });
            }
        }
    }

    /// Body `i`'s geometry for a step to go on. None for a body scaled where it stands, whose
    /// steps would be measured in another size: it is made a fixed shape.
    pub(crate) fn under(&self, i: usize) -> Option<Arc<Operand>> {
        let b = &self.bodies[i];
        ((b.world_xform().s - 1.0).abs() < 1e-12).then(|| {
            Arc::new(Operand {
                geom: b.geom.clone(),
                xf: Xform::IDENTITY,
            })
        })
    }

    /// The new body `geom` makes, placed by `xf`.
    fn made(
        &mut self,
        args: &Value,
        kind: &str,
        geom: Geometry,
        xf: Xform,
        bound: Bound,
    ) -> Result<Value, String> {
        let want = args.get("name").and_then(Value::as_str).unwrap_or(kind);
        let name = self.push(want, geom, xf, None);
        let id = self.next_id;
        self.bind_all(id, bound);
        self.refresh();
        if let Some(e) = self.cache.get(id).and_then(|c| c.error.clone()) {
            return Err(format!("{kind} failed: {e}"));
        }
        Ok(text(self.summary(&name)))
    }

    pub(crate) fn create(&mut self, args: &Value) -> Result<Value, String> {
        let shape = string(args, "shape")?;
        let size = self.amounts(args.get("size").unwrap_or(&Value::Null), "size")?;
        if size.iter().any(|s| s.v <= 0.0) {
            return Err("sizes must be positive".into());
        }
        let v: Vec<f64> = size.iter().map(|s| s.v).collect();
        let (geom, fields): (Geometry, &[&str]) =
            match (shape, v.as_slice()) {
                ("box", &[sx, sy, sz]) => (
                    Geometry::Box { sx, sy, sz },
                    &["Length X", "Length Y", "Length Z"],
                ),
                ("cylinder", &[r, h]) => (Geometry::Cylinder { r, h }, &["Radius", "Height"]),
                ("cone", &[r, h]) => (Geometry::Cone { r, h }, &["Radius", "Height"]),
                ("sphere", &[r]) => (Geometry::Sphere { r }, &["Radius"]),
                ("torus", &[major, minor]) if major > minor => (
                    Geometry::Torus { major, minor },
                    &["Major radius", "Minor radius"],
                ),
                _ => return Err(
                    "sizes: box [x, y, z], cylinder [r, h], cone [r, h], sphere [r], torus [R, r] \
                     (R > r)"
                        .into(),
                ),
            };
        let bound = fields
            .iter()
            .zip(size)
            .map(|(f, s)| (vec![0], f.to_string(), s.expr))
            .collect();
        let at = vec3(args.get("at"), "at")?.unwrap_or(Vec3::ZERO);
        self.made(args, shape, geom, Xform::translation(at), bound)
    }

    /// `extrude` and `revolve`: a profile on a plane made a solid, or added to or cut out of
    /// the body on whose face it is drawn.
    pub(crate) fn sketch_solid(&mut self, args: &Value, revolve: bool) -> Result<Value, String> {
        let sk = self.sketched(args.get("profile").ok_or("'profile' is needed")?)?;
        let on = args.get("on").filter(|v| !v.is_null());
        let used = match on.map(|on| string(on, "op")).transpose()? {
            None => None,
            Some("add") => Some(BoolOp::Union),
            Some("cut") => Some(BoolOp::Subtract),
            Some("split") => Some(BoolOp::Imprint),
            Some(other) => return Err(format!("op '{other}': add, cut or split")),
        };
        let (mut op, field, mut by) = if revolve {
            let axis = match args.get("axis").and_then(Value::as_str).unwrap_or("y") {
                "x" => nurbix_brep::ProfileAxis::X,
                "y" => nurbix_brep::ProfileAxis::Y,
                other => return Err(format!("axis '{other}': x or y")),
            };
            let angle = match args.get("angle") {
                Some(a) => self.amount(Some(a), "angle")?,
                None => Amount::plain(360.0),
            };
            if !(angle.v > 0.0 && angle.v <= 360.0) {
                return Err("the angle is over 0 and at most 360 degrees".into());
            }
            let op = SketchOp::Revolve {
                axis,
                angle: angle.v,
            };
            (op, "Angle (°)", angle)
        } else if used == Some(BoolOp::Imprint) && args.get("depth").is_none_or(Value::is_null) {
            // (the face alone)
            (SketchOp::Curves, "Depth", Amount::plain(0.0))
        } else {
            let depth = self.amount(args.get("depth"), "depth")?;
            if depth.v == 0.0 {
                return Err("the depth must not be 0".into());
            }
            (SketchOp::Extrude { depth: depth.v }, "Depth", depth)
        };
        let kind = if revolve { "revolve" } else { "extrude" };
        let Some(on) = on else {
            let bound = vec![(vec![0], field.to_string(), by.expr)];
            return self.on_plane(args, kind, sk, op, bound);
        };
        // on a face of a body, as a step of it
        let i = self.index(string(on, "body")?)?;
        let used = used.unwrap_or(BoolOp::Union);
        let under = self
            .under(i)
            .ok_or("the body is scaled where it stands: draw on a plane and combine")?;
        let part = under.geom.part().ok_or("the body is not a solid")?;
        let face = on.get("face").and_then(Value::as_u64);
        let face = face.ok_or("'on' needs a face (its number from `faces`)")? as usize;
        let to_body = self.bodies[i].world_xform().inverse();
        let round = part.faces.get(face).filter(|_| !revolve);
        let round = round.filter(|_| crate::seat::plane_of(&part, face).is_none());
        if let Some(on_face) = round {
            // (on a curved face: wrapped round it, about the point of it nearest `at`)
            let at = match vec3(args.get("at"), "at")? {
                Some(p) => to_body.point(p),
                None => nurbix_brep::naming::face_middle(on_face),
            };
            let x = vec3(on.get("x"), "x")?.map(|x| to_body.dir(x));
            let plane = crate::seat::plane_touching(on_face, at, x).ok_or(
                "nothing can be drawn on this face there, or its X direction stands on it",
            )?;
            let mut data = SketchData::new(plane);
            data.sk = sk;
            data.on = crate::seat::on_any(&part, face, at, &Xform::IDENTITY);
            let op = SketchOp::Wrap {
                depth: match used {
                    BoolOp::Imprint => 1.0,
                    _ => by.v,
                },
            };
            if used != BoolOp::Imprint && by.v < 0.0 {
                return Err("the depth is above 0: how far it is raised or sunk".into());
            }
            let tool = Geometry::Sketch {
                data: Arc::new(data),
                op,
            };
            let k = params::line_len(&under.geom) as u32;
            let bound = vec![(vec![k, 0], field.to_string(), by.expr)];
            return self
                .with_tool(i, under, tool, used, bound)
                .map_err(|e| format!("{kind} failed: {e}"));
        }
        let seat = crate::seat::on_face(&part, face, &Xform::IDENTITY);
        let seat = seat.ok_or("the face has to be there and be flat")?;
        let v = |a: [f64; 3]| Vec3::new(a[0], a[1], a[2]);
        let n = v(seat.normal);
        let at = match vec3(args.get("at"), "at")? {
            Some(p) => to_body.point(p),
            None => nurbix_brep::naming::face_middle(&part.faces[face]),
        };
        let at = at - n * (at - v(seat.origin)).dot(n);
        let x = match vec3(on.get("x"), "x")? {
            Some(x) => to_body.dir(x),
            None if n.x.abs() < 0.9 => Vec3::new(1.0, 0.0, 0.0),
            None => Vec3::new(0.0, 1.0, 0.0),
        };
        let x = x - n * x.dot(n);
        if x.length() < 1e-9 {
            return Err("its X direction stands on the face".into());
        }
        let x = x / x.length();
        let mut data = SketchData::new(SketchPlane::Custom {
            origin: [at.x, at.y, at.z],
            normal: [n.x, n.y, n.z],
            x: [x.x, x.y, x.z],
        });
        data.sk = sk;
        data.on = Some(seat);
        // (a cut goes into the material)
        if let (SketchOp::Extrude { depth }, true) = (&mut op, used != BoolOp::Union) {
            by = by.made(|d| -d, "-@");
            *depth = by.v;
        }
        let tool = Geometry::Sketch {
            data: Arc::new(data),
            op,
        };
        let k = params::line_len(&under.geom) as u32;
        let bound = vec![(vec![k, 0], field.to_string(), by.expr)];
        self.with_tool(i, under, tool, used, bound)
            .map_err(|e| format!("{kind} failed: {e}"))
    }

    /// A new body of `sk` drawn on one of the main planes, moved to `at`.
    pub(crate) fn on_plane(
        &mut self,
        args: &Value,
        kind: &str,
        sk: Sketch,
        op: SketchOp,
        bound: Bound,
    ) -> Result<Value, String> {
        let plane = match args.get("plane").and_then(Value::as_str).unwrap_or("xy") {
            "xy" | "XY" => SketchPlane::Xy,
            "xz" | "XZ" => SketchPlane::Xz,
            "yz" | "YZ" => SketchPlane::Yz,
            other => return Err(format!("no plane '{other}' (xy, xz, yz)")),
        };
        let mut data = SketchData::new(plane);
        data.sk = sk;
        let at = vec3(args.get("at"), "at")?.unwrap_or(Vec3::ZERO);
        let geom = Geometry::Sketch {
            data: Arc::new(data),
            op,
        };
        self.made(args, kind, geom, Xform::translation(at), bound)
    }

    /// `tool` added to body `i`, cut out of it or its faces parted by it as its next step; an
    /// error where that changes nothing.
    fn with_tool(
        &mut self,
        i: usize,
        under: Arc<Operand>,
        tool: Geometry,
        op: BoolOp,
        bound: Bound,
    ) -> Result<Value, String> {
        let id = self.bodies[i].id;
        let volume = |s: &Session| s.cache.get(id).map_or(0.0, |c| c.volume);
        let before = volume(self);
        let geom = Geometry::Boolean {
            a: under,
            b: Arc::new(Operand {
                geom: tool,
                xf: Xform::IDENTITY,
            }),
            op,
        };
        let said = self.change(i, geom, bound)?;
        // (faces it does not part are an error already)
        let same = (volume(self) - before).abs() <= 1e-9 * before.abs().max(1.0);
        if same && op != BoolOp::Imprint {
            return Err("it misses the body".into());
        }
        Ok(said)
    }

    pub(crate) fn boolean(&mut self, args: &Value) -> Result<Value, String> {
        let (a, pa) = self.part_of(string(args, "a")?)?;
        let (b, pb) = self.part_of(string(args, "b")?)?;
        if a == b {
            return Err("a and b are the same body".into());
        }
        let op = match string(args, "op")? {
            "union" => BoolOp::Union,
            "subtract" => BoolOp::Subtract,
            "intersect" => BoolOp::Intersect,
            "split" => BoolOp::Imprint,
            other => {
                return Err(format!(
                    "no operation '{other}' (union, subtract, intersect, split)"
                ))
            }
        };
        let keep = args.get("keep").and_then(Value::as_bool).unwrap_or(false);
        let (i, k) = (self.index(&a)?, self.index(&b)?);
        let (ida, idb) = (self.bodies[i].id, self.bodies[k].id);
        // a sketch on a face of the first body goes with that face in the result
        let second = crate::derived::joined(&self.bodies[k].geom, ida);
        let second = second.unwrap_or_else(|| self.bodies[k].geom.clone());
        let place = params::line_len(&self.bodies[i].geom) as u32;
        let to_b = self.bodies[k].world_xform();
        let want = args.get("name").and_then(Value::as_str);
        if keep {
            let geom = Geometry::Boolean {
                a: Arc::new(Operand {
                    geom: self.bodies[i].geom.clone(),
                    xf: self.bodies[i].world_xform(),
                }),
                b: Arc::new(Operand {
                    geom: second,
                    xf: to_b,
                }),
                op,
            };
            let color = self.bodies[i].color;
            let name = self.push(want.unwrap_or(&a), geom, Xform::IDENTITY, Some(color));
            let id = self.next_id;
            params::carry(&mut self.settings.bindings, ida, id, &[]);
            params::carry(&mut self.settings.bindings, idb, id, &[place]);
            self.settings.carry_left_out(ida, id);
            self.refresh();
            if let Some(e) = self.cache.get(id).and_then(|c| c.error.clone()) {
                return Err(e);
            }
            return Ok(text(self.summary(&name)));
        }
        if self.bodies[k].member.is_some() {
            return Err(format!(
                "'{b}' is in a component: give keep: true, or delete it afterwards"
            ));
        }
        let under = self.under(i);
        // in place of a, which may be in a component
        self.bodies.remove(k);
        let at = |s: &Session| s.bodies.iter().position(|x| x.id == ida);
        let i = at(self).ok_or("the body is gone")?;
        if let Some(n) = want {
            let n = match self.bodies[i].member {
                None if self.bodies[i].name != n => self.unique(n),
                _ => n.to_string(),
            };
            self.bodies[i].name = n;
        }
        let Some(under) = under else {
            let out = nurbix_brep::boolean(&pa, &pb, op);
            let out = out.map_err(|e| format!("boolean failed: {e}"))?;
            return self.replace(&self.label(i), nurbix_brep::unify(&out));
        };
        let geom = Geometry::Boolean {
            a: under,
            b: Arc::new(Operand {
                geom: second,
                xf: to_b.then(&self.bodies[i].world_xform().inverse()),
            }),
            op,
        };
        params::carry(&mut self.settings.bindings, idb, ida, &[place]);
        self.settings.bindings.retain(|x| x.body != idb);
        self.change(i, geom, Vec::new())
    }

    /// `fillet` and `chamfer`: all the edges in one step.
    pub(crate) fn round(&mut self, args: &Value, chamfer: bool) -> Result<Value, String> {
        let (body, world) = self.part_of(string(args, "body")?)?;
        let key = if chamfer { "distance" } else { "radius" };
        let size = self.amount(args.get(key), key)?;
        let edges = indices(args, "edges")?;
        let count = world.edges().len();
        if edges.is_empty() {
            return Err("no edges given (numbers from `edges`)".into());
        }
        if let Some(bad) = edges.iter().find(|e| **e >= count) {
            return Err(format!("no edge {bad}: the body has {count} edges"));
        }
        let of =
            |part: &Part| -> Vec<EdgeRef> { edges.iter().map(|e| EdgeRef::of(part, *e)).collect() };
        let kind = if chamfer { "chamfer" } else { "fillet" };
        let other = |key: &str| match args.get(key).filter(|v| chamfer && !v.is_null()) {
            Some(v) => self.amount(Some(v), key).map(Some),
            None => Ok(None),
        };
        let second = match (other("second")?, other("angle")?) {
            (Some(_), Some(_)) => return Err("give `second` or `angle`, not both".into()),
            (Some(w), None) => Some((w, false)),
            (None, angle) => angle.map(|a| (a, true)),
        };
        let bevel = second.as_ref().map(|(v, angle)| crate::model::Bevel {
            second: v.v,
            angle: *angle,
            swap: args.get("swap").and_then(Value::as_bool) == Some(true),
        });
        let how = crate::model::Rounding {
            size: size.v,
            size_end: None,
            chamfer,
            bevel,
            smooth: !chamfer && args.get("smooth").and_then(Value::as_bool) == Some(true),
            chain: true,
        };
        let round = |part: &Part| crate::model::round_edges(part, &of(part), how);
        let i = self.index(&body)?;
        let Some(base) = self.under(i) else {
            let out = round(&world).map_err(|e| format!("{kind} failed: {e}"))?;
            return self.replace(&body, out);
        };
        let part = base.geom.part().ok_or("the body is not a solid")?;
        let mut refs = of(&part);
        let edge = refs.remove(0);
        let k = params::line_len(&base.geom) as u32;
        let geom = Geometry::Fillet {
            base,
            edge,
            size: size.v,
            size_end: None,
            chamfer,
            bevel,
            smooth: how.smooth,
            chain: true,
            more: refs,
        };
        let field = if chamfer { "Distance" } else { "Radius" };
        let mut bound = vec![(vec![k], field.to_string(), size.expr)];
        if let Some((v, angle)) = second {
            let field = if angle {
                "Angle (°)"
            } else {
                "Second distance"
            };
            bound.push((vec![k], field.to_string(), v.expr));
        }
        self.change(i, geom, bound)
    }

    pub(crate) fn shell(&mut self, args: &Value) -> Result<Value, String> {
        let (body, world) = self.part_of(string(args, "body")?)?;
        let open = indices(args, "open")?;
        if let Some(bad) = open.iter().find(|f| **f >= world.faces.len()) {
            return Err(format!(
                "no face {bad}: the body has {} faces",
                world.faces.len()
            ));
        }
        let t = self.amount(args.get("thickness"), "thickness")?;
        let shell = |part: &Part| {
            nurbix_brep::shell_body(part, t.v, &open).map_err(|e| format!("shell failed: {e}"))
        };
        // (a closed shell no better one could be made in place of, its walls measured)
        let told = |made: Result<Value, String>, part: &Part| {
            made.map(|mut said| {
                let all = said["content"].as_array_mut();
                if let Some(all) = all.filter(|_| nurbix_brep::shell_is_uneven(part, t.v, &open)) {
                    let note =
                        "the wall is not of that thickness in every corner: measure it there";
                    all.push(json!({"type": "text", "text": note}));
                }
                said
            })
        };
        let i = self.index(&body)?;
        let base = self.under(i);
        let part = base.as_ref().and_then(|b| b.geom.part());
        // (a face that is not flat has no name to be found by: such a shell is fixed)
        let flat = part.as_ref().and_then(|p| {
            let all = open.iter().map(|f| PlaneRef::of(p, *f));
            all.collect::<Option<Vec<PlaneRef>>>()
        });
        let (Some(base), Some(flat), Some(part)) = (base, flat, part) else {
            let made = shell(&world)?;
            return told(self.replace(&body, made), &world);
        };
        let k = params::line_len(&base.geom) as u32;
        let field = params::round_places(&Geometry::Shell {
            base: base.clone(),
            thickness: t.v,
            open: Vec::new(),
        });
        let field = field.last().map_or("Wall", |x| x.1).to_string();
        let geom = Geometry::Shell {
            base,
            thickness: t.v,
            open: flat,
        };
        let bound = vec![(vec![k], field, t.expr.clone())];
        told(self.change(i, geom, bound), &part)
    }

    pub(crate) fn scale(&mut self, args: &Value) -> Result<Value, String> {
        let (body, world) = self.part_of(string(args, "body")?)?;
        let i = self.index(&body)?;
        let factors = match (args.get("factor"), args.get("factors")) {
            (Some(one), None) => vec![self.amount(Some(one), "factor")?],
            (None, Some(Value::Array(all))) if all.len() == 3 => {
                let each = all.iter().map(|v| self.amount(Some(v), "factors"));
                each.collect::<Result<Vec<_>, _>>()?
            }
            _ => return Err("give `factor`, or `factors` [x, y, z]".into()),
        };
        let place = self.bodies[i].world_xform();
        let about = match vec3(args.get("about"), "about")? {
            Some(p) => p,
            None => {
                let (lo, hi) = world.bounds().ok_or("the body is empty")?;
                (lo + hi) * 0.5
            }
        };
        let base = match self.under(i) {
            Some(base) => base,
            None => return Err("this body is scaled where it stands already".into()),
        };
        let about = place.inverse().point(about);
        let each = factors.len() == 3;
        let by = [0, 1, 2].map(|k| factors[if each { k } else { 0 }].v);
        let edit = crate::model::FaceEdit::Scale {
            about: [about.x, about.y, about.z],
            by,
            each,
        };
        let part = base.geom.part().ok_or("the body is not a solid")?;
        edit.apply(&part)?;
        let k = params::line_len(&base.geom) as u32;
        let names = match each {
            true => ["Factor X", "Factor Y", "Factor Z"],
            false => ["Factor"; 3],
        };
        let bound = (factors.into_iter().zip(names))
            .map(|(f, name)| (vec![k], name.to_string(), f.expr))
            .collect();
        self.change(i, Geometry::FaceEdit { base, edit }, bound)
    }

    pub(crate) fn flex(&mut self, args: &Value) -> Result<Value, String> {
        use crate::flexed::{Flexed, KINDS};
        let i = self.index(string(args, "body")?)?;
        let asked = string(args, "kind")?;
        let kind = (KINDS.into_iter()).find(|k| k.label().eq_ignore_ascii_case(asked));
        let kind = kind.ok_or("kind: bend, twist, taper or stretch")?;
        let amount = self.amount(args.get("amount"), "amount")?;
        let base = self
            .under(i)
            .ok_or("this body is scaled where it stands already")?;
        let part = base.geom.part().ok_or("the body is not a solid")?;
        let (lo, hi) = part.bounds().ok_or("the body is empty")?;
        let size = hi - lo;
        let axes = [
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
        ];
        let along = match vec3(args.get("along"), "along")? {
            Some(d) if d.length() > 0.0 => d * (1.0 / d.length()),
            Some(_) => return Err("'along' needs a direction".into()),
            None => axes.into_iter().fold(axes[2], |a, b| {
                let more = size.dot(b) > size.dot(a) * (1.0 + 1e-9);
                if more {
                    b
                } else {
                    a
                }
            }),
        };
        // across it: towards the thinner of the body's sides
        let towards = match vec3(args.get("towards"), "towards")? {
            Some(d) => d - along * d.dot(along),
            None => {
                let across = axes.map(|a| a - along * a.dot(along));
                let free = across.into_iter().filter(|a| a.length() > 0.5);
                let wide = |a: &Vec3| size.x * a.x.abs() + size.y * a.y.abs() + size.z * a.z.abs();
                free.min_by(|a, b| wide(a).total_cmp(&wide(b)))
                    .unwrap_or(axes[0])
            }
        };
        if towards.length() <= 1e-9 {
            return Err("'towards' must lie across 'along'".into());
        }
        let number = |key: &str| args.get(key).and_then(Value::as_f64);
        let mid = (lo + hi) * 0.5;
        let about = vec3(args.get("about"), "about")?.unwrap_or(mid);
        // from the body's lower end that way
        let half = 0.5 * (size.x * along.x.abs() + size.y * along.y.abs() + size.z * along.z.abs());
        let about = about + along * ((mid - about).dot(along) - half);
        let start = number("start").unwrap_or(0.0);
        let edit = crate::model::FaceEdit::Flex(Flexed {
            kind,
            about: [about.x, about.y, about.z],
            along: [along.x, along.y, along.z],
            towards: [towards.x, towards.y, towards.z],
            start,
            length: number("length").unwrap_or(2.0 * half - start),
            amount: amount.v,
        });
        edit.apply(&part)?;
        let k = params::line_len(&base.geom) as u32;
        let bound = vec![(vec![k], kind.amount().to_string(), amount.expr)];
        self.change(i, Geometry::FaceEdit { base, edit }, bound)
    }

    pub(crate) fn full_round(&mut self, args: &Value) -> Result<Value, String> {
        let i = self.index(string(args, "body")?)?;
        let base = self
            .under(i)
            .ok_or("this body is scaled where it stands already")?;
        let part = base.geom.part().ok_or("the body is not a solid")?;
        let face = args.get("face").and_then(Value::as_u64);
        let face = face.ok_or("'face' is its number from `faces`")? as usize;
        let edit = crate::model::FaceEdit::FullRound {
            face: crate::seat::face_ref(&part, face).ok_or("no such face")?,
            other: args.get("other").and_then(Value::as_bool).unwrap_or(false),
        };
        edit.apply(&part)?;
        self.change(i, Geometry::FaceEdit { base, edit }, Vec::new())
    }

    pub(crate) fn hole(&mut self, args: &Value) -> Result<Value, String> {
        let (body, world) = self.part_of(string(args, "body")?)?;
        let i = self.index(&body)?;
        let at = vec3(args.get("at"), "at")?.ok_or("'at' is needed")?;
        let dir = vec3(args.get("direction"), "direction")?;
        if dir.is_some_and(|d| d.length() <= 0.0) {
            return Err("the direction needs a length".into());
        }
        let asked = |key: &str| -> Result<Option<Amount>, String> {
            let v = args.get(key).filter(|v| !v.is_null());
            let v = v.map(|v| self.amount(Some(v), key)).transpose()?;
            match v {
                Some(v) if v.v <= 0.0 => Err(format!("the {key} must be positive")),
                v => Ok(v),
            }
        };
        let (diameter, depth) = (asked("diameter")?, asked("depth")?);
        let base = self
            .under(i)
            .ok_or("the body is scaled where it stands: cut the hole with a cylinder")?;
        let part = base.geom.part().ok_or("the body is not a solid")?;
        let size = world.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
        let through = 4.0 * size + 10.0;
        // to a standard, or simply so wide
        let kind = match args.get("kind").and_then(Value::as_str).unwrap_or("simple") {
            "simple" => HoleKind::Simple,
            "counterbore" => HoleKind::Counterbore,
            "countersink" => HoleKind::Countersink,
            "tapped" => HoleKind::Tapped,
            other => {
                return Err(format!(
                    "kind '{other}': simple, counterbore, countersink or tapped"
                ))
            }
        };
        let mut spec = match args.get("size").and_then(Value::as_str) {
            Some(m) => {
                let k = SIZES.iter().position(|s| s.name.eq_ignore_ascii_case(m));
                let k = k.ok_or_else(|| {
                    let all: Vec<&str> = SIZES.iter().map(|s| s.name).collect();
                    format!("no size '{m}' ({})", all.join(", "))
                })?;
                let fit = match args.get("fit").and_then(Value::as_str).unwrap_or("normal") {
                    "close" => Fit::Close,
                    "normal" => Fit::Normal,
                    "loose" => Fit::Loose,
                    other => return Err(format!("fit '{other}': close, normal or loose")),
                };
                HoleSpec::standard(kind, k, fit, depth.as_ref().map(|d| d.v), through)
            }
            None if kind != HoleKind::Simple => {
                return Err("a hole of that kind needs a size (\"M6\")".into())
            }
            None => {
                let d = diameter.as_ref().ok_or("a diameter or a size is needed")?;
                HoleSpec {
                    size: String::new(),
                    diameter: d.v,
                    ..HoleSpec::standard(kind, 0, Fit::Normal, depth.as_ref().map(|d| d.v), through)
                }
            }
        };
        if let Some(d) = &diameter {
            spec.diameter = d.v;
        }
        spec.check()?;
        // the flat face it is drilled into, the way it goes
        let to_body = self.bodies[i].world_xform().inverse();
        let (at, dir) = (to_body.point(at), dir.map(|d| to_body.dir(d)));
        let down = to_body.dir(Vec3::new(0.0, 0.0, -1.0));
        let faces = self.faces_at(&part, at);
        let into = |d: Vec3| {
            let d = d / d.length();
            let on = |n: Vec3| n.dot(d) < -1.0 + 1e-9;
            faces.iter().find(|(_, n)| on(*n)).map(|(f, _)| *f)
        };
        let (dir, face) = match dir {
            Some(d) => (d / d.length(), into(d)),
            None => match (into(down), faces.as_slice()) {
                (Some(f), _) => (down, Some(f)),
                (None, [(f, n)]) => (-*n, Some(*f)),
                _ => (down, None),
            },
        };
        // (one through all that starts on no face goes from outside right through)
        let at = match face {
            None if spec.depth.is_none() => at - dir * size,
            _ => at,
        };
        let n = -dir;
        let x = match n.x.abs() < 0.9 {
            true => Vec3::new(1.0, 0.0, 0.0),
            false => Vec3::new(0.0, 1.0, 0.0),
        };
        let x = x - n * x.dot(n);
        let mut data = spec.sketch(at, n, x / x.length());
        data.on = face.and_then(|f| crate::seat::on_face(&part, f, &Xform::IDENTITY));
        let tool = Geometry::Sketch {
            data: Arc::new(data),
            op: crate::hole::OP,
        };
        let k = params::line_len(&base.geom) as u32;
        let mut bound = vec![(
            vec![k, 0],
            "Hole diameter".to_string(),
            diameter.and_then(|d| d.expr),
        )];
        // (a tapped hole is drilled deeper than its thread, which its depth says)
        if let (Some(d), true) = (depth, kind != HoleKind::Tapped) {
            bound.push((vec![k, 0], "Hole depth".to_string(), d.expr));
        }
        let said = self
            .with_tool(i, base, tool, BoolOp::Subtract, bound)
            .map_err(|e| match e.contains("misses") {
                true => "the hole misses the body".to_string(),
                false => format!("the hole failed: {e}"),
            })?;
        Ok(said)
    }

    /// The flat faces of `part` that `p` lies on, with their outward normals.
    fn faces_at(&self, part: &Part, p: Vec3) -> Vec<(usize, Vec3)> {
        let (mesh, tags, _) = Session::mesh(part);
        let size = part.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
        let mut out: Vec<(usize, Vec3)> = Vec::new();
        for (t, tag) in tags.iter().enumerate() {
            let f = *tag as usize;
            let flat = part
                .faces
                .get(f)
                .is_some_and(|f| matches!(f.surface, nurbix_brep::Surface::Plane(_)));
            if !flat || out.iter().any(|x| x.0 == f) {
                continue;
            }
            let [a, b, c] = mesh.triangle_vertices(t);
            let n = (b - a).cross(c - a);
            let twice = n.length();
            if twice <= 1e-14 * size * size {
                continue;
            }
            let n = n / twice;
            if (p - a).dot(n).abs() > 1e-6 * size {
                continue;
            }
            let ahead = |a: Vec3, b: Vec3| (b - a).cross(p - a).dot(n) >= -1e-9 * size * size;
            if ahead(a, b) && ahead(b, c) && ahead(c, a) {
                if let Some(on) = crate::seat::on_face(part, f, &Xform::IDENTITY) {
                    out.push((f, Vec3::new(on.normal[0], on.normal[1], on.normal[2])));
                }
            }
        }
        out
    }

    /// `steps`: the history of a body, read and changed.
    pub(crate) fn steps(&mut self, args: &Value) -> Result<Value, String> {
        let name = string(args, "body")?;
        let i = self.index(name)?;
        let id = self.bodies[i].id;
        let mut geom = self.bodies[i].geom.clone();
        let mut bound: Bound = Vec::new();
        let sets = args.get("set").and_then(Value::as_array);
        let mut changed = false;
        for set in sets.into_iter().flatten() {
            let field = string(set, "field")?;
            let to = self.amount(set.get("value"), "value")?;
            let at = self.place_of_value(&geom, set, field)?;
            let node = params::node_at_mut(&mut geom, &at).ok_or("there is no such step")?;
            changed = true;
            if let Some(k) = dimension_named(field) {
                let Geometry::Sketch { data, .. } = node else {
                    return Err("that step has no sketch".into());
                };
                let sk = &mut Arc::make_mut(data).sk;
                sk.set_value(k, to.v);
                sk.set_expr(k, to.expr);
                if !sk.solve().is_solved() {
                    return Err(format!("the sketch does not solve with {field} = {}", to.v));
                }
                continue;
            }
            *params::value_mut(node, field).ok_or("there is no such value")? = to.v;
            if let Geometry::Sketch { data, .. } = node {
                if data.hole.is_some() {
                    crate::hole::refresh(Arc::make_mut(data));
                }
            }
            bound.push((at, field.to_string(), to.expr));
        }
        if let Some(k) = args.get("remove").and_then(Value::as_u64) {
            let k = k as usize;
            if k == 0 {
                return Err("the first step is the body itself: `delete` removes that".into());
            }
            // (the values just set go in first)
            if changed {
                self.change(i, geom, std::mem::take(&mut bound))?;
            }
            self.next_id += 1;
            let how = crate::steps::How::Remove(k);
            let list = &mut self.bodies;
            if !crate::steps::change(list, &mut self.settings, id, self.next_id, how) {
                return Err(format!("step {k} cannot be taken out"));
            }
            geom = self.bodies[i].geom.clone();
            changed = true;
        }
        let mut said = String::new();
        if changed {
            let out = self.change(i, geom, bound)?;
            said = out["content"][0]["text"].as_str().unwrap_or("").to_string() + "\n";
        }
        let i = self.index(name)?;
        Ok(text(said + &self.told_steps(i)))
    }

    /// Where the value `field` that `set` names is.
    fn place_of_value(&self, g: &Geometry, set: &Value, field: &str) -> Result<Vec<u32>, String> {
        let fit: Vec<Vec<u32>> = match dimension_named(field) {
            Some(k) => {
                let has = |at: &Vec<u32>| match params::node_at(g, at) {
                    Some(Geometry::Sketch { data, .. }) => {
                        k < data.sk.constraints().len() && dimension(&data.sk, k).is_some()
                    }
                    _ => false,
                };
                params::sketch_places(g).into_iter().filter(has).collect()
            }
            None => {
                let all = params::values_in(g).into_iter();
                all.filter(|x| x.1 == field).map(|x| x.0).collect()
            }
        };
        if let Some(at) = set.get("at").filter(|a| !a.is_null()) {
            let at: Vec<u32> =
                serde_json::from_value(at.clone()).map_err(|_| "'at' is a list of numbers")?;
            let known = fit.contains(&at);
            return match known {
                true => Ok(at),
                false => Err(format!("there is no '{field}' at {}", placed(&at))),
            };
        }
        match fit.as_slice() {
            [one] => Ok(one.clone()),
            [] => Err(format!(
                "there is no value '{field}' (see `steps` without `set`)"
            )),
            _ => Err(format!("'{field}' is at {fit:?}: say `at` which")),
        }
    }

    fn told_steps(&self, i: usize) -> String {
        let b = &self.bodies[i];
        let values = params::values_in(&b.geom);
        let sketches = params::sketch_places(&b.geom);
        let by = |at: &[u32], field: &str| {
            let all = self.settings.bindings.iter();
            let mut mine = all.filter(|x| x.body == b.id && x.at == at && x.field == field);
            mine.next().map(|x| x.expr.clone())
        };
        let row = |at: &[u32], field: &str, v: f64, by: Option<String>| {
            let by = by.map_or(String::new(), |e| format!(" (goes by {e})"));
            let v = crate::expr::show(v);
            format!("   at {}: {field} = {v}{by}", placed(at))
        };
        let mut out = Vec::new();
        for (k, step) in crate::model::history(&b.geom).iter().enumerate() {
            out.push(format!("{k}: {step}"));
            let here = |at: &[u32]| at.first() == Some(&(k as u32));
            for (at, field, v) in values.iter().filter(|x| here(&x.0)) {
                out.push(row(at, field, *v, by(at, field)));
            }
            for at in sketches.iter().filter(|at| here(at)) {
                let Some(Geometry::Sketch { data, .. }) = params::node_at(&b.geom, at) else {
                    continue;
                };
                // (a hole's sketch is made from its values)
                if data.hole.is_some() {
                    continue;
                }
                for i in 0..data.sk.constraints().len() {
                    if let Some((what, v)) = dimension(&data.sk, i) {
                        let by = data.sk.expr(i).map(str::to_string);
                        out.push(row(at, &format!("dimension {i}"), v, by) + &format!(", {what}"));
                    }
                }
            }
        }
        out.join("\n")
    }
}

/// The number of the sketch dimension `field` names ("dimension 3").
fn dimension_named(field: &str) -> Option<usize> {
    field.strip_prefix("dimension ")?.trim().parse().ok()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mcp::tests::tool;
    use std::f64::consts::PI;

    fn ok(s: &mut Session, name: &str, args: Value) -> String {
        let (t, e) = tool(s, name, args);
        assert!(!e, "{name}: {t}");
        t
    }

    fn volume(s: &Session, body: &str) -> f64 {
        let id = s.bodies[s.index(body).unwrap()].id;
        s.cache.get(id).unwrap().volume
    }

    fn near(s: &Session, body: &str, want: f64) {
        let v = volume(s, body);
        assert!(
            (v - want).abs() < 1e-3 * want.abs(),
            "{body}: {v}, not {want}"
        );
    }

    fn face(s: &mut Session, body: &str, up: [f64; 3], through: [f64; 3]) -> u64 {
        let v: Value = serde_json::from_str(&ok(s, "faces", json!({"body": body}))).unwrap();
        let num = |v: &Value, k: usize| v[k].as_f64().unwrap();
        let fit = |f: &&Value| {
            let n = &f["normal"];
            let along: f64 = (0..3).map(|k| num(n, k) * up[k]).sum();
            let off: f64 = (0..3)
                .map(|k| (num(&f["centre"], k) - through[k]) * up[k])
                .sum();
            f["kind"] == "plane" && along > 0.999 && off.abs() < 1e-6
        };
        let all = v.as_array().unwrap();
        all.iter().find(fit).expect("the face")["index"]
            .as_u64()
            .unwrap()
    }

    #[test]
    fn every_profile_is_drawn_with_the_sizes_it_was_given_by() {
        let mut s = Session::default();
        s.settings.parameters = vec![("w".into(), "40".into()), ("r".into(), "3".into())];
        let round = |w: f64, h: f64, r: f64| w * h - (4.0 - PI) * r * r;
        let slot = |l: f64, w: f64| (l - w) * w + PI * w * w / 4.0;
        let hex = |r: f64| 1.5 * 3f64.sqrt() * r * r;
        // (its area now, and with w = 60, r = 4)
        let cases = [
            (json!({"rectangle": ["w", 20]}), 800.0, 1200.0),
            (
                json!({"rectangle": ["w", 20], "center": ["w / 2", 5]}),
                800.0,
                1200.0,
            ),
            (
                json!({"rounded_rectangle": ["w", 20, "r"]}),
                round(40.0, 20.0, 3.0),
                round(60.0, 20.0, 4.0),
            ),
            (
                json!({"rounded_rectangle": ["w", 20, "r"], "center": [1, 2]}),
                round(40.0, 20.0, 3.0),
                round(60.0, 20.0, 4.0),
            ),
            (json!({"circle": "r"}), 9.0 * PI, 16.0 * PI),
            (
                json!({"regular": [6, "r"], "center": [7, 0]}),
                hex(3.0),
                hex(4.0),
            ),
            (
                json!({"slot": ["w", "2 * r"]}),
                slot(40.0, 6.0),
                slot(60.0, 8.0),
            ),
            (
                json!({"slot": ["w", 5], "center": [0, 0]}),
                slot(40.0, 5.0),
                slot(60.0, 5.0),
            ),
            (
                json!({"polygon": [[0, 0], ["w", 0], ["w", 10], [0, 20]]}),
                600.0,
                900.0,
            ),
            (
                json!({"rectangle": ["w", 20], "holes": [
                    {"circle": "r", "center": ["w / 2", 10]},
                    {"circle": 1, "center": ["w - 5", 10]}]}),
                800.0 - 10.0 * PI,
                1200.0 - 17.0 * PI,
            ),
        ];
        for (k, (p, a, _)) in cases.iter().enumerate() {
            // nothing of it is free to move but what nobody gave, nothing said twice
            let sk = s.sketched(p).unwrap_or_else(|e| panic!("{p}: {e}"));
            let (free, redundant) = sk.dof();
            assert_eq!((free, redundant), (0, 0), "{p}");
            let (profs, _) = nurbix_brep::sketch2d::profiles(&sk);
            let holes = profs[0].holes.iter().map(|h| h.signed_area().abs());
            let area = profs[0].outer.signed_area().abs() - holes.sum::<f64>();
            assert!((area - a).abs() < 1e-9 * a, "{p}: {area}, not {a}");
            // and where the plain profile is
            let plain = crate::mcp::profile(&s.worked_out(p).unwrap()).unwrap();
            let mid = |p: &nurbix_brep::Profile| {
                let q = p.outer.polyline_points();
                let of = |k: usize| {
                    let v = q.iter().map(|q| q[k]);
                    v.clone().fold(f64::MAX, f64::min) + v.fold(f64::MIN, f64::max)
                };
                [of(0), of(1)]
            };
            let (x, y) = (mid(&plain), mid(&profs[0]));
            assert!(
                (x[0] - y[0]).abs() < 1e-9 && (x[1] - y[1]).abs() < 1e-9,
                "{p}: {x:?} {y:?}"
            );
            let name = format!("p{k}");
            ok(
                &mut s,
                "extrude",
                json!({"profile": p, "depth": "w / 4", "name": name}),
            );
            let v = volume(&s, &name);
            assert!((v - a * 10.0).abs() < 5e-3 * a * 10.0, "{p}: {v}");
        }
        ok(&mut s, "parameters", json!({"set": {"w": 60, "r": 4}}));
        for (k, (p, _, b)) in cases.iter().enumerate() {
            let v = volume(&s, &format!("p{k}"));
            assert!((v - b * 15.0).abs() < 5e-3 * b * 15.0, "{p}: {v}");
        }
        // a hole beside the outline is no hole of it
        let (t, e) = tool(
            &mut s,
            "extrude",
            json!({"profile": {"rectangle": [5, 5], "holes": [{"circle": 1, "center": [9, 9]}]}, "depth": 1}),
        );
        assert!(e && t.contains("inside its outline"), "{t}");
        let (t, e) = tool(
            &mut s,
            "extrude",
            json!({"profile": {"circle": "nope"}, "depth": 1}),
        );
        assert!(e && t.contains("nope"), "{t}");
    }

    #[test]
    fn a_part_modelled_step_by_step_follows_its_parameters() {
        let mut s = Session::default();
        ok(
            &mut s,
            "parameters",
            json!({"set": {"w": 60, "t": 10, "r": 4, "wall": 2}}),
        );
        ok(
            &mut s,
            "extrude",
            json!({"profile": {"rectangle": ["w", 40]}, "depth": "t", "name": "plate"}),
        );
        near(&s, "plate", 24000.0);
        // the four upright edges in one step
        let edges = |s: &mut Session| -> Vec<u64> {
            let t = ok(s, "edges", json!({"body": "plate"}));
            let v: Value = serde_json::from_str(&t).unwrap();
            let up = |e: &&Value| {
                let m = &e["middle"];
                let at = |k: usize, l: f64| {
                    let x = m[k].as_f64().unwrap();
                    x.abs() < 1e-6 || (x - l).abs() < 1e-6
                };
                e["kind"] == "line" && at(0, 60.0) && at(1, 40.0)
            };
            let all = v.as_array().unwrap().iter().filter(up);
            all.map(|e| e["index"].as_u64().unwrap()).collect()
        };
        let four = edges(&mut s);
        assert_eq!(four.len(), 4);
        ok(
            &mut s,
            "fillet",
            json!({"body": "plate", "radius": "r", "edges": four}),
        );
        let plate = |w: f64, t: f64, r: f64| (w * 40.0 - (4.0 - PI) * r * r) * t;
        near(&s, "plate", plate(60.0, 10.0, 4.0));
        // a boss on its top, a hole down it, a pocket cut beside it
        let top = face(&mut s, "plate", [0.0, 0.0, 1.0], [0.0, 0.0, 10.0]);
        ok(
            &mut s,
            "extrude",
            json!({"profile": {"circle": 8}, "depth": "t / 2", "at": [20, 20, 10],
                   "on": {"body": "plate", "face": top, "op": "add"}}),
        );
        let boss = |t: f64| PI * 64.0 * t / 2.0;
        near(&s, "plate", plate(60.0, 10.0, 4.0) + boss(10.0));
        ok(
            &mut s,
            "hole",
            json!({"body": "plate", "at": [20, 20, 15], "diameter": "r"}),
        );
        let bore = |t: f64, r: f64| PI * r * r / 4.0 * t * 1.5;
        let top = face(&mut s, "plate", [0.0, 0.0, 1.0], [0.0, 0.0, 10.0]);
        ok(
            &mut s,
            "extrude",
            json!({"profile": {"rectangle": [10, 10], "center": [0, 0]}, "depth": 3, "at": [45, 20, 10],
                   "on": {"body": "plate", "face": top, "op": "cut"}}),
        );
        let whole = |w: f64, t: f64, r: f64| plate(w, t, r) + boss(t) - bore(t, r) - 300.0;
        near(&s, "plate", whole(60.0, 10.0, 4.0));
        let t = ok(&mut s, "steps", json!({"body": "plate"}));
        for want in [
            "Fillet 4.000 (4 edges)",
            "Radius = 4 (goes by r)",
            "Depth = 10 (goes by t)",
            "= 60 (goes by w)",
            "Hole diameter = 4 (goes by r)",
            "Depth = -3",
        ] {
            assert!(t.contains(want), "{want} in\n{t}");
        }
        // everything follows, what stands on the top with it
        ok(
            &mut s,
            "parameters",
            json!({"set": {"w": 70, "t": 14, "r": 5}}),
        );
        near(&s, "plate", whole(70.0, 14.0, 5.0));
        // a member of its family without the rounded edges: the rest stays where it stood, its
        // values go by what they went by
        let t = "Name,t,plate #1\nRound,14,on\nSharp,9,off\n";
        ok(&mut s, "family", json!({"table": t}));
        let sharp = |t: f64| 70.0 * 40.0 * t + boss(t) - bore(t, 5.0) - 300.0;
        ok(&mut s, "family", json!({"show": "Sharp"}));
        near(&s, "plate", sharp(9.0));
        let t = ok(&mut s, "steps", json!({"body": "plate"}));
        assert!(t.contains("1: Fillet 5.000 (4 edges) (left out)"), "{t}");
        // what is drawn on it while the edges are out stays too when they come back
        ok(&mut s, "family", json!({"show": "Round"}));
        near(&s, "plate", whole(70.0, 14.0, 5.0));
        ok(&mut s, "family", json!({"show": null}));
        near(&s, "plate", whole(70.0, 14.0, 5.0));
        // the pocket deeper, by hand; then taken out
        ok(
            &mut s,
            "steps",
            json!({"body": "plate", "set": [{"at": [4, 0], "field": "Depth", "value": -6}]}),
        );
        near(&s, "plate", whole(70.0, 14.0, 5.0) - 300.0);
        let t = ok(&mut s, "steps", json!({"body": "plate", "remove": 4}));
        assert!(!t.contains("4: "), "{t}");
        near(&s, "plate", whole(70.0, 14.0, 5.0) + 300.0);
        // the fillet taken out from under the rest, whose values still go by their parameters
        ok(&mut s, "steps", json!({"body": "plate", "remove": 1}));
        assert!(s.settings.configurations[1].suppressed.is_empty());
        ok(&mut s, "parameters", json!({"set": {"r": 6, "t": 8}}));
        near(&s, "plate", 70.0 * 40.0 * 8.0 + boss(8.0) - bore(8.0, 6.0));
        // and undone
        ok(&mut s, "undo", json!({}));
        near(
            &s,
            "plate",
            70.0 * 40.0 * 14.0 + boss(14.0) - bore(14.0, 5.0),
        );
        // a value that cannot be leaves everything as it was
        let (t, e) = tool(
            &mut s,
            "steps",
            json!({"body": "plate", "set": [{"field": "Hole diameter", "value": 0}]}),
        );
        assert!(e, "{t}");
        near(
            &s,
            "plate",
            70.0 * 40.0 * 14.0 + boss(14.0) - bore(14.0, 5.0),
        );
        // saved and opened, it goes on following
        let dir = std::env::temp_dir().join(format!("nurbix-mcp-steps-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("plate.nbx").display().to_string();
        ok(&mut s, "export", json!({"path": path}));
        let mut again = Session::default();
        ok(&mut again, "open", json!({"path": path}));
        ok(&mut again, "parameters", json!({"set": {"t": 10}}));
        near(
            &again,
            "plate",
            70.0 * 40.0 * 10.0 + boss(10.0) - bore(10.0, 5.0),
        );
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn combined_bodies_keep_the_values_of_both() {
        let mut s = Session::default();
        ok(&mut s, "parameters", json!({"set": {"a": 20, "d": 3}}));
        let block =
            json!({"shape": "box", "size": ["a", "a", "a"], "at": [5, 0, 0], "name": "block"});
        ok(&mut s, "create", block);
        let pin =
            json!({"shape": "cylinder", "size": ["d", 50], "at": [15, 10, -5], "name": "pin"});
        ok(&mut s, "create", pin);
        ok(
            &mut s,
            "boolean",
            json!({"a": "block", "b": "pin", "op": "union", "keep": true, "name": "both"}),
        );
        let both = |a: f64, d: f64| a.powi(3) + PI * d * d * (50.0 - a);
        near(&s, "both", both(20.0, 3.0));
        ok(
            &mut s,
            "boolean",
            json!({"a": "block", "b": "pin", "op": "subtract"}),
        );
        let cut = |a: f64, d: f64| a.powi(3) - PI * d * d * a;
        near(&s, "block", cut(20.0, 3.0));
        assert!(s.index("pin").is_err());
        // a face split along a circle on it, and all of them by a line right through
        ok(
            &mut s,
            "create",
            json!({"shape": "box", "size": [30, 20, 10], "name": "pad"}),
        );
        let top = face(&mut s, "pad", [0.0, 0.0, 1.0], [0.0, 0.0, 10.0]);
        let faces = |s: &mut Session| {
            let i = s.index("pad").unwrap();
            let id = s.bodies[i].id;
            let built = s.cache.get(id).unwrap();
            (built.part.as_ref().unwrap().faces.len(), built.volume)
        };
        let on = json!({"body": "pad", "face": top, "op": "split"});
        ok(
            &mut s,
            "extrude",
            json!({"profile": {"circle": 4}, "on": on}),
        );
        assert_eq!(faces(&mut s).0, 7);
        ok(
            &mut s,
            "create",
            json!({"shape": "box", "size": [30, 20, 30], "at": [15, -5, -10], "name": "half"}),
        );
        ok(
            &mut s,
            "boolean",
            json!({"a": "pad", "b": "half", "op": "split"}),
        );
        // (the plane at x = 15 goes through the circle, y = 15 beside it)
        let (count, volume) = faces(&mut s);
        assert!(count > 11, "{count}");
        assert!((volume - 6000.0).abs() < 1e-3, "{volume}");
        // on a curved face it is wrapped round it, and follows it
        ok(
            &mut s,
            "create",
            json!({"shape": "cylinder", "size": [20, 60], "name": "drum"}),
        );
        let i = s.index("drum").unwrap();
        let drum = s.bodies[i].geom.part().unwrap();
        let round =
            |f: &nurbix_brep::Face| matches!(f.surface, nurbix_brep::Surface::Cylinder { .. });
        let wall = drum.faces.iter().position(round).unwrap();
        let size = |s: &Session| s.cache.get(s.bodies[i].id).unwrap().volume;
        let bare = size(&s);
        for (op, h) in [("add", 1.5), ("cut", -1.5)] {
            let on = json!({"body": "drum", "face": wall, "op": op});
            let args = json!({"profile": {"rectangle": [12, 6], "center": [0, 0]}, "depth": 1.5, "at": [0, 20, 30], "on": on});
            ok(&mut s, "extrude", args);
            // (measured on triangles)
            let by = size(&s) - bare;
            let want = 72.0 * h * (1.0 + h / 40.0);
            assert!((by - want).abs() < 0.1 * want.abs(), "{by}, not {want}");
            ok(&mut s, "steps", json!({"body": "drum", "remove": 1}));
        }
        // a rib's top made one round
        ok(
            &mut s,
            "create",
            json!({"shape": "box", "size": [6, 40, 25], "name": "fin"}),
        );
        let top = face(&mut s, "fin", [0.0, 0.0, 1.0], [0.0, 0.0, 25.0]);
        ok(&mut s, "full_round", json!({"body": "fin", "face": top}));
        near(&s, "fin", 6000.0 - (4.0 - PI) * 4.5 * 40.0);
        // a mirror image follows, and an open shell of it
        ok(
            &mut s,
            "mirror",
            json!({"body": "block", "normal": [1, 0, 0], "name": "image"}),
        );
        ok(&mut s, "parameters", json!({"set": {"a": 24, "d": 4}}));
        near(&s, "both", both(24.0, 4.0));
        near(&s, "block", cut(24.0, 4.0));
        near(&s, "image", cut(24.0, 4.0));
        ok(
            &mut s,
            "create",
            json!({"shape": "box", "size": [30, 20, 10], "name": "tray"}),
        );
        let top = face(&mut s, "tray", [0.0, 0.0, 1.0], [0.0, 0.0, 10.0]);
        ok(
            &mut s,
            "shell",
            json!({"body": "tray", "thickness": "d / 2", "open": [top]}),
        );
        near(&s, "tray", 6000.0 - 26.0 * 16.0 * 8.0);
        ok(&mut s, "parameters", json!({"set": {"d": 2}}));
        near(&s, "tray", 6000.0 - 28.0 * 18.0 * 9.0);
        // a body in a component moved and turned takes a tool that stands elsewhere
        ok(
            &mut s,
            "transform",
            json!({"body": "tray", "axis": [0, 0, 1], "angle": 90, "translate": [100, 0, 0]}),
        );
        ok(
            &mut s,
            "create",
            json!({"shape": "cylinder", "size": [2, 20], "at": [90, 15, -5], "name": "drill"}),
        );
        ok(
            &mut s,
            "boolean",
            json!({"a": "tray", "b": "drill", "op": "subtract"}),
        );
        near(&s, "tray", 6000.0 - 28.0 * 18.0 * 9.0 - PI * 4.0);
    }

    #[test]
    fn holes_to_a_standard_go_into_the_face_they_are_put_on() {
        let mut s = Session::default();
        let block = json!({"shape": "box", "size": [40, 40, 20], "name": "block"});
        ok(&mut s, "create", block);
        // into a side, the way not said
        ok(
            &mut s,
            "hole",
            json!({"body": "block", "at": [0, 20, 10], "size": "M6", "kind": "counterbore"}),
        );
        let m6 = SIZES.iter().find(|x| x.name == "M6").unwrap();
        let (d, [cd, ch]) = (m6.clearance[1], m6.cbore);
        let one = PI / 4.0 * (d * d * (40.0 - ch) + cd * cd * ch);
        near(&s, "block", 32000.0 - one);
        // tapped from the top, blind
        ok(
            &mut s,
            "hole",
            json!({"body": "block", "at": [8, 8, 20], "size": "m5", "kind": "tapped", "depth": 8}),
        );
        let t = ok(&mut s, "steps", json!({"body": "block"}));
        assert!(t.contains("Hole M6") && t.contains("Hole M5"), "{t}");
        for (args, want) in [
            (json!({"size": "M7"}), "no size"),
            (json!({"kind": "tapped"}), "needs a size"),
            (json!({"diameter": -2}), "positive"),
            (json!({}), "a diameter or a size"),
            (json!({"diameter": 3, "at": [90, 90, 20]}), "misses"),
        ] {
            let mut a = json!({"body": "block", "at": [30, 30, 20]});
            for (k, v) in args.as_object().unwrap() {
                a[k] = v.clone();
            }
            let (t, e) = tool(&mut s, "hole", a);
            assert!(e && t.contains(want), "{t}");
        }
        // across a cylinder, from the middle of it: right through both walls
        let rod = json!({"shape": "cylinder", "size": [10, 40], "at": [100, 0, 0], "name": "rod"});
        ok(&mut s, "create", rod);
        let v = volume(&s, "rod");
        ok(
            &mut s,
            "hole",
            json!({"body": "rod", "at": [100, 0, 20], "direction": [1, 0, 0], "diameter": 2}),
        );
        let gone = v - volume(&s, "rod");
        // (both measured on the triangles shown, which leave out a little of the rod each)
        assert!((gone - PI * 20.0).abs() < 2.0, "{gone}");
    }

    #[test]
    fn a_polygon_may_have_round_sides() {
        let mut s = Session::default();
        let half = std::f64::consts::PI * 50.0;
        // bulging out, bitten in, given clockwise, and a whole round one of two halves
        let cases = [
            (
                json!([[0, 0], [20, 0], {"through": [30, 10], "to": [20, 20]}, [0, 20]]),
                400.0 + half,
            ),
            (
                json!([[0, 0], [20, 0], {"through": [10, 10], "to": [20, 20]}, [0, 20], [0, 0]]),
                400.0 - half,
            ),
            (
                json!([[0, 20], [20, 20], {"through": [30, 10], "to": [20, 0]}, [0, 0]]),
                400.0 + half,
            ),
            (
                json!([[0, 0], {"through": [10, -10], "to": [20, 0]}, {"through": [10, 10], "to": [0, 0]}]),
                2.0 * half,
            ),
        ];
        for (k, (p, area)) in cases.iter().enumerate() {
            let name = format!("p{k}");
            let args = json!({"profile": {"polygon": p}, "depth": 10, "name": name});
            ok(&mut s, "extrude", args);
            let v = volume(&s, &name);
            assert!(
                (v / (area * 10.0) - 1.0).abs() < 5e-3,
                "{p}: {v}, not {}",
                area * 10.0
            );
        }
        let line = json!([[0, 0], {"through": [10, 0], "to": [20, 0]}, [0, 20]]);
        let args = json!({"profile": {"polygon": line}, "depth": 10});
        assert!(crate::mcp::tests::tool(&mut s, "extrude", args).1);
    }
}
