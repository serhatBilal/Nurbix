//! The assistant's tools for machine elements: `gears` (a pair worked out, checked for strength
//! and put in mesh) and `element` (a bearing, key, retaining ring, pin, seal or a single gear,
//! on a shaft or in a bore; see [`crate::element`]), `fastener` (bolts, screws, nuts and washers
//! in the holes of a body) and `look` (colour, material, shown or hidden).

use crate::element::bearing::{Bearing, BearingKind};
use crate::element::insert::{held, key_on, pair, put, On, Round};
use crate::element::mesh_of::Pair;
use crate::element::wear::{carried, Work, STEELS};
use crate::element::{shaft::ring_for, Element, Pin};
use crate::fastener::{Fastener, FastenerKind, Form};
use crate::mcp::{num, round, text, vec3, Session};
use crate::model::{Geometry, Operand};
use nurbix_brep::{Frame, Xform};
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;
use serde_json::{json, Value};
use std::sync::Arc;

pub(crate) fn tools() -> Vec<Value> {
    let steels = STEELS.map(|s| s.0).join("; ");
    let gears = format!("Two gears that run together: worked out, checked, made as exact involute teeth, put in mesh and coupled so that one turns the other. `pair`: {{\"kind\": \"gears\" | \"ring\" (the second has its teeth inside) | \"rack\" | \"bevel\" | \"worm\" (the first is the worm), \"teeth\": [first, second] (a worm: its threads), \"module\", \"width\" (face width, mm), \"helix\" (degrees, + right hand of the first), \"double\" (herringbone), \"angle\" (pressure angle, 20), \"apart\" (distance of the axes; 0: as it comes out of the teeth), \"between\" (bevel: the angle of the axes, 90), \"shift\": [x1, x2] (left out: chosen so that nothing is undercut), \"play\" (mm, 0.1), \"diameter\" and \"left\" (a worm's pitch diameter and hand), \"bore\": [d1, d2], \"key\" (keyways after DIN 6885)}}. `carries` works out what they bear after ISO 6336: {{\"power\" (kW), \"speed\" (1/min of the first), \"hours\", \"steel\": [name, name], \"shocks\" (KA), \"uneven\" (KHb), \"quality\" (5 to 9)}}; materials: {steels}. The first gear's axis goes through `at` along `dir` (the second lies beside it along x, turned about the axis by `turned` degrees). They are hinged `on` a body by name, on a body of their two \"axes\" (default) or on \"nothing\". With `insert` false it is only worked out. Tells distance, diameters, contact, play, safety and notes.");
    vec![
        json!({"name": "gears", "description": gears,
         "inputSchema": {"type": "object", "additionalProperties": false, "required": ["pair"], "properties": {
            "pair": {"type": "object"}, "carries": {"type": "object"},
            "at": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3},
            "dir": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3},
            "turned": {"type": "number"}, "on": {"type": "string"}, "insert": {"type": "boolean"},
            "names": {"type": "array", "items": {"type": "string"}, "minItems": 2, "maxItems": 2}}}}),
        json!({"name": "element", "description": "A machine element from its sizes, on a shaft or in a bore. `make` is one of {\"bearing\": {\"kind\": \"deep_groove\" | \"angular_contact\" | \"cylindrical\" | \"tapered\", \"size\": \"6205\"}}, {\"key\": {\"size\": \"8x7\", \"length\": 36}} (DIN 6885 A), {\"circlip\": {\"size\": \"25\", \"inside\": false}} (DIN 471, in a bore 472), {\"pin\": {\"size\": \"6\", \"length\": 24}} (ISO 2338), {\"seal\": {\"shaft\": 25, \"outer\": 40, \"width\": 7}}, or a single {\"gear\": {\"teeth\", \"module\", \"width\", \"helix\", \"shift\", \"bore\", \"key\", \"hub\", \"hub_length\", …}}, \"ring_gear\", \"rack\", \"bevel\", \"worm\" or \"worm_wheel\". `on` is a cylindrical face (`faces` numbers them): {\"body\", \"face\"}; the element sits `at` mm from its end (from the other one with `other_end`), turned by `turned` degrees, and stays with the body; the keyway or the groove it needs is cut into the body unless `seat` is false (in a bore a key only cuts the hub's keyway). Without `on` it is made at the origin. With `on` and no `make` it tells which elements fit that face. `load` [radial N, axial N, 1/min] tells a bearing's life.",
         "inputSchema": {"type": "object", "additionalProperties": false, "properties": {
            "make": {"type": "object"},
            "on": {"type": "object", "properties": {"body": {"type": "string"}, "face": {"type": "integer"}}, "required": ["body", "face"], "additionalProperties": false},
            "at": {"type": "number"}, "other_end": {"type": "boolean"}, "turned": {"type": "number"},
            "seat": {"type": "boolean"}, "name": {"type": "string"},
            "load": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3}}}}),
        json!({"name": "fastener", "description": "Standard parts with exact sizes: bolts and screws, set screws, studs, nuts, washers and pins of ISO, EN and DIN, and (the `inch_` kinds) of ASME B18. `size` is written as on the sheet: \"M8\", \"M8x1\", \"1/4-20 UNC\", a washer's \"M8\" or \"1/4\", a pin's diameter \"8\"; `length` is in mm. With `in` they are put into the holes of a body made with `hole`: the one whose mouth is nearest `at`, or all of a `size` with `every`; the thread size comes from the hole, the length from what it holds (or `length`), a head sinks into its counterbore or countersink, a nut goes to the far side, and what sits there already (a washer) is stacked on. Without `in` one of `size` and `length` is made at `at`, its head along `dir` (default +Z). `detail`: \"full\" (default), \"simple\" (outer sizes alone) or \"threaded\" (the thread cut as a solid, slow).",
         "inputSchema": {"type": "object", "additionalProperties": false, "required": ["kind"], "properties": {
            "kind": {"enum": FastenerKind::all().map(|k| k.id()).collect::<Vec<_>>()}, "size": {"type": "string"}, "length": {"type": "number"},
            "detail": {"enum": ["full", "simple", "threaded"]},
            "in": {"type": "string", "description": "a body's name"}, "every": {"type": "boolean"},
            "at": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3},
            "dir": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3}, "name": {"type": "string"}}}}),
        json!({"name": "look", "description": "How bodies look and what they are of: `colour` (\"#rrggbb\"), `material` (steel, stainless steel, aluminium, copper, brass, titanium, abs: their weight in masses, parts lists and motion), `shown` (false hides them). `bodies` are names of bodies or components.",
         "inputSchema": {"type": "object", "additionalProperties": false, "required": ["bodies"], "properties": {
            "bodies": {"type": "array", "items": {"type": "string"}}, "colour": {"type": "string"}, "material": {"type": "string"}, "shown": {"type": "boolean"}}}}),
        json!({"name": "part_data", "description": "What is written about parts beside their names: `number` (part number), `description` and `fields` of the user's own ({\"Supplier\": \"…\"}); \"\" clears one. It goes to the bill of materials, the parts list and title block of drawings and STEP files. `of` are names of bodies or components; every component of the same part gets the same. Tells what is written about them now; without anything to write it only tells.",
         "inputSchema": {"type": "object", "additionalProperties": false, "required": ["of"], "properties": {
            "of": {"type": "array", "items": {"type": "string"}}, "number": {"type": "string"}, "description": {"type": "string"},
            "fields": {"type": "object", "additionalProperties": {"type": "string"}}}}}),
        json!({"name": "bill_of_materials", "description": "The visible parts counted, as CSV: number, name, description, quantity, material, mass (g) and the user's own fields. `by_component` lists each component with what one of it holds (the first column is the level). `like` (\"P-001\") first gives every line without a part number the next one of that pattern.",
         "inputSchema": {"type": "object", "additionalProperties": false, "properties": {
            "by_component": {"type": "boolean"}, "like": {"type": "string"}}}}),
    ]
}

/// A value of `args` read as what it stands for; an error says which key and why.
fn read<T: serde::de::DeserializeOwned>(args: &Value, key: &str) -> Result<Option<T>, String> {
    match args.get(key) {
        None | Some(Value::Null) => Ok(None),
        Some(v) => serde_json::from_value(v.clone())
            .map(Some)
            .map_err(|e| format!("'{key}': {e}")),
    }
}

fn told(rows: &[(&'static str, String)]) -> String {
    rows.iter()
        .map(|(n, v)| format!("{n}: {v}"))
        .collect::<Vec<_>>()
        .join("\n")
}

impl Session {
    pub(crate) fn gears(&mut self, args: &Value) -> Result<Value, String> {
        let p: Pair = read(args, "pair")?.ok_or("'pair' is needed")?;
        let work: Option<Work> = read(args, "carries")?;
        let laid = p.laid()?;
        let mut said = vec![told(&laid.figures)];
        let mut notes = laid.notes.clone();
        if let Some(w) = work {
            let t = carried(&p, &laid, &w)?;
            said.push(told(&t.figures()));
            notes.extend(t.notes());
        }
        said.extend(notes.into_iter().map(|n| format!("note: {n}")));
        if args.get("insert").and_then(Value::as_bool) == Some(false) {
            return Ok(text(said.join("\n")));
        }
        let at = vec3(args.get("at"), "at")?.unwrap_or(Vec3::ZERO);
        let z = Vec3::new(0.0, 0.0, 1.0);
        let dir = vec3(args.get("dir"), "dir")?.unwrap_or(z);
        if dir.length() < 1e-9 {
            return Err("'dir' has no length".into());
        }
        let dir = dir * (1.0 / dir.length());
        let turned = args
            .get("turned")
            .map_or(Ok(0.0), |_| num(args, "turned"))?;
        // (upright gears lie with their centres along x, as they do in the window)
        let x = if dir.x.abs() < 0.9 {
            Vec3::new(1.0, 0.0, 0.0)
        } else {
            Vec3::new(0.0, 1.0, 0.0)
        };
        let place = Xform::from_frames(&Frame::world(), &Frame::new(at, dir, x));
        let base = Xform::rotation_about(z, turned.to_radians()).then(&place);
        let first = self.next_id + 1;
        let ids = [first, first + 1, first + 2];
        let mut new = match args.get("on").and_then(Value::as_str).unwrap_or("axes") {
            "nothing" => pair(&p, &laid, &base, On::Nothing, ids),
            "axes" => pair(&p, &laid, &base, On::Axes, ids),
            name => {
                let i = self.index(name)?;
                pair(&p, &laid, &base, On::Body(&self.bodies[i]), ids)
            }
        };
        self.next_id += 3;
        let names: Option<[String; 2]> = read(args, "names")?;
        let mut made = Vec::new();
        for b in &mut new {
            let own = names
                .as_ref()
                .and_then(|n| ids.iter().position(|i| *i == b.id).and_then(|k| n.get(k)));
            b.name = self.unique(own.unwrap_or(&b.name));
            made.push(b.name.clone());
            self.bodies.push(b.clone());
        }
        self.refresh();
        let is = self
            .bodies
            .iter()
            .filter(|b| ids.contains(&b.id))
            .map(|b| b.id)
            .collect::<Vec<_>>();
        for id in is {
            if let Some(e) = self.cache.get(id).and_then(|c| c.error.clone()) {
                return Err(e);
            }
        }
        said.push(format!("made: {}", made.join(", ")));
        Ok(text(said.join("\n")))
    }

    pub(crate) fn element(&mut self, args: &Value) -> Result<Value, String> {
        let make: Option<Element> = read(args, "make")?;
        let mut said = Vec::new();
        if let (Some(Element::Bearing(b)), Some(load)) = (&make, read::<[f64; 3]>(args, "load")?) {
            said.push(life(b, load)?);
        }
        let Some(on) = args.get("on") else {
            let e = make.ok_or("'make' is needed (or 'on' to be told what fits there)")?;
            e.part()?;
            self.next_id += 1;
            let mut new = held(&e, &Xform::IDENTITY, None, self.next_id);
            new.name = self.unique(
                args.get("name")
                    .and_then(Value::as_str)
                    .unwrap_or(&new.name),
            );
            said.insert(0, format!("{} made", new.name));
            self.bodies.push(new);
            self.refresh();
            return Ok(text(said.join("\n")));
        };
        let i = self.index(crate::mcp::string(on, "body")?)?;
        let face = on
            .get("face")
            .and_then(Value::as_u64)
            .ok_or("'on' needs a face (its number from `faces`)")? as usize;
        self.refresh();
        let wx = self.bodies[i].world_xform();
        let id = self.bodies[i].id;
        let r = self.cache.get(id).and_then(|c| Round::of(c, face, &wx));
        let r = r.ok_or("the face has to be there and be a cylinder")?;
        let r = if args.get("other_end").and_then(Value::as_bool) == Some(true) {
            r.back()
        } else {
            r
        };
        let Some(e) = make else {
            return Ok(text(fitting(&r)));
        };
        let at = args.get("at").map_or(Ok(0.0), |_| num(args, "at"))?;
        let turned = args
            .get("turned")
            .map_or(Ok(0.0), |_| num(args, "turned"))?;
        let seat = args.get("seat").and_then(Value::as_bool).unwrap_or(true);
        let got = put(&e, &r, at, turned, seat)?;
        if let Some((tool, x)) = got.cut {
            let under = self
                .under(i)
                .ok_or("the body is scaled where it stands: a seat cannot be cut")?;
            let geom = Geometry::Boolean {
                a: under,
                b: Arc::new(Operand {
                    geom: Geometry::Element(Box::new(tool)),
                    xf: x.then(&wx.inverse()),
                }),
                op: BoolOp::Subtract,
            };
            self.change(i, geom, Vec::new())?;
            said.insert(0, format!("its seat is cut into {}", self.label(i)));
        }
        if let Some((e, x)) = got.part {
            let part = e.part()?;
            drop(part);
            self.next_id += 1;
            let anchor = self.bodies.iter().find(|b| b.id == id);
            let mut new = held(&e, &x, anchor.map(|b| (b, &r)), self.next_id);
            new.name = self.unique(
                args.get("name")
                    .and_then(Value::as_str)
                    .unwrap_or(&new.name),
            );
            let t = x.t;
            said.insert(
                0,
                format!("{} at {:?}", new.name, [round(t.x), round(t.y), round(t.z)]),
            );
            self.bodies.push(new);
            self.refresh();
        }
        Ok(text(said.join("\n")))
    }

    /// The bolts, screws, nuts or washers asked for, at a place or in the holes of a body.
    pub(crate) fn fastener(&mut self, args: &Value) -> Result<Value, String> {
        let id = crate::mcp::string(args, "kind")?;
        let kind = FastenerKind::from_id(id).ok_or_else(|| {
            let all: Vec<&str> = FastenerKind::all().map(|k| k.id()).collect();
            format!("no kind '{id}' ({})", all.join(", "))
        })?;
        let form = match args.get("detail").and_then(Value::as_str) {
            None | Some("full") => Form::Shaped,
            Some("simple") => Form::Simple,
            Some("threaded") if kind.has_thread() => Form::Threaded,
            Some("threaded") => return Err(format!("'{id}' has no thread")),
            Some(other) => return Err(format!("detail '{other}': simple, full or threaded")),
        };
        // (a size as the sheet writes it, however it is typed)
        let plain = |s: &str| s.to_lowercase().replace(' ', "");
        let known = |s: &str| {
            let all = kind.sizes().into_iter();
            all.into_iter().find(|n| plain(n) == plain(s))
        };
        let size =
            match args.get("size").and_then(Value::as_str) {
                Some(s) => Some(known(s).ok_or_else(|| {
                    format!("no size '{s}' of '{id}' ({})", kind.sizes().join(", "))
                })?),
                None => None,
            };
        let long = args
            .get("length")
            .map(|_| num(args, "length"))
            .transpose()?;
        let at = vec3(args.get("at"), "at")?;
        let mut places = Vec::new();
        if let Some(name) = args.get("in").and_then(Value::as_str) {
            let i = self.index(name)?;
            self.refresh();
            let b = &self.bodies[i];
            let wx = b.world_xform();
            let mut holes = crate::hole::holes(&b.geom, &wx);
            holes.retain(|(_, h)| {
                let own = kind.size_for(&h.size);
                own.is_some() && size.is_none_or(|s| own == Some(s))
            });
            if args.get("every").and_then(Value::as_bool) != Some(true) {
                let at = at.unwrap_or(Vec3::ZERO);
                holes.sort_by(|a, b| {
                    let off = |n: &crate::hole::HoleNote| (n.mouth - at).length();
                    off(&a.0).total_cmp(&off(&b.0))
                });
                holes.truncate(1);
            }
            if holes.is_empty() {
                return Err(format!(
                    "'{name}' has no such hole made for a size of '{id}'"
                ));
            }
            let built = self.cache.get(b.id).ok_or("not built")?;
            for (note, spec) in &holes {
                let depth = crate::fastener::depth_of(built, &wx, note);
                let own = kind.size_for(&spec.size).ok_or("no such size")?;
                let fit = crate::fastener::length_for(kind, own, spec, depth);
                let (at, up) = crate::fastener::seat_in(kind, own, note, spec, depth);
                places.push((own.to_string(), long.unwrap_or(fit), at, up));
            }
        } else {
            let z = Vec3::new(0.0, 0.0, 1.0);
            let up = vec3(args.get("dir"), "dir")?.unwrap_or(z);
            if up.length() < 1e-9 {
                return Err("'dir' has no length".into());
            }
            let size = size.ok_or("a 'size' is needed (or 'in' a body with holes)")?;
            let d = Fastener::new(kind, size, 1.0).dims();
            let fit = kind.length_at_least(3.0 * d.ok_or("no such size")?.d);
            let up = up * (1.0 / up.length());
            places.push((
                size.into(),
                long.unwrap_or(fit),
                at.unwrap_or(Vec3::ZERO),
                up,
            ));
        }
        let mut made = Vec::new();
        for (size, length, at, up) in places {
            let f = Fastener {
                kind,
                size,
                length,
                form,
            };
            f.part()
                .ok_or_else(|| format!("{} is too short to be made", f.name()))?;
            let at = crate::fastener::seat_on(&self.bodies, at, up);
            let x = crate::model::rotation_between(Vec3::new(0.0, 0.0, 1.0), up)
                .then(&Xform::translation(at));
            self.next_id += 1;
            // (as an element is held, with nothing to hold it to)
            let pin = Element::Pin(Pin {
                size: "1".into(),
                length: 5.0,
            });
            let mut b = held(&pin, &x, None, self.next_id);
            b.name = self.unique(
                args.get("name")
                    .and_then(Value::as_str)
                    .unwrap_or(&f.name()),
            );
            b.geom = Geometry::Fastener(f);
            (b.color, b.density) = ([0.62, 0.64, 0.68], 7.85e-3);
            made.push(format!(
                "{} at {:?}",
                b.name,
                [round(at.x), round(at.y), round(at.z)]
            ));
            self.bodies.push(b);
        }
        self.refresh();
        Ok(text(made.join("\n")))
    }

    /// The definition a component is of, or the number of a body, by name.
    fn part_named(&self, name: &str) -> Result<(Option<u64>, Vec<u64>), String> {
        let def = self.component(name);
        let def = def.and_then(|c| Some(self.bodies.assembly.comp(c)?.def));
        match def {
            Some(def) => Ok((Some(def), Vec::new())),
            None => Ok((None, vec![self.bodies[self.index(name)?].id])),
        }
    }

    /// Writes and tells the number, the description and the user's own fields of parts.
    pub(crate) fn part_data(&mut self, args: &Value) -> Result<Value, String> {
        use crate::card::{fields, DESCRIPTION, NUMBER};
        let names: Vec<String> = read(args, "of")?.ok_or("'of' is needed")?;
        let mut write: Vec<(String, String)> = Vec::new();
        for (key, field) in [("number", NUMBER), ("description", DESCRIPTION)] {
            let given: Option<String> = read(args, key)?;
            write.extend(given.map(|v| (field.to_string(), v)));
        }
        let own: Option<std::collections::BTreeMap<String, String>> = read(args, "fields")?;
        for (name, value) in own.unwrap_or_default() {
            let name = name.trim().to_string();
            if name.is_empty() {
                return Err("a field needs a name".into());
            }
            write.push((name, value));
        }
        let parts: Result<Vec<_>, String> = names.iter().map(|n| self.part_named(n)).collect();
        let parts = parts?;
        for (name, (def, bodies)) in names.iter().zip(&parts) {
            let a = &self.bodies.assembly;
            let filed = match def {
                Some(def) => a.card_in_file(*def),
                None => (self.bodies.iter())
                    .filter(|b| bodies.contains(&b.id))
                    .any(|b| b.member.is_some_and(|p| a.body_in_file(p.def))),
            };
            if filed && !write.is_empty() {
                return Err(format!("'{name}' follows a file: write it there"));
            }
        }
        for (def, bodies) in &parts {
            for (field, value) in &write {
                crate::assembly::write_field(&mut self.bodies, *def, bodies, field, value);
            }
        }
        self.refresh();
        let mut out = serde_json::Map::new();
        for (name, (def, bodies)) in names.iter().zip(&parts) {
            let card = match def {
                Some(def) => self.bodies.assembly.card(*def),
                None => {
                    let b = self.bodies.iter().find(|b| bodies.contains(&b.id));
                    b.map(|b| b.card.clone()).unwrap_or_default()
                }
            };
            let said = fields([&card]).into_iter().map(|f| {
                let value = Value::from(card.get(&f));
                (f, value)
            });
            out.insert(name.clone(), Value::Object(said.collect()));
        }
        Ok(text(Value::Object(out).to_string()))
    }

    /// The bill of materials as CSV, those without a number given one first where asked.
    pub(crate) fn bill_of_materials(&mut self, args: &Value) -> Result<Value, String> {
        use crate::app::{material_name, UNSET};
        use crate::model::{bom_csv, bom_lines, bom_tree, bom_tree_csv, Body};
        self.refresh();
        let by_component: Option<bool> = read(args, "by_component")?;
        let by_component = by_component.unwrap_or(false);
        let like: Option<String> = read(args, "like")?;
        if let Some(like) = &like {
            if crate::card::next_number(like, &[]).is_none() {
                return Err(format!("no digits to count on in '{like}'"));
            }
        }
        let mass = |s: &Session, b: &Body| {
            let built = s.cache.get(b.id).filter(|_| b.density != UNSET)?;
            Some(built.measures().volume * b.xf.s.powi(3) * b.density)
        };
        let list = |s: &Session| match by_component {
            true => bom_tree(&s.bodies, |b| mass(s, b)),
            false => {
                let lines = bom_lines(&s.bodies, |b| mass(s, b));
                lines.into_iter().map(|l| (0, l)).collect()
            }
        };
        let mut lines = list(self);
        if let Some(like) = like {
            crate::assembly::number_lines(&mut self.bodies, &lines, &like);
            self.refresh();
            lines = list(self);
        }
        let material = |d: f64| material_name(d).to_string();
        Ok(text(match by_component {
            true => bom_tree_csv(&lines, material),
            false => {
                let flat: Vec<_> = lines.into_iter().map(|(_, l)| l).collect();
                bom_csv(&flat, material)
            }
        }))
    }

    /// Colour, material and whether bodies are shown.
    pub(crate) fn look(&mut self, args: &Value) -> Result<Value, String> {
        let names: Vec<String> = read(args, "bodies")?.ok_or("'bodies' is needed")?;
        let mut ids = Vec::new();
        let all = self.names();
        for name in &names {
            match self.component(name) {
                Some(_) => {
                    let of = |n: &String| {
                        n.strip_prefix(name.as_str())
                            .is_some_and(|r| r.starts_with('/'))
                    };
                    let its = (all.bodies.iter().zip(self.bodies.iter())).filter(|(n, _)| of(n));
                    ids.extend(its.map(|(_, b)| b.id));
                }
                None => ids.push(self.bodies[self.index(name)?].id),
            }
        }
        let colour = args.get("colour").and_then(Value::as_str).map(|c| {
            let hex = c.trim_start_matches('#');
            let part = |k: usize| u8::from_str_radix(hex.get(2 * k..2 * k + 2)?, 16).ok();
            let rgb = (hex.len() == 6)
                .then(|| Some([part(0)?, part(1)?, part(2)?]))
                .flatten();
            rgb.map(|v| v.map(|x| f32::from(x) / 255.0))
                .ok_or_else(|| format!("no colour '{c}' (\"#rrggbb\")"))
        });
        let colour = colour.transpose()?;
        let density = args
            .get("material")
            .and_then(Value::as_str)
            .map(crate::mcp_more::density_of)
            .transpose()?;
        let shown = args.get("shown").and_then(Value::as_bool);
        for b in self.bodies.iter_mut().filter(|b| ids.contains(&b.id)) {
            b.color = colour.unwrap_or(b.color);
            b.density = density.unwrap_or(b.density);
            b.visible = shown.unwrap_or(b.visible);
        }
        self.refresh();
        Ok(text(format!("{} bodies set", ids.len())))
    }
}

fn life(b: &Bearing, [radial, axial, speed]: [f64; 3]) -> Result<String, String> {
    let c = b.rating().ok_or("no such size")?;
    let h = b.hours(radial, axial, speed)?;
    Ok(format!(
        "{}: C {:.1} kN, C0 {:.1} kN (from the sizes of its rolling bodies); nine in ten last {h:.0} hours",
        b.name(),
        c.moving / 1000.0,
        c.still / 1000.0
    ))
}

/// What there is for a round face.
fn fitting(r: &Round) -> String {
    let d = (r.d * 1e4).round() / 1e4;
    let mut out = vec![format!(
        "a {} of {d} mm, {} mm long",
        if r.hole { "bore" } else { "shaft" },
        (r.long * 1e4).round() / 1e4
    )];
    for k in BearingKind::ALL {
        let all = k.fitting(r.d, r.hole);
        if !all.is_empty() {
            let name = serde_json::to_value(k)
                .ok()
                .and_then(|v| v.as_str().map(String::from))
                .unwrap_or_default();
            out.push(format!("bearing {name}: {}", all.join(", ")));
        }
    }
    if let Some(Element::Key(k)) = key_on(r) {
        out.push(format!("key: {}", k.size));
    }
    if ring_for(r.d, r.hole).is_some() {
        out.push(format!("circlip: {d}"));
    }
    if r.hole && Pin::sizes().contains(&format!("{d}")) {
        out.push(format!("pin: {d}"));
    }
    out.join("\n")
}

#[cfg(test)]
mod tests {
    use super::*;

    fn call(s: &mut Session, name: &str, args: Value) -> Result<String, String> {
        match crate::mcp::tests::tool(s, name, args) {
            (said, false) => Ok(said),
            (said, true) => Err(said),
        }
    }

    #[test]
    fn a_shaft_gets_its_elements_and_gears_mesh() {
        let mut s = Session::default();
        call(
            &mut s,
            "create",
            json!({"shape": "cylinder", "size": [12.5, 90], "name": "shaft"}),
        )
        .unwrap();
        let faces: Vec<Value> =
            serde_json::from_str(&call(&mut s, "faces", json!({"body": "shaft"})).unwrap())
                .unwrap();
        let round = |faces: &[Value]| {
            faces.iter().find(|f| f["kind"] == "cylinder").unwrap()["index"]
                .as_u64()
                .unwrap()
        };
        let on = json!({"body": "shaft", "face": round(&faces)});
        let fits = call(&mut s, "element", json!({"on": on})).unwrap();
        assert!(
            fits.contains("6205") && fits.contains("8x7") && fits.contains("circlip: 25"),
            "{fits}"
        );
        let said = call(
            &mut s,
            "element",
            json!({"on": on, "at": 5, "make": {"key": {"size": "8x7", "length": 28}}}),
        )
        .unwrap();
        assert!(
            said.contains("seat is cut into shaft") && said.contains("DIN 6885 A 8x7x28"),
            "{said}"
        );
        let bearing = json!({"on": on, "at": 60, "make": {"bearing": {"kind": "deep_groove", "size": "6205"}}, "load": [2000, 500, 1500]});
        let said = call(&mut s, "element", bearing).unwrap();
        assert!(said.contains("hours") && said.contains("6205"), "{said}");
        let wrong = json!({"on": on, "make": {"bearing": {"kind": "deep_groove", "size": "6206"}}});
        assert!(call(&mut s, "element", wrong)
            .unwrap_err()
            .contains("30 mm"));
        assert!(
            call(&mut s, "interference", json!({}))
                .unwrap()
                .contains("no"),
            "{:?}",
            call(&mut s, "interference", json!({}))
        );
        // the elements go with the shaft
        let mut s = Session::default();
        let pair = json!({"kind": "gears", "teeth": [18, 54], "module": 2.5, "width": 25, "helix": 12, "bore": [25, 40], "key": true});
        let only = call(
            &mut s,
            "gears",
            json!({"pair": pair, "carries": {"power": 4, "speed": 960}, "insert": false}),
        )
        .unwrap();
        assert!(
            only.contains("safety of the feet") && s.bodies.is_empty(),
            "{only}"
        );
        let made = call(
            &mut s,
            "gears",
            json!({"pair": pair, "names": ["pinion", "wheel"], "at": [0, 0, 30], "dir": [0, 1, 0]}),
        )
        .unwrap();
        assert!(
            made.contains("made: Axes of the gears, pinion, wheel"),
            "{made}"
        );
        assert!(call(&mut s, "interference", json!({}))
            .unwrap()
            .contains("no"));
        assert!(call(
            &mut s,
            "gears",
            json!({"pair": {"teeth": [18, 54], "modul": 2}})
        )
        .unwrap_err()
        .contains("modul"));
        // and turn together
        let study = json!({"seconds": 0.2, "joints": [{"body": "pinion", "motor": "speed", "speed": 300, "within": 0.05}, {"body": "wheel", "mate": 0, "brake": 6}]});
        let said = call(&mut s, "motion", json!({"study": study})).unwrap();
        assert!(said.contains("100"), "{said}");
    }

    #[test]
    fn inch_and_countersunk_screws_and_cut_threads_are_made_by_the_assistant() {
        let mut s = Session::default();
        let plate = json!({"shape": "box", "size": [60, 40, 20], "name": "plate"});
        call(&mut s, "create", plate).unwrap();
        let hole = json!({"body": "plate", "at": [30, 20, 20], "size": "1/4-20 UNC", "kind": "countersink"});
        call(&mut s, "hole", hole).unwrap();
        let screw = json!({"kind": "inch_flat_screw", "in": "plate"});
        let made = call(&mut s, "fastener", screw).unwrap();
        assert!(
            made.contains("ASME B18.3") && made.contains("1⁄4-20"),
            "{made}"
        );
        // flush in its countersink: nothing overlaps
        let clash = call(&mut s, "interference", json!({})).unwrap();
        assert!(clash.contains("no"), "{clash}");
        // (a metric kind has no size for that hole)
        let metric = json!({"kind": "hex_nut", "in": "plate"});
        assert!(call(&mut s, "fastener", metric).is_err());

        let volume = |s: &mut Session, detail: &str| {
            let bolt =
                json!({"kind": "hex_bolt", "size": "m8 X 1", "length": 16, "detail": detail});
            call(s, "fastener", bolt).map(|_| {
                let last = s.bodies.len() - 1;
                crate::model::build(&s.bodies[last].geom).volume
            })
        };
        let [simple, full, cut] =
            ["simple", "full", "threaded"].map(|d| volume(&mut s, d).unwrap());
        assert!(simple > full && full > 1.05 * cut, "{simple} {full} {cut}");
        assert!(volume(&mut s, "half").unwrap_err().contains("threaded"));
        let washer = json!({"kind": "washer", "size": "M8", "detail": "threaded"});
        assert!(call(&mut s, "fastener", washer)
            .unwrap_err()
            .contains("no thread"));
        let short = json!({"kind": "countersunk_screw", "size": "M8", "length": 4});
        assert!(call(&mut s, "fastener", short)
            .unwrap_err()
            .contains("too short"));
    }

    #[test]
    fn bolts_go_into_holes_and_bodies_get_colour_and_material() {
        let mut s = Session::default();
        call(
            &mut s,
            "create",
            json!({"shape": "box", "size": [60, 40, 12], "name": "plate"}),
        )
        .unwrap();
        for x in [15, 45] {
            call(
                &mut s,
                "hole",
                json!({"body": "plate", "at": [x, 20, 12], "size": "M8", "kind": "counterbore"}),
            )
            .unwrap();
        }
        let made = call(
            &mut s,
            "fastener",
            json!({"kind": "socket_screw", "in": "plate", "every": true}),
        )
        .unwrap();
        assert_eq!(made.lines().count(), 2, "{made}");
        assert!(made.contains("ISO 4762 M8x"), "{made}");
        // sunk into the counterbore: nothing overlaps
        assert!(call(&mut s, "interference", json!({}))
            .unwrap()
            .contains("no"));
        let made = call(
            &mut s,
            "fastener",
            json!({"kind": "hex_nut", "in": "plate", "at": [45, 20, 12]}),
        )
        .unwrap();
        assert!(
            made.contains("ISO 4032 M8") && made.contains("45") && made.contains("0.0]"),
            "{made}"
        );
        assert!(
            call(&mut s, "fastener", json!({"kind": "washer", "size": "M7"}))
                .unwrap_err()
                .contains("M8")
        );
        call(
            &mut s,
            "look",
            json!({"bodies": ["plate"], "colour": "#3366cc", "material": "aluminium"}),
        )
        .unwrap();
        let b = &s.bodies[0];
        assert!((b.color[2] - 0.8).abs() < 1e-6 && b.density == 2.70e-3 && b.visible);
        assert!(call(
            &mut s,
            "look",
            json!({"bodies": ["plate"], "colour": "blue"})
        )
        .is_err());
    }

    #[test]
    fn parts_are_written_about_and_counted() {
        let mut s = Session::default();
        for (name, size) in [("plate", 40), ("lid", 30), ("cap", 20)] {
            let args = json!({"shape": "box", "size": [size, 20, 5], "name": name});
            call(&mut s, "create", args).unwrap();
        }
        let args = json!({"of": ["lid"], "number": "P-002", "description": "a lid", "fields": {"Finish": "zinc"}});
        let said = call(&mut s, "part_data", args).unwrap();
        let said: Value = serde_json::from_str(&said).unwrap();
        let want =
            json!({"lid": {"Part number": "P-002", "Description": "a lid", "Finish": "zinc"}});
        assert_eq!(said, want);
        call(
            &mut s,
            "look",
            json!({"bodies": ["lid"], "material": "steel"}),
        )
        .unwrap();
        // the others get what is free
        let csv = call(&mut s, "bill_of_materials", json!({"like": "P-001"})).unwrap();
        let rows: Vec<&str> = csv.lines().collect();
        assert_eq!(
            rows,
            [
                "Item,Part number,Name,Description,Qty,Material,Unit mass,Total mass,Finish",
                "1,P-001,plate,,1,Not set,,,",
                "2,P-002,lid,a lid,1,Steel,23.550000,23.550000,zinc",
                "3,P-003,cap,,1,Not set,,,",
            ]
        );
        assert!(call(&mut s, "bill_of_materials", json!({"like": "P"})).is_err());
        assert!(call(&mut s, "part_data", json!({"of": ["nothing"]})).is_err());
        // cleared: the column is gone with it
        let clear = json!({"of": ["lid"], "description": "", "fields": {"Finish": ""}});
        call(&mut s, "part_data", clear).unwrap();
        let csv = call(&mut s, "bill_of_materials", json!({})).unwrap();
        assert!(csv.starts_with("Item,Part number,Name,Qty,"), "{csv}");
    }
}
