//! The assistant's tools for machine elements: `gears` (a pair worked out, checked for strength
//! and put in mesh) and `element` (a bearing, key, retaining ring, pin, seal or a single gear,
//! on a shaft or in a bore; see [`crate::element`]).

use crate::element::bearing::{Bearing, BearingKind};
use crate::element::insert::{held, key_on, pair, put, On, Round};
use crate::element::mesh_of::Pair;
use crate::element::wear::{carried, Work, STEELS};
use crate::element::{shaft::ring_for, Element, Pin};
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
}
