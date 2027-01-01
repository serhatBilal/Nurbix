//! The MCP server's tool for hoses: one between two places, in the shape it takes by itself, as
//! the program's own window makes them.

use crate::derived::Make;
use crate::hosing::{stub, Grip, Hose, HoseEnd};
use crate::mcp::{string, text, vec3, Session};
use crate::mcp_pipes::{a3, edge_of, number, short};
use crate::model::Geometry;
use crate::piping::Stop;
use nurbix_brep::hose::{hose_size, SIZES};
use nurbix_brep::EdgeRef;
use serde_json::{json, Value};

pub(crate) fn tools() -> Vec<Value> {
    let number = json!({"type": "number"});
    let point = json!({"type": "array", "items": number});
    let stop = json!({"type": "object", "properties": {
        "point": point,
        "body": {"type": "string", "description": "the body whose opening it begins or ends at (the end of a pipe, a thread, a hole), or a clip it goes through"},
        "edge": {"type": "integer", "description": "the round edge of that opening, by its number in `edges`"},
        "near": {"type": "array", "items": number, "description": "in place of `edge`: the opening nearest to this point"}}});
    let sizes: Vec<&str> = SIZES.iter().map(|s| s.name).collect();
    let end = json!({"type": "object", "properties": {
        "held": {"type": "string", "enum": ["plain", "pushed", "nut"], "description": "plain, pushed on a pipe with a clamp, or by a crimped fitting with a 24° cone and a nut"},
        "takes": {"type": "number", "description": "how far it is pushed on, or how long the fitting is before the hose begins"}}});
    vec![
        json!({"name": "hose", "description": "A hose as one body with its fittings or clamps, in the shape it takes by itself: bent as evenly as it can be, and hanging if `droop` tells how soft it is. It goes `through` stops in order: openings of bodies at its ends, points and clips between. Without a `length` it is the shortest that is nowhere bent tighter than its least radius. Without a `size` it takes the one that goes with the pipe or thread it begins at. Tells its length, the cut length, its tightest bend and where that is, and the parts list. With `body` a hose made before is laid anew, keeping what is not given.",
        "inputSchema": {"type": "object", "properties": {
            "name": {"type": "string"},
            "body": {"type": "string", "description": "a hose made before, to change"},
            "through": {"type": "array", "items": stop, "description": "two stops or more"},
            "size": {"type": "string", "enum": sizes, "description": "hydraulic hose with one or two braids of wire (EN 853)"},
            "inside": {"type": "number", "description": "in place of `size`: its inside diameter"},
            "outside": {"type": "number", "description": "and its outside diameter"},
            "radius": {"type": "number", "description": "the least radius it may be bent to"},
            "begins": end, "ends": end,
            "straight": {"type": "number", "description": "how far it goes straight from what holds it"},
            "length": {"type": ["number", "null"], "description": "from end to end with its fittings; null for the shortest"},
            "droop": {"type": ["number", "null"], "description": "how far the free end of a metre of it droops, held level at the other end: it hangs by its weight then; null for a hose without weight"}}}}),
    ]
}

impl Session {
    pub(crate) fn hose(&mut self, args: &Value) -> Result<Value, String> {
        self.refresh();
        let old = match args.get("body").and_then(Value::as_str) {
            None => None,
            Some(name) => {
                let i = self.index(name)?;
                match &self.bodies[i].geom {
                    Geometry::Linked {
                        from,
                        make: Make::Hose(h),
                    } => Some((i, from.clone(), (**h).clone())),
                    _ => return Err(format!("'{name}' is no hose")),
                }
            }
        };
        let base = hose_size("2SN DN 12").ok_or("no sizes")?;
        let (at, mut from, mut h) = match old {
            Some((i, from, h)) => (Some(i), from, h),
            None => (None, Vec::new(), Hose::of(base)),
        };
        // how wide the stubs at its ends are
        let mut stubs = [None; 2];
        match args.get("through").and_then(Value::as_array) {
            Some(all) if all.len() > 1 => {
                (from, h.stops) = (Vec::new(), Vec::new());
                let mut held: Vec<(u64, usize)> = Vec::new();
                for (i, v) in all.iter().enumerate() {
                    let v = match v {
                        Value::Array(_) => json!({"point": v}),
                        v => v.clone(),
                    };
                    if let Some(p) = vec3(v.get("point"), "point")? {
                        h.stops.push(Stop::At(a3(p)));
                        continue;
                    }
                    let name = string(&v, "body")
                        .map_err(|_| "a stop is a 'point' or a 'body' with an opening")?;
                    let (s, part) = self.source(name)?;
                    let id = s.body.unwrap_or(0);
                    let k = match held.iter().find(|n| n.0 == id) {
                        Some(n) => n.1,
                        None => {
                            from.push(s);
                            held.push((id, from.len() - 1));
                            from.len() - 1
                        }
                    };
                    let e = edge_of(&part, name, &v)?;
                    let end = match i {
                        0 => Some(0),
                        i if i + 1 == all.len() => Some(1),
                        _ => None,
                    };
                    if let Some(k) = end {
                        stubs[k] = stub(&part, e);
                    }
                    h.stops.push(Stop::Opening(k, EdgeRef::of(&part, e)));
                }
            }
            Some(_) => return Err("'through' needs two stops or more".into()),
            None if at.is_none() => return Err("a hose needs 'through'".into()),
            None => {}
        }
        let new = at.is_none();
        match (
            args.get("size").and_then(Value::as_str),
            number(args, "inside")?,
            number(args, "outside")?,
        ) {
            (Some(n), ..) => {
                let all = || {
                    let all: Vec<&str> = SIZES.iter().map(|s| s.name).collect();
                    format!("there is no size '{n}', there are {}", all.join(", "))
                };
                h.take(hose_size(n).ok_or_else(all)?);
            }
            (None, Some(d), out) => {
                h.own(d);
                h.od = out.unwrap_or(h.od);
            }
            (None, None, Some(d)) if h.name.is_empty() => h.od = d,
            (None, None, Some(_)) => return Err("'outside' goes with 'inside'".into()),
            _ if new => {
                if let Some(s) = stubs[0].or(stubs[1]) {
                    h.fit(&s);
                }
            }
            _ => {}
        }
        h.radius = number(args, "radius")?.unwrap_or(h.radius);
        // (on a stub it is held as that asks for)
        for (k, d) in stubs.iter().enumerate() {
            if let Some(grip) = d.and_then(|d| h.grip_on(&d)) {
                h.ends[k] = HoseEnd::usual(grip, h.id);
            }
        }
        for (k, key) in ["begins", "ends"].into_iter().enumerate() {
            let Some(e) = args.get(key) else { continue };
            if let Some(g) = e.get("held").and_then(Value::as_str) {
                let g = Grip::of(g).ok_or(format!("'{key}' is held plain, pushed or nut"))?;
                h.ends[k] = HoseEnd::usual(g, h.id);
            }
            h.ends[k].take = number(e, "takes")?.unwrap_or(h.ends[k].take);
        }
        h.straight = number(args, "straight")?.unwrap_or(h.straight);
        if args.get("length").is_some() {
            h.length = number(args, "length")?;
        }
        if args.get("droop").is_some() {
            h.droop = number(args, "droop")?;
        }
        // (told with the place it is about)
        let mut parts = std::collections::HashMap::new();
        for (k, s) in from.iter().enumerate() {
            parts.insert(k, s.part()?);
        }
        if let Err(w) = h.lay(&parts) {
            let at = a3(w.at).map(short);
            return Err(format!("hose failed: {} (at {at:?})", w.what));
        }
        let made = h.made(&from).map_err(|e| format!("hose failed: {e}"))?;
        let list: Vec<Value> = (made.rows.iter())
            .map(|r| {
                let [what, size, standard] = r.what.text();
                let kg = made.mass(r, crate::frames::STEEL).map(short);
                json!({"count": r.count, "part": what, "size": size, "standard": standard,
                    "kg_each": kg})
            })
            .collect();
        let (round, place) = made.laid.rod.tightest();
        let mut told = json!({"length": short(made.laid.rod.length), "cut": short(made.laid.cut()),
            "least_radius": h.radius, "tightest_bend": short(round), "at": a3(place).map(short),
            "parts": list});
        if !made.laid.good {
            told["warning"] = json!("it is bent tighter than its least radius: try another length, or lead it another way");
        }
        if made.laid.loops(h.radius) {
            told["loops"] = json!("it has to go round in loops to keep its radius: move its points, or lead it another way");
        }
        let name = match at {
            Some(i) => {
                let make = Make::Hose(Box::new(h));
                self.change(i, Geometry::Linked { from, make }, Vec::new())?;
                self.refresh();
                self.bodies[i].name.clone()
            }
            None => {
                self.linked(args, "hose", from, Make::Hose(Box::new(h)))?;
                self.bodies[self.bodies.len() - 1].name.clone()
            }
        };
        told["body"] = json!(name);
        Ok(text(told.to_string()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn call(s: &mut Session, name: &str, args: Value) -> Result<Value, String> {
        let ask = json!({"jsonrpc": "2.0", "id": 1, "method": "tools/call", "params": {"name": name, "arguments": args}});
        let told = s.handle(&ask.to_string()).expect("an answer");
        let v: Value = serde_json::from_str(&told).unwrap();
        let r = &v["result"];
        let said = r["content"][0]["text"].as_str().unwrap_or("").to_string();
        match r["isError"].as_bool().unwrap_or(false) || v.get("error").is_some() {
            true => Err(said),
            false => Ok(serde_json::from_str(&said).unwrap_or(Value::String(said))),
        }
    }

    #[test]
    fn a_hose_between_two_pipes() {
        let mut s = Session::default();
        let mut ok = |name: &str, args: Value| {
            call(&mut s, name, args.clone()).unwrap_or_else(|e| panic!("{name} {args}: {e}"))
        };
        ok(
            "pipes",
            json!({"name": "stubs", "lines": [
                {"through": [[0, 0, 0], [0, 0, 80]], "size": "16 mm"},
                {"through": [[500, 0, 0], [500, 0, 80]], "size": "16 mm"}]}),
        );
        let ends =
            json!([{"body": "stubs", "near": [0, 0, 80]}, {"body": "stubs", "near": [500, 0, 80]}]);
        let told = ok("hose", json!({"name": "hose", "through": ends}));
        // (one kind of mouth is the bore, 12 wide: the stub round it gives the size)
        assert!(
            told["parts"][0]["size"].as_str().unwrap().contains("DN 16"),
            "{told}"
        );
        assert_eq!(told["parts"][1]["part"], "Hose clamp");
        assert!(told["tightest_bend"].as_f64() >= Some(200.0), "{told}");
        let long = told["length"].as_f64().unwrap();
        let anew = ok(
            "hose",
            json!({"body": "hose", "length": long + 300.0, "droop": 200}),
        );
        assert!(
            (anew["length"].as_f64().unwrap() - long - 300.0).abs() < 0.02,
            "{anew}"
        );
        let e = call(&mut s, "hose", json!({"body": "hose", "length": 300}));
        assert!(e.unwrap_err().contains("too short to reach"));
    }
}
