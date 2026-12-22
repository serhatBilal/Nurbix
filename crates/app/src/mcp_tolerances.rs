//! The MCP tool that gives datums, sizes, tolerance frames, surface texture and notes to the
//! faces of a body (see `crate::callout`).

use crate::callout::{self, Callout, Says, Size};
use crate::mcp::{num, string, text, Session};
use crate::model::FaceRef;
use nurbix_brep::Part;
use nurbix_mesh::drawing::gdt::{Characteristic, Frame, Material};
use nurbix_mesh::drawing::{placed::Look, Removal};
use nurbix_nurbs::Vec3;
use serde_json::{json, Value};

pub(crate) fn tools() -> Vec<Value> {
    let planes = callout::PLANES.map(|p| p.0.to_lowercase());
    let tolerance = json!({"type": "object", "properties": {
        "kind": {"type": "string", "enum": Characteristic::ALL.map(Characteristic::key)},
        "zone": {"type": "number", "description": "mm"},
        "round": {"type": "boolean", "description": "a round zone (Ø) about an axis"},
        "material": {"type": "string", "enum": ["max", "least"], "description": "(M) or (L)"},
        "datums": {"type": "array", "maxItems": 3, "items": {"type": "string"}, "description": "in order: \"A\", \"B(M)\", \"A-B\" for a common datum"}
    }, "required": ["kind", "zone"]});
    vec![
        json!({"name": "tolerances", "description": "Dimensions and tolerances (PMI) on the faces of a body, kept with it: they follow the model, are shown in 3D and go into STEP files (AP242) as semantic PMI. Each of `add` is given to `faces` (numbers from `faces`; a pattern of holes: one face of each) and says one thing: a `datum` letter, a `size` (of holes, pins and balls; with `to` the distance or angle to that face), a `tolerance` frame, a surface `finish` (Ra) or a `note` (without `faces`: of the whole part). Give datums before the frames that name them. What the standards do not allow of such a face is refused. Without `add` and `remove`: says what the body has, by number.",
               "inputSchema": {"type": "object", "properties": {
                   "body": {"type": "string"},
                   "add": {"type": "array", "items": {"type": "object", "properties": {
                       "faces": {"type": "array", "items": {"type": "integer"}},
                       "to": {"type": "integer"},
                       "datum": {"type": "string"},
                       "size": {"type": "object", "properties": {
                           "radius": {"type": "boolean"},
                           "before": {"type": "string"}, "after": {"type": "string", "description": "as \" H7\": a fit is written to STEP as one"},
                           "look": {"type": "string", "enum": Look::ALL.map(Look::name), "description": "basic: theoretically exact, boxed; reference: in brackets"},
                           "plus": {"type": "number", "description": "the upper deviation"}, "minus": {"type": "number", "description": "the lower deviation, below 0 for less"}}},
                       "tolerance": tolerance,
                       "finish": {"type": "number", "description": "Ra in micrometres"},
                       "removal": {"type": "string", "enum": ["required", "prohibited"], "description": "with `finish`: of material"},
                       "note": {"type": "string"},
                       "plane": {"type": "string", "enum": planes, "description": "the plane it is read on; the best one if left out"}
                   }}},
                   "remove": {"type": "array", "items": {"type": "integer"}, "description": "numbers as last listed, or [] for none"}
               }, "required": ["body"]}}),
    ]
}

fn frame(v: &Value) -> Result<Frame, String> {
    let key = string(v, "kind")?;
    let word = |k: &str| v.get(k).and_then(Value::as_str).unwrap_or_default();
    let mut datums = Vec::new();
    for d in v
        .get("datums")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
    {
        let d = d.as_str().ok_or("'datums' are letters")?.trim();
        datums.push(match (d.strip_suffix("(M)"), d.strip_suffix("(L)")) {
            (Some(l), _) => (l.trim().to_string(), Material::Maximum),
            (_, Some(l)) => (l.trim().to_string(), Material::Least),
            _ => (d.to_string(), Material::Any),
        });
    }
    Ok(Frame {
        what: Characteristic::of_key(key).ok_or_else(|| format!("no tolerance '{key}'"))?,
        zone: num(v, "zone")?,
        round: v.get("round").and_then(Value::as_bool).unwrap_or(false),
        material: Material::of_key(word("material")).ok_or("'material' is max or least")?,
        datums,
    })
}

fn says(v: &Value) -> Result<Says, String> {
    let there = |k: &str| v.get(k).is_some_and(|x| !x.is_null());
    let kinds: Vec<&str> = ["datum", "size", "tolerance", "finish", "note"]
        .iter()
        .filter(|k| there(k))
        .copied()
        .collect();
    let kind = match kinds[..] {
        [one] => one,
        // a face to go to is a distance
        [] if there("to") => "size",
        _ => return Err("say one thing: datum, size, tolerance, finish or note".into()),
    };
    Ok(match kind {
        "datum" => Says::Datum(string(v, "datum")?.into()),
        "note" => Says::Note(string(v, "note")?.into()),
        "tolerance" => Says::Frame(frame(&v["tolerance"])?),
        "finish" => Says::Finish(
            num(v, "finish")?,
            match v.get("removal").and_then(Value::as_str) {
                None => Removal::Any,
                Some("required") => Removal::Required,
                Some("prohibited") => Removal::Prohibited,
                Some(_) => return Err("'removal' is required or prohibited".into()),
            },
        ),
        _ => {
            let s = v.get("size").unwrap_or(&Value::Null);
            let given = |k: &str| s.get(k).and_then(Value::as_f64);
            let word = |k: &str| s.get(k).and_then(Value::as_str).unwrap_or_default();
            Says::Size(Size {
                radius: s.get("radius").and_then(Value::as_bool),
                before: word("before").into(),
                after: word("after").into(),
                look: match word("look") {
                    "" => Look::Plain,
                    w => Look::of_name(w).ok_or("'look' is plain, basic or reference")?,
                },
                limits: match (given("plus"), given("minus")) {
                    (None, None) => None,
                    (up, low) => Some([up.unwrap_or(0.0), low.unwrap_or(0.0)]),
                },
            })
        }
    })
}

fn face(part: &Part, v: &Value) -> Result<FaceRef, String> {
    let i = v.as_u64().ok_or("faces are given by their numbers")? as usize;
    FaceRef::of(part, i)
        .ok_or_else(|| format!("there is no face {i} (0 to {})", part.faces.len() - 1))
}

impl Session {
    pub(crate) fn tolerances(&mut self, args: &Value) -> Result<Value, String> {
        self.refresh();
        let name = string(args, "body")?.to_string();
        let i = self.index(&name)?;
        let built = self.cache.get(self.bodies[i].id).cloned();
        let built = built.ok_or("the body is not built")?;
        let part = built
            .part
            .clone()
            .ok_or_else(|| format!("'{name}' has no exact faces"))?;
        // (all of it or nothing)
        let mut all = self.bodies[i].callouts.clone();
        if args.get("remove").is_some_and(|r| !r.is_null()) {
            let gone = crate::mcp::indices(args, "remove")?;
            if let Some(n) = gone.iter().find(|n| **n < 1 || **n > all.len()) {
                return Err(format!("there is no callout {n}"));
            }
            let mut k = 0;
            all.retain(|_| {
                k += 1;
                !gone.contains(&k)
            });
        }
        let add = args.get("add").and_then(Value::as_array);
        for (n, v) in add.into_iter().flatten().enumerate() {
            let bad = |e: String| format!("callout {} of 'add': {e}", n + 1);
            let on = v
                .get("faces")
                .and_then(Value::as_array)
                .into_iter()
                .flatten()
                .map(|f| face(&part, f))
                .collect::<Result<Vec<_>, _>>()
                .map_err(bad)?;
            let to = v
                .get("to")
                .filter(|t| !t.is_null())
                .map(|t| face(&part, t))
                .transpose()
                .map_err(bad)?;
            let c = Callout {
                on,
                to,
                says: says(v).map_err(bad)?,
                dir: Vec3::ZERO,
                up: Vec3::ZERO,
                place: [0.0; 3],
            };
            let k = callout::settle(&built, &mut all, c);
            callout::check(&part, &all, Some(k), &all[k]).map_err(|e| bad(e.into()))?;
            if let Some(p) = v.get("plane").and_then(Value::as_str) {
                let p = callout::PLANES
                    .iter()
                    .position(|q| q.0.eq_ignore_ascii_case(p))
                    .ok_or_else(|| bad(format!("no plane '{p}'")))?;
                callout::turn_to(&built, &mut all, k, p);
            }
        }
        let mut lines = vec![format!("{name}: {} callouts", all.len())];
        for (k, c) in all.iter().enumerate() {
            let on: Vec<String> =
                c.on.iter()
                    .chain(&c.to)
                    .map(|f| f.found(&part).map_or("gone".into(), |f| f.to_string()))
                    .collect();
            let on = if on.is_empty() {
                "the whole part".into()
            } else {
                format!("faces {}", on.join(", "))
            };
            let wrong = callout::check(&part, &all, Some(k), c).err();
            lines.push(format!(
                "{}: {} on {on}{}",
                k + 1,
                callout::text(&part, c),
                wrong.map_or(String::new(), |e| format!(" (not shown: {e})")),
            ));
        }
        self.bodies[i].callouts = all;
        // (every component of the part it is of has them)
        self.refresh();
        Ok(text(lines.join("\n")))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn call(s: &mut Session, name: &str, args: Value) -> (String, bool) {
        let line = json!({"jsonrpc": "2.0", "id": 1, "method": "tools/call",
            "params": {"name": name, "arguments": args}})
        .to_string();
        let v: Value = serde_json::from_str(&s.handle(&line).unwrap()).unwrap();
        let r = &v["result"];
        (
            r["content"][0]["text"].as_str().unwrap_or("").to_string(),
            r["isError"].as_bool().unwrap_or(false),
        )
    }

    #[test]
    fn a_part_is_toleranced_and_written_to_step() {
        let mut s = Session::default();
        call(
            &mut s,
            "create",
            json!({"shape": "box", "name": "plate", "size": [60, 30, 10]}),
        );
        let (t, e) = call(
            &mut s,
            "hole",
            json!({"body": "plate", "at": [15, 15, 10], "direction": [0, 0, -1], "diameter": 8}),
        );
        assert!(!e, "{t}");
        let (t, _) = call(&mut s, "faces", json!({"body": "plate"}));
        let list: Vec<Value> = serde_json::from_str(&t).unwrap();
        let number = |what: &str| -> u64 {
            let f = list.iter().find(|f| f["kind"] == what);
            f.and_then(|f| f["index"].as_u64()).expect("such a face")
        };
        let (hole, flat) = (number("cylinder"), number("plane"));
        let (t, e) = call(
            &mut s,
            "tolerances",
            json!({"body": "plate", "add": [
                {"faces": [flat], "datum": "A"},
                {"faces": [hole], "size": {"after": " H7"}},
                {"faces": [hole], "tolerance": {"kind": "position", "zone": 0.1, "round": true, "material": "max", "datums": ["A"]}, "plane": "top"},
                {"faces": [flat], "finish": 1.6, "removal": "required"},
                {"note": "Deburr"}
            ]}),
        );
        assert!(!e, "{t}");
        assert!(t.contains("2: Ø8 H7 on faces"), "{t}");
        assert!(t.contains("3: Position Ø0.1 (M) | A on faces"), "{t}");
        assert!(t.contains("5: Deburr on the whole part"), "{t}");
        for bad in [
            json!({"faces": [flat], "datum": "A"}),
            json!({"faces": [flat], "tolerance": {"kind": "cylindricity", "zone": 0.1}}),
            json!({"faces": [hole], "tolerance": {"kind": "position", "zone": 0.1, "datums": ["Z"]}}),
            json!({"faces": [999], "datum": "B"}),
            json!({"faces": [flat]}),
            json!({"faces": [flat], "datum": "B", "note": "two"}),
        ] {
            let (t, e) = call(&mut s, "tolerances", json!({"body": "plate", "add": [bad]}));
            assert!(e, "{t}");
        }
        let (t, e) = call(
            &mut s,
            "tolerances",
            json!({"body": "plate", "remove": [4]}),
        );
        assert!(!e && t.contains("4 callouts") && !t.contains("Ra"), "{t}");
        // moved with the body
        let (t, e) = call(
            &mut s,
            "transform",
            json!({"body": "plate", "axis": [1, 0, 0], "angle": 90, "translate": [5, 0, 0], "scale": 2}),
        );
        assert!(!e, "{t}");
        let (t, e) = call(&mut s, "tolerances", json!({"body": "plate"}));
        assert!(!e && !t.contains("gone") && !t.contains("not shown"), "{t}");
        assert!(t.contains("Ø16 H7"), "{t}");
        // kept with the project and written to STEP
        let dir = std::env::temp_dir().join(format!("nurbix-tol-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let file = |n: &str| dir.join(n).to_string_lossy().to_string();
        for f in ["p.nbx", "p.step"] {
            let (t, e) = call(&mut s, "export", json!({"path": file(f)}));
            assert!(!e, "{t}");
        }
        let mut again = Session::default();
        let (t, e) = call(&mut again, "open", json!({"path": file("p.nbx")}));
        assert!(!e, "{t}");
        assert_eq!(again.bodies[0].callouts, s.bodies[0].callouts);
        let step = std::fs::read_to_string(file("p.step")).unwrap();
        std::fs::remove_dir_all(&dir).ok();
        assert!(step.contains("AP242") && step.contains("POSITION_TOLERANCE"));
        assert!(step.contains("LIMITS_AND_FITS('H','hole','7'"));
    }
}
