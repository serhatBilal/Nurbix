//! The assistant's `feature_pattern`: holes, cuts and bosses of a body copied as one step more
//! of its history (see `pattern`).

use crate::mcp::{string, text, vec3, Session};
use crate::model::Geometry;
use crate::params;
use crate::pattern::{Layout, Pattern, PatternKind};
use nurbix_nurbs::Vec3;
use serde_json::{json, Value};

pub(crate) fn tools() -> Vec<Value> {
    let amount = crate::mcp::amount_schema();
    let point = json!({"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3});
    vec![
        json!({"name": "feature_pattern", "description": "Holes, cuts and bosses of a body (its steps by number, as `steps` tells them; default the last that can be copied) copied as one step more of its history, which follows them when they change. One of: `row` (the way `along`, `spacing`, `count` with the first; with `along2`, `spacing2`, `count2` a grid), `circle` (round `axis` through `origin`, `count` with the first over `angle` degrees, default 360), `mirror` (across the plane through `point` with `normal`), `points` (each [x, y, z] or [x, y, z, turned by degrees]: where the middle of the first feature comes, as seen square to its face), `fill` (all over the flat face number `face`, default the one the first feature is on: `spacing`, `margin` to the outlines and other holes, `layout` staggered, square or rings, `angle` of the rows). `skip` leaves copies out by their numbers [i, j], counted from the first (0). Answers with the numbers of the copies.",
        "inputSchema": {"type": "object", "properties": {
            "body": {"type": "string"},
            "steps": {"type": "array", "items": {"type": "integer", "minimum": 1}},
            "row": {"type": "object", "properties": {"along": point, "spacing": amount, "count": amount,
                "along2": point, "spacing2": amount, "count2": amount}, "required": ["along", "spacing", "count"]},
            "circle": {"type": "object", "properties": {"axis": point, "origin": point, "count": amount,
                "angle": amount}, "required": ["axis", "count"]},
            "mirror": {"type": "object", "properties": {"normal": point, "point": point}, "required": ["normal"]},
            "points": {"type": "array", "items": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 4}},
            "fill": {"type": "object", "properties": {"face": {"type": "integer", "minimum": 0}, "spacing": amount,
                "margin": amount, "layout": {"type": "string", "enum": ["staggered", "square", "rings"]},
                "angle": amount}, "required": ["spacing"]},
            "skip": {"type": "array", "items": {"type": "array", "items": {"type": "integer"}, "minItems": 2, "maxItems": 2}}},
            "required": ["body"]}}),
    ]
}

impl Session {
    pub(crate) fn feature_pattern(&mut self, args: &Value) -> Result<Value, String> {
        let (body, _) = self.part_of(string(args, "body")?)?;
        let i = self.index(&body)?;
        let base = match self.under(i) {
            Some(base) => base,
            None => return Err("this body is scaled where it stands already".into()),
        };
        let part = base.geom.part().ok_or("the body is not a solid")?;
        let can = crate::pattern::seeds(&base.geom);
        let mut seeds: Vec<u32> = match args.get("steps") {
            None => can.last().copied().into_iter().collect(),
            Some(v) => {
                let all = v.as_array().ok_or("'steps' are numbers of steps")?;
                let all = all.iter().map(|k| k.as_u64().map(|k| k as u32));
                all.collect::<Option<_>>()
                    .ok_or("'steps' are numbers of steps")?
            }
        };
        if let Some(bad) = seeds.iter().find(|k| !can.contains(k)) {
            return Err(format!("step {bad} is no hole, cut or boss to copy"));
        }
        if seeds.is_empty() {
            return Err("the body has no hole, cut or boss to copy".into());
        }
        let k = params::line_len(&base.geom) as u32;
        // (its place in the world, for the directions and points told there)
        let to_local = self.bodies[i].world_xform().inverse();
        let a = |v: Vec3| [v.x, v.y, v.z];
        let way = |v: Option<&Value>, key: &str| -> Result<Option<[f64; 3]>, String> {
            let Some(v) = vec3(v, key)? else {
                return Ok(None);
            };
            let v = to_local.dir(v);
            match v.length() {
                l if l > 1e-12 => Ok(Some(a(v * (1.0 / l)))),
                _ => Err(format!("'{key}' needs a direction")),
            }
        };
        let at = |v: Option<&Value>, key: &str| -> Result<[f64; 3], String> {
            Ok(a(to_local.point(vec3(v, key)?.unwrap_or(Vec3::ZERO))))
        };
        let mut bound = Vec::new();
        let mut amount = |v: &Value, key: &str, field: &str, or: Option<f64>| {
            let v = match (v.get(key), or) {
                (None, Some(or)) => return Ok(or),
                (v, _) => self.amount(v, key)?,
            };
            bound.push((vec![k], field.to_string(), v.expr));
            Ok::<f64, String>(v.v)
        };
        let mut pattern = Pattern::new(seeds.remove(0), PatternKind::none());
        let given = ["row", "circle", "mirror", "points", "fill"];
        let mut given = given.iter().filter_map(|k| Some((*k, args.get(*k)?)));
        let (Some((name, v)), None) = (given.next(), given.next()) else {
            return Err("give one of row, circle, mirror, points and fill".into());
        };
        pattern.kind = match name {
            "row" => {
                let dir = way(v.get("along"), "along")?.ok_or("'along' is missing")?;
                let dir2 = way(v.get("along2"), "along2")?;
                PatternKind::Linear {
                    dir,
                    count: amount(v, "count", "Count", None)?,
                    step: amount(v, "spacing", "Spacing", None)?,
                    count2: match dir2 {
                        Some(_) => amount(v, "count2", "Count 2", None)?,
                        None => 1.0,
                    },
                    step2: match dir2 {
                        Some(_) => amount(v, "spacing2", "Spacing 2", None)?,
                        None => 1.0,
                    },
                    dir2: dir2.unwrap_or([0.0, 0.0, 1.0]),
                }
            }
            "circle" => PatternKind::Circular {
                point: at(v.get("origin"), "origin")?,
                dir: way(v.get("axis"), "axis")?.ok_or("'axis' is missing")?,
                count: amount(v, "count", "Count", None)?,
                angle: amount(v, "angle", "Angle (°)", Some(360.0))?,
            },
            "mirror" => PatternKind::Mirror {
                point: at(v.get("point"), "point")?,
                normal: way(v.get("normal"), "normal")?.ok_or("'normal' is missing")?,
            },
            _ => {
                let (solids, middle, _) = crate::pattern::laid(&base.geom, &part, &pattern)
                    .ok_or("the feature cannot be made")?;
                let own = crate::pattern::face_under(&part, &solids, middle);
                if name == "points" {
                    let n = own.and_then(|f| crate::seat::plane_of(&part, f));
                    let up = Vec3::new(0.0, 0.0, 1.0);
                    let (x, y) = crate::pattern::across(n.map_or(up, |p| p.1));
                    let mut rows = Vec::new();
                    for p in v.as_array().into_iter().flatten() {
                        let c: Vec<f64> = (p.as_array().into_iter().flatten())
                            .filter_map(Value::as_f64)
                            .collect();
                        let (&[px, py, pz], turn) = match c.len() {
                            3 | 4 => (c.first_chunk().ok_or("")?, c.get(3)),
                            _ => return Err("a point is [x, y, z] or [x, y, z, turn]".into()),
                        };
                        let by = to_local.point(Vec3::new(px, py, pz)) - middle;
                        rows.push([by.dot(x), by.dot(y), turn.copied().unwrap_or(0.0)]);
                    }
                    PatternKind::Points {
                        x: a(x),
                        y: a(y),
                        from: None,
                        at: rows,
                    }
                } else {
                    let f = match v.get("face").and_then(Value::as_u64) {
                        Some(f) => f as usize,
                        None => own.ok_or("say which `face` to fill")?,
                    };
                    if crate::seat::plane_of(&part, f).is_none() {
                        return Err(format!("face {f} is not flat"));
                    }
                    let face = crate::seat::face_ref(&part, f).ok_or("there is no such face")?;
                    PatternKind::Fill {
                        face: face.index,
                        face_at: face.at,
                        face_name: face.name,
                        layout: match v.get("layout").and_then(Value::as_str) {
                            None | Some("staggered") => Layout::Staggered,
                            Some("square") => Layout::Square,
                            Some("rings") => Layout::Rings,
                            Some(other) => return Err(format!("no layout '{other}'")),
                        },
                        spacing: amount(v, "spacing", "Spacing", None)?,
                        margin: amount(v, "margin", "Margin", Some(1.0))?,
                        angle: amount(v, "angle", "Angle (°)", Some(0.0))?,
                    }
                }
            }
        };
        pattern.more = seeds;
        for key in args
            .get("skip")
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
        {
            let n: Vec<i32> = (key.as_array().into_iter().flatten())
                .filter_map(|n| n.as_i64().map(|n| n as i32))
                .collect();
            pattern
                .skip
                .push(*n.first_chunk().ok_or("'skip' is a list of [i, j]")?);
        }
        let laid = crate::pattern::laid(&base.geom, &part, &pattern);
        let (solids, middle, places) = laid.ok_or("no copies can be laid so")?;
        let spot = crate::pattern::look(&part, &pattern.seeds(), &solids).1;
        let middle = spot.unwrap_or(middle);
        let mirror = matches!(pattern.kind, PatternKind::Mirror { .. });
        if places.iter().all(|c| pattern.skip.contains(&c.key)) && !mirror {
            return Err("that leaves no copy".into());
        }
        // where they come, for leaving some out
        let world = self.bodies[i].world_xform();
        let told = |c: &crate::pattern::Place| {
            let p = world.point(c.to.point(middle));
            let out = match pattern.skip.contains(&c.key) {
                true => " left out",
                false => "",
            };
            let [i, j] = c.key;
            format!("[{i}, {j}] at {:.2}, {:.2}, {:.2}{out}", p.x, p.y, p.z)
        };
        let mut list: Vec<String> = places.iter().take(200).map(told).collect();
        if places.len() > 200 {
            list.push(format!("and {} more", places.len() - 200));
        }
        let geom = Geometry::Pattern { base, how: pattern };
        if geom.part().is_none() {
            return Err("a copy leaves the body or fails".into());
        }
        let made = self.change(i, geom, bound)?;
        let mut said = made["content"][0]["text"]
            .as_str()
            .unwrap_or("")
            .to_string();
        if !list.is_empty() {
            said += &format!("\ncopies: {}", list.join("; "));
        }
        Ok(text(said))
    }
}

#[cfg(test)]
mod tests {
    use crate::mcp::{tests::tool, Session};
    use serde_json::{json, Value};

    fn ok(s: &mut Session, name: &str, args: Value) -> String {
        let (t, e) = tool(s, name, args);
        assert!(!e, "{t}");
        t
    }

    /// The round holes of the plate, as the thickness of 10 tells them.
    fn cut(s: &Session) -> f64 {
        let b = s.bodies.iter().find(|b| b.name == "plate").unwrap();
        let part = b.geom.part().unwrap();
        let round = part.faces.iter().filter_map(|f| match f.surface {
            nurbix_brep::Surface::Cylinder { ref frame, radius } => Some(
                (radius * 10.0).round() as i64 * 1_000_000_000
                    + (frame.o.x * 100.0).round() as i64 * 10_000
                    + (frame.o.y * 100.0).round() as i64,
            ),
            _ => None,
        });
        round.collect::<std::collections::HashSet<_>>().len() as f64
    }

    #[test]
    fn features_are_copied_every_way() {
        let mut s = Session::default();
        let plate = json!({"shape": "box", "size": [100, 60, 10], "name": "plate"});
        ok(&mut s, "create", plate);
        for (x, d) in [(10, 4), (20, 2)] {
            let hole = json!({"body": "plate", "at": [x, 10, 10], "diameter": d});
            ok(&mut s, "hole", hole);
        }
        let undone = |s: &mut Session| ok(s, "undo", json!({}));
        for (more, holes) in [
            (
                json!({"row": {"along": [0, 1, 0], "spacing": 10, "count": 4}}),
                5.0,
            ),
            (
                json!({"steps": [1, 2], "row": {"along": [0, 1, 0], "spacing": 10, "count": 4}}),
                8.0,
            ),
            (
                json!({"steps": [1, 2], "skip": [[1, 0]],
                "row": {"along": [0, 1, 0], "spacing": 10, "count": 4}}),
                6.0,
            ),
            (
                json!({"steps": [1], "row": {"along": [0, 1, 0], "spacing": 10, "count": 4,
                "along2": [1, 0, 0], "spacing2": 20, "count2": 3}}),
                13.0,
            ),
            (
                json!({"circle": {"axis": [0, 0, 1], "origin": [25, 30, 0], "count": 6}}),
                7.0,
            ),
            (
                json!({"steps": [1, 2], "mirror": {"normal": [1, 0, 0], "point": [50, 0, 0]}}),
                4.0,
            ),
            (json!({"points": [[40, 40, 10], [50, 40, 0, 45]]}), 4.0),
        ] {
            let mut args = json!({"body": "plate"});
            for (k, v) in more.as_object().unwrap() {
                args[k] = v.clone();
            }
            ok(&mut s, "feature_pattern", args);
            assert_eq!(cut(&s), holes, "{more}");
            undone(&mut s);
        }
        // over the face it is on: told with their numbers, and one then left out by its own
        let mut args = json!({"body": "plate", "steps": [2],
            "fill": {"spacing": 10, "margin": 2, "layout": "square"}});
        let t = ok(&mut s, "feature_pattern", args.clone());
        assert!(t.contains("[3, 2] at 50.00, 30.00, 5.00"), "{t}");
        let all = cut(&s);
        assert!(all > 40.0, "{all}");
        undone(&mut s);
        args["skip"] = json!([[3, 2]]);
        ok(&mut s, "feature_pattern", args);
        assert_eq!(cut(&s), all - 1.0);
        undone(&mut s);
        for (more, want) in [
            (json!({}), "one of row"),
            (json!({"steps": [7], "points": [[1, 1, 1]]}), "step 7"),
            (json!({"points": [[1, 1]]}), "a point is"),
            (json!({"points": []}), "no copy"),
            (
                json!({"row": {"along": [0, 0, 0], "spacing": 1, "count": 2}}),
                "direction",
            ),
            (json!({"fill": {"spacing": 10, "face": 999}}), "not flat"),
        ] {
            let mut args = json!({"body": "plate"});
            for (k, v) in more.as_object().unwrap() {
                args[k] = v.clone();
            }
            let (t, e) = tool(&mut s, "feature_pattern", args);
            assert!(e && t.contains(want), "{t}");
        }
    }

    #[test]
    fn a_pattern_goes_by_the_projects_parameters() {
        let mut s = Session::default();
        ok(&mut s, "parameters", json!({"set": {"n": 3}}));
        let plate = json!({"shape": "box", "size": [100, 60, 10], "name": "plate"});
        ok(&mut s, "create", plate);
        let hole = json!({"body": "plate", "at": [10, 10, 10], "diameter": 4});
        ok(&mut s, "hole", hole);
        let row = json!({"body": "plate", "row": {"along": [1, 0, 0], "spacing": "30 / n", "count": "n"}});
        ok(&mut s, "feature_pattern", row);
        assert_eq!(cut(&s), 3.0);
        ok(&mut s, "parameters", json!({"set": {"n": 6}}));
        assert_eq!(cut(&s), 6.0);
    }
}
