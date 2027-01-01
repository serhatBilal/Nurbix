//! The MCP server's tools for pipes: the sizes there are, and runs of pipe between openings of
//! bodies, as the program's own window makes them.

use crate::derived::{Make, Source};
use crate::frames::Along;
use crate::mcp::{string, text, vec3, Session};
use crate::model::Geometry;
use crate::piping::{
    bends, flange_at, mouth, opening, openings, size_for, Corner, Course, End, Line, PipeSize,
    Pipes, Stop,
};
use nurbix_brep::piping::sizes::{self, Series};
use nurbix_brep::{EdgeRef, Part};
use nurbix_nurbs::Vec3;
use serde_json::{json, Value};

pub(crate) fn tools() -> Vec<Value> {
    let number = json!({"type": "number"});
    let end = json!({"type": "string", "enum": ["plain", "flange", "blind", "cap"]});
    let stop = json!({"type": "object", "properties": {
        "point": {"type": "array", "items": number, "description": "[x, y, z] it goes through, begins or ends at"},
        "body": {"type": "string", "description": "the body whose opening it begins or ends at"},
        "edge": {"type": "integer", "description": "the round edge of that opening, by its number in `edges`"},
        "near": {"type": "array", "items": number, "description": "in place of `edge`: the opening nearest to this point"},
        "on": {"type": "array", "items": number, "description": "branches off an earlier line of this run, where that is nearest to this point"}}});
    vec![
        json!({"name": "pipe_sizes", "description": "The sizes of pipe there are, with their outside diameters, wall thicknesses and the pressure classes of their flanges: steel pipe by DN (EN 10220) and NPS (ASME B36.10), precision tube (EN 10305).",
        "inputSchema": {"type": "object", "properties": {"series": {"type": "string", "enum": ["dn", "nps", "tube"]}}}}),
        json!({"name": "pipes", "description": "A run of pipe as one body, with the elbows, tees, reducers, flanges, gaskets and caps it needs, all by their standards; or tube bent from one piece. It follows the bodies it joins. Each of `lines` goes `through` stops in order (an opening of a body, a point, a place `on` an earlier line where it branches off) along the axes with as few corners as can be, or straight from stop to stop, or `along` the lines of a body of curves. Without a `size` a line takes that of the flange or hole it begins at. Tells the parts list, the welds, the bends of bent tube, and where pipes run through each other. With `body` a run made before is laid anew, keeping what is not given.",
        "inputSchema": {"type": "object", "properties": {
            "name": {"type": "string"},
            "body": {"type": "string", "description": "a run made before, to change"},
            "lines": {"type": "array", "items": {"type": "object", "properties": {
                "through": {"type": "array", "items": stop},
                "along": {"type": "object", "properties": {"body": {"type": "string"}}, "required": ["body"]},
                "size": {"type": "string", "description": "a name from `pipe_sizes`: `DN 50`, `NPS 2`, `12 mm`"},
                "diameter": {"type": "number", "description": "in place of `size`: the outside diameter of a pipe of its own measures"},
                "wall": {"type": "number", "description": "its wall thickness (default the usual one)"},
                "corners": {"type": "string", "enum": ["elbows", "short", "bent"]},
                "radius": {"type": "number", "description": "of bends"},
                "class": {"type": "string", "description": "of its flanges: `PN 16`, `Class 150`"},
                "begins": end, "ends": end,
                "square": {"type": "boolean", "description": "along the axes (default), else straight from stop to stop"}}}},
            "straight": {"type": "number", "description": "how far it goes straight out of openings at the least"},
            "gap": {"type": "number", "description": "left open at the welds"},
            "gasket": {"type": "number", "description": "how thick the gaskets are (default 2)"},
            "branches": {"type": "string", "enum": ["tees", "welded"], "description": "by tees (default), or the branch cut to the pipe and welded on"}}}}),
    ]
}

pub(crate) fn number(args: &Value, key: &str) -> Result<Option<f64>, String> {
    match args.get(key) {
        None | Some(Value::Null) => Ok(None),
        Some(v) => (v.as_f64().map(Some)).ok_or_else(|| format!("'{key}' must be a number")),
    }
}

pub(crate) fn a3(p: Vec3) -> [f64; 3] {
    [p.x, p.y, p.z]
}

pub(crate) fn short(v: f64) -> f64 {
    (v * 100.0).round() / 100.0
}

/// The round edge a stop means on a body.
pub(crate) fn edge_of(part: &Part, name: &str, v: &Value) -> Result<usize, String> {
    if let Some(e) = v.get("edge") {
        let e = e.as_u64().map(|e| e as usize);
        return e.and_then(|e| mouth(part, e)).ok_or(format!(
            "that edge of '{name}' is no round opening in a flat face"
        ));
    }
    let mut all: Vec<usize> = (0..part.faces.len())
        .flat_map(|f| openings(part, f).into_iter().map(|o| o.0))
        .collect();
    all.sort_unstable();
    all.dedup();
    if let Some(p) = vec3(v.get("near"), "near")? {
        let off = |k: &usize| opening(part, *k).map_or(f64::MAX, |o| (o.at - p).length());
        let best = all.into_iter().min_by(|a, b| off(a).total_cmp(&off(b)));
        return best.ok_or(format!("'{name}' has no round opening in a flat face"));
    }
    if all.iter().any(|k| flange_at(part, *k).is_some()) {
        all.retain(|k| flange_at(part, *k).is_some());
    }
    match all[..] {
        [] => Err(format!("'{name}' has no round opening in a flat face")),
        [one] => Ok(one),
        _ => {
            let told = |k: &usize| {
                let o = opening(part, *k)?;
                let at = a3(o.at).map(short);
                Some(format!("edge {k}: {} across at {at:?}", short(o.d)))
            };
            let all: Vec<String> = all.iter().filter_map(told).collect();
            Err(format!(
                "'{name}' has several openings, say which by 'edge' or 'near': {}",
                all.join("; ")
            ))
        }
    }
}

impl Session {
    pub(crate) fn pipe_sizes(&self, args: &Value) -> Result<Value, String> {
        let want = args.get("series").and_then(Value::as_str);
        let key = |s: Series| match s {
            Series::Dn => "dn",
            Series::Nps => "nps",
            Series::Tube => "tube",
        };
        let all: Vec<Value> = (Series::ALL.into_iter())
            .filter(|s| want.is_none_or(|w| w == key(*s)))
            .map(|s| {
                let sizes: Vec<Value> = (s.sizes().iter())
                    .map(|z| {
                        let mut walls: Vec<f64> = z.walls.iter().map(|w| w.1).collect();
                        walls.dedup();
                        json!({"size": z.name, "diameter": z.od, "walls": walls})
                    })
                    .collect();
                json!({"series": key(s), "is": s.name(), "classes": s.classes(), "sizes": sizes})
            })
            .collect();
        match all.is_empty() {
            true => Err("'series' is dn, nps or tube".into()),
            false => Ok(text(json!(all).to_string())),
        }
    }

    pub(crate) fn pipes(&mut self, args: &Value) -> Result<Value, String> {
        self.refresh();
        let old = match args.get("body").and_then(Value::as_str) {
            None => None,
            Some(name) => {
                let i = self.index(name)?;
                match &self.bodies[i].geom {
                    Geometry::Linked {
                        from,
                        make: Make::Pipes(p),
                    } => Some((i, from.clone(), (**p).clone())),
                    _ => return Err(format!("'{name}' is no pipe run")),
                }
            }
        };
        let base = sizes::size("DN 50").ok_or("no sizes")?;
        let (at, mut from, mut run) = match old {
            Some((i, from, run)) => (Some(i), from, run),
            None => (None, Vec::new(), Pipes::new(PipeSize::of(&base))),
        };
        let lines = args.get("lines").and_then(Value::as_array);
        match lines.filter(|l| !l.is_empty()) {
            Some(l) => {
                (from, run.sizes, run.lines) = (Vec::new(), Vec::new(), Vec::new());
                for l in l {
                    self.pipe_line(l, &mut from, &mut run)?;
                }
            }
            None if at.is_none() => return Err("'lines' needs a line".into()),
            None => {}
        }
        run.lead = number(args, "straight")?.unwrap_or(run.lead);
        run.gap = number(args, "gap")?.unwrap_or(run.gap);
        run.gasket = number(args, "gasket")?.unwrap_or(run.gasket);
        run.welded = match args.get("branches").and_then(Value::as_str) {
            None => run.welded,
            Some("tees") => false,
            Some("welded") => true,
            Some(b) => return Err(format!("branches '{b}': tees or welded")),
        };
        // (told with the place it is about)
        let mut parts = std::collections::HashMap::new();
        for (k, s) in from.iter().enumerate() {
            parts.insert(k, s.part()?);
        }
        let laid = run
            .ready_of(&parts)
            .and_then(|r| nurbix_brep::piping::lay(&r.legs, &r.specs, &r.how));
        if let Err(w) = laid {
            let at = a3(w.at).map(short);
            return Err(format!("pipes failed: {} (at {at:?})", w.what));
        }
        let made = run.made(&from).map_err(|e| format!("pipes failed: {e}"))?;
        let parts: Vec<Value> = (made.rows.iter())
            .map(|r| {
                let [what, size, standard] = r.what.text(&run.sizes);
                let kg = made.volume(r) * crate::frames::STEEL * 1e-3;
                json!({"count": r.count, "part": what, "size": size, "standard": standard,
                    "kg_each": short(kg)})
            })
            .collect();
        let welds: Vec<Value> = (made.laid.welds.iter())
            .map(|(od, n)| json!({"round": od, "count": n}))
            .collect();
        let bent: Vec<Value> = (made.laid.pieces.iter())
            .filter(|p| matches!(p.kind, nurbix_brep::piping::Kind::Pipe { .. }))
            .map(|p| (p, bends(p)))
            .filter(|b| !b.1.is_empty())
            .map(|(p, b)| {
                let table: Vec<Value> = (b.iter())
                    .map(|b| json!({"push": short(b.on), "turn": short(b.turn), "bend": short(b.by), "radius": b.radius}))
                    .collect();
                json!({"length": short(p.middle()), "bends": table})
            })
            .collect();
        let clashes: Vec<[f64; 3]> = (made.laid.clashes.iter())
            .map(|p| a3(*p).map(short))
            .collect();
        let name = match at {
            Some(i) => {
                let make = Make::Pipes(Box::new(run));
                self.change(i, Geometry::Linked { from, make }, Vec::new())?;
                self.refresh();
                self.bodies[i].name.clone()
            }
            None => {
                self.linked(args, "pipes", from, Make::Pipes(Box::new(run)))?;
                self.bodies[self.bodies.len() - 1].name.clone()
            }
        };
        Ok(text(
            json!({"body": name, "parts": parts, "welds": welds, "bent": bent,
                "run_through_each_other": clashes})
            .to_string(),
        ))
    }

    /// One line of a run, its bodies put to `from` and its size to those of the run.
    fn pipe_line(&self, l: &Value, from: &mut Vec<Source>, run: &mut Pipes) -> Result<(), String> {
        let mut names: Vec<(u64, usize)> = (from.iter().enumerate())
            .filter_map(|(k, s)| Some((s.body?, k)))
            .collect();
        let mut source = |name: &str| -> Result<(usize, Part), String> {
            let (s, part) = self.source(name)?;
            let id = s.body.unwrap_or(0);
            let k = match names.iter().find(|n| n.0 == id) {
                Some(n) => n.1,
                None => {
                    from.push(s);
                    names.push((id, from.len() - 1));
                    from.len() - 1
                }
            };
            Ok((k, part))
        };
        let (mut flange, mut wide) = ([None; 2], None);
        let course = match l.get("along") {
            Some(a) => {
                let (k, part) = source(string(a, "body")?)?;
                if !part.is_wire() {
                    return Err("'along' needs a body of curves (see `curve`)".into());
                }
                Course::Lines(Along::All(k))
            }
            None => {
                let all = l.get("through").and_then(Value::as_array);
                let all = all.filter(|a| a.len() > 1);
                let all = all.ok_or("a line needs 'through' with two stops or more, or 'along'")?;
                let mut stops = Vec::new();
                for (i, v) in all.iter().enumerate() {
                    let v = match v {
                        Value::Array(_) => json!({"point": v}),
                        v => v.clone(),
                    };
                    if let Some(p) = vec3(v.get("point"), "point")? {
                        stops.push(Stop::At(a3(p)));
                    } else if let Some(p) = vec3(v.get("on"), "on")? {
                        stops.push(Stop::On(a3(p)));
                    } else {
                        let name = string(&v, "body").map_err(|_| {
                            "a stop is a 'point', a 'body' with an opening, or 'on'"
                        })?;
                        let (k, part) = source(name)?;
                        let e = edge_of(&part, name, &v)?;
                        let of = flange_at(&part, e);
                        if i == 0 || i + 1 == all.len() {
                            flange[usize::from(i > 0)] = of;
                        }
                        wide = wide.or(opening(&part, e).map(|o| o.d));
                        stops.push(Stop::Opening(k, EdgeRef::of(&part, e)));
                    }
                }
                let square = l.get("square").and_then(Value::as_bool).unwrap_or(true);
                Course::Through { stops, square }
            }
        };
        let class = l.get("class").and_then(Value::as_str);
        let mut size = match (
            l.get("size").and_then(Value::as_str),
            number(l, "diameter")?,
        ) {
            (Some(n), _) => {
                let s = sizes::size(n);
                PipeSize::of(&s.ok_or(format!("there is no size '{n}': see `pipe_sizes`"))?)
            }
            (None, Some(d)) => {
                let wall = number(l, "wall")?.ok_or("a pipe with a 'diameter' needs its 'wall'")?;
                PipeSize {
                    name: String::new(),
                    od: d,
                    wall,
                    corner: Corner::Bent,
                    radius: (2.5 * d).ceil(),
                    class: String::new(),
                }
            }
            (None, None) => match (flange[0].or(flange[1]), wide) {
                (Some((s, class)), _) => PipeSize {
                    class: class.into(),
                    ..PipeSize::of(&s)
                },
                (None, Some(d)) => PipeSize::of(&size_for(Series::Dn, d)),
                _ => match run.sizes.last() {
                    Some(s) => s.clone(),
                    None => return Err("a line needs a 'size': see `pipe_sizes`".into()),
                },
            },
        };
        size.wall = number(l, "wall")?.unwrap_or(size.wall);
        if !(size.wall > 0.0 && size.wall < 0.5 * size.od) {
            return Err("the wall is thicker than the pipe".into());
        }
        if let Some(c) = l.get("corners").and_then(Value::as_str) {
            let c = Corner::of(c).ok_or("'corners' is elbows, short or bent")?;
            let has = size
                .size()
                .is_some_and(|s| s.elbow(c == Corner::Short).is_some());
            if c != Corner::Bent && !has {
                return Err("there are no such elbows of this size".into());
            }
            size.corner = c;
        }
        size.radius = number(l, "radius")?.unwrap_or(size.radius);
        if let Some(c) = class {
            let known = size.size().filter(|s| s.series.classes().contains(&c));
            known.ok_or(format!("there is no class '{c}' of this size"))?;
            size.class = c.into();
        }
        // (it meets a flange with one of its own)
        let like = |f: Option<(sizes::Size, &str)>| {
            f.is_some_and(|f| f.0.name == size.name && class.is_none_or(|c| c == f.1))
        };
        let mut ends = flange.map(|f| if like(f) { End::Flange } else { End::Plain });
        for (k, key) in ["begins", "ends"].into_iter().enumerate() {
            if let Some(e) = l.get(key).and_then(Value::as_str) {
                ends[k] = End::of(e).ok_or(format!("'{key}' is plain, flange, blind or cap"))?;
            }
        }
        let size = match run.sizes.iter().position(|s| *s == size) {
            Some(k) => k,
            None => {
                run.sizes.push(size);
                run.sizes.len() - 1
            }
        };
        run.lines.push(Line { course, size, ends });
        Ok(())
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
    fn a_run_between_two_bodies_with_a_branch() {
        let mut s = Session::default();
        let mut ok = |name: &str, args: Value| {
            call(&mut s, name, args.clone()).unwrap_or_else(|e| panic!("{name} {args}: {e}"))
        };
        ok(
            "pipes",
            json!({"name": "nozzle", "lines": [{"through": [[0, 0, 0], [0, 0, 120]], "size": "DN 50", "ends": "flange"}]}),
        );
        let told = ok(
            "pipes",
            json!({"name": "run", "lines": [
                {"through": [{"body": "nozzle"}, [600, 300, 500]], "ends": "cap"},
                {"through": [{"on": [300, 0, 400]}, [300, 0, 800]], "size": "DN 40"}]}),
        );
        let has = |told: &Value, part: &str| {
            let all = told["parts"].as_array().unwrap();
            all.iter()
                .any(|p| p["part"] == part && p["kg_each"].as_f64() > Some(0.01))
        };
        for part in ["Reducing tee", "Weld neck flange", "Cap", "Gasket"] {
            assert!(has(&told, part), "{part}: {told}");
        }
        // the flange of the nozzle gives the size
        assert!(told.to_string().contains("DN 50 PN 16"), "{told}");
        let bent = ok(
            "pipes",
            json!({"body": "run", "lines": [{"through": [[0, 0, 0], [100, 0, 0], [100, 80, 0]], "size": "12 mm", "radius": 30}]}),
        );
        let b = &bent["bent"][0]["bends"][0];
        assert!(b["bend"] == 90.0 && b["push"] == 70.0, "{bent}");
        let sizes = ok("pipe_sizes", json!({"series": "nps"}));
        assert!(sizes[0]["classes"][0] == "Class 150", "{sizes}");
        let e = call(
            &mut s,
            "pipes",
            json!({"lines": [{"through": [[0, 0, 0], [10, 0, 0], [10, 10, 0]], "size": "DN 50", "square": false}]}),
        );
        assert!(e.unwrap_err().contains("no room"));
    }
}
