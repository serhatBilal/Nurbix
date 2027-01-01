//! The MCP server's tool for cable harnesses: connectors, bundles and wires as the program's own
//! window makes them, with their lists and the board drawing.

use crate::app::drawing::{files_of, sheet_path, DrawingFormat};
use crate::derived::{Make, Source};
use crate::harness::{
    bundles_csv, usual_od, wires_csv, Around, Cover, Doubt, Harness, Line, Look, Pin, Plug, Seat,
    Spot, Wire,
};
use crate::mcp::{string, text, vec3, Session};
use crate::mcp_pipes::{a3, edge_of, number, short};
use crate::model::Geometry;
use nurbix_brep::EdgeRef;
use nurbix_mesh::drawing::{board_sheets, Format, Paper, TitleBlock};
use nurbix_nurbs::Vec3;
use serde_json::{json, Value};

pub(crate) fn tools() -> Vec<Value> {
    let number = json!({"type": "number"});
    let on = |what: &str| json!({"type": "string", "description": what});
    let edge = json!({"type": "integer", "description": "the round edge of an opening of that body, by its number in `edges`"});
    let near = json!({"type": "array", "items": number, "description": "in place of `edge`: the opening nearest to this point"});
    let looks: Vec<&str> = Look::ALL.iter().map(|l| l.key()).collect();
    let covers: Vec<&str> = Cover::ALL.iter().map(|c| c.key()).collect();
    let plug = json!({"type": "object", "properties": {
        "name": on("what wires call it by: X1"),
        "part": on("its part number"),
        "pins": {"type": "integer"}, "rows": {"type": "integer"},
        "pitch": number, "housing": {"type": "string", "enum": looks},
        "long": {"type": "number", "description": "how long its housing is"},
        "turn": {"type": "number", "description": "turned about the way its wires leave, degrees"},
        "at": {"type": "array", "items": number, "description": "where it sits, in the world"},
        "way": {"type": "array", "items": number, "description": "the way its wires leave: [1,0,0]"},
        "body": on("a body it sits on and moves with (with `at` and `way`), or whose opening it sits in (with `edge` or `near`)"),
        "edge": edge, "near": near}, "required": ["name"]});
    let stop = json!({"description": "the name of a connector (an end), a point [x, y, z], {\"on\": [x, y, z]} where it branches off an earlier bundle (an end), or a round clip it goes through: {\"body\", \"edge\" or \"near\"}"});
    let bundle = json!({"type": "object", "properties": {
        "through": {"type": "array", "items": stop},
        "length": {"type": ["number", "null"], "description": "from end to end; without it the shortest its bends allow"},
        "cover": {"type": "string", "enum": covers},
        "thickness": {"type": "number", "description": "of the cover"}}, "required": ["through"]});
    let wire = json!({"type": "object", "properties": {
        "name": on("W1"),
        "from": on("connector and pin: X1:3"), "to": on("connector and pin: M1:1"),
        "size": {"type": "number", "description": "its copper, mm²"},
        "outside": {"type": "number", "description": "how thick it is with its insulation; else as vehicle wire of that size is"},
        "color": on("letters of IEC 60757: RD, GNYE, RD/BK")}, "required": ["from", "to"]});
    vec![
        json!({"name": "harness", "description": "A cable harness as one body: connectors, bundles between them and the wires in those. Each wire takes the shortest way through the bundles; that gives its cut length and how thick each bundle is, and a bundle is laid as short as it goes without being bent tighter than `bend` times its thickness. Without `bundles` they are laid by themselves: from connector to connector, the others branching off. Tells each wire with its cut length, resistance and weight, each bundle, the parts list and what looks wrong. `board` writes the board drawing (bundles flat and in their true length, with the tables of wires and connectors) to a file, `wire_list` and `bundle_list` CSV files. With `body` a harness made before is changed, keeping what is not given.",
        "inputSchema": {"type": "object", "properties": {
            "name": {"type": "string"},
            "body": {"type": "string", "description": "a harness made before, to change or to write out"},
            "connectors": {"type": "array", "items": plug},
            "bundles": {"type": "array", "items": bundle},
            "wires": {"type": "array", "items": wire},
            "bend": {"type": "number", "description": "the least bend radius, times the bundle's thickness (4)"},
            "straight": {"type": "number", "description": "how far bundles go straight from connectors (10 mm)"},
            "allowance": {"type": "number", "description": "added to a wire at each of its ends (15 mm)"},
            "slack": {"type": "number", "description": "added all along a wire, in percent (3)"},
            "board": {"type": "string", "description": "file to write the board drawing to: .pdf, .svg, .dxf or .dwg"},
            "full_size": {"type": "boolean", "description": "its first sheet as large as it takes to have the harness in full size"},
            "paper": {"type": "string", "description": "A4 … A0 (A3)"},
            "wire_list": {"type": "string", "description": "CSV file to write the wires to"},
            "bundle_list": {"type": "string", "description": "CSV file to write the bundles to"}}}}),
    ]
}

/// The harness being put together and the bodies it holds.
struct Draft {
    h: Harness,
    from: Vec<Source>,
    held: Vec<(u64, usize)>,
}

fn whole(v: &Value, key: &str) -> Result<Option<usize>, String> {
    match v.get(key) {
        None | Some(Value::Null) => Ok(None),
        Some(n) => match n.as_u64() {
            Some(n) if n < 10_000 => Ok(Some(n as usize)),
            _ => Err(format!("'{key}' is a whole number")),
        },
    }
}

/// A connector by its name.
fn plug_of(h: &Harness, name: &str) -> Result<usize, String> {
    let all = h.plugs.iter().position(|p| p.name == name);
    all.ok_or_else(|| {
        let names: Vec<&str> = h.plugs.iter().map(|p| p.name.as_str()).collect();
        format!(
            "there is no connector '{name}', there are {}",
            names.join(", ")
        )
    })
}

impl Draft {
    /// The number of a source, put to those held.
    fn hold(&mut self, s: Source) -> usize {
        let id = s.body.unwrap_or(0);
        if let Some(h) = self.held.iter().find(|h| h.0 == id) {
            return h.1;
        }
        self.from.push(s);
        self.held.push((id, self.from.len() - 1));
        self.from.len() - 1
    }

    fn around(&self) -> Result<Around, String> {
        self.h.around(&self.from)
    }
}

impl Session {
    fn plug(&mut self, d: &mut Draft, v: &Value) -> Result<Plug, String> {
        let name = string(v, "name").map_err(|_| "a connector needs a 'name'")?;
        let odd = |e: &str| format!("connector '{name}': {e}");
        let at = vec3(v.get("at"), "at")?;
        let way = vec3(v.get("way"), "way")?;
        let seat = match v.get("body").and_then(Value::as_str) {
            None => Seat::Free {
                at: a3(at.ok_or_else(|| odd("it needs 'at', or a 'body'"))?),
                way: a3(way.unwrap_or(Vec3::new(0.0, 0.0, 1.0))),
            },
            Some(body) => {
                let (s, part) = self.source(body)?;
                match at {
                    Some(p) => {
                        let back = s.of.xf.inverse();
                        let way = way.ok_or_else(|| odd("it needs the 'way' its wires leave"))?;
                        let (p, w) = (back.point(p), back.dir(way));
                        Seat::On {
                            from: d.hold(s),
                            at: a3(p),
                            way: a3(w),
                        }
                    }
                    None => {
                        let e = edge_of(&part, body, v).map_err(|e| odd(&e))?;
                        Seat::Opening(d.hold(s), EdgeRef::of(&part, e))
                    }
                }
            }
        };
        if let Seat::Free { way, .. } | Seat::On { way, .. } = &seat {
            if way.iter().all(|w| w.abs() < 1e-12) {
                return Err(odd("its 'way' has no direction"));
            }
        }
        let mut p = Plug::new(name.into(), whole(v, "pins")?.unwrap_or(4), seat);
        p.rows = whole(v, "rows")?.unwrap_or(p.rows).max(1);
        p.part = v.get("part").and_then(Value::as_str).unwrap_or("").into();
        p.pitch = number(v, "pitch")?.unwrap_or(p.pitch);
        p.long = number(v, "long")?.unwrap_or(p.long);
        p.turn = number(v, "turn")?.unwrap_or(0.0);
        if let Some(k) = v.get("housing").and_then(Value::as_str) {
            p.look = Look::of(k).ok_or_else(|| odd("its 'housing' is block, round or bare"))?;
        }
        Ok(p)
    }

    fn spot(&mut self, d: &mut Draft, v: &Value) -> Result<Spot, String> {
        if let Some(name) = v.as_str() {
            return Ok(Spot::Plug(plug_of(&d.h, name)?));
        }
        if v.is_array() {
            let p = vec3(Some(v), "point")?.unwrap_or(Vec3::ZERO);
            return Ok(Spot::At(a3(p)));
        }
        if let Some(p) = vec3(v.get("on"), "on")? {
            return Ok(Spot::On(a3(p)));
        }
        if let Some(p) = vec3(v.get("point"), "point")? {
            return Ok(Spot::At(a3(p)));
        }
        let what = "a stop is the name of a connector, a point, 'on' a bundle, or a 'body' with an opening";
        let name = string(v, "body").map_err(|_| what)?;
        let (s, part) = self.source(name)?;
        let e = edge_of(&part, name, v)?;
        Ok(Spot::Clip(d.hold(s), EdgeRef::of(&part, e)))
    }

    pub(crate) fn harness(&mut self, args: &Value) -> Result<Value, String> {
        self.refresh();
        let old = match args.get("body").and_then(Value::as_str) {
            None => None,
            Some(name) => {
                let i = self.index(name)?;
                match &self.bodies[i].geom {
                    Geometry::Linked {
                        from,
                        make: Make::Harness(h),
                    } => Some((i, from.clone(), (**h).clone())),
                    _ => return Err(format!("'{name}' is no cable harness")),
                }
            }
        };
        let at = old.as_ref().map(|o| o.0);
        let (from, h) = old.map_or((Vec::new(), Harness::default()), |o| (o.1, o.2));
        let held = (from.iter().enumerate())
            .filter_map(|(k, s)| Some((s.body?, k)))
            .collect();
        let was = (from.clone(), h.clone());
        let mut d = Draft { h, from, held };
        let list = |key: &str| args.get(key).and_then(Value::as_array);
        if let Some(all) = list("connectors") {
            // (wires and bundles find theirs again by name)
            let before: Vec<String> = d.h.plugs.iter().map(|p| p.name.clone()).collect();
            let mut plugs: Vec<Plug> = Vec::new();
            for v in all {
                let p = self.plug(&mut d, v)?;
                if plugs.iter().any(|q| q.name == p.name) {
                    return Err(format!("two connectors are called '{}'", p.name));
                }
                plugs.push(p);
            }
            d.h.plugs = plugs;
            let find = |k: usize| plug_of(&d.h, before.get(k).map_or("", |n| n.as_str()));
            let mut wires = d.h.wires.clone();
            for e in wires.iter_mut().flat_map(|w| &mut w.ends) {
                e.0 = find(e.0)?;
            }
            let mut lines = d.h.lines.clone();
            for s in lines.iter_mut().flat_map(|l| &mut l.spots) {
                if let Spot::Plug(k) = s {
                    *k = find(*k)?;
                }
            }
            (d.h.wires, d.h.lines) = (wires, lines);
        }
        if d.h.plugs.is_empty() {
            return Err("a cable harness needs 'connectors'".into());
        }
        for (key, v) in [
            ("bend", &mut d.h.bend),
            ("straight", &mut d.h.straight),
            ("allowance", &mut d.h.allowance),
            ("slack", &mut d.h.slack),
        ] {
            *v = number(args, key)?.unwrap_or(*v);
        }
        match list("bundles") {
            Some(all) => {
                let mut lines = Vec::new();
                for v in all {
                    let through = (v.get("through").and_then(Value::as_array))
                        .filter(|t| t.len() > 1)
                        .ok_or("a bundle goes 'through' two stops or more")?;
                    let spots = through.iter().map(|s| self.spot(&mut d, s));
                    let mut l = Line::new(spots.collect::<Result<_, _>>()?);
                    l.length = number(v, "length")?;
                    if let Some(c) = v.get("cover").and_then(Value::as_str) {
                        l.cover = Cover::of(c).ok_or(format!("there is no cover '{c}'"))?;
                        l.thick = number(v, "thickness")?.unwrap_or(l.cover.usual());
                    }
                    lines.push(l);
                }
                d.h.lines = lines;
            }
            None if d.h.lines.is_empty() && d.h.plugs.len() > 1 => {
                let around = d.around()?;
                d.h.lay_all(&around)
                    .map_err(|w| format!("harness failed: {}", w.what))?;
            }
            None => {}
        }
        if let Some(all) = list("wires") {
            let mut wires: Vec<Wire> = Vec::new();
            for v in all {
                let end = |key: &str| -> Result<Pin, String> {
                    let s = string(v, key)
                        .map_err(|_| "a wire goes 'from' a pin 'to' a pin: \"X1:3\"")?;
                    let (plug, pin) = (s.rsplit_once(':'))
                        .ok_or(format!("'{s}' is no connector and pin: \"X1:3\""))?;
                    Ok((plug_of(&d.h, plug.trim())?, pin.trim().to_string()))
                };
                let size = number(v, "size")?.unwrap_or(0.5);
                let name = v.get("name").and_then(Value::as_str);
                wires.push(Wire {
                    name: name.map_or(format!("W{}", wires.len() + 1), String::from),
                    ends: [end("from")?, end("to")?],
                    size,
                    od: number(v, "outside")?.unwrap_or(usual_od(size)),
                    colour: (v.get("color").and_then(Value::as_str))
                        .unwrap_or("")
                        .to_uppercase(),
                });
            }
            d.h.wires = wires;
        }
        // (bodies nothing holds any more are let go)
        let mut used: Vec<usize> = d.h.sources_mut().map(|k| *k).collect();
        used.sort_unstable();
        used.dedup();
        for k in d.h.sources_mut() {
            *k = used.binary_search(k).unwrap_or(0);
        }
        let from: Vec<Source> = used.iter().map(|k| d.from[*k].clone()).collect();
        let h = d.h;
        if let Err(w) = h.lay(&h.around(&from)?) {
            let at = a3(w.at).map(short);
            return Err(format!("harness failed: {} (at {at:?})", w.what));
        }
        let made = h.made(&from).map_err(|e| format!("harness failed: {e}"))?;
        let laid = &made.laid;
        let wires: Vec<Value> = (h.wire_rows(laid).into_iter())
            .map(|r| {
                json!({"wire": r.name, "from": r.ends[0], "to": r.ends[1], "mm2": r.size,
                    "color": r.colour, "cut": r.cut.map(f64::round), "mohm": r.ohm.map(short),
                    "g": r.gram.map(short)})
            })
            .collect();
        let bundles: Vec<Value> = (laid.segments.iter().enumerate())
            .map(|(k, s)| {
                let end = |e: usize| h.node_name(&laid.nodes[s.ends[e]]);
                let [a, b] = [0, 1].map(|e| a3(laid.nodes[s.ends[e]].at).map(short));
                json!({"from": end(0), "to": end(1), "begins": a, "ends": b,
                    "wires": s.wires.len(), "thick": short(s.od), "length": short(laid.seen(k))})
            })
            .collect();
        let parts: Vec<Value> = (made.rows.iter())
            .map(|r| {
                let [what, size, _] = r.text();
                json!({"count": r.count, "part": what, "size": size})
            })
            .collect();
        let mut wrong: Vec<String> = (h.doubts().iter())
            .map(|w| match w {
                Doubt::NoPin(k, pin) => format!("{}: there is no pin {pin}", h.wires[*k].name),
                Doubt::Twice(pin) => format!("several wires go to {pin}"),
                Doubt::Itself(k) => format!("{} goes from a pin to itself", h.wires[*k].name),
            })
            .collect();
        for (w, _) in (h.wires.iter().zip(&laid.paths)).filter(|p| p.1.is_none()) {
            wrong.push(format!("{}: no bundle joins its connectors", w.name));
        }
        for (k, r, at) in &laid.tight {
            let s = &laid.segments[*k];
            wrong.push(format!(
                "the bundle {} – {} is bent to a radius of {} at {:?}, tighter than {}",
                h.node_name(&laid.nodes[s.ends[0]]),
                h.node_name(&laid.nodes[s.ends[1]]),
                short(*r),
                a3(*at).map(short),
                short(h.bend * s.od)
            ));
        }
        let mut told = json!({"wires": wires, "bundles": bundles, "parts": parts});
        if !wrong.is_empty() {
            told["warnings"] = json!(wrong);
        }
        let path = |key: &str| args.get(key).and_then(Value::as_str);
        let keep = |path: &str, bytes: &[u8]| {
            std::fs::write(path, bytes).map_err(|e| format!("could not write '{path}': {e}"))
        };
        let mut files: Vec<String> = Vec::new();
        for (key, text) in [
            ("wire_list", wires_csv(&h.wire_rows(laid))),
            ("bundle_list", bundles_csv(&h, laid)),
        ] {
            if let Some(p) = path(key) {
                keep(p, text.as_bytes())?;
                files.push(p.into());
            }
        }
        let board = h.board(laid);
        // (one harness changed stays where it is, one only written out is not changed)
        let same = at.is_some() && was == (from.clone(), h.clone());
        let name = match at {
            Some(i) if same => self.bodies[i].name.clone(),
            Some(i) => {
                let make = Make::Harness(Box::new(h));
                self.change(i, Geometry::Linked { from, make }, Vec::new())?;
                self.refresh();
                self.bodies[i].name.clone()
            }
            None => {
                self.linked(args, "harness", from, Make::Harness(Box::new(h)))?;
                self.bodies[self.bodies.len() - 1].name.clone()
            }
        };
        if let Some(p) = path("board") {
            let paper = match path("paper") {
                None => Paper::default(),
                Some(n) => (Paper::ALL.into_iter())
                    .find(|p| p.name().eq_ignore_ascii_case(n))
                    .ok_or(format!("there is no paper '{n}'"))?,
            };
            let format = Format {
                paper,
                ..Format::default()
            };
            let full = args.get("full_size").and_then(Value::as_bool) == Some(true);
            let sheets = board_sheets(&board, format, full, &TitleBlock::default(), &name);
            let first = std::path::Path::new(p);
            let all = files_of(&sheets, &name, DrawingFormat::of_path(first));
            for (k, bytes) in all.iter().enumerate() {
                let to = match k {
                    0 => first.to_path_buf(),
                    k => sheet_path(first, k + 1),
                };
                let to = to.to_string_lossy().into_owned();
                keep(&to, bytes)?;
                files.push(to);
            }
        }
        if !files.is_empty() {
            told["written"] = json!(files);
        }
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
    fn a_harness_is_laid_changed_and_written_out() {
        let mut s = Session::default();
        let dir = std::env::temp_dir().join(format!("nurbix-harness-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let file = |n: &str| dir.join(n).to_string_lossy().into_owned();
        let mut ok = |name: &str, args: Value| {
            call(&mut s, name, args.clone()).unwrap_or_else(|e| panic!("{name} {args}: {e}"))
        };
        ok(
            "create",
            json!({"shape": "box", "name": "box", "size": [50, 50, 50], "at": [600, -25, -25]}),
        );
        let told = ok(
            "harness",
            json!({"name": "loom", "connectors": [
                {"name": "X1", "pins": 6, "at": [0, 0, 0], "way": [1, 0, 0]},
                {"name": "X2", "pins": 4, "body": "box", "at": [600, 0, 0], "way": [-1, 0, 0]},
                {"name": "X3", "pins": 2, "at": [300, 200, 0], "way": [0, -1, 0]}],
              "wires": [
                {"from": "X1:1", "to": "X2:1", "size": 1.5, "color": "rd"},
                {"from": "X1:2", "to": "X3:1", "size": 0.5, "color": "BK"}],
              "board": file("board.pdf"), "wire_list": file("wires.csv")}),
        );
        assert_eq!(told["bundles"].as_array().unwrap().len(), 3, "{told}");
        assert_eq!(told["wires"][0]["cut"], 649.0, "{told}");
        assert!(told.get("warnings").is_none(), "{told}");
        assert!(std::fs::read(file("board.pdf"))
            .unwrap()
            .starts_with(b"%PDF"));
        let csv = std::fs::read_to_string(file("wires.csv")).unwrap();
        assert!(csv.lines().count() == 3 && csv.contains("\"X1:1\",\"X2:1\",1.5"));
        // the box moved takes its connector along
        ok(
            "transform",
            json!({"body": "box", "translate": [100, 0, 0]}),
        );
        let told = ok("harness", json!({"body": "loom"}));
        assert_eq!(told["wires"][0]["cut"], 752.0, "{told}");
        // led otherwise, with a cover
        let told = ok(
            "harness",
            json!({"body": "loom", "bundles": [
                {"through": ["X1", [300, 0, 100], "X2"], "cover": "sleeve"},
                {"through": [{"on": [300, 0, 100]}, "X3"]}]}),
        );
        assert!(told["wires"][0]["cut"].as_f64().unwrap() > 760.0, "{told}");
        let e = call(
            &mut s,
            "harness",
            json!({"body": "loom", "wires": [{"from": "X1:1", "to": "X9:1"}]}),
        );
        assert!(e
            .unwrap_err()
            .contains("there is no connector 'X9', there are X1, X2, X3"));
        std::fs::remove_dir_all(&dir).ok();
    }
}
