//! The assistant's `nest` tool: flat parts and bent sheets laid out on sheets, and the files the
//! shop gets of it (see [`crate::nesting`]).

use crate::mcp::{text, Session};
use crate::nesting::{page, used_line, Nesting, Outline, Outlines, Plate, Wanted, Way};
use crate::tooling::num;
use nurbix_mesh::cut2d::{self, Cut2dParams, Machine};
use serde_json::{json, Value};
use std::path::Path;

const MACHINES: [(&str, Machine); 4] = [
    ("router", Machine::Router),
    ("laser", Machine::Laser),
    ("plasma", Machine::Plasma),
    ("waterjet", Machine::Waterjet),
];

const ENDINGS: [&str; 7] = ["nc", "gcode", "ngc", "tap", "mpf", "h", "cnc"];

pub fn tools() -> Value {
    let number = json!({"type": "number"});
    json!({"name": "nest", "description": "Lays plates and bent sheets (flattened for it) out on the sheets they are cut from, close together, each thickness and material by itself; says how many sheets it takes and how full they are. Bodies alike are counted as one part. What is set stays in the project: a second call changes only what it is given. `path` writes the sheets (.dxf, .svg, or a G-code ending for a program; several sheets: -1, -2 … put to the name), .html the cutting list.",
    "inputSchema": {"type": "object", "properties": {
        "parts": {"type": "array", "description": "what is cut (default: every body shown that is flat or bent sheet)", "items": {"type": "object", "properties": {
            "body": {"type": "string"},
            "count": {"type": "integer", "minimum": 0, "description": "default 1"},
            "turns": {"type": "string", "enum": ["none", "half", "quarters", "any"], "description": "how it may be turned (default quarters; none or half keep it along the grain)"},
            "flips": {"type": "boolean", "description": "it may lie on its other side"}}, "required": ["body"]}},
        "sheets": {"type": "array", "description": "the sheets there are, in the order they are used (default 2000 x 1000, any number)", "items": {"type": "object", "properties": {
            "length": number, "width": number,
            "count": {"type": "integer", "minimum": 0, "description": "how many there are (0, default: any number)"},
            "thickness": {"type": "number", "description": "only for parts of it (default: any)"}}, "required": ["length", "width"]}},
        "gap": {"type": "number", "description": "between parts, mm (default 5)"},
        "margin": {"type": "number", "description": "along the edges, mm (default 10)"},
        "sets": {"type": "integer", "minimum": 1, "description": "everything so many times"},
        "inside": {"type": "boolean", "description": "small parts in the holes of large ones (default true)"},
        "seconds": {"type": "number", "description": "how long better layouts are looked for (default 10, at most 120)"},
        "path": {"type": "string"},
        "machine": {"type": "string", "enum": MACHINES.map(|m| m.0), "description": "for a program (default laser)"},
        "kerf": {"type": "number", "description": "how wide the cut is, or the router's cutter, mm"},
        "feed": {"type": "number", "description": "mm/min"},
        "controller": {"type": "string", "description": "plain, grbl, linuxcnc, mach3, fanuc, haas, sinumerik, heidenhain, or the name of one of the user's own (see controller)"}
    }}})
}

fn size(v: &Value, key: &str) -> Result<Option<f64>, String> {
    let Some(v) = v.get(key) else { return Ok(None) };
    let good = v.as_f64().filter(|v| (0.0..1e6).contains(v));
    good.map(Some)
        .ok_or_else(|| format!("'{key}' is a number, 0 or more"))
}

fn whole(v: &Value, key: &str) -> Result<Option<usize>, String> {
    let Some(v) = v.get(key) else { return Ok(None) };
    let good = v.as_u64().filter(|v| *v <= 100_000);
    good.map(|v| Some(v as usize))
        .ok_or_else(|| format!("'{key}' is a whole number, 0 or more"))
}

impl Session {
    pub(crate) fn nest(&mut self, args: &Value) -> Result<Value, String> {
        let mut n = self.settings.nesting.clone().unwrap_or_default();
        let was = n.clone();
        let outline = |s: &Session, k: usize| Outline::new(&Wanted::of(&s.bodies[k], &s.cache));
        let mut outlines = Outlines::new();
        let mut left_out = Vec::new();
        if let Some(parts) = args.get("parts") {
            let parts = parts.as_array().ok_or("'parts' is a list")?;
            n.rows.clear();
            for p in parts {
                let name = p.get("body").and_then(Value::as_str);
                let name = name.ok_or("each of the parts needs its 'body'")?;
                let k = self.index(name)?;
                let id = self.bodies[k].id;
                if outlines.contains_key(&id) {
                    return Err(format!("'{name}' is among the parts twice"));
                }
                let o = outline(self, k).map_err(|e| format!("'{name}': {e}"))?;
                outlines.insert(id, Ok(o));
                let mut row = crate::nesting::alike(&[id], &outlines);
                if let Some(r) = row.first_mut() {
                    r.count = whole(p, "count")?.unwrap_or(1);
                    r.flips = p.get("flips").and_then(Value::as_bool).unwrap_or(false);
                    if let Some(t) = p.get("turns") {
                        r.turns = serde_json::from_value::<Way>(t.clone())
                            .map_err(|_| "'turns' is none, half, quarters or any")?;
                    }
                }
                n.rows.append(&mut row);
            }
        } else if n.rows.is_empty() {
            let mut all = Vec::new();
            for k in 0..self.bodies.len() {
                let b = &self.bodies[k];
                if !b.visible || b.used {
                    continue;
                }
                match outline(self, k) {
                    Ok(o) => {
                        all.push(b.id);
                        outlines.insert(b.id, Ok(o));
                    }
                    Err(_) => left_out.push(b.name.clone()),
                }
            }
            n.add(&all, &outlines);
        }
        // what was set before, as it is now
        for id in n.bodies() {
            if let Some(k) = self.bodies.iter().position(|b| b.id == id) {
                outlines.entry(id).or_insert_with(|| outline(self, k));
            }
        }
        n.sort_out(&outlines, |b| outlines.contains_key(&b));
        if let Some(sheets) = args.get("sheets") {
            let sheets = sheets.as_array().ok_or("'sheets' is a list")?;
            n.sheets = (sheets.iter())
                .map(|s| {
                    let long = size(s, "length")?.ok_or("a sheet needs its 'length'")?;
                    let wide = size(s, "width")?.ok_or("a sheet needs its 'width'")?;
                    Ok(Plate {
                        size: [long, wide],
                        count: whole(s, "count")?.unwrap_or(0),
                        thick: size(s, "thickness")?.unwrap_or(0.0),
                        density: 0.0,
                    })
                })
                .collect::<Result<_, String>>()?;
        }
        n.gap = size(args, "gap")?.unwrap_or(n.gap);
        n.margin = size(args, "margin")?.unwrap_or(n.margin);
        n.sets = whole(args, "sets")?.unwrap_or(n.sets).max(1);
        n.seconds = size(args, "seconds")?.unwrap_or(n.seconds).min(120.0);
        if let Some(i) = args.get("inside").and_then(Value::as_bool) {
            n.inside = i;
        }
        // (the layout there is serves when nothing it is made of changed)
        let asked = was.seconds >= n.seconds;
        let done = match n.done.take() {
            Some(d) if asked && d.of == n.of(&outlines) => d,
            _ => n.lay(&outlines, &|_| false)?,
        };
        let names = self.names();
        let name = |id: u64| {
            let k = self.bodies.iter().position(|b| b.id == id);
            k.map_or_else(String::new, |k| names.bodies[k].clone())
        };
        let mut lines = Vec::new();
        for (k, r) in n.rows.iter().enumerate() {
            let Some(Ok(o)) = outlines.get(&r.body) else {
                continue;
            };
            let few = |v: f64| num((v * 100.0).round() / 100.0);
            let [w, h] = o.size.map(few);
            let note = o.note.as_ref().map_or(String::new(), |n| format!(" ({n})"));
            lines.push(format!(
                "part {}: {} x {}, {w} x {h} x {} mm{note}",
                k + 1,
                r.count * n.sets,
                name(r.body),
                few(o.thick)
            ));
        }
        for (k, s) in done.sheets.iter().enumerate() {
            lines.push(format!(
                "sheet {}: {} x {} x {} mm; {}",
                k + 1,
                num(s.size[0]),
                num(s.size[1]),
                num((s.thick * 100.0).round() / 100.0),
                used_line(s)
            ));
        }
        for (b, k) in &done.left {
            lines.push(format!("{k} of {} found no place", name(*b)));
        }
        if !left_out.is_empty() {
            lines.push(format!("left out, not flat: {}", left_out.join(", ")));
        }
        n.done = Some(done);
        if let Some(path) = args.get("path").and_then(Value::as_str) {
            lines.push(write(&n, &outlines, &name, Path::new(path), args)?);
        }
        self.settings.nesting = Some(n);
        Ok(text(lines.join("\n")))
    }
}

/// Writes the layout in the way the ending of `path` says.
fn write(
    n: &Nesting,
    outlines: &Outlines,
    name: &dyn Fn(u64) -> String,
    path: &Path,
    args: &Value,
) -> Result<String, String> {
    let ending = path.extension().map(|e| e.to_string_lossy().to_lowercase());
    let ending = ending.unwrap_or_default();
    let put =
        |p: &Path, t: String| std::fs::write(p, t).map_err(|e| format!("{}: {e}", p.display()));
    let stem = path.file_stem().map(|s| s.to_string_lossy().into_owned());
    let stem = stem.unwrap_or_default();
    if ending == "html" || ending == "htm" {
        put(path, page(n, outlines, name, &stem))?;
        return Ok(format!("written to {}", path.display()));
    }
    let sheets = n.done.as_ref().map_or(&[][..], |d| &d.sheets);
    let post = match args.get("controller").and_then(Value::as_str) {
        Some(c) => nurbix_mesh::post::Post {
            arc_tolerance: 0.01,
            ..crate::controls::Chosen::for_a(nurbix_mesh::post::Machine::Mill, c)?.post()?
        },
        None => Default::default(),
    };
    let mut written = Vec::new();
    for (k, s) in sheets.iter().enumerate() {
        let text = match ending.as_str() {
            "dxf" => s.to_dxf(outlines, name),
            "svg" => s.to_svg(outlines, name),
            e if ENDINGS.contains(&e) => {
                let what = args
                    .get("machine")
                    .and_then(Value::as_str)
                    .unwrap_or("laser");
                let machine = MACHINES.iter().find(|m| m.0 == what);
                let (_, machine) =
                    machine.ok_or("'machine' is router, laser, plasma or waterjet")?;
                let mut p = Cut2dParams::new(*machine);
                p.top = 0.0;
                p.width = size(args, "kerf")?.unwrap_or(p.width);
                p.feed = size(args, "feed")?.unwrap_or(p.feed);
                if *machine == Machine::Router {
                    p.depth = s.thick + 0.5;
                }
                let cut = cut2d::plan(&s.loops(outlines), &p)?;
                if cut.lost > 0 {
                    return Err(format!(
                        "sheet {}: {} outlines are too near each other or too small for a cut {} mm wide",
                        k + 1,
                        cut.lost,
                        num(p.width)
                    ));
                }
                nurbix_mesh::post::write(&cut2d::program(&cut, &p, &stem), &post)
            }
            _ => {
                return Err(format!(
                    "'path' ends in .dxf, .svg, .html or one of G-code: .{}",
                    ENDINGS.join(", .")
                ))
            }
        };
        let to = match sheets.len() {
            1 => path.to_path_buf(),
            _ => path.with_file_name(format!("{stem}-{}.{ending}", k + 1)),
        };
        put(&to, text)?;
        written.push(to.display().to_string());
    }
    match written.is_empty() {
        true => Err("there is no sheet to write".into()),
        false => Ok(format!("written to {}", written.join(", "))),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mcp::tests::tool;

    #[test]
    fn plates_are_laid_out_and_written() {
        let mut s = Session::default();
        for (name, size) in [
            ("a", [100.0, 50.0, 3.0]),
            ("b", [100.0, 50.0, 3.0]),
            ("c", [60.0, 40.0, 5.0]),
        ] {
            tool(
                &mut s,
                "create",
                json!({"shape": "box", "size": size, "name": name}),
            );
        }
        tool(
            &mut s,
            "create",
            json!({"shape": "torus", "size": [40, 5], "name": "ring"}),
        );
        let (t, bad) = tool(&mut s, "nest", json!({"seconds": 0}));
        assert!(!bad, "{t}");
        assert!(t.contains("part 1: 2 x a, 100 x 50 x 3 mm"), "{t}");
        assert!(t.contains("sheet 2: 2000 x 1000 x 5 mm"), "{t}");
        assert!(t.contains("left out, not flat: ring"), "{t}");
        // what was set stays, what is given changes
        let (t, bad) = tool(
            &mut s,
            "nest",
            json!({"parts": [{"body": "a", "count": 30, "turns": "half"}], "sheets": [{"length": 500, "width": 300, "count": 1}]}),
        );
        assert!(!bad && t.contains("of a found no place"), "{t}");
        let dir = std::env::temp_dir().join(format!("nurbix-nest-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let file = |n: &str| dir.join(n).to_string_lossy().into_owned();
        for (path, has) in [
            ("s.dxf", "LWPOLYLINE|LINE"),
            ("s.svg", "<svg"),
            ("s.html", "<table>"),
            ("s.nc", "G1"),
        ] {
            let (t, bad) = tool(
                &mut s,
                "nest",
                json!({"path": file(path), "controller": "fanuc"}),
            );
            assert!(!bad, "{t}");
            let made = std::fs::read_to_string(file(path)).unwrap();
            assert!(has.split('|').any(|h| made.contains(h)), "{path}");
        }
        for (args, why) in [
            (json!({"path": file("s.pdf")}), "'path' ends in"),
            (json!({"parts": [{"body": "ring"}]}), "'ring'"),
            (
                json!({"parts": [{"body": "a", "turns": "round"}]}),
                "'turns'",
            ),
            (json!({"sheets": [{"length": 500}]}), "'width'"),
            (json!({"path": file("t.nc"), "kerf": 9}), "too near"),
        ] {
            let (t, bad) = tool(&mut s, "nest", args);
            assert!(bad && t.contains(why), "{t}");
        }
        std::fs::remove_dir_all(&dir).ok();
    }
}
