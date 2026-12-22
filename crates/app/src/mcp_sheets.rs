//! The MCP server's drawing tools: `sheets` says what the drawing's sheets are, `drawing`
//! writes them to a file.

use crate::app::drawing::{
    drawing_files_of, drawing_views_of, sheet_of, sheet_path, DrawingFormat,
};
use crate::mcp::{num, string, text, vec3, Session};
use nurbix_mesh::drawing::{
    scale_label, Broken, Detail, DimStyle, Drawing, Drawn, Paper, Section, Setup, Shown, Side,
};
use serde_json::{json, Value};
use std::path::Path;

/// The two tools as `tools/list` has them.
pub(crate) fn tools() -> Vec<Value> {
    let pair = json!({"type": "array", "items": {"type": "number"}, "minItems": 2, "maxItems": 2});
    let point = json!({"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3});
    let names = json!({"type": "array", "items": {"type": "string"}});
    let view = json!({
        "type": "object",
        "properties": {
            "kind": {"type": "string", "enum": ["front", "top", "left", "right", "bottom", "back", "isometric", "section", "detail", "auxiliary", "broken"]},
            "of": {"type": "string", "description": "section, broken: a side (front if left out); detail: any view's name, as Front or Section A-A"},
            "letter": {"type": "string", "description": "the next free one if left out"},
            "scale": {"description": "its own scale, as 2 or \"2:1\" (not for the sides)"},
            "horizontal": {"type": "boolean", "description": "section: cut along a horizontal line of that view, else a vertical one"},
            "at": {"type": "number", "description": "section: the plane's place along the world axis it is square to (the model's middle if left out)"},
            "flip": {"type": "boolean", "description": "section: seen from the other side"},
            "step": pair, "bend": pair,
            "centre": pair, "radius": {"type": "number", "description": "detail: a share of the view's larger side"},
            "times": {"type": "number", "description": "detail: how many times larger"},
            "dir": point, "up": point,
            "from": {"type": "number"}, "to": {"type": "number"}
        },
        "required": ["kind"]
    });
    let sheet = json!({
        "type": "object",
        "properties": {
            "name": {"type": "string"},
            "paper": {"type": "string", "enum": Paper::ALL.map(Paper::name)},
            "portrait": {"type": "boolean"},
            "scale": {"description": "as 0.5 or \"1:2\"; the largest standard scale that fits if left out"},
            "projection": {"type": "string", "enum": ["first", "third"]},
            "bodies": names,
            "views": {"type": "array", "items": view},
            "dimensions": {"type": "string", "enum": ["baseline", "chain", "ordinate"]},
            "tolerances": {"type": "object", "properties": {"position": {"type": "number"}, "flatness": {"type": "number"},
                "perpendicularity": {"type": "number"}, "general": {"type": "string"}}},
            "title": {"type": "object", "properties": {"title": {"type": "string"}, "drawn_by": {"type": "string"},
                "date": {"type": "string"}, "material": {"type": "string"}, "number": {"type": "string"}, "revision": {"type": "string"}}}
        }
    });
    let schema = |p: Value, required: &[&str]| json!({"type": "object", "properties": p, "required": required});
    vec![
        json!({"name": "sheets", "description": "Say what the technical drawing's sheets are (all of them, in order), each with its paper, scale, bodies and views; a sheet without `views` gets front, top, left and isometric. Sections: `step` [where along the line, the plane's place past it], `bend` [where, degrees]. Details: `centre` as shares of the view's width and height (0 to 1). Broken views: the band taken out `from`, `to` as shares of the width. A section or detail may be of a view on another sheet of the same bodies; it is marked there. Says how each sheet came out. Without `sheets`: says what they are. Kept with the session's project; `drawing` writes them.",
               "inputSchema": schema(json!({"sheets": {"type": "array", "items": sheet}}), &[])}),
        json!({"name": "drawing", "description": "Write the technical drawing to `path`, as .pdf (every sheet a page), .svg or .dxf (a file for each sheet: name.svg, name-2.svg): the sheets set with `sheets`, or with `bodies` one sheet of those bodies, with dimensions and a title block.",
               "inputSchema": schema(json!({"path": {"type": "string"}, "bodies": names}), &["path"])}),
    ]
}

/// A scale given as a number or as "1:2".
fn scale(v: Option<&Value>) -> Result<Option<f64>, String> {
    let bad = || "'scale' is a number above 0 or a ratio as \"1:2\"".to_string();
    let s = match v {
        None | Some(Value::Null) => return Ok(None),
        Some(Value::String(s)) => {
            let part = |x: &str| x.trim().parse::<f64>().map_err(|_| bad());
            match s.split_once(':') {
                Some((a, b)) => part(a)? / part(b)?,
                None => part(s)?,
            }
        }
        Some(v) => v.as_f64().ok_or_else(bad)?,
    };
    if s > 0.0 && s.is_finite() {
        Ok(Some(s))
    } else {
        Err(bad())
    }
}

fn pair(v: &Value, key: &str) -> Result<Option<[f64; 2]>, String> {
    let Some(p) = v.get(key).filter(|p| !p.is_null()) else {
        return Ok(None);
    };
    let c: Vec<f64> = p
        .as_array()
        .map(|a| a.iter().filter_map(Value::as_f64).collect())
        .unwrap_or_default();
    match c[..] {
        [a, b] => Ok(Some([a, b])),
        _ => Err(format!("'{key}' must be two numbers")),
    }
}

fn flag(v: &Value, key: &str) -> bool {
    v.get(key).and_then(Value::as_bool).unwrap_or(false)
}

fn number(v: &Value, key: &str, default: f64) -> Result<f64, String> {
    match v.get(key) {
        None | Some(Value::Null) => Ok(default),
        Some(_) => num(v, key),
    }
}

/// The side `v` names under "of" (the front one if none).
fn side(v: &Value) -> Result<Side, String> {
    let name = v.get("of").and_then(Value::as_str).unwrap_or("front");
    Side::ALL
        .into_iter()
        .find(|s| s.flat() && s.name().eq_ignore_ascii_case(name))
        .ok_or_else(|| format!("'{name}' is no side: front, top, left, right, bottom or back"))
}

/// The view `v` asks for, named `letter` unless it brings its own.
fn shown(v: &Value, letter: &str) -> Result<Shown, String> {
    // (a side may be given by its name alone)
    let kind = match v {
        Value::String(s) => s.as_str(),
        _ => string(v, "kind")?,
    };
    let array = |p: Option<nurbix_nurbs::Vec3>| p.map(|p| [p.x, p.y, p.z]);
    let drawn = match kind.to_ascii_lowercase().as_str() {
        "section" => Drawn::Section(Section {
            of: side(v)?,
            horizontal: flag(v, "horizontal"),
            at: v.get("at").map(|_| num(v, "at")).transpose()?,
            flip: flag(v, "flip"),
            step: pair(v, "step")?,
            bend: pair(v, "bend")?,
        }),
        "detail" => {
            let usual = Detail::default();
            Drawn::Detail(Detail {
                of: match v.get("of").and_then(Value::as_str) {
                    None => usual.of,
                    Some(n) => Side::ALL
                        .into_iter()
                        .find(|s| s.name().eq_ignore_ascii_case(n))
                        .map_or_else(|| n.to_string(), |s| s.name().to_string()),
                },
                centre: pair(v, "centre")?.unwrap_or(usual.centre),
                radius: number(v, "radius", usual.radius)?,
                factor: number(v, "times", usual.factor)?,
            })
        }
        "auxiliary" => Drawn::Auxiliary {
            dir: array(vec3(v.get("dir"), "dir")?.filter(|d| d.length() > 1e-9))
                .ok_or("an auxiliary view needs its direction 'dir'")?,
            up: array(vec3(v.get("up"), "up")?),
        },
        "broken" => {
            let usual = Broken::default();
            Drawn::Broken(Broken {
                of: side(v)?,
                from: number(v, "from", usual.from)?,
                to: number(v, "to", usual.to)?,
            })
        }
        k => Drawn::Side(
            Side::ALL
                .into_iter()
                .find(|s| s.name().eq_ignore_ascii_case(k))
                .ok_or_else(|| format!("no kind of view '{kind}'"))?,
        ),
    };
    let own = v
        .get("letter")
        .and_then(Value::as_str)
        .map(str::trim)
        .filter(|l| !l.is_empty());
    Ok(Shown {
        letter: match drawn {
            Drawn::Side(_) => String::new(),
            _ => own.unwrap_or(letter).to_string(),
        },
        drawn,
        scale: scale(v.get("scale"))?,
    })
}

impl Session {
    /// The sheet `v` asks for, without its views.
    fn sheet(&self, v: &Value) -> Result<Setup, String> {
        let mut s = Setup::default();
        let word = |v: &Value, key: &str| {
            v.get(key)
                .and_then(Value::as_str)
                .map(|t| t.trim().to_string())
        };
        s.name = word(v, "name").unwrap_or_default();
        if let Some(p) = word(v, "paper") {
            s.format.paper = Paper::of_name(&p)
                .ok_or_else(|| format!("no paper '{p}' (A4 to A0, ANSI A to ANSI E)"))?;
        }
        s.format.portrait = flag(v, "portrait");
        s.format.scale = scale(v.get("scale"))?;
        s.format.third_angle = match word(v, "projection").as_deref() {
            None | Some("first") => false,
            Some("third") => true,
            Some(p) => return Err(format!("projection '{p}': first or third")),
        };
        if v.get("bodies").is_some_and(|b| !b.is_null()) {
            s.bodies = Some(self.chosen(v)?.iter().map(|b| b.id).collect());
        }
        s.dim_style = match word(v, "dimensions").as_deref() {
            None | Some("baseline") => DimStyle::Baseline,
            Some("chain") => DimStyle::Chain,
            Some("ordinate") => DimStyle::Ordinate,
            Some(d) => return Err(format!("dimensions '{d}': baseline, chain or ordinate")),
        };
        if let Some(t) = v.get("tolerances") {
            let own = &mut s.tolerances;
            own.position = number(t, "position", own.position)?;
            own.flatness = number(t, "flatness", own.flatness)?;
            own.perpendicularity = number(t, "perpendicularity", own.perpendicularity)?;
            if let Some(g) = word(t, "general") {
                own.general = g;
            }
        }
        if let Some(t) = v.get("title") {
            for (key, to) in [
                ("title", &mut s.title.title),
                ("drawn_by", &mut s.title.drawn_by),
                ("date", &mut s.title.date),
                ("material", &mut s.title.material),
                ("number", &mut s.title.number),
                ("revision", &mut s.title.revision),
            ] {
                *to = word(t, key).unwrap_or_default();
            }
        }
        Ok(s)
    }

    /// `sheets`: what the drawing's sheets are, and how they come out.
    pub(crate) fn sheets(&mut self, args: &Value) -> Result<Value, String> {
        if let Some(list) = args.get("sheets") {
            let list = list
                .as_array()
                .filter(|l| !l.is_empty())
                .ok_or("'sheets' must be a list of one sheet or more")?;
            let mut drawing = Drawing { sheets: Vec::new() };
            let mut order: Vec<Vec<usize>> = vec![Vec::new(); list.len()];
            // letters given first: those left out take what remains
            for v in list {
                drawing.sheets.push(self.sheet(v)?);
            }
            for lettered in [true, false] {
                for (k, v) in list.iter().enumerate() {
                    let Some(views) = v.get("views").and_then(Value::as_array) else {
                        continue;
                    };
                    if lettered {
                        drawing.sheets[k].views.clear();
                    }
                    for (i, w) in views.iter().enumerate() {
                        if w.get("letter").is_some() == lettered {
                            let made = shown(w, &drawing.free_letter())?;
                            let name = made.name();
                            if drawing
                                .sheets
                                .iter()
                                .any(|s| !made.letter.is_empty() && s.view(&name).is_some())
                                || drawing.sheets[k].view(&name).is_some()
                            {
                                return Err(format!("the view {name} is there twice"));
                            }
                            let at = order[k].partition_point(|o| *o < i);
                            order[k].insert(at, i);
                            drawing.sheets[k].views.insert(at, made);
                        }
                    }
                }
            }
            self.settings.drawing = drawing;
        }
        self.refresh();
        let names = self.names().bodies;
        let mut lines = Vec::new();
        for (k, s) in self.settings.drawing.sheets.iter().enumerate() {
            let of = match &s.bodies {
                None => "all visible bodies".to_string(),
                Some(ids) => self
                    .bodies
                    .iter()
                    .zip(&names)
                    .filter(|(b, _)| ids.contains(&b.id))
                    .map(|(_, n)| n.as_str())
                    .collect::<Vec<_>>()
                    .join(", "),
            };
            let made = drawing_views_of(&self.bodies, &self.cache, &self.settings.drawing, k);
            let mut line = format!("sheet {}", k + 1);
            if !s.name.is_empty() {
                line += &format!(" ({})", s.name);
            }
            line += &format!(
                ": {}{}, of {of}",
                s.format.paper.name(),
                if s.format.portrait { " upright" } else { "" }
            );
            match made {
                None => line += "; nothing to draw",
                Some((views, ann)) => {
                    let sheet = sheet_of(&views, &ann, &self.settings.drawing, k, "");
                    let there: Vec<&str> = views.iter().map(|v| v.name.as_str()).collect();
                    line += &format!("; scale {}", scale_label(sheet.scale));
                    line += &format!("; views {}", there.join(", "));
                    if sheet.overfull {
                        line += "; the views do not fit the paper at this scale";
                    }
                    let gone: Vec<String> = s
                        .views
                        .iter()
                        .map(Shown::name)
                        .filter(|n| !there.contains(&n.as_str()))
                        .collect();
                    if !gone.is_empty() {
                        line += &format!("; nothing shows in {}", gone.join(", "));
                    }
                }
            }
            lines.push(line);
        }
        Ok(text(lines.join("\n")))
    }

    /// `drawing`: the technical drawing written to a file.
    pub(crate) fn drawing(&mut self, args: &Value) -> Result<Value, String> {
        let path = Path::new(string(args, "path")?);
        let ext = path
            .extension()
            .and_then(|e| e.to_str())
            .unwrap_or("")
            .to_ascii_lowercase();
        if !matches!(ext.as_str(), "pdf" | "svg" | "dxf") {
            return Err("the drawing is written as .pdf, .svg or .dxf".into());
        }
        self.refresh();
        let drawing = if args.get("bodies").is_some() {
            let ids = self.chosen(args)?.iter().map(|b| b.id).collect();
            Drawing {
                sheets: vec![Setup {
                    bodies: Some(ids),
                    ..Setup::default()
                }],
            }
        } else {
            self.settings.drawing.clone()
        };
        let title = path
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or("drawing");
        let files = drawing_files_of(
            &self.bodies,
            &self.cache,
            &drawing,
            None,
            title,
            DrawingFormat::of_path(path),
        );
        if files.is_empty() {
            return Err("nothing to draw".into());
        }
        let mut done = Vec::new();
        for (i, bytes) in files.iter().enumerate() {
            let to = if i == 0 {
                path.to_path_buf()
            } else {
                sheet_path(path, i + 1)
            };
            std::fs::write(&to, bytes).map_err(|e| format!("{}: {e}", to.display()))?;
            done.push(format!("{} ({} bytes)", to.display(), bytes.len()));
        }
        Ok(text(format!(
            "drawing of {} sheets written to {}",
            drawing.sheets.len(),
            done.join(", ")
        )))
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
    fn a_drawing_of_two_sheets_is_set_written_and_kept_with_the_project() {
        let dir = std::env::temp_dir().join(format!("nurbix-mcp-sheets-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let file = |n: &str| dir.join(n).to_string_lossy().into_owned();
        let mut s = Session::default();
        for (name, x) in [("plate", 0.0), ("cover", 100.0)] {
            let (t, e) = call(
                &mut s,
                "create",
                json!({"shape": "box", "name": name, "size": [60.0, 40.0, 10.0], "at": [x, 0.0, 0.0]}),
            );
            assert!(!e, "{t}");
        }
        let sheets = json!([
            {"name": "Plate", "paper": "A3", "scale": "1:1", "bodies": ["plate"]},
            {"paper": "a4", "portrait": true, "bodies": ["plate"], "views": [
                {"kind": "section", "at": 20.0},
                {"kind": "detail", "of": "Section A-A", "times": 4.0},
                {"kind": "right"}]}
        ]);
        let (t, e) = call(&mut s, "sheets", json!({"sheets": sheets}));
        assert!(!e, "{t}");
        assert!(
            t.contains("sheet 1 (Plate): A3, of plate; scale 1:1"),
            "{t}"
        );
        assert!(
            t.contains("sheet 2: A4 upright, of plate")
                && t.contains("views Section A-A, Detail B, Right"),
            "{t}"
        );
        let (t, e) = call(&mut s, "drawing", json!({"path": file("d.svg")}));
        assert!(!e && t.contains("d-2.svg"), "{t}");
        // the cutting line of the second sheet's section stands on the first sheet's front view
        let first = std::fs::read_to_string(file("d.svg")).unwrap();
        assert!(first.matches(">A<").count() >= 2 && !first.contains("SECTION"));
        let second = std::fs::read_to_string(file("d-2.svg")).unwrap();
        assert!(second.contains("SECTION A-A") && second.contains("DETAIL B"));
        // kept with the project
        let (t, e) = call(&mut s, "export", json!({"path": file("d.nbx")}));
        assert!(!e, "{t}");
        let mut again = Session::default();
        call(&mut again, "open", json!({"path": file("d.nbx")}));
        assert_eq!(again.settings.drawing, s.settings.drawing);
        // what cannot be drawn is refused, the sheets staying as they were
        for bad in [
            json!([{"paper": "A9"}]),
            json!([{"scale": "0"}]),
            json!([{"views": [{"kind": "section", "of": "isometric"}]}]),
            json!([{"views": [{"kind": "front"}, "front"]}]),
            json!([]),
        ] {
            let (t, e) = call(&mut s, "sheets", json!({"sheets": bad}));
            assert!(e, "{t}");
        }
        assert_eq!(again.settings.drawing, s.settings.drawing);
        std::fs::remove_dir_all(&dir).ok();
    }
}
