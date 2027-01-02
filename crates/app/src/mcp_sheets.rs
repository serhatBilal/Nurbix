//! The MCP server's drawing tools: `sheets` says what the drawing's sheets are, `dimensions`
//! places dimensions on them, `drawing` writes them to a file.

use crate::app::drawing::{
    drawing_files_of, drawing_views_of, held_of, sheet_of, sheet_path, DrawingFormat,
};
use crate::app::sheet_pmi::standing;
use crate::mcp::{num, string, text, vec3, Session};
use nurbix_mesh::drawing::placed::{self, Measured, Placed, Way};
use nurbix_mesh::drawing::{
    scale_label, Broken, Detail, DimStyle, Drawing, Drawn, Half, HiddenLines, Opening, Other,
    Paper, Revision, Section, Setup, Shown, Side,
};
use serde_json::{json, Value};
use std::path::Path;

/// The tools as `tools/list` has them.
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
            "half": {"type": "object", "description": "section: a half section, cut on one side of a point of its line alone", "properties": {
                "at": {"type": "number", "description": "the point's place along the world axis the line runs along (the model's middle if left out)"},
                "past": {"type": "boolean", "description": "cut past the point rather than before it"}}},
            "open": {"type": "array", "description": "a side alone: broken-out sections, pieces of the view opened down to a depth", "items": {"type": "object", "properties": {
                "outline": {"type": "array", "minItems": 3, "items": pair, "description": "points a freehand line goes through round the piece, as shares of the view's width and height from its lower left corner (0 to 1, or past the edge)"},
                "depth": {"type": "number", "description": "how deep: the world coordinate along the axis the view looks along (a hole's axis, say); the model's middle if left out"}}, "required": ["outline"]}},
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
            "hidden": {"type": "string", "enum": HiddenLines::ALL.map(HiddenLines::name), "description": "lines behind the model, dashed; usual (if left out): on the sides of a single part, not on its isometric view nor on an assembly's sheet"},
            "bodies": names,
            "views": {"type": "array", "items": view},
            "dimensions": {"type": "string", "enum": ["baseline", "chain", "ordinate"]},
            "tolerances": {"type": "object", "properties": {"position": {"type": "number"}, "flatness": {"type": "number"},
                "perpendicularity": {"type": "number"}, "general": {"type": "string"}}},
            "title": {"type": "object", "properties": {"title": {"type": "string"}, "drawn_by": {"type": "string"},
                "date": {"type": "string"}, "material": {"type": "string"}, "number": {"type": "string"}, "revision": {"type": "string"}, "approved": {"type": "string", "description": "who approved it and when (`approval` writes it)"}}},
            "hole_table": {"description": "the round holes of a view in a table (tag, X and Y from its corner, size, depth) in place of their callouts: a side's name, or true for the one with the most (a sheet of a single part)"},
            "cut_table": {"type": "boolean", "description": "what the members of the frames drawn are cut from in a table, each piece with a balloon in the isometric view"},
            "exploded": {"type": "boolean", "description": "the bodies taken apart, as `explode` has them"},
            "bend_table": {"type": "boolean", "description": "the bends of a flat pattern in a table, each tagged on the view, in place of a note on each"},
            "other_positions": {"type": "array", "description": "what moves drawn a second time in dash and two dots, where it stands with a mate at another value", "items": {"type": "object", "properties": {
                "body": {"type": "string"}, "mate": {"type": "integer", "description": "which of the body's mates, counted from 0 (0 if left out): a hinge, a slider or an angle"}, "value": {"type": "number", "description": "degrees, or mm for a slider"}}, "required": ["body", "value"]}},
            "revisions": {"type": "array", "description": "the table of revisions, the first first; the last stands in the title block when `title` has none", "items": {"type": "object", "properties": {
                "mark": {"type": "string", "description": "as A or 1"}, "description": {"type": "string"}, "date": {"type": "string"}, "by": {"type": "string"}}, "required": ["mark"]}}
        }
    });
    let schema = |p: Value, required: &[&str]| json!({"type": "object", "properties": p, "required": required});
    vec![
        json!({"name": "sheets", "description": "Say what the technical drawing's sheets are (all of them, in order), each with its paper, scale, bodies and views; a sheet without `views` gets front, top, left and isometric. Sections: `step` [where along the line, the plane's place past it], `bend` [where, degrees]. `half`: one half cut, the other seen from outside. On a side `open`: broken-out sections. Details: `centre` as shares of the view's width and height (0 to 1). Broken views: the band taken out `from`, `to` as shares of the width. A section or detail may be of a view on another sheet of the same bodies; it is marked there. Says how each sheet came out. Without `sheets`: says what they are. Kept with the session's project; `drawing` writes them.",
               "inputSchema": schema(json!({"sheets": {"type": "array", "items": sheet}}), &[])}),
        json!({"name": "explode", "description": "How the model comes apart, for an exploded view: steps, one after the other, each of which moves bodies or components `by` a way. Display only: the model stays as it is. `by_itself` works the steps out: screws the way they are screwed out, the rest along what holds it, each clear of the others, the outermost first. Without arguments: says what the steps are. `render` with `exploded` shows it, and so does a sheet with `exploded` (`sheets`).",
               "inputSchema": schema(json!({"steps": {"type": "array", "description": "all of them, in order; an empty list takes them away", "items": {"type": "object", "properties": {"move": {"type": "array", "items": {"type": "string"}, "description": "names of bodies or components"}, "by": point}, "required": ["move", "by"]}},
                   "by_itself": {"type": "boolean"}, "trails": {"type": "boolean", "description": "lines from where things were, on sheets (default yes)"}}), &[])}),
        json!({"name": "dimensions", "description": "Dimensions placed by hand on a view of a sheet of the drawing (`sheets`), measuring the model's own edges and faces, so that they follow it. Each of `add` is on a `view` (as Front or Section A-A; on Isometric it gives true lengths, drawn in the plane it lies in) and measures `of`: one thing (an edge's length, a circle's or a round face's diameter or radius) or two (the distance or the angle between them). A thing is a body with an `edge` (numbers from `edges`), one `end` of that edge, or a `face` (numbers from `faces`; a flat one seen from the side). `way` is for two points and for one edge: horizontal, vertical or aligned; the one that measures if left out (on Isometric horizontal is over the ground, and what lies along an axis can be drawn in two planes: horizontal or vertical in the one, aligned in the other). Says what each on the sheet measures, by number.",
               "inputSchema": schema(json!({
                   "sheet": {"type": "integer", "description": "1 if left out"},
                   "add": {"type": "array", "items": {"type": "object", "properties": {
                       "view": {"type": "string"},
                       "of": {"type": "array", "minItems": 1, "maxItems": 2, "items": {"type": "object", "properties": {
                           "body": {"type": "string"}, "edge": {"type": "integer"},
                           "end": {"type": "string", "enum": ["start", "end"]}, "face": {"type": "integer"}}, "required": ["body"]}},
                       "way": {"type": "string", "enum": placed::Way::ALL.map(placed::Way::name)},
                       "radius": {"type": "boolean", "description": "a radius rather than a diameter, or the other way round"},
                       "at": {"type": "array", "items": {"type": "number"}, "minItems": 2, "maxItems": 2, "description": "where the value stands: mm on the sheet from the view's lower left corner; clear of the view if left out"},
                       "before": {"type": "string", "description": "as \"4× \""}, "after": {"type": "string", "description": "as \" H7\""},
                       "look": {"type": "string", "enum": placed::Look::ALL.map(placed::Look::name), "description": "basic: boxed; reference: in brackets"},
                       "plus": {"type": "number", "description": "the upper deviation"}, "minus": {"type": "number", "description": "the lower deviation, below 0 for less"}
                   }, "required": ["view", "of"]}},
                   "remove": {"type": "array", "items": {"type": "integer"}, "description": "numbers of dimensions to take off, as last listed"},
                   "model": {"type": "boolean", "description": "whether what `tolerances` gave to the part's faces stands on the sheet, in place of the program's own datums and tolerances"},
                   "automatic": {"type": "boolean", "description": "whether the program's own dimensions, callouts and tolerances stand on the sheet too"}
               }), &[])}),
        json!({"name": "drawing", "description": "Write the technical drawing to `path`, as .pdf (every sheet a page), .svg, .dxf or .dwg (a file for each sheet: name.svg, name-2.svg): the sheets set with `sheets`, or with `bodies` one sheet of those bodies, with dimensions and a title block.",
               "inputSchema": schema(json!({"path": {"type": "string"}, "bodies": names}), &["path"])}),
        json!({"name": "check_drawing", "description": "Look the drawing set with `sheets` over: holes and faces without a size or a place, dimensions given more than once, texts over one another, views off the paper or over the title block, fields left empty, positions that cannot be reached. Says what is wrong sheet by sheet, first what has to be put right.",
               "inputSchema": schema(json!({}), &[])}),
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

/// The half section `v` asks for (`half`: true for the usual one).
fn half(v: &Value) -> Result<Option<Half>, String> {
    let h = match v.get("half") {
        None | Some(Value::Null | Value::Bool(false)) => return Ok(None),
        Some(h) => h,
    };
    if !(h.is_object() || h.is_boolean()) {
        return Err("'half' is an object with 'at' and 'past'".into());
    }
    if v.get("step")
        .or(v.get("bend"))
        .is_some_and(|s| !s.is_null())
    {
        return Err("a half section has neither 'step' nor 'bend'".into());
    }
    let at = h.get("at").filter(|a| !a.is_null());
    Ok(Some(Half {
        at: at.map(|_| num(h, "at")).transpose()?,
        past: flag(h, "past"),
    }))
}

/// The broken-out sections `v` asks for.
fn openings(v: &Value) -> Result<Vec<Opening>, String> {
    let list = match v.get("open") {
        None | Some(Value::Null) => return Ok(Vec::new()),
        Some(l) => l.as_array().ok_or("'open' must be a list")?,
    };
    let one = |o: &Value| {
        let bad = || "'outline' must be a list of three points or more, each two numbers";
        let points = o.get("outline").and_then(Value::as_array).ok_or_else(bad)?;
        let point = |p: &Value| match p.as_array().map(|a| &a[..]) {
            Some([x, y]) => Some([x.as_f64()?, y.as_f64()?]),
            _ => None,
        };
        let outline: Option<Vec<[f64; 2]>> = points.iter().map(point).collect();
        let depth = o.get("depth").filter(|d| !d.is_null());
        Ok(Opening {
            outline: outline.filter(|l| l.len() > 2).ok_or_else(bad)?,
            depth: depth.map(|_| num(o, "depth")).transpose()?,
        })
    };
    list.iter().map(one).collect()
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
            half: half(v)?,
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
    let open = openings(v)?;
    if !open.is_empty() && !matches!(drawn, Drawn::Side(s) if s.flat()) {
        return Err("'open' is for front, top, left, right, bottom or back".into());
    }
    Ok(Shown {
        open,
        letter: match drawn {
            Drawn::Side(_) => String::new(),
            _ => own.unwrap_or(letter).to_string(),
        },
        drawn,
        scale: scale(v.get("scale"))?,
    })
}

impl Session {
    /// `check_drawing`: what is wrong with the drawing.
    pub(crate) fn check_drawing(&mut self) -> Result<Value, String> {
        use crate::app::drawing_check::{findings, said};
        self.refresh();
        let found = findings(&self.bodies, &self.cache, &self.settings.drawing);
        if found.is_empty() {
            return Ok(text("nothing found"));
        }
        let line = |f: &nurbix_mesh::drawing::Finding| {
            let how = if f.what.grave() { "wrong" } else { "look at" };
            format!("sheet {}, {how}: {}", f.sheet + 1, said(&f.what))
        };
        let all: Vec<String> = found.iter().map(line).collect();
        Ok(text(all.join("\n")))
    }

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
        if let Some(h) = word(v, "hidden") {
            s.format.hidden = HiddenLines::of_name(&h)
                .ok_or_else(|| format!("hidden '{h}': usual, everywhere or nowhere"))?;
        }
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
                ("approved", &mut s.title.approved),
            ] {
                *to = word(t, key).unwrap_or_default();
            }
        }
        s.cut_table = v.get("cut_table").and_then(Value::as_bool).unwrap_or(false);
        s.exploded = v.get("exploded").and_then(Value::as_bool).unwrap_or(false);
        // (what is taken apart is not measured, unless asked for)
        s.bare = s.exploded && v.get("dimensions").is_none();
        s.bend_table = v
            .get("bend_table")
            .and_then(Value::as_bool)
            .unwrap_or(false);
        s.hole_table = match v.get("hole_table") {
            None | Some(Value::Null | Value::Bool(false)) => None,
            Some(Value::Bool(true)) => Some(String::new()),
            Some(n) => {
                let n = n.as_str().unwrap_or("").trim();
                let mut flat = Side::ALL.into_iter().filter(|s| s.flat());
                let side = flat.find(|s| s.name().eq_ignore_ascii_case(n));
                let side = side.ok_or(
                    "'hole_table' is true or a side: front, top, left, right, bottom or back",
                )?;
                Some(side.name().into())
            }
        };
        if let Some(list) = v.get("other_positions").filter(|l| !l.is_null()) {
            let list = list.as_array().ok_or("'other_positions' must be a list")?;
            for o in list {
                let name = string(o, "body")?;
                let b = &self.bodies[self.index(name)?];
                let mate = number(o, "mate", 0.0)? as usize;
                if !b.mates.get(mate).is_some_and(|m| m.kind.drivable()) {
                    return Err(format!(
                        "'{name}' has no hinge, slider or angle mate {mate}"
                    ));
                }
                s.others.push(Other {
                    body: b.id,
                    mate,
                    value: num(o, "value")?,
                });
            }
        }
        if let Some(list) = v.get("revisions").filter(|l| !l.is_null()) {
            let list = list.as_array().ok_or("'revisions' must be a list")?;
            for r in list {
                let of = |key: &str| word(r, key).unwrap_or_default();
                s.revisions.push(Revision {
                    mark: string(r, "mark")?.trim().into(),
                    what: of("description"),
                    date: of("date"),
                    by: of("by"),
                });
            }
        }
        Ok(s)
    }

    /// `explode`: how the model comes apart, step by step.
    pub(crate) fn explode(&mut self, args: &Value) -> Result<Value, String> {
        self.refresh();
        let mut all = self.settings.drawing.exploded.clone();
        if args.get("by_itself").and_then(Value::as_bool) == Some(true) {
            all.steps = crate::explode::by_itself(&self.bodies, &self.cache);
            if all.steps.is_empty() {
                return Err("nothing to take apart: it takes two bodies or components".into());
            }
        }
        if let Some(list) = args.get("steps") {
            let list = list.as_array().ok_or("'steps' must be a list")?;
            all.steps.clear();
            for s in list {
                let mut step = nurbix_mesh::drawing::Blast::default();
                let names = s.get("move").and_then(Value::as_array);
                for n in names.ok_or("'move' must be names")? {
                    let n = n.as_str().ok_or("'move' must be names")?;
                    match self.component(n) {
                        Some(c) => step.comps.push(c),
                        None => step.bodies.push(self.bodies[self.index(n)?].id),
                    }
                }
                if step.comps.is_empty() && step.bodies.is_empty() {
                    return Err("a step has to move something".into());
                }
                let by = vec3(s.get("by"), "by")?.ok_or("'by' is needed")?;
                step.by = [by.x, by.y, by.z];
                all.steps.push(step);
            }
        }
        if let Some(on) = args.get("trails").and_then(Value::as_bool) {
            all.trails = on;
        }
        crate::explode::refresh(&self.bodies, &mut all);
        self.settings.drawing.exploded = all;
        let names = self.names();
        let all = &self.settings.drawing.exploded;
        let told = all.steps.iter().enumerate().map(|(k, s)| {
            let comps = s.comps.iter().filter_map(|c| names.comps.get(c));
            let bodies = self.bodies.iter().zip(&names.bodies);
            let bodies = bodies.filter(|(b, _)| s.bodies.contains(&b.id));
            let of: Vec<&str> = (comps.map(String::as_str))
                .chain(bodies.map(|(_, n)| n.as_str()))
                .collect();
            let by = s.by.map(crate::mcp::round);
            format!("step {}: {} by {by:?}", k + 1, of.join(", "))
        });
        let told: Vec<String> = told.collect();
        Ok(text(match told.is_empty() {
            true => "no steps".into(),
            false => told.join("\n"),
        }))
    }

    /// `sheets`: what the drawing's sheets are, and how they come out.
    pub(crate) fn sheets(&mut self, args: &Value) -> Result<Value, String> {
        if let Some(list) = args.get("sheets") {
            let list = list
                .as_array()
                .filter(|l| !l.is_empty())
                .ok_or("'sheets' must be a list of one sheet or more")?;
            let mut drawing = Drawing {
                sheets: Vec::new(),
                exploded: self.settings.drawing.exploded.clone(),
            };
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
            // what was placed by hand stays on the views that are still there
            for (new, old) in drawing.sheets.iter_mut().zip(&self.settings.drawing.sheets) {
                new.bare = old.bare;
                new.placed = old.placed.clone();
                new.without_model = old.without_model;
                new.given = old.given.clone();
                let views: Vec<String> = new.views.iter().map(Shown::name).collect();
                new.placed.retain(|d| views.contains(&d.view));
            }
            self.settings.drawing = drawing;
        }
        self.refresh();
        let names = self.names().bodies;
        let mut lines = Vec::new();
        let given = standing(&self.bodies, &self.cache, &self.settings.drawing);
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
                    let drawing = &self.settings.drawing;
                    let held = held_of(&self.bodies, &self.cache, (drawing, k));
                    let sheet = sheet_of(&views, &ann, drawing, k, "", &held, &given);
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
                    for v in views.iter().filter(|v| v.refused) {
                        line += &format!(
                            "; {} could not be opened: a body of triangles is in the way, or the outline crosses itself",
                            v.name
                        );
                    }
                    for i in &ann.stuck {
                        line += &format!("; the mates do not let position {} be reached", i + 1);
                    }
                    if !gone.is_empty() {
                        line += &format!("; nothing shows in {}", gone.join(", "));
                    }
                }
            }
            lines.push(line);
        }
        Ok(text(lines.join("\n")))
    }

    /// What a dimension is to hold to: `{body, edge}`, `{body, edge, end}` or `{body, face}`.
    fn target(&self, v: &Value) -> Result<placed::Target, String> {
        use crate::holding::{target, Piece};
        let name = string(v, "body")?;
        let b = &self.bodies[self.index(name)?];
        let part = self
            .cache
            .get(b.id)
            .and_then(|c| c.part.as_ref())
            .ok_or_else(|| format!("'{name}' has no exact edges and faces"))?;
        let at = |key: &str| -> Result<Option<usize>, String> {
            match v.get(key) {
                None | Some(Value::Null) => Ok(None),
                Some(n) => match n.as_u64() {
                    Some(n) => Ok(Some(n as usize)),
                    None => Err(format!("'{key}' must be a number")),
                },
            }
        };
        let piece = match (at("edge")?, at("face")?) {
            (Some(e), None) => match v.get("end").and_then(Value::as_str) {
                None => Piece::Edge(e),
                Some("start") => Piece::End(e, false),
                Some("end") => Piece::End(e, true),
                Some(w) => return Err(format!("'{w}' is no end: start or end")),
            },
            (None, Some(f)) => Piece::Face(f),
            _ => return Err("a dimension holds to an 'edge' or a 'face'".into()),
        };
        target(b.id, part, piece).ok_or_else(|| format!("'{name}' has no such edge or face"))
    }

    /// `dimensions`: dimensions placed by hand on a sheet.
    pub(crate) fn dimensions(&mut self, args: &Value) -> Result<Value, String> {
        self.refresh();
        let k = match args.get("sheet") {
            None | Some(Value::Null) => 0,
            Some(_) => (num(args, "sheet")? as usize).wrapping_sub(1),
        };
        let mut drawing = self.settings.drawing.clone();
        let sheets = drawing.sheets.len();
        let setup = drawing
            .sheets
            .get_mut(k)
            .ok_or_else(|| format!("there are {sheets} sheets"))?;
        let there = setup.placed.len();
        if let Some(list) = args.get("remove") {
            let mut gone = crate::mcp::indices(args, "remove")?;
            if list.is_null() {
                gone.clear();
            }
            if let Some(n) = gone.iter().find(|n| **n < 1 || **n > there) {
                return Err(format!("there is no dimension {n}"));
            }
            let mut i = 0;
            setup.placed.retain(|_| {
                i += 1;
                !gone.contains(&i)
            });
        }
        if let Some(on) = args.get("automatic").and_then(Value::as_bool) {
            setup.bare = !on;
        }
        if let Some(on) = args.get("model").and_then(Value::as_bool) {
            setup.without_model = !on;
        }
        let made = drawing_views_of(&self.bodies, &self.cache, &drawing, k);
        let (views, ann) = made.ok_or("nothing is drawn on that sheet")?;
        let given = standing(&self.bodies, &self.cache, &drawing);
        // the scale the sheet comes out at, for the places given on it
        let laid = sheet_of(&views, &ann, &drawing, k, "", &[], &given);
        let setup = &mut drawing.sheets[k];
        let find = |t: &placed::Target| crate::holding::find(&self.bodies, &self.cache, t);
        for (n, v) in args
            .get("add")
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
            .enumerate()
        {
            let bad = |e: String| format!("dimension {} of 'add': {e}", n + 1);
            let name = string(v, "view").map_err(bad)?;
            let view = views
                .iter()
                .find(|w| w.name.eq_ignore_ascii_case(name))
                .ok_or_else(|| bad(format!("the sheet has no view '{name}'")))?;
            let of = v
                .get("of")
                .and_then(Value::as_array)
                .filter(|of| (1..=2).contains(&of.len()))
                .ok_or_else(|| bad("'of' is one thing or two".into()))?
                .iter()
                .map(|t| self.target(t))
                .collect::<Result<Vec<_>, _>>()
                .map_err(bad)?;
            let held = of
                .iter()
                .map(find)
                .collect::<Option<Vec<_>>>()
                .ok_or_else(|| bad("a free-form edge or face cannot be measured from".into()))?;
            let word = |key: &str| {
                let w = v.get(key).and_then(Value::as_str);
                w.filter(|w| !w.is_empty())
            };
            let ways = match word("way") {
                None => Way::ALL.to_vec(),
                Some(w) => vec![Way::of_name(w)
                    .ok_or_else(|| bad("'way' is horizontal, vertical or aligned".into()))?],
            };
            let mut why = "";
            let (way, m) = ways
                .into_iter()
                .find_map(|w| match placed::measure(view, &held, w) {
                    Ok(m) => Some((w, m)),
                    Err(e) => {
                        why = e;
                        None
                    }
                })
                .ok_or_else(|| bad(why.into()))?;
            let place = match pair(v, "at").map_err(bad)? {
                Some(p) => {
                    let s = laid.frames.iter().find(|f| f.name == view.name).map(|f| {
                        let k = usize::from(view.max[0] - view.min[0] <= 0.0);
                        (f.max[k] - f.min[k]) / (view.max[k] - view.min[k])
                    });
                    placed::place_at(view, s.unwrap_or(laid.scale), &m, p)
                }
                None => match m {
                    // over the others that are there, a row for each
                    Measured::Distance { .. } => {
                        let rows = setup.placed.iter().filter(|d| d.view == view.name).count();
                        [1.0, 12.0 + 8.0 * rows as f64, 0.0]
                    }
                    Measured::Round { arc, .. } => {
                        [arc.map_or(45.0, |a| a.0.to_degrees()), 10.0, 0.0]
                    }
                    Measured::Angle { .. } => [0.5, 20.0, 0.0],
                },
            };
            let given = |key: &str| v.get(key).and_then(Value::as_f64);
            let words = |key: &str| {
                let w = v.get(key).and_then(Value::as_str);
                w.unwrap_or_default().to_string()
            };
            setup.placed.push(Placed {
                view: view.name.clone(),
                of,
                way,
                radius: v.get("radius").and_then(Value::as_bool),
                place,
                before: words("before"),
                after: words("after"),
                look: match word("look") {
                    None => placed::Look::Plain,
                    Some(w) => placed::Look::of_name(w)
                        .ok_or_else(|| bad("'look' is plain, basic or reference".into()))?,
                },
                limits: match (given("plus"), given("minus")) {
                    (None, None) => None,
                    (up, low) => Some([up.unwrap_or(0.0), low.unwrap_or(0.0)]),
                },
            });
        }
        let setup = &drawing.sheets[k];
        let held = held_of(&self.bodies, &self.cache, (&drawing, k));
        let sheet = sheet_of(&views, &ann, &drawing, k, "", &held, &given);
        let mut lines = vec![format!(
            "sheet {}: {} dimensions placed{}",
            k + 1,
            setup.placed.len(),
            if setup.bare {
                ", none by the program"
            } else {
                " beside the program's own"
            }
        )];
        for (i, d) in setup.placed.iter().enumerate() {
            let says = match held.iter().find(|h| h.0 == i) {
                None => "what it measured is gone".to_string(),
                Some((_, _, held)) => match views.iter().find(|v| v.name == d.view) {
                    None => "its view shows nothing".to_string(),
                    Some(v) => match placed::measure(v, held, d.way) {
                        Err(e) => e.to_string(),
                        Ok(_) => {
                            let it = sheet.items.iter().find(|it| it.placed == Some(i));
                            let texts =
                                it.map_or(&[][..], |it| &sheet.texts[it.texts[0]..it.texts[1]]);
                            let texts: Vec<&str> = texts.iter().map(|t| t.text.as_str()).collect();
                            texts.join(" ")
                        }
                    },
                },
            };
            lines.push(format!("{} on {}: {says}", i + 1, d.view));
        }
        for g in &given {
            let at = match g.sheet {
                None => "read on no view".to_string(),
                Some(o) if o != k => format!("on sheet {}", o + 1),
                Some(_) if g.given.block.loose => "on the title block".into(),
                Some(_) => format!("on {}", g.given.view),
            };
            lines.push(format!("given in the model: {} {at}", g.text));
        }
        self.settings.drawing = drawing;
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
        if !matches!(ext.as_str(), "pdf" | "svg" | "dxf" | "dwg") {
            return Err("the drawing is written as .pdf, .svg, .dxf or .dwg".into());
        }
        self.refresh();
        let drawing = if args.get("bodies").is_some() {
            let ids = self.chosen(args)?.iter().map(|b| b.id).collect();
            Drawing {
                sheets: vec![Setup {
                    bodies: Some(ids),
                    ..Setup::default()
                }],
                ..Drawing::default()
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
    fn a_box_comes_apart_in_steps_on_a_sheet_and_the_model_stays() {
        let mut s = Session::default();
        for (name, z) in [("Base", 0.0), ("Lid", 20.0)] {
            let args = json!({"shape": "box", "name": name, "size": [60, 40, 20], "at": [0, 0, z]});
            assert!(!call(&mut s, "create", args).1);
        }
        let was: Vec<[f64; 3]> = s.bodies.iter().map(|b| b.pos).collect();
        let (t, bad) = call(&mut s, "explode", json!({"by_itself": true}));
        assert!(!bad && t.starts_with("step 1: Lid by [0.0, 0.0, "), "{t}");
        let steps = json!({"steps": [{"move": ["Lid"], "by": [0, 0, 50]}]});
        let (t, bad) = call(&mut s, "explode", steps);
        assert!(!bad && t == "step 1: Lid by [0.0, 0.0, 50.0]", "{t}");
        let high = |s: &mut Session, apart: bool| {
            let sheet = json!({"sheets": [{"scale": 1, "exploded": apart, "dimensions": "chain"}]});
            assert!(!call(s, "sheets", sheet).1);
            let drawing = s.settings.drawing.clone();
            let (views, _) = drawing_views_of(&s.bodies, &s.cache, &drawing, 0).unwrap();
            let v = views.iter().find(|v| v.name == "Front").unwrap();
            let ys = v.lines.iter().flat_map(|l| [l.a[1], l.b[1]]);
            let (lo, hi) = ys.fold((f64::MAX, f64::MIN), |(a, b), y| (a.min(y), b.max(y)));
            (hi - lo, v.ghost.lines.len())
        };
        assert_eq!(high(&mut s, false), (40.0, 0));
        let (size, ways) = high(&mut s, true);
        assert!((size - 90.0).abs() < 1e-9 && ways > 0, "{size} {ways}");
        assert!(s.bodies.iter().map(|b| b.pos).eq(was));
        // (kept with the project, and wrong names told)
        let (back, set) =
            crate::doc::load_project(&crate::doc::save_project(&s.bodies, &s.settings), 1).unwrap();
        assert_eq!(set.drawing, s.settings.drawing);
        assert_eq!(back.len(), 2);
        let wrong = json!({"steps": [{"move": ["Cover"], "by": [0, 0, 5]}]});
        assert!(call(&mut s, "explode", wrong).1);
        assert!(
            call(
                &mut s,
                "explode",
                json!({"steps": [{"move": [], "by": [0, 0, 5]}]})
            )
            .1
        );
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
        let (t, e) = call(&mut s, "sheets", json!({"sheets": &sheets}));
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
        // dimensions placed on the plate's own edges and faces, kept with the views
        let (t, e) = call(&mut s, "faces", json!({"body": "plate"}));
        assert!(!e, "{t}");
        let all = json!([{"view": "Top", "of": [{"body": "plate", "edge": 0}]}]);
        let two = |a: usize, b: usize| {
            json!([{"view": "Front", "of": [{"body": "plate", "face": a}, {"body": "plate", "face": b}],
                "after": " h9", "plus": 0.0, "minus": -0.05}])
        };
        let across = (1..6).find_map(|b| {
            let (t, e) = call(
                &mut s,
                "dimensions",
                json!({"add": two(0, b), "automatic": false}),
            );
            (!e).then_some(t)
        });
        assert!(
            across.as_ref().unwrap().contains("1 on Front:"),
            "{across:?}"
        );
        assert!(across.unwrap().contains(" h9 0 -0.05"));
        let (t, e) = call(&mut s, "dimensions", json!({"add": all}));
        assert!(!e && t.contains("2 on Top:"), "{t}");
        let (t, e) = call(&mut s, "dimensions", json!({"remove": [1]}));
        assert!(!e && t.contains("1 on Top:") && !t.contains("Front"), "{t}");
        for bad in [
            json!({"sheet": 5}),
            json!({"remove": [4]}),
            json!({"add": [{"view": "Isometric", "of": [{"body": "plate", "face": 0}]}]}),
            json!({"add": [{"view": "Front", "of": [{"body": "plate", "edge": 99}]}]}),
            json!({"add": [{"view": "Front", "of": [{"body": "plate"}]}]}),
        ] {
            let (t, e) = call(&mut s, "dimensions", bad);
            assert!(e, "{t}");
        }
        // on the isometric view an edge says its true length
        let edge = json!([{"view": "Isometric", "of": [{"body": "plate", "edge": 0}]}]);
        let (t, e) = call(&mut s, "dimensions", json!({"add": edge}));
        assert!(!e && t.contains("2 on Isometric:"), "{t}");
        let said = |t: &str, on: &str| -> String {
            let l = t.lines().find(|l| l.contains(on)).unwrap();
            l.split(on).nth(1).unwrap().trim().into()
        };
        assert_eq!(said(&t, "on Isometric:"), said(&t, "on Top:"), "{t}");
        let (t, e) = call(&mut s, "dimensions", json!({"remove": [2]}));
        assert!(!e, "{t}");
        let kept = s.settings.drawing.sheets[0].placed.clone();
        assert_eq!(kept.len(), 1);
        let (t, e) = call(&mut s, "sheets", json!({"sheets": sheets}));
        assert!(!e && s.settings.drawing.sheets[0].placed == kept, "{t}");
        again.settings.drawing = s.settings.drawing.clone();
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

    #[test]
    fn a_half_section_and_an_opened_view_are_asked_for_and_read_back() {
        let dir = std::env::temp_dir().join(format!("nurbix-mcp-open-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let file = |n: &str| dir.join(n).to_string_lossy().into_owned();
        let mut s = Session::default();
        for (name, r, z, h) in [("bush", 20.0, 0.0, 40.0), ("bore", 8.0, -5.0, 60.0)] {
            let made =
                json!({"shape": "cylinder", "name": name, "size": [r, h], "at": [0.0, 0.0, z]});
            let (t, e) = call(&mut s, "create", made);
            assert!(!e, "{t}");
        }
        let (t, e) = call(
            &mut s,
            "boolean",
            json!({"a": "bush", "b": "bore", "op": "subtract"}),
        );
        assert!(!e, "{t}");
        let square = json!([[0.2, 0.2], [0.8, 0.2], [0.8, 0.8], [0.2, 0.8]]);
        let sheet = |front: Value, half: Value| {
            json!({"sheets": [{"views": [front, "top",
                {"kind": "section", "of": "top", "horizontal": true, "half": half}]}]})
        };
        let front = json!({"kind": "front", "open": [{"outline": square, "depth": 0.0}]});
        let half = json!({"at": 0.0, "past": true});
        let (t, e) = call(&mut s, "sheets", sheet(front.clone(), half.clone()));
        assert!(!e && !t.contains("could not be opened"), "{t}");
        let views = &s.settings.drawing.sheets[0].views;
        assert_eq!(
            (views[0].open.len(), views[0].open[0].depth),
            (1, Some(0.0))
        );
        // both are cut and hatched on the paper, and kept with the project
        let (t, e) = call(&mut s, "drawing", json!({"path": file("o.svg")}));
        assert!(!e, "{t}");
        let (t, e) = call(&mut s, "export", json!({"path": file("o.nbx")}));
        assert!(!e, "{t}");
        let mut again = Session::default();
        call(&mut again, "open", json!({"path": file("o.nbx")}));
        assert_eq!(again.settings.drawing, s.settings.drawing);
        // a table of its holes and the revisions
        let tables = json!({"sheets": [{"hole_table": true, "revisions": [
            {"mark": "A", "description": "first", "date": "2027-01-04", "by": "ab"}, {"mark": "B"}]}]});
        let (t, e) = call(&mut s, "sheets", tables);
        assert!(!e, "{t}");
        let (t, e) = call(&mut s, "drawing", json!({"path": file("t.svg")}));
        assert!(!e, "{t}");
        let svg = std::fs::read_to_string(file("t.svg")).unwrap();
        for said in [">HOLE<", ">A1<", ">Ø16 THRU<", ">REV<", ">first<"] {
            assert!(svg.contains(said), "{said}");
        }
        for bad in [
            json!({"hole_table": "isometric"}),
            json!({"hole_table": 3}),
            json!({"revisions": [{"date": "x"}]}),
        ] {
            let (t, e) = call(&mut s, "sheets", json!({"sheets": [bad]}));
            assert!(e, "{t}");
        }
        // an outline over itself: the view as it is, and it is said
        let bow = json!({"kind": "front", "open": [{"outline": [[0.1, 0.1], [0.9, 0.9], [0.9, 0.1], [0.1, 0.9]]}]});
        let (t, e) = call(&mut s, "sheets", sheet(bow, json!(true)));
        assert!(!e && t.contains("Front could not be opened"), "{t}");
        for (front, half) in [
            (
                json!({"kind": "isometric", "open": [{"outline": square}]}),
                half.clone(),
            ),
            (
                json!({"kind": "front", "open": [{"outline": [[0.1, 0.1], [0.9, 0.9]]}]}),
                half.clone(),
            ),
            (
                json!({"kind": "front", "open": [{"depth": 1.0}]}),
                half.clone(),
            ),
            (front, json!(3)),
        ] {
            let (t, e) = call(&mut s, "sheets", sheet(front, half));
            assert!(e, "{t}");
        }
        std::fs::remove_dir_all(&dir).ok();
    }
}
