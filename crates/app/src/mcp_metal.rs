//! The MCP server's sheet metal tools: a base with flanges, a solid made sheet, a sheet between
//! two outlines, the steps on a sheet (walls, bends, tabs, slots, punched forms) and the sheet
//! laid flat. Each is what the program's own windows make.

use crate::derived::{Make, Source};
use crate::flat::{laid, FlatHow};
use crate::mcp::{profile, string, text, vec3, Session};
use crate::mcp_steps::Bound;
use crate::model::{FaceEdit, FaceRef, Geometry};
use nurbix_brep::bend_rule::{BendRule, BendTable};
use nurbix_brep::bending::{Bent, EdgeWall, Lies};
use nurbix_brep::forming::{FormKind, Formed};
use nurbix_brep::loft_sheet::LoftedSheet;
use nurbix_brep::sheet::{Bend, Flange, SheetMetal};
use nurbix_brep::tabs::Tabs;
use nurbix_brep::to_sheet::ToSheet;
use nurbix_brep::{EdgeRef, Part};
use serde_json::{json, Value};
use std::sync::Arc;

pub(crate) fn tools() -> Vec<Value> {
    let number = json!({"type": ["number", "string"]});
    let numbers = json!({"type": "array", "items": {"type": "number"}});
    let whole = json!({"type": "integer"});
    let edges = json!({"type": "array", "items": {"type": "integer"}, "description": "numbers from `edges`"});
    let bodies = json!({"type": "string"});
    let k = json!({"type": "number", "description": "K-factor of the bends (default 0.44)"});
    let table = json!({"type": "string", "description": "a bend table in place of the K-factor: a CSV file with the heading thickness,radius,angle,k-factor (or allowance, or deduction)"});
    let yes = json!({"type": "boolean"});
    let outline = json!({"type": "object", "properties": {"body": bodies, "face": whole}, "required": ["body"]});
    vec![
        json!({"name": "sheet_metal", "description": "A new sheet metal body: a flat base, a rectangle `width` × `length` in XY or a `profile` (as `extrude` takes it), and flanges bent from its straight edges. A flange is a chain of bends, each [angle in degrees (above 0: up), flat length after it]: [[90, 20]] a wall, [[90, 20], [90, 10]] a C, [[180, 8]] a hem. Sizes may be expressions of the parameters.",
        "inputSchema": {"type": "object", "properties": {
            "name": {"type": "string"}, "width": number, "length": number,
            "profile": {"type": "object"},
            "thickness": number, "radius": {"type": ["number", "string"], "description": "inside radius of the bends (default 2)"},
            "k_factor": k, "table": table,
            "relief": {"type": "number", "description": "corner relief where two flanges meet"},
            "flanges": {"type": "array", "items": {"type": "object", "properties": {
                "edge": {"type": "integer", "description": "of the base, from 0 the way round it; of a rectangle 0: -Y, 1: +X, 2: +Y, 3: -X"},
                "bends": {"type": "array", "items": numbers},
                "inset": {"type": "array", "items": {"type": "number"}, "description": "how far it stays off the two ends of its edge"}}, "required": ["edge", "bends"]}},
            "at": numbers, "plane": {"type": "string"}, "normal": numbers}}}),
        json!({"name": "sheet_from_solid", "description": "A solid drawn as a block made sheet metal, as a step of its history: the flat face `face` becomes the first wall, `bends` are the edges that are bent and bring the walls behind them, walls that meet without a bend are cut `gap` apart. Faces no bend leads to are left open.",
        "inputSchema": {"type": "object", "properties": {
            "body": bodies, "face": whole, "bends": edges,
            "thickness": number, "radius": number, "gap": number,
            "relief": {"type": ["number", "string"], "description": "width of the cuts at the ends of the bends (default 0)"},
            "outside": {"type": "boolean", "description": "the sheet lies round the solid, not within it"}},
            "required": ["body", "face", "bends"]}}),
        json!({"name": "lofted_sheet", "description": "Sheet metal from one outline to another in a parallel plane (a hopper, a square mouth going over into a round one), which can be laid flat without being stretched; it follows its outlines. An outline is a body of curves of lines and arcs (see `curve`) or a flat `face` of a body.",
        "inputSchema": {"type": "object", "properties": {
            "name": {"type": "string"}, "from": outline, "to": outline,
            "thickness": number, "radius": {"type": ["number", "string"], "description": "inside radius sharp corners get (default 2)"},
            "outside": {"type": "boolean", "description": "the sheet lies outside of the outlines (default) or inside"},
            "gap": {"type": ["number", "string"], "description": "how wide the slit is that opens a closed one (default 1)"},
            "slit": {"type": "number", "description": "where it is, 0 to 1 round the first outline (default: the middle of its longest straight stretch)"}},
            "required": ["from", "to"]}}),
        json!({"name": "sheet_step", "description": "A step on a sheet of any origin. `kind`: `wall` (on `edges`: `angle` above 0 towards the side the edge is on, 180 a hem, `radius`, `length` beyond the bend, `inset` [start, end], `within`: the sheet keeps its size, `relief`); `bend` (the wall of `edge` bent along a line `away` from it: `angle`, `radius`, `line` middle/start/end of the bend, `other`: the other side turns, `jog`: a second bend back, the wall going on this far beside itself, `k_factor` or `table`); `tabs` (on `edge`: `count`, `width`, `length` they stand out, `margin` from the ends, `chamfer`); `slots` (in the flat face `face`, wherever body `through` goes into it, `room` larger all round); `form` (punched in the flat face `face` at `at`, `form`: dimple, bead, louver, bridge or collar, `turned` degrees, `length`, `width` (diameter of a dimple, of a collar's hole), `height`, `radius`, `draft` degrees its sides lean, `down`: to the other side, `gap` of the cut, `count` and `pitch` [along, across] for a grid).",
        "inputSchema": {"type": "object", "properties": {
            "body": bodies, "kind": {"type": "string", "enum": ["wall", "bend", "tabs", "slots", "form"]},
            "edges": edges, "edge": whole, "face": whole,
            "angle": number, "radius": number, "length": number, "relief": number, "inset": numbers, "within": yes,
            "away": number, "line": {"type": "string", "enum": ["middle", "start", "end"]}, "other": yes, "jog": number, "k_factor": k, "table": table,
            "count": {"type": ["integer", "array"], "items": {"type": "integer"}}, "width": number, "margin": number, "chamfer": number,
            "through": bodies, "room": number,
            "form": {"type": "string", "enum": ["dimple", "bead", "louver", "bridge", "collar"]},
            "at": numbers, "turned": {"type": "number"}, "height": number, "draft": {"type": "number"}, "down": yes, "gap": {"type": "number"}, "pitch": numbers},
            "required": ["body", "kind"]}}),
        json!({"name": "flat_pattern", "description": "A bent sheet laid flat (sheet metal of this program or any solid that is bent sheet, one read from STEP too), with its holes, bend lines and marks where something is formed. Adds it as a body that follows the sheet, unless `path` is given: then a DXF with the layers OUTLINE, BEND_UP, BEND_DOWN and FORM is written. Tells its size and its bends.",
        "inputSchema": {"type": "object", "properties": {
            "body": bodies, "name": {"type": "string"},
            "face": {"type": "integer", "description": "the flat face it is seen from (default the largest)"},
            "k_factor": k, "table": table,
            "strokes": {"type": "integer", "description": "in how many strokes of the press brake a bend with a radius over five thicknesses is made"},
            "path": {"type": "string", "description": "a .dxf file"}}, "required": ["body"]}}),
    ]
}

fn flag(args: &Value, key: &str) -> bool {
    args.get(key).and_then(Value::as_bool).unwrap_or(false)
}

fn number(args: &Value, key: &str) -> Result<Option<usize>, String> {
    match args.get(key) {
        None => Ok(None),
        Some(v) => match v.as_u64() {
            Some(n) => Ok(Some(n as usize)),
            None => Err(format!("'{key}' must be a whole number")),
        },
    }
}

fn pair(args: &Value, key: &str) -> Result<Option<[f64; 2]>, String> {
    let Some(v) = args.get(key) else {
        return Ok(None);
    };
    let two = v.as_array().filter(|a| a.len() == 2);
    let two = two.and_then(|a| Some([a[0].as_f64()?, a[1].as_f64()?]));
    two.map(Some)
        .ok_or_else(|| format!("'{key}' must be two numbers"))
}

/// The bend rule an argument names, if any.
fn rule(args: &Value) -> Result<Option<BendRule>, String> {
    if let Some(path) = args.get("table").and_then(Value::as_str) {
        let said = std::fs::read_to_string(path).map_err(|e| format!("{path}: {e}"))?;
        let table = BendTable::parse(path, &said).map_err(|e| format!("{path}: {e}"))?;
        return Ok(Some(BendRule::Table(Arc::new(table))));
    }
    match args.get("k_factor") {
        None => Ok(None),
        Some(v) => {
            let k = v.as_f64().filter(|k| (0.0..=1.0).contains(k));
            let k = k.ok_or("'k_factor' must be a number from 0 to 1")?;
            Ok(Some(BendRule::K(k)))
        }
    }
}

fn edge_ref(part: &Part, i: usize) -> Result<EdgeRef, String> {
    if i >= part.edges().len() {
        return Err(format!("there is no edge {i}"));
    }
    Ok(EdgeRef::of(part, i))
}

fn face_of(part: &Part, i: usize) -> Result<FaceRef, String> {
    FaceRef::of(part, i).ok_or_else(|| format!("there is no face {i}"))
}

/// The values of a step as they are asked for, those given as expressions kept as such.
struct Values<'a> {
    of: &'a Session,
    args: &'a Value,
    at: u32,
    bound: Bound,
}

impl Values<'_> {
    /// Sets `v` from the argument `key`; `field` is what Properties calls it.
    fn set(&mut self, v: &mut f64, key: &str, field: &str) -> Result<(), String> {
        if let Some(asked) = self.args.get(key) {
            let a = self.of.amount(Some(asked), key)?;
            *v = a.v;
            if a.expr.is_some() {
                self.bound.push((vec![self.at], field.to_string(), a.expr));
            }
        }
        Ok(())
    }
}

impl Session {
    fn values<'a>(&'a self, args: &'a Value, at: u32) -> Values<'a> {
        Values {
            of: self,
            args,
            at,
            bound: Vec::new(),
        }
    }

    pub(crate) fn sheet_metal(&mut self, args: &Value) -> Result<Value, String> {
        let mut s = SheetMetal {
            flanges: Vec::new(),
            ..SheetMetal::default()
        };
        let mut v = self.values(args, 0);
        v.set(&mut s.width, "width", "Width")?;
        v.set(&mut s.length, "length", "Length")?;
        v.set(&mut s.thickness, "thickness", "Thickness")?;
        v.set(&mut s.radius, "radius", "Bend radius")?;
        let bound = v.bound;
        if let Some(r) = args.get("relief") {
            s.relief = r.as_f64().ok_or("'relief' must be a number")?;
        }
        match rule(args)? {
            Some(BendRule::K(k)) => s.k_factor = k,
            Some(BendRule::Table(t)) => s.table = Some(t),
            None => {}
        }
        s.base = args.get("profile").map(profile).transpose()?;
        for f in args
            .get("flanges")
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
        {
            let bends = f.get("bends").and_then(Value::as_array);
            let bends = bends.ok_or("a flange needs `bends`: [[angle, length], ...]")?;
            let bend = |b: &Value| {
                let two = b.as_array().filter(|b| b.len() == 2)?;
                Some(Bend {
                    angle: two[0].as_f64()?,
                    length: two[1].as_f64()?,
                })
            };
            let bends: Option<Vec<Bend>> = bends.iter().map(bend).collect();
            s.flanges.push(Flange {
                edge: number(f, "edge")?.ok_or("a flange needs its `edge`")?,
                bends: bends.ok_or("a bend is [angle, length]")?,
                inset: pair(f, "inset")?.unwrap_or([0.0; 2]),
            });
        }
        s.part().map_err(|e| e.to_string())?;
        let xf = crate::mcp_wires::placed(args)?;
        let want = args.get("name").and_then(Value::as_str);
        let name = self.push(want.unwrap_or("sheet"), Geometry::SheetMetal(s), xf, None);
        self.bind_all(self.next_id, bound);
        self.refresh();
        Ok(text(self.summary(&name)))
    }

    /// Puts `make` on top of the history of the body `args` names.
    fn sheet_edit(
        &mut self,
        args: &Value,
        make: impl FnOnce(&Session, &Part, &mut Values) -> Result<FaceEdit, String>,
    ) -> Result<Value, String> {
        let i = self.index(string(args, "body")?)?;
        let base = self
            .under(i)
            .ok_or("this body is scaled where it stands already")?;
        let part = base.geom.part().ok_or("the body is not a solid")?;
        let mut v = self.values(args, crate::params::line_len(&base.geom) as u32);
        let edit = make(self, &part, &mut v)?;
        let bound = v.bound;
        edit.apply(&part)?;
        self.change(i, Geometry::FaceEdit { base, edit }, bound)
    }

    pub(crate) fn sheet_from_solid(&mut self, args: &Value) -> Result<Value, String> {
        self.sheet_edit(args, |_, part, v| {
            let mut how = ToSheet {
                outside: flag(args, "outside"),
                ..ToSheet::default()
            };
            v.set(&mut how.thickness, "thickness", "Thickness")?;
            v.set(&mut how.radius, "radius", "Bend radius")?;
            v.set(&mut how.gap, "gap", "Gap")?;
            v.set(&mut how.relief, "relief", "Bend relief")?;
            let face = number(args, "face")?.ok_or("'face' is its number from `faces`")?;
            Ok(FaceEdit::ToSheet {
                face: face_of(part, face)?,
                bends: edges_of(args, "bends", part)?,
                how,
            })
        })
    }

    pub(crate) fn sheet_step(&mut self, args: &Value) -> Result<Value, String> {
        let kind = string(args, "kind")?;
        // (another body, and where a form stands, are looked up before this one is changed)
        let place = self.bodies[self.index(string(args, "body")?)?].world_xform();
        let through = match kind {
            "slots" => {
                let other = self.index(string(args, "through")?)?;
                Some(Source::new(&self.bodies[other], place.inverse()))
            }
            _ => None,
        };
        self.sheet_edit(args, |_, part, v| {
            let edge = || {
                let i = number(args, "edge")?.ok_or("'edge' is its number from `edges`")?;
                edge_ref(part, i)
            };
            let face = || {
                let i = number(args, "face")?.ok_or("'face' is its number from `faces`")?;
                Ok::<_, String>((i, face_of(part, i)?))
            };
            Ok(match kind {
                "wall" => {
                    let mut how = EdgeWall {
                        within: flag(args, "within"),
                        inset: pair(args, "inset")?.unwrap_or([0.0; 2]),
                        ..EdgeWall::default()
                    };
                    v.set(&mut how.angle, "angle", "Wall angle (°)")?;
                    v.set(&mut how.radius, "radius", "Bend radius")?;
                    v.set(&mut how.length, "length", "Wall length")?;
                    v.set(&mut how.relief, "relief", "Bend relief")?;
                    FaceEdit::EdgeWalls {
                        edges: edges_of(args, "edges", part)?,
                        how,
                    }
                }
                "bend" => {
                    let line = args.get("line").and_then(Value::as_str);
                    let mut how = Bent {
                        lies: match line.unwrap_or("middle") {
                            "middle" => Lies::Middle,
                            "start" => Lies::Start,
                            "end" => Lies::End,
                            _ => return Err("'line' is middle, start or end".into()),
                        },
                        other: flag(args, "other"),
                        rule: rule(args)?.unwrap_or_default(),
                        ..Bent::default()
                    };
                    v.set(&mut how.away, "away", "Away from the edge")?;
                    v.set(&mut how.angle, "angle", "Bend angle (°)")?;
                    v.set(&mut how.radius, "radius", "Bend radius")?;
                    if args.get("jog").is_some() {
                        let mut j = 0.0;
                        v.set(&mut j, "jog", "Step height")?;
                        how.jog = Some(j);
                    }
                    FaceEdit::Bent { edge: edge()?, how }
                }
                "tabs" => {
                    let mut how = Tabs::default();
                    how.count = number(args, "count")?.unwrap_or(how.count);
                    v.set(&mut how.width, "width", "Tab width")?;
                    v.set(&mut how.length, "length", "Tab length")?;
                    v.set(&mut how.margin, "margin", "Away from the ends")?;
                    v.set(&mut how.chamfer, "chamfer", "Corners cut off")?;
                    FaceEdit::Tabs { edge: edge()?, how }
                }
                "slots" => {
                    let mut room = 0.1;
                    v.set(&mut room, "room", "Room round a tab")?;
                    FaceEdit::Slots {
                        face: face()?.1,
                        through: through.ok_or("'through' is the body with the tabs")?,
                        room,
                    }
                }
                "form" => {
                    let (i, face) = face()?;
                    let name = string(args, "form")?;
                    let kind = FormKind::named(name)
                        .ok_or("'form' is dimple, bead, louver, bridge or collar")?;
                    let t = nurbix_brep::unfold::thickness_at(part, i);
                    let mut how = Formed::sized(kind, t.unwrap_or(1.5));
                    how.at = match vec3(args.get("at"), "at")? {
                        Some(p) => place.inverse().point(p),
                        None => nurbix_brep::naming::face_middle(&part.faces[i]),
                    };
                    v.set(&mut how.width, "width", "Form width")?;
                    v.set(&mut how.height, "height", "Form height")?;
                    v.set(&mut how.radius, "radius", "Bend radius")?;
                    v.set(&mut how.length, "length", "Form length")?;
                    for (key, x) in [
                        ("turned", &mut how.turned),
                        ("draft", &mut how.draft),
                        ("gap", &mut how.gap),
                    ] {
                        if let Some(v) = args.get(key) {
                            *x = v.as_f64().ok_or(format!("'{key}' must be a number"))?;
                        }
                    }
                    how.down = flag(args, "down");
                    if let Some([a, b]) = pair(args, "count")? {
                        how.count = [a as usize, b as usize];
                    }
                    how.pitch = pair(args, "pitch")?.unwrap_or(how.pitch);
                    FaceEdit::Formed { face, how }
                }
                _ => return Err("'kind' is wall, bend, tabs, slots or form".into()),
            })
        })
    }

    pub(crate) fn lofted_sheet(&mut self, args: &Value) -> Result<Value, String> {
        let mut from: Vec<Source> = Vec::new();
        let mut end = |key: &str| -> Result<(usize, Option<FaceRef>), String> {
            let v = args.get(key).ok_or(format!("'{key}' is an outline"))?;
            let (s, part) = self.source(string(v, "body")?)?;
            let face = number(v, "face")?.map(|i| face_of(&part, i)).transpose()?;
            from.push(s);
            Ok((from.len() - 1, face))
        };
        let ends = [end("from")?, end("to")?];
        let mut how = LoftedSheet {
            slit: args.get("slit").and_then(Value::as_f64),
            ..LoftedSheet::default()
        };
        if let Some(o) = args.get("outside").and_then(Value::as_bool) {
            how.outside = o;
        }
        let mut v = self.values(args, 0);
        v.set(&mut how.thickness, "thickness", "Thickness")?;
        v.set(&mut how.radius, "radius", "Bend radius")?;
        v.set(&mut how.gap, "gap", "Slit width")?;
        let bound = v.bound;
        let made = self.linked(args, "lofted sheet", from, Make::LoftedSheet { ends, how })?;
        self.bind_all(self.next_id, bound);
        Ok(made)
    }

    pub(crate) fn flat_pattern(&mut self, args: &Value) -> Result<Value, String> {
        let name = string(args, "body")?;
        let (source, part) = self.source(name)?;
        let how = FlatHow {
            face: number(args, "face")?
                .map(|i| face_of(&part, i))
                .transpose()?,
            rule: rule(args)?,
            strokes: number(args, "strokes")?.unwrap_or(0).min(60),
        };
        let flat = laid(&how, &source)?;
        let (lo, hi) = flat.bounds();
        let few = |v: f64| (v * 1000.0).round() / 1000.0;
        let bends: Vec<Value> = (flat.bends.iter())
            .map(|b| {
                json!({"way": if b.angle > 0.0 { "up" } else { "down" }, "angle": few(b.angle.abs()),
                       "radius": few(b.radius), "length": few(b.lines.iter().map(|[a, b]| (*b - *a).length()).sum()), "takes": few(b.allowance)})
            })
            .collect();
        let told = json!({"thickness": few(flat.thickness), "size": [few(hi[0] - lo[0]), few(hi[1] - lo[1])],
                          "cut_out": flat.loops.len().saturating_sub(1), "formed": flat.marks.len(), "bends": bends});
        if let Some(path) = args.get("path").and_then(Value::as_str) {
            if !path.to_ascii_lowercase().ends_with(".dxf") {
                return Err("'path' must end in .dxf".into());
            }
            std::fs::write(path, flat.to_dxf()).map_err(|e| format!("{path}: {e}"))?;
            return Ok(text(format!("written to {path}\n{told}")));
        }
        let mut args = args.clone();
        if args.get("name").is_none() {
            args["name"] = json!(format!("{name} flat"));
        }
        let made = self.linked(&args, "flat pattern", vec![source], Make::Flat(how))?;
        let said = made["content"][0]["text"].as_str().unwrap_or("");
        Ok(text(format!("{said}\n{told}")))
    }
}

fn edges_of(args: &Value, key: &str, part: &Part) -> Result<Vec<EdgeRef>, String> {
    let all = args.get(key).and_then(Value::as_array);
    let all = all.ok_or(format!("'{key}' are numbers from `edges`"))?;
    (all.iter())
        .map(|v| {
            let i = v
                .as_u64()
                .ok_or(format!("'{key}' are numbers from `edges`"))?;
            edge_ref(part, i as usize)
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn call(s: &mut Session, name: &str, args: Value) -> Result<String, String> {
        let asked = json!({"jsonrpc": "2.0", "id": 1, "method": "tools/call",
                           "params": {"name": name, "arguments": args}});
        let answer: Value = serde_json::from_str(&s.handle(&asked.to_string()).unwrap()).unwrap();
        let r = &answer["result"];
        let said = r["content"][0]["text"].as_str().unwrap_or("").to_string();
        match r["isError"].as_bool() {
            Some(true) => Err(said),
            _ => Ok(said),
        }
    }

    /// The number of the flat face whose middle is highest, or of the edge that lies as told.
    fn top(s: &Session, name: &str) -> usize {
        let part = s.part_of(name).unwrap().1;
        let high = |i: &usize| nurbix_brep::naming::face_middle(&part.faces[*i]).z;
        (0..part.faces.len())
            .max_by(|a, b| high(a).total_cmp(&high(b)))
            .unwrap()
    }

    fn edge(s: &Session, name: &str, on: impl Fn(nurbix_nurbs::Vec3) -> bool) -> usize {
        let part = s.part_of(name).unwrap().1;
        let all = part.edges();
        all.iter().position(|e| on(e.start) && on(e.end)).unwrap()
    }

    /// A channel made, walled, tabbed, slotted, punched and laid flat, its width an expression.
    #[test]
    fn a_sheet_from_nothing_to_its_flat_pattern() {
        let mut s = Session::default();
        call(
            &mut s,
            "sheet_metal",
            json!({"name": "tray", "width": 120, "length": 80, "thickness": 1.5, "radius": 2,
                   "k_factor": 0.4, "flanges": [{"edge": 0, "bends": [[90, 20]]}, {"edge": 2, "bends": [[90, 20], [90, 8]]}]}),
        )
        .unwrap();
        let e = edge(&s, "tray", |p| p.x > 119.9 && p.z > 1.4 && p.z < 1.6);
        let wall =
            json!({"body": "tray", "kind": "wall", "edges": [e], "length": 15, "inset": [4, 4]});
        call(&mut s, "sheet_step", wall).unwrap();
        // the inside of the floor: the largest flat face that looks up
        let part = s.part_of("tray").unwrap().1;
        let floor = nurbix_brep::unfold::main_face(&part).unwrap();
        let said = call(
            &mut s,
            "sheet_step",
            json!({"body": "tray", "kind": "form", "face": floor, "form": "louver", "at": [55, 40, 0],
                   "length": 30, "width": 8, "count": [1, 3], "pitch": [40, 16]}),
        )
        .unwrap();
        assert!(said.contains("tray"), "{said}");
        let flat = call(
            &mut s,
            "flat_pattern",
            json!({"body": "tray", "k_factor": 0.4}),
        )
        .unwrap();
        assert!(flat.contains("\"formed\":3"), "{flat}");
        assert_eq!(flat.matches("\"way\"").count(), 4, "{flat}");
        assert!(call(
            &mut s,
            "sheet_step",
            json!({"body": "tray", "kind": "curl"})
        )
        .is_err());
    }

    /// A block made sheet, a plate with tabs in a slotted base, a square mouth to a round pipe.
    #[test]
    fn solids_outlines_and_tabs() {
        let mut s = Session::default();
        call(
            &mut s,
            "create",
            json!({"shape": "box", "name": "block", "size": [80, 60, 30]}),
        )
        .unwrap();
        let face = top(&s, "block");
        let bends: Vec<usize> = vec![
            edge(&s, "block", |p| p.z > 29.9 && p.x < 0.1),
            edge(&s, "block", |p| p.z > 29.9 && p.x > 79.9),
        ];
        let args = json!({"body": "block", "face": face, "bends": bends, "thickness": 1});
        call(&mut s, "sheet_from_solid", args).unwrap();
        let flat = call(&mut s, "flat_pattern", json!({"body": "block"})).unwrap();
        assert_eq!(flat.matches("\"way\"").count(), 2, "{flat}");

        call(
            &mut s,
            "create",
            json!({"shape": "box", "name": "plate", "size": [60, 2, 40], "at": [200, 20, 0]}),
        )
        .unwrap();
        call(
            &mut s,
            "create",
            json!({"shape": "box", "name": "base", "size": [100, 60, 2], "at": [180, 0, -2]}),
        )
        .unwrap();
        let e = edge(&s, "plate", |p| p.z < 0.1 && p.y < 20.1);
        let tabs = json!({"body": "plate", "kind": "tabs", "edge": e, "count": 2, "width": 10, "length": 2});
        call(&mut s, "sheet_step", tabs).unwrap();
        let before = s.part_of("base").unwrap().1.faces.len();
        let slots =
            json!({"body": "base", "kind": "slots", "face": top(&s, "base"), "through": "plate"});
        call(&mut s, "sheet_step", slots).unwrap();
        assert_eq!(s.part_of("base").unwrap().1.faces.len(), before + 8);

        let path = std::env::temp_dir().join(format!("nurbix-flat-{}.dxf", std::process::id()));
        let out = json!({"body": "block", "path": path.to_str().unwrap()});
        assert!(call(&mut s, "flat_pattern", out)
            .unwrap()
            .contains("written"));
        let dxf = std::fs::read_to_string(&path).unwrap();
        std::fs::remove_file(&path).unwrap();
        assert!(dxf.contains("OUTLINE") && dxf.contains("BEND_"));
    }

    #[test]
    fn a_square_mouth_goes_over_into_a_round_one() {
        let mut s = Session::default();
        call(
            &mut s,
            "create",
            json!({"shape": "box", "name": "mouth", "size": [100, 100, 10], "at": [0, 0, -10]}),
        )
        .unwrap();
        call(
            &mut s,
            "create",
            json!({"shape": "cylinder", "name": "pipe", "size": [25, 10], "at": [50, 50, 60]}),
        )
        .unwrap();
        let under = {
            let part = s.part_of("pipe").unwrap().1;
            let low = |i: &usize| nurbix_brep::naming::face_middle(&part.faces[*i]).z;
            (0..part.faces.len())
                .min_by(|a, b| low(a).total_cmp(&low(b)))
                .unwrap()
        };
        let args = json!({"name": "hopper", "from": {"body": "mouth", "face": top(&s, "mouth")},
                          "to": {"body": "pipe", "face": under}, "thickness": 1.5, "radius": 4});
        call(&mut s, "lofted_sheet", args).unwrap();
        let flat = call(
            &mut s,
            "flat_pattern",
            json!({"body": "hopper", "strokes": 4}),
        )
        .unwrap();
        assert!(flat.contains("\"thickness\":1.5"), "{flat}");
    }
}
