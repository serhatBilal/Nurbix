//! The MCP server's tool for what bodies and single faces look like: the program's own window
//! for paint and finish, as one call.

use crate::look::{self, Cover, Finish, Looks, Paint, Pic, Ready, What};
use crate::mcp::{string, text, vec3, Session};
use crate::mcp_pipes::{number, short};
use crate::model::FaceRef;
use nurbix_brep::Part;
use nurbix_mesh::look::Pattern;
use serde_json::{json, Value};
use std::sync::Arc;

pub(crate) fn tools() -> Vec<Value> {
    let number = |what: &str| json!({"type": "number", "description": what});
    let on = |what: &str| json!({"type": "string", "description": what});
    let ready: Vec<&str> = look::READY.iter().map(|r| r.name).collect();
    let patterns: Vec<&str> = (Pattern::ALL.iter().map(|p| p.name()))
        .chain(["none"])
        .collect();
    let point = json!({"type": "array", "items": {"type": "number"}});
    vec![
        json!({"name": "paint", "description": "What bodies or single faces look like: metal, plastic, glass, wood, a lamp, a color, a pattern in its true size, a picture stuck on. Seen in the program, in `render` and in GLB files (there without patterns and pictures); the shape is not changed. `ready` takes a ready-made look, the other values are set on top of it or of what is there. Without `faces` the whole body is given the look, with them those faces alone; they keep it while the body changes. Without anything to set it tells what is on the bodies.",
        "inputSchema": {"type": "object", "properties": {
            "bodies": {"type": "array", "items": {"type": "string"}},
            "faces": {"type": "array", "items": {"type": "integer"}, "description": "by their numbers in `faces`, of one body"},
            "ready": {"type": "string", "enum": ready},
            "color": on("\"#rrggbb\", or \"body\" for the body's own"),
            "metallic": number("0 for paint and plastic, 1 for bare metal"),
            "roughness": number("0 a mirror, 1 matte"),
            "clear": number("0 solid, 1 clear glass"),
            "glow": number("how strongly it shines in its own color; 0 not at all"),
            "pattern": {"type": "string", "enum": patterns},
            "picture": on("a PNG or JPEG file all over it in place of a pattern"),
            "spacing": number("how wide one picture, board, rib… of the pattern is, mm"),
            "height": number("how high the pattern stands out, mm; the shape stays smooth"),
            "turn": number("the pattern turned on the face, degrees"),
            "stick": {"type": "object", "description": "a picture stuck on one place: a label, a sign, a screen", "properties": {
                "picture": on("a PNG or JPEG file"),
                "face": {"type": "integer", "description": "by its number in `faces`"},
                "at": {"type": "array", "items": point["items"], "description": "its middle, in the world; else the middle of the face"},
                "width": number("mm"), "turn": number("degrees"),
                "strength": number("1 covers what is under it, less lets it through"),
                "beyond": {"type": "boolean", "description": "goes over to the faces beside it"}},
                "required": ["picture", "face"]},
            "remove": {"type": "boolean", "description": "takes the look of `faces` off again, or without them all looks and pictures"}},
            "required": ["bodies"]}}),
    ]
}

/// "#rrggbb" as a colour.
pub(crate) fn color(c: &str) -> Result<[f32; 3], String> {
    let hex = c.trim_start_matches('#');
    let part = |k: usize| u8::from_str_radix(hex.get(2 * k..2 * k + 2)?, 16).ok();
    let rgb = (hex.len() == 6 && hex.is_ascii())
        .then(|| Some([part(0)?, part(1)?, part(2)?]))
        .flatten();
    rgb.map(|v| v.map(|x| f32::from(x) / 255.0))
        .ok_or_else(|| format!("no color '{c}' (\"#rrggbb\")"))
}

fn picture(path: &str) -> Result<Pic, String> {
    let bytes = std::fs::read(path).map_err(|e| format!("'{path}' is not read: {e}"))?;
    Pic::new(bytes)
}

/// A value of `args` from `lo` to `hi`.
fn within(args: &Value, key: &str, lo: f64, hi: f64) -> Result<Option<f64>, String> {
    match number(args, key)? {
        Some(v) if !(lo..=hi).contains(&v) => Err(format!("'{key}' goes from {lo} to {hi}")),
        v => Ok(v),
    }
}

/// `f` as `args` change it; whether there was anything to change.
fn changed(f: &mut Finish, args: &Value) -> Result<bool, String> {
    let before = f.clone();
    let mut asked = false;
    if let Some(c) = args.get("color").and_then(Value::as_str) {
        f.color = match c {
            "body" => None,
            c => Some(color(c)?),
        };
        asked = true;
    }
    for (key, hi, v) in [
        ("metallic", 1.0, &mut f.metallic),
        ("roughness", 1.0, &mut f.roughness),
        ("clear", 1.0, &mut f.clear),
        ("glow", 100.0, &mut f.glow),
    ] {
        if let Some(x) = within(args, key, 0.0, hi)? {
            *v = x as f32;
            asked = true;
        }
    }
    match args.get("pattern").and_then(Value::as_str) {
        Some("none") => (f.cover, asked) = (None, true),
        Some(p) => {
            let of = Pattern::ALL.into_iter().find(|q| q.name() == p);
            let of = of.ok_or_else(|| format!("there is no pattern '{p}'"))?;
            if f.cover.as_ref().is_none_or(|c| c.what != What::Pattern(of)) {
                f.cover = Some(Cover::of(of));
            }
            asked = true;
        }
        None => {}
    }
    if let Some(p) = args.get("picture").and_then(Value::as_str) {
        f.cover = Some(Cover {
            what: What::Picture(picture(p)?),
            size: 100.0,
            turn: 0.0,
            depth: 0.0,
        });
        asked = true;
    }
    let size = within(args, "spacing", 1e-3, 1e6)?;
    let height = within(args, "height", -1e3, 1e3)?;
    let turn = within(args, "turn", -360.0, 360.0)?;
    if size.or(height).or(turn).is_some() {
        let c = f.cover.as_mut();
        let c = c.ok_or("there is no pattern or picture to set that on")?;
        c.size = size.unwrap_or(c.size);
        c.depth = height.unwrap_or(c.depth);
        c.turn = turn.map_or(c.turn, f64::to_radians);
        asked = true;
    }
    Ok(asked || *f != before)
}

/// What is on a body, for an assistant to read.
fn told(l: &Looks, part: Option<&Part>) -> Value {
    let hex = |c: [f32; 3]| {
        let [r, g, b] = c.map(|x| (x.clamp(0.0, 1.0) * 255.0).round() as u8);
        format!("#{r:02x}{g:02x}{b:02x}")
    };
    let faces = |on: &[FaceRef]| {
        let mut all: Vec<usize> = (part.iter())
            .flat_map(|p| on.iter().flat_map(|f| look::faces_of(p, f)))
            .collect();
        all.sort_unstable();
        all.dedup();
        all
    };
    let paints = l.paints.iter().map(|p| {
        let f = &p.finish;
        let mut out = json!({
            "on": if p.on.is_empty() { json!("the whole body") } else { json!(faces(&p.on)) },
            "color": f.color.map_or("body".into(), hex),
            "metallic": short(f.metallic as f64), "roughness": short(f.roughness as f64),
        });
        if !p.name.is_empty() {
            out["ready"] = json!(p.name);
        }
        if f.clear > 0.0 {
            out["clear"] = json!(short(f.clear as f64));
        }
        if f.glow > 0.0 {
            out["glow"] = json!(short(f.glow as f64));
        }
        if let Some(c) = &f.cover {
            let what = match &c.what {
                What::Pattern(p) => p.name(),
                What::Picture(_) => "a picture",
            };
            out["pattern"] = json!(what);
            out["spacing"] = json!(short(c.size));
            out["height"] = json!(short(c.depth));
        }
        out
    });
    let stuck = l.stickers.iter().map(|s| {
        json!({"on": faces(std::slice::from_ref(&s.on)), "width": short(s.width),
            "height": short(s.width * s.picture.slim()), "strength": short(s.strength as f64)})
    });
    json!({"looks": paints.collect::<Vec<_>>(), "pictures": stuck.collect::<Vec<_>>()})
}

impl Session {
    pub(crate) fn paint(&mut self, args: &Value) -> Result<Value, String> {
        let names = args.get("bodies").and_then(Value::as_array);
        let names = names.ok_or("'bodies' must be names")?;
        let mut at = Vec::new();
        for n in names {
            let n = n.as_str().ok_or("'bodies' must be names")?;
            match self.component(n) {
                Some(comp) => {
                    let ids = self.bodies_under(comp);
                    at.extend((0..self.bodies.len()).filter(|i| ids.contains(&self.bodies[*i].id)));
                }
                None => at.push(self.index(n)?),
            }
        }
        let on: Vec<usize> = match args.get("faces") {
            None | Some(Value::Null) => Vec::new(),
            Some(v) => (v.as_array().into_iter().flatten())
                .map(|f| f.as_u64().map(|f| f as usize))
                .collect::<Option<_>>()
                .filter(|f: &Vec<usize>| !f.is_empty())
                .ok_or("'faces' must be numbers")?,
        };
        if at.len() != 1 && (!on.is_empty() || args.get("stick").is_some()) {
            return Err("faces are of one body".into());
        }
        let ready = match args.get("ready").and_then(Value::as_str) {
            Some(r) => Some(Ready::named(r).ok_or_else(|| format!("there is no look '{r}'"))?),
            None => None,
        };
        let remove = args.get("remove").and_then(Value::as_bool) == Some(true);
        for i in &at {
            let part = self.cache.get(self.bodies[*i].id);
            let part = part.and_then(|b| b.part.clone());
            let refs: Vec<FaceRef> = (on.iter())
                .map(|f| {
                    let of = part.as_ref().and_then(|p| FaceRef::of(p, *f));
                    of.ok_or_else(|| format!("there is no face {f}"))
                })
                .collect::<Result<_, _>>()?;
            let world = self.bodies[*i].world_xform();
            let mut looks = (*self.bodies[*i].looks).clone();
            let k = looks.paint_on(part.as_deref(), &on);
            if remove {
                match on.is_empty() {
                    true => looks = Looks::default(),
                    false => {
                        let k = k.ok_or("these faces have no look of their own")?;
                        looks.paints.remove(k);
                    }
                }
            }
            let k = k.filter(|_| !remove);
            let mut finish = match (ready, k) {
                (Some(r), _) => r.finish(),
                (None, Some(k)) => looks.paints[k].finish.clone(),
                (None, None) => Finish::default(),
            };
            let set = changed(&mut finish, args)?;
            if set || ready.is_some() {
                let name = match ready {
                    Some(r) if r.finish() == finish => r.name,
                    _ => "",
                };
                let paint = Paint {
                    on: refs,
                    name: name.into(),
                    finish,
                };
                match k {
                    Some(k) => looks.paints[k] = paint,
                    None => looks.paints.push(paint),
                }
            }
            if let Some(s) = args.get("stick") {
                let part = part.as_deref().ok_or("it has no B-Rep faces")?;
                let f = s.get("face").and_then(Value::as_u64).map(|f| f as usize);
                let f = f.filter(|f| *f < part.faces.len());
                let f = f.ok_or("'face' must be the number of one of its faces")?;
                let at = match vec3(s.get("at"), "at")? {
                    Some(p) => world.inverse().point(p),
                    None => nurbix_brep::naming::face_middle(&part.faces[f]),
                };
                let made = look::sticker_on(part, f, at, picture(string(s, "picture")?)?);
                let mut made = made.ok_or("a picture does not hold on that face")?;
                if let Some(w) = within(s, "width", 1e-3, 1e6)? {
                    made.width = w;
                }
                if let Some(t) = within(s, "turn", -360.0, 360.0)? {
                    made.turn = t.to_radians();
                }
                if let Some(v) = within(s, "strength", 0.0, 1.0)? {
                    made.strength = v as f32;
                }
                made.beyond = s.get("beyond").and_then(Value::as_bool) == Some(true);
                looks.stickers.push(made);
            }
            if looks != *self.bodies[*i].looks {
                self.bodies[*i].looks = Arc::new(looks);
            }
        }
        self.refresh();
        let all: Vec<Value> = (at.iter())
            .map(|i| {
                let b = &self.bodies[*i];
                let part = self.cache.get(b.id).and_then(|c| c.part.clone());
                let mut of = told(&b.looks, part.as_deref());
                of["body"] = json!(b.name);
                of
            })
            .collect();
        Ok(text(json!(all).to_string()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn call(s: &mut Session, name: &str, args: Value) -> Result<String, String> {
        let out = s.run(name, &args)?;
        Ok(out["content"][0]["text"].as_str().unwrap_or("").to_string())
    }

    #[test]
    fn bodies_and_faces_are_given_looks() {
        let mut s = Session::default();
        let make = json!({"shape": "box", "size": [80, 60, 20], "name": "plate"});
        call(&mut s, "create", make).unwrap();
        let of = |v: &str| serde_json::from_str::<Value>(v).unwrap()[0].clone();
        let all = json!({"bodies": ["plate"], "ready": "Brushed stainless steel"});
        let got = of(&call(&mut s, "paint", all).unwrap());
        assert_eq!(got["looks"][0]["ready"], "Brushed stainless steel");
        assert_eq!(got["looks"][0]["pattern"], "brushed");
        // one face, which keeps its look after a hole; the ready look with another colour is
        // no longer that
        let faces: Vec<Value> =
            serde_json::from_str(&call(&mut s, "faces", json!({"body": "plate"})).unwrap())
                .unwrap();
        let up = |f: &Value| f["normal"][2].as_f64().is_some_and(|z| z > 0.9);
        let top = faces.iter().position(up).unwrap();
        let one =
            json!({"bodies": ["plate"], "faces": [top], "color": "#ff0000", "roughness": 0.2});
        let got = of(&call(&mut s, "paint", one).unwrap());
        assert_eq!(got["looks"][1]["on"], json!([top]));
        assert_eq!(got["looks"][1]["color"], "#ff0000");
        // (changed, not laid over)
        let more = json!({"bodies": ["plate"], "faces": [top], "glow": 2});
        let got = of(&call(&mut s, "paint", more).unwrap());
        assert_eq!(got["looks"].as_array().unwrap().len(), 2);
        assert_eq!(got["looks"][1]["color"], "#ff0000");
        assert_eq!(got["looks"][1]["glow"], 2.0);

        // a picture stuck on the same face
        let file = std::env::temp_dir().join(format!("nurbix-look-{}.png", std::process::id()));
        let img = image::RgbaImage::from_pixel(40, 20, image::Rgba([0, 0, 255, 255]));
        img.save(&file).unwrap();
        let stick = json!({"bodies": ["plate"],
            "stick": {"picture": file, "face": top, "at": [40, 30, 20], "width": 30}});
        let got = of(&call(&mut s, "paint", stick).unwrap());
        assert_eq!(got["pictures"][0]["width"], 30.0);
        assert_eq!(got["pictures"][0]["height"], 15.0);
        assert_eq!(got["pictures"][0]["on"], json!([top]));

        // wrong asks change nothing
        for wrong in [
            json!({"bodies": ["plate"], "ready": "Unobtainium"}),
            json!({"bodies": ["plate"], "color": "red"}),
            json!({"bodies": ["plate"], "color": "#é123"}),
            json!({"bodies": ["plate"], "roughness": 3}),
            json!({"bodies": ["plate"], "faces": [99], "color": "#ffffff"}),
            json!({"bodies": ["plate"], "faces": [0], "spacing": 5}),
            json!({"bodies": ["plate"], "picture": "/nowhere.png"}),
            json!({"bodies": ["cup"], "color": "#ffffff"}),
        ] {
            assert!(call(&mut s, "paint", wrong.clone()).is_err(), "{wrong}");
        }
        let told = of(&call(&mut s, "paint", json!({"bodies": ["plate"]})).unwrap());
        assert_eq!(told, got);

        let off = json!({"bodies": ["plate"], "faces": [top], "remove": true});
        let got = of(&call(&mut s, "paint", off).unwrap());
        assert_eq!(got["looks"].as_array().unwrap().len(), 1);
        let got = of(&call(
            &mut s,
            "paint",
            json!({"bodies": ["plate"], "remove": true}),
        )
        .unwrap());
        assert_eq!(got["looks"], json!([]));
        assert_eq!(got["pictures"], json!([]));
        std::fs::remove_file(&file).unwrap();
    }
}
