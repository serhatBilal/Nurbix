//! The MCP server's tools for pictures (one shows them, one writes files): as the program's own Render window makes them.

use crate::files;
use crate::mcp::{base64, text, vec3, Session};
use crate::studio::{Behind, Ground, Setup};
use nurbix_mesh::light::Studio;
use serde_json::{json, Value};
use std::path::Path;

pub(crate) fn tools() -> Vec<Value> {
    let properties = json!({"bodies": {"type": "array", "items": {"type": "string"}},
            "width": {"type": "integer"}, "height": {"type": "integer"},
            "exploded": {"type": ["boolean", "number"], "description": "taken apart as `explode` has it, or after so many of its steps"},
            "from": {"type": "array", "items": {"type": "number"}, "description": "the side it is seen from, as a direction: [1, -1, 0.8]"},
            "light": {"type": "string", "description": "Daylight, Overcast, Evening sun, \"Studio, soft lamps\", \"Studio, white\", \"Studio, dark\", or the path of a picture of light from every direction (.hdr)"},
            "turn": {"type": "number", "description": "the light turned about the upright axis, degrees"},
            "strength": {"type": "number", "description": "how many times the light (1)"},
            "floor": {"type": "string", "enum": ["none", "matte", "polished"]},
            "behind": {"type": "string", "description": "\"light\" (where the light comes from), a color \"#rrggbb\", or \"nothing\" for a clear background; of the floor the shadow stays"},
            "blur": {"type": "number", "description": "how much is out of focus before and behind what is sharp, 0 to 1"},
            "sharp": {"type": "array", "items": {"type": "number"}, "description": "a point that is sharp"},
            "samples": {"type": "integer", "description": "paths per point: 16 for a sketch, 64 good, 256 fine"}});
    let mut with_path = properties.clone();
    with_path["path"] = json!({"type": "string"});
    vec![
        json!({"name": "render", "description": "A picture of bodies (default all), path traced, from the front right, above, or from the side `from`. Small and quick unless told otherwise. What is not given is as the project has it.",
         "inputSchema": {"type": "object", "properties": properties}}),
        json!({"name": "render_file", "description": "The same picture as `render`, large and fine, written to a file (.png, .jpg) instead of shown: what is not given, its size and samples too, is as the project has it.",
         "inputSchema": {"type": "object", "properties": with_path, "required": ["path"]}}),
    ]
}

fn wrong(key: &str) -> String {
    format!("'{key}' is not one of its values")
}

impl Session {
    /// The project's way to make pictures with what `args` say of the light, the floor, the
    /// background and the lens.
    pub(crate) fn setup_told(&self, args: &Value) -> Result<Setup, String> {
        let mut setup = self.settings.render.clone().unwrap_or_default();
        if let Some(l) = args.get("light").and_then(Value::as_str) {
            match Studio::named(l) {
                Some(s) => setup.lit(s),
                None if Path::new(l).is_file() => setup.lit_by(l.into()),
                None => return Err(wrong("light")),
            }
        }
        let number = |key: &str| crate::mcp_pipes::number(args, key);
        setup.turn = number("turn")?.unwrap_or(setup.turn);
        setup.strength = number("strength")?.unwrap_or(setup.strength);
        setup.blur = number("blur")?.unwrap_or(setup.blur);
        if let Some(p) = vec3(args.get("sharp"), "sharp")? {
            setup.focus = Some([p.x, p.y, p.z]);
        }
        match args.get("floor").and_then(Value::as_str) {
            Some("none") => setup.floor = Ground::None,
            Some("matte") => setup.floor = Ground::Matte,
            Some("polished") => setup.floor = Ground::Polished,
            Some(_) => return Err(wrong("floor")),
            None => {}
        }
        match args.get("behind").and_then(Value::as_str) {
            Some("light") => setup.behind = Behind::Light,
            Some("nothing") => setup.behind = Behind::Nothing,
            Some(c) => setup.behind = Behind::Color(crate::mcp_looks::color(c)?),
            None => {}
        }
        Ok(setup)
    }

    /// The picture `args` asks for: shown, or written to `file`.
    pub(crate) fn render(&self, args: &Value, file: Option<&str>) -> Result<Value, String> {
        let mut bodies = self.chosen(args)?;
        let done = match args.get("exploded") {
            Some(Value::Bool(true)) => f64::INFINITY,
            Some(n) => n.as_f64().unwrap_or(0.0),
            None => 0.0,
        };
        crate::explode::apart(&mut bodies, &self.settings.drawing.exploded, done);
        let mut setup = self.setup_told(args)?;
        let most = if file.is_some() { 8192 } else { 1600 };
        let dim = |key: &str, default: usize| {
            let v = args.get(key).and_then(Value::as_u64);
            v.map_or(default, |v| v.clamp(16, most) as usize)
        };
        let usual = match file {
            Some(_) => setup.size,
            None => [640, 480],
        };
        setup.size = [dim("width", usual[0]), dim("height", usual[1])];
        let samples = args.get("samples").and_then(Value::as_u64);
        setup.samples = match (samples, file) {
            (Some(n), _) => n.clamp(1, 16384) as usize,
            (None, Some(_)) => setup.samples,
            (None, None) => 12,
        };
        let setup = setup.sound();
        let from = vec3(args.get("from"), "from")?;
        if from.is_some_and(|d| d.length() < 1e-9) {
            return Err(wrong("from"));
        }
        let to = Path::new(file.unwrap_or("view.png"));
        let (bytes, _) = files::picture(&bodies, &self.cache, &setup, from, to)?;
        let names: Vec<&str> = (bodies.iter())
            .filter(|b| b.visible)
            .map(|b| b.name.as_str())
            .collect();
        let what = if names.len() == 1 { "1 body" } else { "bodies" };
        let side = if from.is_some() {
            "from that side"
        } else {
            "from the front right, above"
        };
        let told = format!("{what} {side}: {}", names.join(", "));
        if let Some(path) = file {
            std::fs::write(path, bytes).map_err(|e| format!("'{path}' is not written: {e}"))?;
            let [w, h] = setup.size;
            return Ok(text(format!("{told}; {w} × {h} written to {path}")));
        }
        Ok(json!({"content": [
            {"type": "image", "data": base64(&bytes), "mimeType": "image/png"},
            {"type": "text", "text": told}
        ]}))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_picture_is_made_as_asked_for() {
        let mut s = Session::default();
        let make = json!({"shape": "box", "size": [80, 60, 20], "name": "plate"});
        s.run("create", &make).unwrap();
        let out = s
            .run("render", &json!({"width": 40, "height": 30}))
            .unwrap();
        assert_eq!(out["content"][0]["type"], "image");
        let dir = std::env::temp_dir().join(format!("nurbix-render-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let to = |name: &str| dir.join(name).display().to_string();
        let ask = json!({"width": 64, "height": 48, "samples": 4, "light": "Studio, dark",
            "behind": "nothing", "from": [0, 0, 1], "blur": 0.5, "sharp": [0, 0, 20],
            "path": to("a.png")});
        s.run("render_file", &ask).unwrap();
        let img = image::open(dir.join("a.png")).unwrap();
        assert_eq!((img.width(), img.height()), (64, 48));
        // seen from above it is in the middle, with nothing round it
        let img = img.to_rgba8();
        assert!(img.get_pixel(32, 24)[3] == 255 && img.get_pixel(1, 1)[3] < 40);
        let jpeg = json!({"width": 64, "height": 48, "samples": 2, "behind": "#ffffff",
            "path": to("b.jpg")});
        s.run("render_file", &jpeg).unwrap();
        assert_eq!(image::open(dir.join("b.jpg")).unwrap().width(), 64);
        for wrong in [
            json!({"light": "Moonlight"}),
            json!({"floor": "lava"}),
            json!({"behind": "blue"}),
            json!({"from": [0, 0, 0]}),
            json!({"behind": "nothing", "path": to("c.jpg")}),
            json!({"bodies": ["cup"]}),
        ] {
            let tool = ["render", "render_file"][usize::from(wrong.get("path").is_some())];
            assert!(s.run(tool, &wrong).is_err(), "{wrong}");
        }
        // the one that only shows writes nothing, whatever it is given
        let ask = json!({"width": 40, "height": 30, "path": to("d.png")});
        s.run("render", &ask).unwrap();
        assert!(!dir.join("d.png").exists());
        assert!(s.run("render_file", &json!({"width": 40})).is_err());
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
