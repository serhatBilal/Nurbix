//! The MCP server's tool for films: the program's own Film window without the window.

use crate::film::{without_window, Film, Scene, Way, What};
use crate::mcp::{string, text, vec3, Session};
use crate::mcp_pipes::number;
use serde_json::{json, Value};
use std::path::Path;

pub(crate) fn tool() -> Value {
    let n = json!({"type": "number"});
    let scene = json!({"type": "object", "properties": {
        "model": {"type": "string", "enum": ["stands", "apart", "together", "moves"], "description": "taken apart by the steps of `explode`, put together again, or moving as the study of `motion` says, from its start to its end"},
        "round": {"type": "number", "description": "the camera goes round it by so many degrees"},
        "to": {"type": "array", "items": n, "description": "the camera goes to where it sees it from this side, as a direction: [1, 0, 0.3]"},
        "seconds": n}});
    let properties = json!({
        "path": {"type": "string", "description": ".mp4 (AV1), .avi (larger, for older programs), .gif, or .png for a numbered picture of each frame"},
        "scenes": {"type": "array", "items": scene, "description": "one after the other, each going on from where the one before left off; without them the project's own, or once round the model in 8 seconds"},
        "from": {"type": "array", "items": n, "description": "the side it is seen from at first, as a direction: [1, -1, 0.8]"},
        "width": {"type": "integer"}, "height": {"type": "integer"},
        "rate": {"type": "integer", "description": "frames a second (30)"},
        "photo": {"type": "boolean", "description": "photos as `render` makes them, which takes seconds for each frame, not a drawing as in the window"},
        "samples": {"type": "integer", "description": "paths per point of a photo (8)"},
        "light": {"type": "string", "description": "the light of photos, as in `render`"},
        "edges": {"type": "boolean"}});
    json!({"name": "film", "description": "Write a film of the model to a file: going round it, taking it apart and putting it together, or moving as its motion study says.",
         "inputSchema": {"type": "object", "properties": properties, "required": ["path"]}})
}

fn scene(v: &Value) -> Result<Scene, String> {
    let what = match v.get("model").and_then(Value::as_str) {
        None | Some("stands") => What::Stands,
        Some("apart") => What::Apart,
        Some("together") => What::Together,
        Some("moves") => What::Moves,
        Some(_) => return Err("'model' is not one of its values".into()),
    };
    let way = match (number(v, "round")?, vec3(v.get("to"), "to")?) {
        (Some(a), _) => Way::Round(a),
        (None, Some(d)) if d.length() > 1e-9 => Way::To(crate::film::side(d)),
        (None, Some(_)) => return Err("'to' is not one of its values".into()),
        (None, None) => Way::Stands,
    };
    let seconds = number(v, "seconds")?.unwrap_or(Scene::default().seconds);
    Ok(Scene { what, way, seconds })
}

impl Session {
    pub(crate) fn film(&mut self, args: &Value) -> Result<Value, String> {
        let path = string(args, "path")?;
        let mut film = self.settings.film.clone().unwrap_or_default();
        if let Some(list) = args.get("scenes").and_then(Value::as_array) {
            film = Film {
                scenes: list.iter().map(scene).collect::<Result<_, _>>()?,
                from: None,
                whole: true,
                ..film
            };
        }
        let whole = |key: &str| args.get(key).and_then(Value::as_u64).map(|v| v as usize);
        let [w, h] = film.size;
        film.size = [whole("width").unwrap_or(w), whole("height").unwrap_or(h)];
        film.samples = whole("samples").unwrap_or(film.samples);
        film.rate = whole("rate").map_or(film.rate, |r| r.min(60) as u32);
        let yes = |key: &str| args.get(key).and_then(Value::as_bool);
        film.photo = yes("photo").unwrap_or(film.photo);
        film.edges = yes("edges").unwrap_or(film.edges);
        let setup = self.setup_told(args)?;
        let from = vec3(args.get("from"), "from")?.filter(|d| d.length() > 1e-9);
        if from.is_some() {
            film.from = None;
        }
        let set = &self.settings;
        let (reel, card) = without_window(&film, &self.bodies, &self.cache, set, &setup, from)?;
        let bytes = reel.make(Path::new(path), card.as_ref(), &|_| {})?;
        let kind = match (film.photo, &card) {
            (true, _) => "photos",
            (false, Some(_)) => "drawn as in the window",
            (false, None) => "photos, as there is no graphics card to draw with",
        };
        Ok(text(format!(
            "film of {} s, {} frames of {} × {}, {kind}, {:.1} MB written to {path}",
            reel.film.seconds(),
            reel.film.frames(),
            reel.film.size[0],
            reel.film.size[1],
            bytes as f64 / 1e6
        )))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_film_is_written_as_asked_for() {
        let mut s = Session::default();
        let make = json!({"shape": "box", "size": [80, 60, 20], "name": "plate"});
        s.run("create", &make).unwrap();
        let dir = std::env::temp_dir().join(format!("nurbix-film-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let to = |name: &str| dir.join(name).display().to_string();
        let ask = json!({"path": to("a.gif"), "photo": true, "samples": 1, "width": 64,
            "height": 64, "rate": 5, "light": "Studio, white",
            "scenes": [{"round": 90, "seconds": 0.6}, {"to": [0, 0, 1], "seconds": 0.4}]});
        let said = s.run("film", &ask).unwrap();
        let said = said["content"][0]["text"].as_str().unwrap();
        assert!(
            said.starts_with("film of 1 s, 5 frames of 64 × 64, photos"),
            "{said}"
        );
        let mut d = gif::DecodeOptions::new()
            .read_info(std::fs::File::open(dir.join("a.gif")).unwrap())
            .unwrap();
        let mut n = 0;
        while d.read_next_frame().unwrap().is_some() {
            n += 1;
        }
        assert_eq!(n, 5);
        for (wrong, why) in [
            (json!({"path": to("b.mov"), "photo": true}), "saved as"),
            (
                json!({"path": to("b.gif"), "photo": true, "scenes": []}),
                "no scenes",
            ),
            (
                json!({"path": to("b.gif"), "photo": true, "scenes": [{"model": "apart"}]}),
                "comes apart",
            ),
            (
                json!({"path": to("b.gif"), "photo": true, "scenes": [{"model": "moves"}]}),
                "how it moves",
            ),
            (
                json!({"path": to("b.gif"), "scenes": [{"model": "flies"}]}),
                "'model'",
            ),
        ] {
            let e = s.run("film", &wrong).unwrap_err();
            assert!(e.contains(why), "{wrong}: {e}");
        }
        assert_eq!(std::fs::read_dir(&dir).unwrap().count(), 1);
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
