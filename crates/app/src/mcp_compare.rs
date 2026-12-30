//! The assistant's tools for judging a design: `tolerance_chain` (how much a distance across an
//! assembly varies; see [`crate::chain`]) and `compare` (what changed between two bodies, or
//! since an earlier project file; see [`crate::changes`]).

use crate::chain::{signed, work, Chain, Extra, Own, Source, Told};
use crate::changes::{all, between, in_one_place, Change, Kind, Side};
use crate::job::FacePick;
use crate::mcp::{string, text, Session};
use crate::model::{refresh_cache, BuiltCache};
use serde_json::{json, Value};

pub(crate) fn tools() -> Vec<Value> {
    let face = json!({"type": "object", "properties": {"body": {"type": "string"}, "face": {"type": "integer"}}, "required": ["body", "face"], "additionalProperties": false});
    let limits =
        json!({"type": "array", "items": {"type": "number"}, "minItems": 2, "maxItems": 2});
    vec![
        json!({"name": "tolerance_chain", "description": "How much the distance between two faces of an assembly varies when every part keeps to its tolerances. The way from face `from` to face `to` (flat or cylindrical, parallel; `faces` numbers them) is found through the faces the parts touch at; round pins in larger bores add their play. Every length takes the tolerance typed in `lengths` [{\"body\", \"faces\": [a, b], \"limits\": [upper, lower]}], else that of its PMI, of the standard part, or the general one of ISO 2768-1 (`class`: fine, medium, coarse, verycoarse). `more` adds links that are not drawn [{\"name\", \"value\", \"limits\"}]; `around` names lengths the way is not to take [{\"body\", \"faces\"}]. Tells the distance, the worst case, what 99.73 % keep within (`spread`: bell or even) and each link's part in it; with `wanted` [least, most] also how many fall outside and by how much the tolerances may grow. `keep` stores it in the project under that name.",
         "inputSchema": {"type": "object", "additionalProperties": false, "required": ["from", "to"], "properties": {
            "from": face, "to": face, "wanted": limits,
            "class": {"enum": ["fine", "medium", "coarse", "verycoarse"]}, "spread": {"enum": ["bell", "even"]},
            "lengths": {"type": "array", "items": {"type": "object"}}, "more": {"type": "array", "items": {"type": "object"}},
            "around": {"type": "array", "items": {"type": "object"}}, "keep": {"type": "string"}}}}),
        json!({"name": "compare", "description": "What changed between two states of a part, face by face: how many faces are new, have another outline, are gone or unchanged, the volume, area and mass before and after, and the material added and removed. Either two bodies (`old`, `new`), or the session's model with an earlier project `file` (.nbx).",
         "inputSchema": {"type": "object", "additionalProperties": false, "properties": {
            "old": {"type": "string"}, "new": {"type": "string"}, "file": {"type": "string"}}}}),
    ]
}

fn said(t: &Told) -> String {
    let mut out: Vec<String> = t
        .figures()
        .into_iter()
        .map(|(n, v)| format!("{n}: {v}"))
        .collect();
    out.push(format!(
        "measured along [{:.4}, {:.4}, {:.4}]",
        t.dir.x, t.dir.y, t.dir.z
    ));
    for (k, l) in t.links.iter().enumerate() {
        let faces = l.faces.map_or(String::new(), |[a, b]| {
            format!(" (faces {} and {})", a.index, b.index)
        });
        let size = match l.source {
            Source::Play => format!("±{}", crate::strength::short(l.limits[0])),
            _ => format!(
                "{} {} {}",
                signed(l.value),
                signed(l.own_limits()[0]),
                signed(l.own_limits()[1])
            ),
        };
        out.push(format!(
            "{}. {}{faces}: {size}, {}, {:.0} % of the spread",
            k + 1,
            l.name,
            l.source.label(),
            100.0 * l.share
        ));
    }
    out.extend(t.notes());
    out.join("\n")
}

fn told(c: &Change, times: usize) -> String {
    let many = if times > 1 {
        format!(" ({times} times)")
    } else {
        String::new()
    };
    let moved = if c.moved { ", moved" } else { "" };
    let mut out = format!("{}: {}{moved}{many}", c.name, c.kind.label());
    if c.kind != Kind::Same {
        for (n, v) in c.figures() {
            out += &format!("\n  {n}: {v}");
        }
    }
    out
}

impl Session {
    fn pick_of(&self, body: &str, face: &Value) -> Result<FacePick, String> {
        let i = self.index(body)?;
        let id = self.bodies[i].id;
        let part = self.cache.get(id).and_then(|b| b.part.clone());
        let part = part.ok_or_else(|| format!("'{body}' has no faces"))?;
        let k = face.as_u64().ok_or("a face is a number from `faces`")? as usize;
        FacePick::of(id, &part, k).ok_or_else(|| format!("'{body}' has no face {k}"))
    }

    fn two_faces(&self, v: &Value) -> Result<[FacePick; 2], String> {
        let body = string(v, "body")?;
        let f = v
            .get("faces")
            .and_then(Value::as_array)
            .filter(|f| f.len() == 2);
        let f = f.ok_or("'faces' are two numbers from `faces`")?;
        Ok([self.pick_of(body, &f[0])?, self.pick_of(body, &f[1])?])
    }

    pub(crate) fn tolerance_chain(&mut self, args: &Value) -> Result<Value, String> {
        self.refresh();
        let limits = |v: &Value| -> Result<[f64; 2], String> {
            let l: Result<[f64; 2], _> =
                serde_json::from_value(v.get("limits").cloned().unwrap_or(Value::Null));
            l.map_err(|_| "'limits' are the upper and the lower deviation".to_string())
        };
        let end = |key: &str| {
            let v = args.get(key).ok_or_else(|| format!("'{key}' is needed"))?;
            self.pick_of(string(v, "body")?, v.get("face").unwrap_or(&Value::Null))
                .map(Some)
        };
        let mut c = Chain {
            from: end("from")?,
            to: end("to")?,
            ..Default::default()
        };
        let list = |key: &str| {
            args.get(key)
                .and_then(Value::as_array)
                .cloned()
                .unwrap_or_default()
        };
        for v in list("lengths") {
            let [a, b] = self.two_faces(&v)?;
            c.own.push(Own {
                a,
                b,
                limits: limits(&v)?,
            });
        }
        for v in list("around") {
            c.around.push(self.two_faces(&v)?);
        }
        for v in list("more") {
            let value = crate::mcp::num(&v, "value")?;
            c.extra.push(Extra {
                name: string(&v, "name")?.into(),
                value,
                limits: limits(&v)?,
            });
        }
        let read = |key: &str| args.get(key).cloned();
        if let Some(w) = read("wanted") {
            c.wanted = Some(
                serde_json::from_value(w)
                    .map_err(|_| "'wanted' is the least and the greatest distance")?,
            );
        }
        if let Some(v) = read("class") {
            c.class = serde_json::from_value(v).map_err(|e| format!("'class': {e}"))?;
        }
        if let Some(v) = read("spread") {
            c.spread = serde_json::from_value(v).map_err(|e| format!("'spread': {e}"))?;
        }
        let t = work(&c, &self.bodies, &self.cache)?;
        if let Some(name) = args.get("keep").and_then(Value::as_str) {
            c.name = name.into();
            self.settings.chains.retain(|k| k.name != name);
            self.settings.chains.push(c);
        }
        Ok(text(said(&t)))
    }

    pub(crate) fn compare(&mut self, args: &Value) -> Result<Value, String> {
        self.refresh();
        let now = Side::all(&self.bodies, &self.cache);
        let list = if let Some(file) = args.get("file").and_then(Value::as_str) {
            let path = std::path::Path::new(file);
            let old = std::fs::read_to_string(path).map_err(|e| format!("{file}: {e}"))?;
            let (mut bodies, _) = crate::doc::load_project(&old, 1)?;
            if let Some(dir) = path.parent() {
                crate::partfile::resolve(&mut bodies, dir);
            }
            let mut cache = BuiltCache::default();
            refresh_cache(&bodies, &mut cache);
            all(&Side::all(&bodies, &cache), &now)
        } else {
            let side = |key: &str| {
                let name = string(args, key)
                    .map_err(|_| "two bodies ('old' and 'new') or a 'file' are needed")?;
                let id = self.bodies[self.index(name)?].id;
                let s = now.iter().find(|s| s.body.id == id).cloned();
                s.ok_or_else(|| format!("'{name}' is no solid"))
            };
            let (old, new) = (side("old")?, side("new")?);
            vec![between(&old, &new, in_one_place(&old, &new))]
        };
        let same = |c: &Change| c.kind == Kind::Same && !c.moved;
        let mut out: Vec<String> = crate::changes::told_once(&list)
            .into_iter()
            .filter(|(k, _)| !same(&list[*k]))
            .map(|(k, times)| told(&list[k], times))
            .collect();
        let same = list.iter().filter(|c| same(c)).count();
        if out.is_empty() {
            out.push("no differences".into());
        } else if same > 0 {
            out.push(format!("{same} bodies unchanged"));
        }
        Ok(text(out.join("\n")))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn call(s: &mut Session, name: &str, args: Value) -> Result<String, String> {
        match crate::mcp::tests::tool(s, name, args) {
            (said, false) => Ok(said),
            (said, true) => Err(said),
        }
    }

    /// The face of a body whose normal is `n`.
    fn face(s: &mut Session, body: &str, n: [f64; 3]) -> Value {
        let list: Vec<Value> =
            serde_json::from_str(&call(s, "faces", json!({"body": body})).unwrap()).unwrap();
        let on = |f: &&Value| {
            (0..3).all(|k| (f["normal"][k].as_f64().unwrap_or(9.0) - n[k]).abs() < 1e-6)
        };
        json!({"body": body, "face": list.iter().find(on).unwrap()["index"]})
    }

    #[test]
    fn a_chain_is_told_and_kept_and_bodies_are_compared() {
        let mut s = Session::default();
        for (name, size, at) in [
            ("floor", [60, 30, 10], [0, 0, 0]),
            ("block", [20, 30, 30], [0, 0, 10]),
            ("post", [10, 30, 32], [40, 0, 10]),
        ] {
            call(
                &mut s,
                "create",
                json!({"shape": "box", "size": size, "at": at, "name": name}),
            )
            .unwrap();
        }
        let up = [0.0, 0.0, 1.0];
        let (from, to) = (face(&mut s, "block", up), face(&mut s, "post", up));
        let args = json!({"from": from, "to": to, "wanted": [1.8, 2.2], "keep": "gap"});
        let said = call(&mut s, "tolerance_chain", args).unwrap();
        for want in [
            "distance: 2 mm",
            "worst case: 1.5 … 2.5 mm",
            "it does not hold",
            "% of the spread",
        ] {
            assert!(said.contains(want), "{want}: {said}");
        }
        assert_eq!(s.settings.chains.len(), 1);
        let text = crate::doc::save_project(&s.bodies, &s.settings);
        assert_eq!(
            crate::doc::load_project(&text, 1).unwrap().1.chains,
            s.settings.chains
        );
        call(
            &mut s,
            "create",
            json!({"shape": "box", "size": [20, 30, 33], "at": [0, 0, 10], "name": "taller"}),
        )
        .unwrap();
        let said = call(&mut s, "compare", json!({"old": "block", "new": "taller"})).unwrap();
        for want in [
            "taller: shape changed",
            "new faces: 1",
            "other outline: 4",
            "faces gone: 1",
            "unchanged faces: 1",
            "+10.00 %",
        ] {
            assert!(said.contains(want), "{want}: {said}");
        }
        // against the project as it was
        let old = std::env::temp_dir().join(format!("nurbix-compare-{}.nbx", std::process::id()));
        std::fs::write(&old, text).unwrap();
        let said = call(&mut s, "compare", json!({"file": old})).unwrap();
        std::fs::remove_file(&old).unwrap();
        assert!(
            said.starts_with("taller: added") && said.contains("3 bodies unchanged"),
            "{said}"
        );
        assert!(call(&mut s, "compare", json!({"old": "block"})).is_err());
    }
}
