//! The MCP tool `feature`: features of one's own listed, made and placed (see `crate::own`).

use crate::mcp::{num, string, text, vec3, Session};
use crate::model::{FaceEdit, Geometry, Operand};
use crate::own::{self, Placed, Recipe, Role};
use nurbix_brep::Xform;
use serde_json::{json, Value};
use std::sync::Arc;

pub(crate) fn tools() -> Vec<Value> {
    let texts = json!({"type": "array", "items": {"type": "string"}});
    vec![
        json!({"name": "feature", "description": "Features of one's own: a project (.nbx) whose bodies are added to a part or cut out of it where it is placed, with its own values, ready sizes and rules. Without arguments: the features at hand (`standoff`, `keyhole`, `o-ring-groove` and those kept by the user), each with its sizes and values. `place`: one of them (its name, or the path of a .nbx) on the face `face` (number from `faces`) of `body`, at the point of the face nearest `at` (default the face's middle), its X along `x`; on a curved face it stands on the plane that touches it there, carried on to the face under all of its foot, turned by `angle` degrees; `size` picks a ready size, `values` set others. The feature is a step of the body's history: it follows its face, and placing with `step` (as the answer to placing gives) changes it. `make`: the session's project made a feature: the bodies `add` and `cut`, `about` what it is for; the part's face is the XY plane, Z out of the part, and a parameter called material is given how thick the part is there. `export` to .nbx then keeps it.",
        "inputSchema": {"type": "object", "properties": {
            "place": {"type": "string"}, "body": {"type": "string"},
            "face": {"type": "integer"},
            "at": {"type": "array", "items": {"type": "number"}},
            "x": {"type": "array", "items": {"type": "number"}},
            "angle": {"type": "number"}, "size": {"type": "string"},
            "values": {"type": "object", "additionalProperties": {"type": "number"}},
            "step": {"type": "integer"},
            "make": {"type": "object", "properties": {
                "add": texts, "cut": texts, "about": {"type": "string"}}}
        }}}),
    ]
}

fn values(v: &own::Values) -> String {
    let one = |(n, v): &(String, f64)| format!("{n} = {}", crate::expr::show(*v));
    v.iter().map(one).collect::<Vec<_>>().join(", ")
}

impl Session {
    pub(crate) fn feature(&mut self, args: &Value) -> Result<Value, String> {
        if let Some(make) = args.get("make") {
            return self.make_feature(make);
        }
        let step = args.get("step").and_then(Value::as_u64).map(|k| k as u32);
        if args.get("place").is_none() && step.is_none() {
            let mut rows = Vec::new();
            for (name, _) in own::library() {
                rows.push(match own::find(&name) {
                    Err(e) => format!("{name}: {e}"),
                    Ok(f) => {
                        let sizes = f.sizes();
                        let sizes = match sizes.is_empty() {
                            true => String::new(),
                            false => format!("; sizes {}", sizes.join(", ")),
                        };
                        format!("{name}: {}. {}{sizes}", f.about(), values(&f.values(None)?))
                    }
                });
            }
            return Ok(text(rows.join("\n")));
        }
        let i = self.index(string(args, "body")?)?;
        let size = args.get("size").and_then(Value::as_str).map(String::from);
        let whole = self.bodies[i].geom.clone();
        let to_body = self.bodies[i].world_xform().inverse();
        let gone = "there is no such feature at that step";
        // the part it goes on, and what is there already
        let (mut placed, part) = match step {
            None => {
                let part = whole.part().ok_or("the body is no solid")?;
                let face = num(args, "face")? as usize;
                let f = part.faces.get(face).ok_or("there is no such face")?;
                let at = match vec3(args.get("at"), "at")? {
                    Some(p) => to_body.point(p),
                    None => nurbix_brep::naming::face_middle(f),
                };
                let x = vec3(args.get("x"), "x")?.map(|x| to_body.dir(x));
                let feature = own::find(string(args, "place")?)?;
                (Placed::on(feature, size, &part, face, at, x)?, part)
            }
            Some(k) => {
                let node = crate::params::node_at(&whole, &[k]).ok_or(gone)?;
                let Geometry::FaceEdit {
                    base,
                    edit: FaceEdit::Placed(p),
                } = node
                else {
                    return Err(gone.into());
                };
                let part = crate::model::evaluated(base).ok_or("the body before it failed")?;
                let part = Arc::new(part.transformed(&base.xf));
                let mut p = (**p).clone();
                p.settle(&part);
                if let Some(at) = vec3(args.get("at"), "at")? {
                    p.put_at(&part, to_body.point(at));
                }
                if size.is_some() {
                    p.resize(size)?;
                }
                (p, part)
            }
        };
        placed.turn(args.get("angle").and_then(Value::as_f64).unwrap_or(0.0));
        for (n, v) in args
            .get("values")
            .and_then(Value::as_object)
            .into_iter()
            .flatten()
        {
            let v = v.as_f64().ok_or("a value is a number")?;
            let known = placed.values.iter_mut().find(|(m, _)| m == n);
            known.ok_or_else(|| format!("it has no value '{n}'"))?.1 = v;
        }
        placed.apply(&part, 0)?;
        let said = format!("{}: {}", placed.feature.name, values(&placed.values));
        let edit = FaceEdit::Placed(Arc::new(placed));
        let mut geom = whole.clone();
        match step {
            None => {
                geom = Geometry::FaceEdit {
                    base: Arc::new(Operand {
                        geom: whole.clone(),
                        xf: Xform::IDENTITY,
                    }),
                    edit,
                }
            }
            Some(k) => {
                if let Some(Geometry::FaceEdit { edit: e, .. }) =
                    crate::params::node_at_mut(&mut geom, &[k])
                {
                    *e = edit;
                }
            }
        }
        let k = step.unwrap_or(crate::params::line_len(&geom) as u32 - 1);
        self.next_id += 1;
        self.bodies[i].geom = geom;
        self.bodies[i].rev = self.next_id;
        self.refresh();
        let failed = self
            .cache
            .get(self.bodies[i].id)
            .and_then(|c| c.error.clone());
        if let Some(e) = failed {
            self.next_id += 1;
            self.bodies[i].geom = whole;
            self.bodies[i].rev = self.next_id;
            self.refresh();
            return Err(e);
        }
        Ok(text(format!(
            "{}\nstep {k}: {said}",
            self.summary_at(i, &self.label(i))
        )))
    }

    fn make_feature(&mut self, make: &Value) -> Result<Value, String> {
        let mut recipe = Recipe {
            about: make
                .get("about")
                .and_then(Value::as_str)
                .unwrap_or_default()
                .into(),
            roles: Vec::new(),
        };
        for (key, role) in [("add", Role::Add), ("cut", Role::Cut)] {
            for n in make
                .get(key)
                .and_then(Value::as_array)
                .into_iter()
                .flatten()
            {
                let i = self.index(n.as_str().ok_or("bodies are names")?)?;
                recipe.roles.push((self.bodies[i].id, role));
            }
        }
        if recipe.roles.is_empty() {
            return Err("name the bodies to 'add' or to 'cut'".into());
        }
        // (tried as it would be placed)
        let mut s = self.settings.clone();
        s.feature = Some(recipe);
        let f = own::Feature::of("", &crate::doc::save_project(&self.bodies, &s));
        let v = f.values(None)?;
        let thick = f.asks_material().then_some(10.0);
        if let Err(e) = f.made(&(None, v.clone(), thick)).as_ref() {
            return Err(e.clone());
        }
        self.settings = s;
        Ok(text(format!(
            "the project is a feature; its values: {}",
            values(&v)
        )))
    }
}

#[cfg(test)]
mod tests {
    use crate::mcp::Session;
    use serde_json::{json, Value};

    fn run(s: &mut Session, tool: &str, args: Value) -> Result<String, String> {
        let m = json!({"jsonrpc": "2.0", "id": 1, "method": "tools/call",
            "params": {"name": tool, "arguments": args}});
        let v: Value = serde_json::from_str(&s.handle(&m.to_string()).unwrap()).unwrap();
        let r = &v["result"];
        let t = r["content"][0]["text"].as_str().unwrap_or_default();
        match r["isError"].as_bool() {
            Some(true) => Err(t.into()),
            _ => Ok(t.into()),
        }
    }

    #[test]
    fn features_are_made_placed_changed_and_saved() {
        let dir = std::env::temp_dir().join(format!("nurbix-feature-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let file = |n: &str| dir.join(n).to_string_lossy().into_owned();
        // a round pocket with a raised rim, its depth half of what is under it
        let mut s = Session::default();
        let mut ok = |tool: &str, args: Value| run(&mut s, tool, args).unwrap();
        ok(
            "create",
            json!({"shape": "cylinder", "name": "rim", "size": [6, 2]}),
        );
        ok(
            "create",
            json!({"shape": "cylinder", "name": "pocket", "size": [4, 9], "at": [0, 0, -5]}),
        );
        ok(
            "parameters",
            json!({"set": {"r": 4, "rim": "r + 2", "material": 10},
            "bind": [{"body": "rim", "field": "Radius", "value": "rim"},
                {"body": "pocket", "field": "Radius", "value": "r"}]}),
        );
        let t = ok(
            "feature",
            json!({"make": {"add": ["rim"], "cut": ["pocket"], "about": "a cup"}}),
        );
        assert!(t.ends_with("r = 4"), "{t}");
        ok("export", json!({"path": file("cup.nbx")}));
        // on a plate
        let mut s = Session::default();
        run(
            &mut s,
            "create",
            json!({"shape": "box", "name": "plate", "size": [60, 40, 8]}),
        )
        .unwrap();
        let faces = run(&mut s, "faces", json!({"body": "plate"})).unwrap();
        let faces: Vec<Value> = serde_json::from_str(&faces).unwrap();
        let top = faces
            .iter()
            .find(|f| f["normal"][2].as_f64() == Some(1.0))
            .unwrap();
        let place = json!({"place": file("cup.nbx"), "body": "plate", "face": top["index"], "at": [12, 20, 8]});
        let t = run(&mut s, "feature", place).unwrap();
        assert!(t.contains("step 1: cup: r = 4"), "{t}");
        let volume = |s: &Session| {
            let b = s.bodies.iter().find(|b| b.name == "plate").unwrap();
            s.cache.get(b.id).unwrap().measures().volume
        };
        let pi = std::f64::consts::PI;
        let want = 60.0 * 40.0 * 8.0 + pi * 36.0 * 2.0 - pi * 16.0 * (5.0 + 2.0);
        assert!((volume(&s) - want).abs() < 1e-3 * want, "{}", volume(&s));
        // changed at its step; and a wrong value leaves all as it is
        run(
            &mut s,
            "feature",
            json!({"body": "plate", "step": 1, "values": {"r": 5}}),
        )
        .unwrap();
        let want = 60.0 * 40.0 * 8.0 + pi * 49.0 * 2.0 - pi * 25.0 * 7.0;
        assert!((volume(&s) - want).abs() < 1e-3 * want, "{}", volume(&s));
        let bad = json!({"body": "plate", "step": 1, "values": {"q": 5}});
        assert!(run(&mut s, "feature", bad).is_err());
        // three in a row
        let plate = &s.bodies[0].geom;
        assert_eq!(crate::pattern::seeds(plate), [1]);
        let row = crate::model::Geometry::Pattern {
            base: std::sync::Arc::new(crate::model::Operand {
                geom: plate.clone(),
                xf: nurbix_brep::Xform::IDENTITY,
            }),
            how: crate::pattern::Pattern::new(
                1,
                crate::pattern::PatternKind::Linear {
                    dir: [1.0, 0.0, 0.0],
                    count: 3.0,
                    step: 16.0,
                    dir2: [0.0, 1.0, 0.0],
                    step2: 0.0,
                    count2: 1.0,
                },
            ),
        };
        let three = 60.0 * 40.0 * 8.0 + 3.0 * (pi * 49.0 * 2.0 - pi * 25.0 * 7.0);
        let got = crate::model::build(&row).measures().volume;
        assert!((got - three).abs() < 1e-3 * three, "{got} for {three}");
        // its value goes by a parameter, the plate thicker: it stays on top
        run(
            &mut s,
            "parameters",
            json!({"set": {"t": 12, "hole": 3}, "bind": [
            {"body": "plate", "field": "Length Z", "value": "t"},
            {"body": "plate", "field": "r", "value": "hole"}]}),
        )
        .unwrap();
        let want = 60.0 * 40.0 * 12.0 + pi * 25.0 * 2.0 - pi * 9.0 * 7.0;
        assert!((volume(&s) - want).abs() < 1e-3 * want, "{}", volume(&s));
        // saved and opened: the same without the feature's file
        run(&mut s, "export", json!({"path": file("plate.nbx")})).unwrap();
        std::fs::remove_file(dir.join("cup.nbx")).unwrap();
        let mut s = Session::default();
        run(&mut s, "open", json!({"path": file("plate.nbx")})).unwrap();
        assert!((volume(&s) - want).abs() < 1e-3 * want, "{}", volume(&s));
        // those that come with the program stand on it in all their sizes
        let t = run(&mut s, "feature", json!({})).unwrap();
        for name in ["standoff", "keyhole", "o-ring-groove"] {
            assert!(t.contains(name), "{t}");
            let f = crate::own::find(name).unwrap();
            for size in f.sizes() {
                let mut s = Session::default();
                run(
                    &mut s,
                    "create",
                    json!({"shape": "box", "name": "p", "size": [90, 90, 8]}),
                )
                .unwrap();
                let place = json!({"place": name, "size": size, "body": "p", "face": top["index"]});
                run(&mut s, "feature", place).unwrap_or_else(|e| panic!("{name} {size}: {e}"));
            }
        }
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
