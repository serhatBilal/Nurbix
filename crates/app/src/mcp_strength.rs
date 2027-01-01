//! The assistant's tool for strength studies: `strength` (the project's studies, set, worked
//! out and told; see [`crate::strength`]).

use crate::job::FacePick;
use crate::mcp::{arr3, num, round, text, vec3, Session};
use crate::strength::{short, v3, work, Measure, Outcome, Study, Stuff};
use nurbix_fea::bvh::Bvh;
use nurbix_nurbs::Vec3;
use serde_json::{json, Value};

const KEYS: [&str; 20] = [
    "name", "body", "kind", "as", "size", "thick", "pinned", "material", "join", "friction",
    "acts", "gravity", "spin", "warm", "yields", "life", "count", "made", "shaking", "shape",
];

pub(crate) fn tools() -> Vec<Value> {
    let materials = Stuff::names().collect::<Vec<_>>().join("; ");
    let about = format!("Whether a part bears its loads: stress and deflection, natural frequencies, vibration, buckling or heat, by finite elements. Studies are kept in the project; `study` sets one whole (one of the same name is replaced): {{\"name\", \"body\", \"kind\": \"static\" | \"modes\" | \"harmonic\" | \"transient\" | \"random\" (vibration) | \"buckling\" | \"heat\" | \"shape\" (topology optimisation: the stiffest shape of a given weight, then checked), \"as\": \"solid\" | \"thin\" (a wall of one thickness, or a surface with \"thick\" mm) | \"beams\" (a frame of members), \"material\": a name or {{\"name\", \"young\", \"poisson\", \"density\" (t/mm³), \"yields\", \"breaks\", \"hardens\" (MPa), \"grows\" (10⁻⁶/K), \"conducts\" (W/m·K), \"endures\" (MPa), \"forever\"}}, \"acts\": [{{\"face\": n (`faces` numbers them; \"body\" for another body's), or \"joint\": [x, y, z] of a frame, or \"edge\": [x, y, z] the middle of a surface's border edge, \"what\": …}}], \"gravity\": [x, y, z] (m/s²), \"spin\": {{\"at\", \"dir\", \"speed\" (1/min)}}, \"join\": \"alone\" | \"glued\" | \"touching\" (the bodies it touches), \"friction\" (of touching bodies), \"size\" (mm, of the elements; 0: by the body), \"yields\": true (plastic), \"warm\": {{\"even\": K}} or {{\"flow\": °C free of stress}}, \"life\": {{\"course\": [0, 1] (shares of the load gone through again and again), \"wanted\": times, \"surface\": polished | ground | machined | rolled | forged, \"mean\": none | goodman | gerber | soderberg, \"sure\": 0.5 | 0.9 | 0.99 | 0.999}}, \"count\" (modes), \"shaking\" (of harmonic, transient, random): {{\"damping\": % of the critical, \"base\": [x, y, z] the shake of the supports in g (without it the loads swing; for random its direction), \"range\": [Hz, Hz] (harmonic; to 0: by the modes), \"pulse\": \"sudden\" | \"square\" | \"half-sine\" | \"triangle\" | \"sawtooth\" | {{\"table\": [[ms, share], …]}}, \"lasts\": ms, \"until\": ms looked at (0: by itself), \"levels\": [[Hz, g²/Hz], …] (random)}}, \"shape\" (of kind shape): {{\"share\": % of the body that stays, \"thinnest\": mm of its thinnest wall, \"keep\": mm that stay under the faces held, loaded or kept, \"cubes\": 12000 | 40000 | 120000 (how finely), \"mirror\": [x, y, z] the same on both sides, \"through\": 0 | 1 | 2 the same all along X, Y or Z}}, \"pinned\", \"made\" (W inside)}}. What acts: \"fixed\"; \"slides\" (held square to the face); {{\"held\": [x, y, z]}} (true, false); {{\"force\": [x, y, z]}} (N in all); {{\"pressure\": MPa}}; {{\"torque\": N·m}} (about the round face's axis); {{\"bearing\": [x, y, z]}} (N, a pin in a bore); {{\"bolt\": {{\"size\": mm, \"class\": \"8.8\" (4.6, 5.8, 10.9, 12.9, A2-70, A4-80), \"force\": N it is tightened to (0: 70% of its yield), \"seat\": mm its head bears over}}}} (on the wall of the hole under its head, with join touching; the other end is found); \"kept\" (of a shape: the body stays under this face); {{\"temperature\": °C}}; {{\"heat\": W}}; {{\"convection\": [W/m²K, °C]}}. Places and directions are the world's. Materials: {materials}. Without `study` the one named is worked out, or the only one. Tells the largest stress and displacement and where, the safety factor, the forces of the supports, notes, and the study as JSON.");
    vec![json!({"name": "strength", "description": about,
        "inputSchema": {"type": "object", "additionalProperties": false, "properties": {
            "study": {"type": "object"},
            "name": {"type": "string", "description": "which of the project's studies"},
            "at": {"type": "array", "items": {"type": "array", "items": {"type": "number"}}, "description": "points on the body to tell the values at"},
            "path": {"type": "string", "description": "a file to write: .html (a report with pictures), or a solid's mesh as .vtk (ParaView) or .inp (CalculiX)"},
            "list": {"type": "boolean", "description": "only tell the studies there are"},
            "remove": {"type": "boolean", "description": "take the study named out of the project"}}}})]
}

impl Session {
    pub(crate) fn strength(&mut self, args: &Value) -> Result<Value, String> {
        let flag = |k: &str| args.get(k).and_then(Value::as_bool).unwrap_or(false);
        self.refresh();
        if flag("list") {
            let all: Result<Vec<String>, String> = self
                .settings
                .strength
                .iter()
                .map(|s| self.strength_told(s))
                .collect();
            return Ok(text(match all? {
                all if all.is_empty() => "the project has no strength study".to_string(),
                all => all.join("\n"),
            }));
        }
        let named = args.get("name").and_then(Value::as_str);
        let known = |s: &Session| -> Result<usize, String> {
            let all = &s.settings.strength;
            match (named, all.len()) {
                (_, 0) => Err("the project has no strength study: give one as 'study'".into()),
                (Some(n), _) => (all.iter().position(|s| s.name == n))
                    .ok_or_else(|| format!("no strength study '{n}'")),
                (None, 1) => Ok(0),
                (None, _) => {
                    let names: Vec<String> = all.iter().map(|s| format!("{:?}", s.name)).collect();
                    Err(format!(
                        "say which study by its 'name': {}",
                        names.join(", ")
                    ))
                }
            }
        };
        if flag("remove") {
            let k = known(self)?;
            let s = self.settings.strength.remove(k);
            return Ok(text(format!("the study {:?} is removed", s.name)));
        }
        let study = match args.get("study") {
            Some(j) => self.strength_read(j)?,
            None => self.settings.strength[known(self)?].clone(),
        };
        let out = work(&study, &self.bodies, &self.cache, &|_| true)?;
        let mut said = out.report(&study, &self.bodies);
        for p in args
            .get("at")
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
        {
            let p = vec3(Some(p), "at")?.ok_or("'at' must be a list of points")?;
            said.push(values_at(&out, p));
        }
        if let Some(p) = args.get("path").and_then(Value::as_str) {
            out.keep(
                std::path::Path::new(p),
                "",
                &study,
                &self.bodies,
                &self.cache,
            )?;
            said.push(format!("written to {p}"));
        }
        said.push(format!("study: {}", self.strength_told(&study)?));
        match self
            .settings
            .strength
            .iter_mut()
            .find(|s| s.name == study.name)
        {
            Some(s) => *s = study,
            None => self.settings.strength.push(study),
        }
        Ok(text(said.join("\n")))
    }

    /// A study with bodies, faces and materials by name or number and places in the world as
    /// the program keeps it.
    fn strength_read(&self, given: &Value) -> Result<Study, String> {
        let mut v = given.clone();
        let o = v.as_object_mut().ok_or("'study' must be an object")?;
        if let Some(k) = o.keys().find(|k| !KEYS.contains(&k.as_str())) {
            return Err(format!("'study' has no '{k}' (it has {})", KEYS.join(", ")));
        }
        let own = match (o.get("body").and_then(Value::as_str), &self.bodies[..]) {
            (Some(name), _) => self.index(name)?,
            (None, [_]) => 0,
            (None, _) => return Err("say which 'body' the study is of".into()),
        };
        o.insert("body".into(), json!(self.bodies[own].id));
        o.entry("name").or_insert_with(|| json!("Study"));
        if let Some(m) = o.remove("material") {
            let stuff = match m.as_str() {
                Some(name) => Stuff::named(name).ok_or_else(|| {
                    format!(
                        "no material '{name}': {}",
                        Stuff::names().collect::<Vec<_>>().join("; ")
                    )
                })?,
                None => serde_json::from_value(m).map_err(|e| format!("'material': {e}"))?,
            };
            o.insert(
                "stuff".into(),
                serde_json::to_value(stuff).map_err(|e| e.to_string())?,
            );
        }
        let home = self.bodies[own].world_xform().inverse();
        let local = |p: Vec3| arr3(home.point(p));
        for a in o
            .get_mut("acts")
            .and_then(Value::as_array_mut)
            .into_iter()
            .flatten()
        {
            let what = match a.get("what") {
                Some(w) if w == "slides" => json!({"slides": {}}),
                Some(w) => w.clone(),
                None => return Err("every one of 'acts' has a 'what'".into()),
            };
            let on = if a.get("face").is_some() {
                let i = match a.get("body").and_then(Value::as_str) {
                    Some(name) => self.index(name)?,
                    None => own,
                };
                let part = self
                    .cache
                    .get(self.bodies[i].id)
                    .and_then(|b| b.part.clone());
                let part = part
                    .ok_or_else(|| format!("{} has no faces of its own (a mesh)", self.label(i)))?;
                let f = num(a, "face")? as usize;
                let pick = FacePick::of(self.bodies[i].id, &part, f);
                json!({"face": pick.ok_or_else(|| format!("{} has no face {f}", self.label(i)))?})
            } else if let Some(p) = vec3(a.get("joint"), "joint")? {
                json!({"joint": local(p)})
            } else if let Some(p) = vec3(a.get("edge"), "edge")? {
                json!({"edge": local(p)})
            } else {
                return Err("every one of 'acts' is on a 'face', a 'joint' or an 'edge'".into());
            };
            *a = json!({"on": on, "what": what});
        }
        if let Some(s) = o.get_mut("spin").filter(|s| !s.is_null()) {
            let at = vec3(s.get("at"), "at")?.unwrap_or(Vec3::ZERO);
            let dir = vec3(s.get("dir"), "dir")?.unwrap_or(Vec3::new(0.0, 0.0, 1.0));
            *s = json!({"at": local(at), "dir": arr3(home.dir(dir)), "speed": num(s, "speed")?});
        }
        serde_json::from_value(v).map_err(|e| format!("'study': {e}"))
    }

    /// The study as `strength_read` takes it.
    fn strength_told(&self, s: &Study) -> Result<String, String> {
        let mut v = serde_json::to_value(s).map_err(|e| e.to_string())?;
        let i = self
            .bodies
            .iter()
            .position(|b| b.id == s.body)
            .ok_or("the body studied is gone")?;
        let xf = self.bodies[i].world_xform();
        let o = v.as_object_mut().ok_or("not a study")?;
        o.insert("body".into(), json!(self.label(i)));
        if let Some(stuff) = o.remove("stuff") {
            let usual = Stuff::named(&s.stuff.name).is_some_and(|u| u == s.stuff);
            o.insert(
                "material".into(),
                if usual { json!(s.stuff.name) } else { stuff },
            );
        }
        let acts: Vec<Value> = (s.acts.iter())
            .map(|a| {
                let mut one = json!({"what": a.what});
                match a.on {
                    crate::strength::On::Face(f) => {
                        let part = self.cache.get(f.body).and_then(|b| b.part.clone());
                        let now = part.and_then(|p| f.resolve(&p)).unwrap_or(f.index);
                        one["face"] = json!(now);
                        if let Some(k) = self
                            .bodies
                            .iter()
                            .position(|b| b.id == f.body && f.body != s.body)
                        {
                            one["body"] = json!(self.label(k));
                        }
                    }
                    crate::strength::On::Joint(p) => one["joint"] = arr3(xf.point(v3(p))),
                    crate::strength::On::Edge(p) => one["edge"] = arr3(xf.point(v3(p))),
                }
                one
            })
            .collect();
        o.insert("acts".into(), json!(acts));
        if let Some(spin) = &s.spin {
            let (at, dir) = (arr3(xf.point(v3(spin.at))), arr3(xf.dir(v3(spin.dir))));
            o.insert(
                "spin".into(),
                json!({"at": at, "dir": dir, "speed": spin.speed}),
            );
        }
        Ok(v.to_string())
    }
}

/// What there is on the outside of the elements nearest `p`.
fn values_at(out: &Outcome, p: Vec3) -> String {
    let near = (out.skins.iter())
        .filter_map(|s| {
            let all = s.tris.iter().map(|t| t.map(|n| s.at[n as usize])).collect();
            Bvh::new(all)
                .nearest(p)
                .map(|(q, t)| (s, s.tris[t as usize], q))
        })
        .min_by(|a, b| (a.2 - p).length().total_cmp(&(b.2 - p).length()));
    let Some((s, t, q)) = near else {
        return "nothing to tell there".into();
    };
    // the shares of the triangle's corners in it
    let [a, b, c] = t.map(|n| s.at[n as usize]);
    let area = |a: Vec3, b: Vec3, c: Vec3| (b - a).cross(c - a).length();
    let share = [area(q, b, c), area(a, q, c), area(a, b, q)];
    let all = share.iter().sum::<f64>().max(1e-300);
    let of = |v: &dyn Fn(usize) -> f64| {
        t.iter()
            .zip(share)
            .map(|(n, w)| v(*n as usize) * w / all)
            .sum::<f64>()
    };
    let mut said: Vec<String> = (s.fields.iter())
        .map(|(m, v)| {
            format!(
                "{} {} {}",
                m.label().to_lowercase(),
                short(of(&|n| v[n])),
                m.unit()
            )
            .trim()
            .to_string()
        })
        .collect();
    if let (Some(m), false) = (
        s.moves.first(),
        s.fields.iter().any(|f| f.0 == Measure::Moved),
    ) {
        said.push(format!("displacement {} mm", short(of(&|n| m[n].length()))));
    }
    let at = [q.x, q.y, q.z].map(|v| round(v).to_string()).join(", ");
    format!(
        "at [{at}] ({} mm off): {}",
        round((q - p).length()),
        said.join(", ")
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tool(s: &mut Session, name: &str, args: Value) -> Result<String, String> {
        let m = json!({"jsonrpc": "2.0", "id": 1, "method": "tools/call",
                       "params": {"name": name, "arguments": args}});
        let r: Value = serde_json::from_str(&s.handle(&m.to_string()).unwrap()).unwrap();
        let t = r["result"]["content"][0]["text"]
            .as_str()
            .unwrap()
            .to_string();
        match r["result"]["isError"] == json!(true) {
            true => Err(t),
            false => Ok(t),
        }
    }

    /// The number after `before` in `said`.
    fn after(said: &str, before: &str) -> f64 {
        let at = said
            .find(before)
            .unwrap_or_else(|| panic!("{before}: {said}"))
            + before.len();
        let rest = said[at..].trim_start();
        let end = rest
            .find(|c: char| !"-.0123456789".contains(c))
            .unwrap_or(rest.len());
        rest[..end].parse().unwrap()
    }

    #[test]
    fn a_bracket_is_loaded_and_told() {
        let mut s = Session::default();
        let mut call = |name: &str, args: Value| tool(&mut s, name, args);
        call(
            "create",
            json!({"shape": "box", "size": [100, 20, 10], "at": [5, 0, 0], "name": "bar"}),
        )
        .unwrap();
        let faces: Value =
            serde_json::from_str(&call("faces", json!({"body": "bar"})).unwrap()).unwrap();
        let end = |x: f64| {
            let is = |f: &Value| {
                let c = |k: usize| f["centre"][k].as_f64().unwrap();
                (c(0) - x).abs() < 1e-6
            };
            faces
                .as_array()
                .unwrap()
                .iter()
                .position(is)
                .unwrap_or_else(|| panic!("{x}: {faces}"))
        };
        assert!(call("strength", json!({}))
            .unwrap_err()
            .contains("no strength study"));
        let (near, far) = (end(5.0), end(105.0));
        let study = json!({"name": "tip", "body": "bar", "material": "Steel S355", "size": 5,
            "acts": [{"face": near, "what": "fixed"}, {"face": far, "what": {"force": [0, 0, -500]}}]});
        let said = call(
            "strength",
            json!({"study": study, "at": [[105, 10, 10], [55, 10, 10]]}),
        )
        .unwrap();
        // P L³ / 3 E I, and P L/2 / W halfway
        assert!(
            (after(&said, "largest displacement:") - 0.476).abs() < 0.01,
            "{said}"
        );
        let half = &said[said.find("at [55").unwrap()..];
        assert!(
            (after(half, "von mises stress") - 75.0).abs() < 4.0,
            "{said}"
        );
        assert!(
            said.contains("Steel S355") && said.contains(&format!("\"face\":{near}")),
            "{said}"
        );
        // kept, told again as it was given, and worked out by its name
        let listed = call("strength", json!({"list": true})).unwrap();
        let again: Value = serde_json::from_str(&listed).unwrap();
        assert_eq!(again["acts"][1]["what"]["force"][2], -500.0);
        let twice = call("strength", json!({"study": again})).unwrap();
        assert_eq!(
            after(&twice, "largest displacement:"),
            after(&said, "largest displacement:")
        );
        let bad = json!({"name": "x", "body": "bar", "acts": [{"face": 77, "what": "fixed"}]});
        assert!(call("strength", json!({"study": bad}))
            .unwrap_err()
            .contains("no face 77"));
        assert!(
            call("strength", json!({"study": {"body": "bar", "load": 3}}))
                .unwrap_err()
                .contains("no 'load'")
        );
        let modes = json!({"name": "hum", "body": "bar", "kind": "modes", "count": 2, "size": 5,
            "acts": [{"face": near, "what": "fixed"}]});
        let said = call("strength", json!({"study": modes})).unwrap();
        assert!((after(&said, "mode 1:") - 837.0).abs() < 8.0, "{said}");
        assert!(call("strength", json!({})).unwrap_err().contains("\"hum\""));
        call("strength", json!({"name": "hum", "remove": true})).unwrap();
        assert!(call("strength", json!({})).is_ok());
    }
}
