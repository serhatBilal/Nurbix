//! The assistant's tools for mechanisms: `couple` (gears, belts, racks and screws between
//! mates) and `motion` (the project's motion study set, worked out and told; see
//! [`crate::mechanism`]).

use crate::mcp::{num, string, text, Session};
use crate::mechanism::{joint_name, way_of, work, Motor, Study};
use crate::model::{Coupling, Follow, MateKind};
use nurbix_dynamics::Way;
use nurbix_nurbs::Vec3;
use serde_json::{json, Value};

pub(crate) fn tools() -> Vec<Value> {
    let schema = |props: Value, required: &[&str]| json!({"type": "object", "properties": props, "required": required, "additionalProperties": false});
    let body =
        json!({"type": "string", "description": "a body's name as `list` and `tree` tell it"});
    vec![
        json!({"name": "couple", "description": "Make a body's hinge or slider follow another one's, as gears, a belt or chain, a rack and pinion or a screw do. `body` follows, `to` leads; each needs a hinge or a slider mate (`mate` makes them). gear: `a` and `b` are the leader's and the follower's teeth (they turn opposite ways; those of a ring gear, with teeth inside, negative: the same way); belt: the leader's and the follower's pulley diameters; rack-pinion: `a` is the pinion's pitch radius; screw: `a` is the lead, the advance for a turn (negative: left-handed), and `to` may be the body itself. Nothing moves when it is made. The `motion` tool hands on forces through couplings.",
         "inputSchema": schema(json!({"body": body, "to": body,
            "kind": {"type": "string", "enum": Coupling::ALL.map(|c| c.code())},
            "a": {"type": "number"}, "b": {"type": "number"},
            "mate": {"type": "integer", "description": "which of the body's mates, counted from 0, if several could follow"},
            "to_mate": {"type": "integer", "description": "which of the leader's mates"},
            "remove": {"type": "boolean", "description": "take the coupling away"}}), &["body"])}),
        json!({"name": "motion", "description": "How a mechanism moves under motors, gravity, loads, springs and friction, worked out from its mates and couplings: speeds, the force in every joint, the torque and the power of the motors. Hinges and sliders move, face mates hold; bodies do not touch one another. A study is kept in the project; `study` sets it whole: {\"seconds\", \"rate\" (moments kept a second), \"gravity\" [m/s²], \"joints\": [{\"body\", \"mate\" (0), \"motor\": …, \"brake\", \"friction\" (coefficient), \"across\" (mm, the diameter it works at), \"damping\", \"spring\", \"slack\", \"bounce\", and for a coupled one \"pressure\", \"helix\", \"tension\"}], \"forces\": [{\"body\", \"at\", \"dir\", \"size\" (text: N, or N·m with \"torque\": true; a formula of t), \"turns\" (with the body)}], \"springs\": [{\"bodies\": [a, b], \"at\": [p, q], \"stiffness\" (N/mm), \"damping\", \"length\" (0: as it is)}]}. Bodies by their names, places and directions in the world as the bodies stand now. Motors: \"free\"; \"held\"; \"speed\" with \"speed\" (1/min or mm/s) and \"within\" (s, the run-up); \"through\" with \"points\" [[s, ° or mm], …]; \"speed-by\", \"place-by\" and \"effort\" (N·m or N) with \"formula\" (of t; sin takes degrees). Units: N·m and degrees at hinges, N and mm at sliders. Without `study` the project's is worked out. Tells the greatest value of everything and when, notes, and the study as JSON; `path` writes everything over time as CSV.",
         "inputSchema": schema(json!({"study": {"type": "object"},
            "joints": {"type": "boolean", "description": "only tell the joints there are"},
            "path": {"type": "string", "description": "a .csv file"},
            "remove": {"type": "boolean", "description": "take the study out of the project"}}), &[])}),
    ]
}

impl Session {
    /// The mate of `body` that can be coupled: the one asked for, or the only one that `fits`.
    fn coupled_mate(
        &self,
        i: usize,
        asked: Option<&Value>,
        fits: impl Fn(usize) -> bool,
    ) -> Result<usize, String> {
        let b = &self.bodies[i];
        let turns = |k: usize| {
            let kind = b.mates.get(k).map(|m| m.kind);
            matches!(kind, Some(MateKind::Revolute | MateKind::Slider))
        };
        if let Some(k) = asked {
            let k = k.as_u64().ok_or("a mate is a number from 0")? as usize;
            return match turns(k) {
                true => Ok(k),
                false => Err(format!(
                    "mate {k} of {} is no hinge or slider",
                    self.label(i)
                )),
            };
        }
        let all: Vec<usize> = (0..b.mates.len())
            .filter(|k| turns(*k) && fits(*k))
            .collect();
        match all[..] {
            [k] => Ok(k),
            [] => Err(format!(
                "{} has no hinge or slider mate for that",
                self.label(i)
            )),
            _ => Err(format!(
                "{} has several such mates: say which ({})",
                self.label(i),
                all.iter()
                    .map(|k| k.to_string())
                    .collect::<Vec<_>>()
                    .join(", ")
            )),
        }
    }

    pub(crate) fn couple(&mut self, args: &Value) -> Result<Value, String> {
        self.refresh();
        let i = self.index(string(args, "body")?)?;
        if args.get("remove").and_then(Value::as_bool) == Some(true) {
            let k = self.coupled_mate(i, args.get("mate"), |k| {
                self.bodies[i].mates[k].follow.is_some()
            })?;
            self.bodies[i].mates[k].follow = None;
            return Ok(text(format!("{} follows no more", self.label(i))));
        }
        let kind = string(args, "kind")?;
        let kind = Coupling::from_code(kind).ok_or_else(|| format!("no coupling '{kind}'"))?;
        let a = num(args, "a")?;
        let b = match kind {
            Coupling::Gear | Coupling::Belt => num(args, "b")?,
            _ => 0.0,
        };
        let j = self.index(string(args, "to")?)?;
        let own = |i: usize, k: usize| self.bodies[i].mates[k].kind;
        let trial = |body: u64, mate: usize| Follow {
            kind,
            body,
            mate,
            a,
            b,
            offset: 0.0,
        };
        // (the mates whose kinds the coupling joins)
        let k = self.coupled_mate(i, args.get("mate"), |k| {
            (0..self.bodies[j].mates.len())
                .any(|l| trial(0, 0).ratio(own(j, l), own(i, k)).is_some())
        })?;
        let l = self.coupled_mate(j, args.get("to_mate"), |l| {
            trial(0, 0).ratio(own(j, l), own(i, k)).is_some()
        })?;
        if i == j && (k != l || kind != Coupling::Screw) {
            return Err("a body follows itself only as a screw".into());
        }
        let lead = &self.bodies[j].mates[l];
        let (lead_kind, value) = (lead.kind, lead.held_gap());
        let follow = trial(self.bodies[j].id, l);
        let Some(ratio) = follow.ratio(lead_kind, own(i, k)) else {
            return Err("this coupling does not join these two mates".into());
        };
        let was = self.bodies[i].mates[k].follow.clone();
        self.bodies[i].mates[k].couple(follow, lead_kind, value);
        if goes_round(&self.bodies, self.bodies[i].id, k) {
            self.bodies[i].mates[k].follow = was;
            return Err("the couplings would follow one another in a ring".into());
        }
        self.refresh();
        let unit = |k: MateKind| if k == MateKind::Slider { "mm" } else { "°" };
        let to = match self.bodies[i].mates[k].kind {
            _ if kind == Coupling::Screw && i == j => "mm",
            k => unit(k),
        };
        Ok(text(format!(
            "{} follows {} ({}): {} {to} for each {} of it",
            self.label(i),
            self.label(j),
            kind.code(),
            crate::mechanism::figure(ratio),
            unit(lead_kind)
        )))
    }

    pub(crate) fn motion(&mut self, args: &Value) -> Result<Value, String> {
        let flag = |k: &str| args.get(k).and_then(Value::as_bool).unwrap_or(false);
        if flag("remove") {
            return match self.settings.motion.take() {
                Some(_) => Ok(text("the motion study is removed")),
                None => Err("the project has no motion study".into()),
            };
        }
        self.refresh();
        if flag("joints") {
            let all = self.joints();
            return Ok(text(match all.is_empty() {
                true => "no body has a mate: `mate` makes them".to_string(),
                false => all.join("\n"),
            }));
        }
        let mut study = match args.get("study") {
            Some(j) => self.study_read(j)?,
            None => (self.settings.motion.clone())
                .ok_or("the project has no motion study: give one as 'study'")?,
        };
        for j in &study.joints {
            let b = self.bodies.iter().find(|b| b.id == j.body);
            let Some(b) = b.filter(|b| j.mate < b.mates.len()) else {
                return Err(format!(
                    "a joint's mate {} is not there ('joints' lists them)",
                    j.mate
                ));
            };
            if way_of(b, j.mate).is_none() && !matches!(j.motor, Motor::Free) {
                return Err(format!(
                    "{} cannot be driven: only hinges and sliders can",
                    joint_name(&self.bodies, b, j.mate)
                ));
            }
        }
        study.tidy(&self.bodies);
        let vars = crate::family::values(&self.settings, self.settings.active).unwrap_or_default();
        let out = work(&study, &self.bodies, &self.cache, &vars, &|_| {})?;
        let mut said = match &out.stopped {
            None => vec![format!(
                "{} s of motion worked out",
                crate::mechanism::figure(out.seconds())
            )],
            Some((t, why)) => vec![format!(
                "STOPPED after {} s: {why}",
                crate::mechanism::figure(*t)
            )],
        };
        said.extend(out.notes.iter().cloned());
        said.extend(out.report());
        if let Some(p) = args.get("path").and_then(Value::as_str) {
            std::fs::write(p, out.csv()).map_err(|e| format!("{p}: {e}"))?;
            said.push(format!("everything over time written to {p}"));
        }
        said.push(format!("study: {}", self.study_told(&study)?));
        self.settings.motion = Some(study);
        Ok(text(said.join("\n")))
    }

    /// The joints there are, one a line.
    fn joints(&self) -> Vec<String> {
        let mut all = Vec::new();
        for (i, b) in self.bodies.iter().enumerate() {
            for (k, m) in b.mates.iter().enumerate() {
                let what = match way_of(b, k) {
                    Some(Way::Turn) => "turns (°, 1/min, N·m)",
                    Some(Way::Slide) => "slides (mm, mm/s, N)",
                    Some(Way::Along) => "goes along its path (mm, mm/s, N)",
                    None => "holds",
                };
                let mut s = format!(
                    "body {:?}, mate {k}: {}; {what}",
                    self.label(i),
                    joint_name(&self.bodies, b, k)
                );
                if let Some(f) = &m.follow {
                    let lead = self.bodies.iter().position(|b| b.id == f.body);
                    let lead = lead.map_or("?".into(), |j| self.label(j));
                    s += &format!("; coupled to {lead} ({})", f.kind.code());
                }
                all.push(s);
            }
        }
        all
    }

    /// A study with bodies by name and places in the world as the program keeps it.
    fn study_read(&self, given: &Value) -> Result<Study, String> {
        let mut v = given.clone();
        let id = |v: &mut Value| -> Result<(), String> {
            if let Some(name) = v.as_str() {
                *v = json!(self.bodies[self.index(name)?].id);
            }
            Ok(())
        };
        for list in ["joints", "forces", "springs"] {
            for one in v
                .get_mut(list)
                .and_then(Value::as_array_mut)
                .into_iter()
                .flatten()
            {
                if let Some(b) = one.get_mut("body") {
                    id(b)?;
                }
                for b in one
                    .get_mut("bodies")
                    .and_then(Value::as_array_mut)
                    .into_iter()
                    .flatten()
                {
                    id(b)?;
                }
                // (a force of one size may be given as the number it is)
                if let Some(size) = one.get_mut("size").filter(|s| s.is_number()) {
                    *size = json!(size.to_string());
                }
                if let Some(o) = one.as_object_mut().filter(|_| list == "joints") {
                    o.entry("motor").or_insert(json!("free"));
                }
            }
        }
        let known = ["seconds", "rate", "gravity", "joints", "forces", "springs"];
        if let Some(k) =
            (v.as_object()).and_then(|o| o.keys().find(|k| !known.contains(&k.as_str())))
        {
            return Err(format!(
                "'study' has no '{k}' (it has {})",
                known.join(", ")
            ));
        }
        let mut s: Study = serde_json::from_value(v).map_err(|e| format!("'study': {e}"))?;
        self.turned(&mut s, true)?;
        Ok(s)
    }

    /// The places and directions of a study from the world into the bodies' frames, or back.
    fn turned(&self, s: &mut Study, inward: bool) -> Result<(), String> {
        let frame = |id: u64| {
            let b = self.bodies.iter().find(|b| b.id == id);
            let x = b
                .map(|b| b.world_xform())
                .ok_or("a body of the study is gone")?;
            Ok::<_, String>(if inward { x.inverse() } else { x })
        };
        let v = |a: [f64; 3]| Vec3::new(a[0], a[1], a[2]);
        let clean = |p: Vec3| [p.x, p.y, p.z].map(|v| (v * 1e9).round() / 1e9 + 0.0);
        for f in &mut s.forces {
            let x = frame(f.body)?;
            (f.at, f.dir) = (clean(x.point(v(f.at))), clean(x.dir(v(f.dir))));
        }
        for l in &mut s.springs {
            for (id, at) in l.bodies.into_iter().zip(&mut l.at) {
                *at = clean(frame(id)?.point(v(*at)));
            }
        }
        Ok(())
    }

    /// The study as `study_read` takes it.
    fn study_told(&self, s: &Study) -> Result<String, String> {
        let mut s = s.clone();
        self.turned(&mut s, false)?;
        let mut v = serde_json::to_value(&s).map_err(|e| e.to_string())?;
        let name = |v: &mut Value| {
            let id = v.as_u64();
            if let Some(i) = self.bodies.iter().position(|b| Some(b.id) == id) {
                *v = json!(self.label(i));
            }
        };
        for list in ["joints", "forces", "springs"] {
            for one in v
                .get_mut(list)
                .and_then(Value::as_array_mut)
                .into_iter()
                .flatten()
            {
                if let Some(b) = one.get_mut("body") {
                    name(b);
                }
                let two = one.get_mut("bodies").and_then(Value::as_array_mut);
                two.into_iter().flatten().for_each(&name);
            }
        }
        Ok(v.to_string())
    }
}

/// Whether what mate `mate` of `body` follows follows it in the end.
fn goes_round(bodies: &[crate::model::Body], body: u64, mate: usize) -> bool {
    let mut at = (body, mate);
    for _ in 0..=bodies.iter().map(|b| b.mates.len()).sum::<usize>() {
        let b = bodies.iter().find(|b| b.id == at.0);
        let Some(f) = b.and_then(|b| b.mates.get(at.1)?.follow.as_ref()) else {
            return false;
        };
        // (a screw follows its own turn)
        if (f.body, f.mate) == at {
            return false;
        }
        at = (f.body, f.mate);
    }
    true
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

    /// The round face of `body` about the upright line at `x`.
    fn round_face(s: &mut Session, body: &str, x: f64) -> usize {
        let t = tool(s, "faces", json!({"body": body})).unwrap();
        let v: Value = serde_json::from_str(&t).unwrap();
        let is = |f: &Value| {
            f["kind"] == "cylinder" && (f["centre"][0].as_f64().unwrap() - x).abs() < 1.0
        };
        v.as_array().unwrap().iter().position(is).unwrap()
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
    fn two_geared_shafts_are_coupled_and_driven() {
        let mut s = Session::default();
        let mut ok = |name: &str, args: Value| {
            tool(&mut s, name, args.clone()).unwrap_or_else(|e| panic!("{name} {args}: {e}"))
        };
        ok(
            "create",
            json!({"shape": "box", "size": [200, 60, 10], "name": "plate"}),
        );
        for (name, x) in [("one", 50.0), ("two", 110.0)] {
            ok(
                "hole",
                json!({"body": "plate", "at": [x, 30, 10], "diameter": 10}),
            );
            ok(
                "create",
                json!({"shape": "cylinder", "size": [5, 40], "at": [x, 30, 0], "name": name}),
            );
        }
        // each shaft hinged in its hole
        for (name, x) in [("one", 50.0), ("two", 110.0)] {
            let (own, hole) = (round_face(&mut s, name, x), round_face(&mut s, "plate", x));
            let given =
                json!({"body": name, "face": own, "to": "plate", "to_face": hole, "kind": "hinge"});
            tool(&mut s, "mate", given).unwrap();
        }
        let mut call = |name: &str, args: Value| tool(&mut s, name, args);
        let gear = json!({"body": "two", "to": "one", "kind": "gear", "a": 20, "b": 40});
        let said = call("couple", gear).unwrap();
        assert!(said.contains("-0.5 °"), "{said}");
        let ring = json!({"body": "one", "to": "two", "kind": "gear", "a": 40, "b": 20});
        assert!(call("couple", ring).unwrap_err().contains("ring"));
        let list = call("motion", json!({"joints": true})).unwrap();
        assert!(list.contains("coupled to one (gear)"), "{list}");
        // driven at 300 turns a minute against 4 N·m on the slow shaft: 2 N·m, 62.83 W
        let study = json!({"seconds": 1, "joints": [
            {"body": "one", "motor": "speed", "speed": 300, "within": 0.1},
            {"body": "two", "mate": 0, "brake": 4}],
            "forces": [{"body": "two", "at": [110, 30, 40], "dir": [0, 0, -1], "size": 100}]});
        let said = call("motion", json!({"study": study})).unwrap();
        let one = &said[said.find("one – plate").unwrap()..];
        assert!(
            (after(one, "motor power: at most") - 62.83).abs() < 1.0,
            "{said}"
        );
        assert!(said.contains(r#""at":[110.0,30.0,40.0]"#), "{said}");
        // what is told is read back as it is
        let told = said.rsplit("study: ").next().unwrap();
        let again: Value = serde_json::from_str(told).unwrap();
        let twice = call("motion", json!({"study": again})).unwrap();
        assert_eq!(twice, said);
        assert_eq!(call("motion", json!({})).unwrap(), said);
        let bad = json!({"study": {"joints": [{"body": "three"}]}});
        assert!(call("motion", bad).is_err());
        let bad = json!({"study": {"second": 3}});
        assert!(call("motion", bad).unwrap_err().contains("second"));
        call("couple", json!({"body": "two", "remove": true})).unwrap();
        call("motion", json!({"remove": true})).unwrap();
        assert!(call("motion", json!({})).is_err());
    }
}
