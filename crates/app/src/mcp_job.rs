//! The assistant's `machining` tool: the project's machining job set, suggested, worked out,
//! checked and written as G-code (see [`crate::job`]).

use crate::job::{plan, prune, report, sheet, sound, suggest, write_files, BlankShape, Input, Job};
use crate::mcp::{text, Session};
use serde_json::Value;
use std::path::Path;

/// Every kind of operation and of machine as a job has it, to write one's own from.
fn kinds() -> Result<Vec<String>, String> {
    use crate::job::{usual, BlankShape, Op, Rotary, Turning};
    let json = |v: serde_json::Result<String>| v.map_err(|e| e.to_string());
    let tool = crate::tooling::ToolDef::default();
    let mut out =
        vec!["operations (of a setup's `ops`; `tool` is a number of the job's `tools`):".into()];
    for what in usual() {
        let label = what.label();
        let op = json(serde_json::to_string(&Op::new(what, &tool)))?;
        out.push(format!("{label}: {op}"));
    }
    out.push(
        "mm, mm/min and degrees; `stepover` is a part of the tool's diameter; `apart` is in mm, but in \
         roughing round an axis in percent of the diameter"
            .into(),
    );
    out.push(
        "a probe's `x` and `y` are \"no\", \"low\", \"high\" or \"middle\" of the blank; put it first in its \
         setup, with a tool of the kind \"probe\", whose `feed` and `plunge` are its two touches"
            .into(),
    );
    out.push(
        "faces are {\"body\": its number, \"index\": the face's, \"at\": [a point on it]}".into(),
    );
    out.push("machines (`turning`; by hand: {\"by\":\"hand\"}):".into());
    for axes in Rotary::ALL {
        let turning = json(serde_json::to_string(&Turning::rotary(axes)))?;
        out.push(format!("{}: {turning}", axes.name()));
    }
    out.push("blanks (`along`: 0, 1, 2 for X, Y, Z):".into());
    let bar = BlankShape::Bar {
        along: 0,
        more: 2.0,
        ends: 0.0,
    };
    for blank in [BlankShape::default(), bar, BlankShape::Body { id: 1 }] {
        out.push(json(serde_json::to_string(&blank))?);
    }
    Ok(out)
}

impl Session {
    /// The bodies named in the list `key` of `args`, by their numbers.
    fn job_bodies(&self, args: &Value, key: &str) -> Result<Option<Vec<u64>>, String> {
        let Some(list) = args.get(key) else {
            return Ok(None);
        };
        let names = list
            .as_array()
            .ok_or_else(|| format!("'{key}' is a list of names"))?;
        let id = |n: &Value| {
            let n = n
                .as_str()
                .ok_or_else(|| format!("'{key}' is a list of names"))?;
            Ok(self.bodies[self.index(n)?].id)
        };
        names
            .iter()
            .map(id)
            .collect::<Result<_, String>>()
            .map(Some)
    }

    pub(crate) fn machining(&mut self, args: &Value) -> Result<Value, String> {
        let flag = |k: &str| args.get(k).and_then(Value::as_bool).unwrap_or(false);
        if flag("remove") {
            return match self.settings.machining.take() {
                Some(_) => Ok(text("the machining job is removed")),
                None => Err("the project has no machining job".into()),
            };
        }
        if flag("kinds") {
            return kinds().map(|lines| text(lines.join("\n")));
        }
        let mut job = match args.get("job") {
            Some(j) => {
                serde_json::from_value::<Job>(j.clone()).map_err(|e| format!("'job': {e}"))?
            }
            None => self.settings.machining.clone().unwrap_or_default(),
        };
        if let Some(ids) = self.job_bodies(args, "parts")? {
            job.parts = ids;
        }
        if let Some(ids) = self.job_bodies(args, "holding")? {
            job.holding = ids;
        }
        if let Some(n) = args.get("blank_body").and_then(Value::as_str) {
            let id = self.bodies[self.index(n)?].id;
            job.blank = BlankShape::Body { id };
        }
        if let Some(c) = args.get("controller").and_then(Value::as_str) {
            job.output.take(&crate::controls::Chosen::for_a(
                nurbix_mesh::post::Machine::Mill,
                c,
            )?);
        }
        crate::mcp_speeds::take(&mut job.cutting, args)?;
        self.refresh();
        let input = Input::of(&job, &self.bodies, &self.cache)?;
        let limits = Default::default();
        let suggested =
            flag("suggest") && suggest(&mut job, &input, &crate::tooling::load_library())? > 0;
        if job.setups.iter().all(|s| s.ops.is_empty()) {
            return Err("the job has no operations: give them in 'job', or 'suggest' some".into());
        }
        let mut unset = Vec::new();
        if flag("speeds") {
            if job.cutting.material().is_none() {
                return Err("say what is cut with 'material'".into());
            }
            unset = crate::job_speeds::set_all(&mut job).1;
        }
        let mut planned = plan(&job, &input, &limits)?;
        if suggested {
            prune(&mut job, &mut planned, &limits);
        }
        let mut said = report(&job, &planned);
        said.extend(unset.iter().map(|w| format!("speeds not set: {w}")));
        if let Some(p) = args.get("path").and_then(Value::as_str) {
            if !sound(&planned) && !flag("anyway") {
                said.insert(
                    0,
                    "NOT WRITTEN, for the warnings below ('anyway' writes it):".into(),
                );
            } else {
                said.extend(write_files(&job, &planned, Path::new(p))?);
                said.push("Check it before running a machine.".into());
            }
        }
        if let Some(p) = args.get("sheet").and_then(Value::as_str) {
            let page = sheet(&job, &planned, "Setup sheet");
            std::fs::write(p, page).map_err(|e| format!("{p}: {e}"))?;
            said.push(format!("setup sheet written to {p}"));
        }
        said.push(format!(
            "job: {}",
            serde_json::to_string(&job).map_err(|e| e.to_string())?
        ));
        self.settings.machining = Some(job);
        Ok(text(said.join("\n")))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn the_kinds_told_are_read_back() {
        let lines = kinds().unwrap();
        for l in &lines {
            let Some((_, json)) = l
                .split_once(": {")
                .filter(|_| !l.starts_with("faces") && !l.starts_with("machines"))
            else {
                continue;
            };
            let json = format!("{{{json}");
            let op = serde_json::from_str::<crate::job::Op>(&json).is_ok();
            let machine = serde_json::from_str::<crate::job::Turning>(&json).is_ok();
            assert!(op || machine, "{l}");
        }
        assert_eq!(lines.len(), 6 + 11 + 7 + 3);
        assert_eq!(
            serde_json::to_string(&crate::job::Turning::Hand).unwrap(),
            r#"{"by":"hand"}"#
        );
    }

    #[test]
    fn a_part_is_machined_from_a_suggestion() {
        let dir = std::env::temp_dir().join(format!("nurbix-job-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let file = |n: &str| dir.join(n).to_string_lossy().into_owned();
        let mut s = Session::default();
        let mut tool = |name: &str, args: Value| {
            let v = s.run(name, &args)?;
            Ok::<_, String>(v["content"][0]["text"].as_str().unwrap_or("").to_string())
        };
        tool(
            "create",
            json!({"shape": "box", "size": [60, 40, 15], "name": "block"}),
        )
        .unwrap();
        tool(
            "hole",
            json!({"body": "block", "at": [15, 20, 15], "diameter": 6.8}),
        )
        .unwrap();
        let said = tool(
            "machining",
            json!({"suggest": true, "controller": "haas", "path": file("block.nc"), "sheet": file("block.html")}),
        )
        .unwrap();
        assert!(
            !said.contains("WARNING") && !said.contains("FAILED"),
            "{said}"
        );
        let code = std::fs::read_to_string(file("block.nc")).unwrap();
        assert!(
            code.contains("G83") && code.contains("G55") && code.contains("M00"),
            "{code}"
        );
        assert!(std::fs::read_to_string(file("block.html"))
            .unwrap()
            .contains("<table>"));
        // the job comes back as it can be given again, changed
        let job: Value = serde_json::from_str(said.rsplit("job: ").next().unwrap()).unwrap();
        let mut one = job.clone();
        one["setups"].as_array_mut().unwrap().truncate(1);
        let said = tool("machining", json!({"job": one, "holding": ["block"]}));
        assert!(said.is_err(), "nothing is left to machine: {said:?}");
        let said = tool("machining", json!({"job": one})).unwrap();
        assert!(
            said.contains("setup 1") && !said.contains("setup 2"),
            "{said}"
        );
        assert!(tool("machining", json!({"remove": true})).is_ok());
        assert!(tool("machining", json!({"remove": true})).is_err());
        let _ = std::fs::remove_dir_all(&dir);
    }
}
