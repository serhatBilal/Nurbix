//! The assistant's `machining` tool: the project's machining job set, suggested, worked out,
//! checked and written as G-code (see [`crate::job`]).

use crate::job::{plan, prune, report, sheet, sound, suggest, write_files, BlankShape, Input, Job};
use crate::mcp::{text, Session};
use serde_json::Value;
use std::path::Path;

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
            if c != "plain" && nurbix_mesh::post::Dialect::from_key(c).is_none() {
                return Err(format!("no controller '{c}'"));
            }
            job.output.controller = c.into();
        }
        self.refresh();
        let input = Input::of(&job, &self.bodies, &self.cache)?;
        let limits = Default::default();
        let suggested =
            flag("suggest") && suggest(&mut job, &input, &crate::tooling::load_library())? > 0;
        if job.setups.iter().all(|s| s.ops.is_empty()) {
            return Err("the job has no operations: give them in 'job', or 'suggest' some".into());
        }
        let mut planned = plan(&job, &input, &limits)?;
        if suggested {
            prune(&mut job, &mut planned, &limits);
        }
        let mut said = report(&job, &planned);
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
