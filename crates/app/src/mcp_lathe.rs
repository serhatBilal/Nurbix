//! The assistant's `turning` tool: the project's turning job set, suggested, worked out, checked
//! and written as G-code (see [`crate::lathe`]).

use crate::controls::Chosen;
use crate::lathe::{plan, report, sheet, sound, suggest, write_files, Input, Job};
use crate::lathe_live::Driven;
use crate::mcp::{text, Session};
use nurbix_mesh::post::Machine;
use serde_json::Value;
use std::path::Path;

impl Session {
    pub(crate) fn turning(&mut self, args: &Value) -> Result<Value, String> {
        let flag = |k: &str| args.get(k).and_then(Value::as_bool).unwrap_or(false);
        if flag("remove") {
            return match self.settings.turning.take() {
                Some(_) => Ok(text("the turning job is removed")),
                None => Err("the project has no turning job".into()),
            };
        }
        let mut job = match args.get("job") {
            Some(j) => {
                serde_json::from_value::<Job>(j.clone()).map_err(|e| format!("'job': {e}"))?
            }
            None => self.settings.turning.clone().unwrap_or_default(),
        };
        if let Some(n) = args.get("body").and_then(Value::as_str) {
            job.part = Some(self.bodies[self.index(n)?].id);
        }
        if let Some(c) = args.get("controller").and_then(Value::as_str) {
            (job.output).take(&Chosen::for_a(Machine::Lathe, c)?);
        }
        if let Some(d) = args.get("bar").and_then(Value::as_f64) {
            job.blank.diameter = d;
        }
        crate::mcp_speeds::take(&mut job.cutting, args)?;
        if let Some(rpm) = args.get("machine").and_then(|m| m.get("rpm")?.as_f64()) {
            if rpm > 0.0 {
                job.machine.most = rpm;
            }
            job.cutting.rpm = 0.0;
        }
        if let Some(d) = args.get("driven_tools") {
            let d = serde_json::from_value::<Driven>(d.clone());
            job.machine.driven = Some(d.map_err(|e| format!("'driven_tools': {e}"))?);
        }
        let mut unset = Vec::new();
        if flag("speeds") {
            if job.cutting.material().is_none() {
                return Err("say what is cut with 'material'".into());
            }
            unset = crate::lathe_speeds::set_all(&mut job).1;
        }
        self.refresh();
        let input = Input::of(&job, &self.bodies, &self.cache)?;
        let empty = job.setups.iter().all(|s| s.ops.is_empty());
        let planned = if flag("suggest") {
            let library = crate::lathe_tools::load_lathe_tools();
            let mills = crate::tooling::load_library();
            let (made, planned) = suggest(&job, &input, &library, &mills)?;
            job = made;
            planned
        } else if empty {
            return Err("the job has no operations: give them in 'job', or 'suggest' some".into());
        } else {
            plan(&job, &input)?
        };
        let mut said = report(&job, &input, &planned);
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
            let page = sheet(&job, &input, &planned, "Setup sheet");
            std::fs::write(p, page).map_err(|e| format!("{p}: {e}"))?;
            said.push(format!("setup sheet written to {p}"));
        }
        said.push(format!(
            "job: {}",
            serde_json::to_string(&job).map_err(|e| e.to_string())?
        ));
        self.settings.turning = Some(job);
        Ok(text(said.join("\n")))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn a_pin_is_turned_from_a_suggestion() {
        let dir = std::env::temp_dir().join(format!("nurbix-lathe-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let file = |n: &str| dir.join(n).to_string_lossy().into_owned();
        let mut s = Session::default();
        let mut tool = |name: &str, args: Value| {
            let v = s.run(name, &args)?;
            Ok::<_, String>(v["content"][0]["text"].as_str().unwrap_or("").to_string())
        };
        tool(
            "create",
            json!({"shape": "cylinder", "size": [10, 40], "name": "pin"}),
        )
        .unwrap();
        let said = tool(
            "turning",
            json!({"suggest": true, "controller": "haas", "path": file("pin.nc"), "sheet": file("pin.html")}),
        )
        .unwrap();
        assert!(
            !said.contains("WARNING") && !said.contains("FAILED") && said.contains("Parting off"),
            "{said}"
        );
        let code = std::fs::read_to_string(file("pin.nc")).unwrap();
        assert!(code.contains("G50 S3000") && code.contains("G96"), "{code}");
        assert!(std::fs::read_to_string(file("pin.html"))
            .unwrap()
            .contains("<table>"));
        // given back changed: a bar thinner than the part is refused
        let job: Value = serde_json::from_str(said.rsplit("job: ").next().unwrap()).unwrap();
        assert!(tool("turning", json!({"job": job, "bar": 15})).is_err());
        assert!(tool("turning", json!({"job": job, "controller": "grbl"})).is_err());
        assert!(tool("turning", json!({"job": job})).is_ok());
        assert!(tool("turning", json!({"remove": true})).is_ok());
        assert!(tool("turning", json!({"remove": true})).is_err());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn driven_tools_mill_what_turning_leaves() {
        let mut s = Session::default();
        let mut tool = |name: &str, args: Value| {
            let v = s.run(name, &args)?;
            Ok::<_, String>(v["content"][0]["text"].as_str().unwrap_or("").to_string())
        };
        let made = [
            json!({"shape": "cylinder", "size": [15, 60], "name": "shaft"}),
            json!({"shape": "box", "size": [20, 40, 20], "at": [5, -20, 48], "name": "beside"}),
        ];
        for m in made {
            tool("create", m).unwrap();
        }
        let cut = json!({"op": "subtract", "a": "shaft", "b": "beside"});
        tool("boolean", cut).unwrap();
        // without them what does not go round is only said
        let plain = tool("turning", json!({"suggest": true})).unwrap();
        assert!(!plain.contains("driven tools cut"), "{plain}");
        let driven = json!({"most": 5000, "y": 30});
        let said = tool("turning", json!({"suggest": true, "driven_tools": driven})).unwrap();
        assert!(
            said.contains("from the side") && said.contains("cut: nothing is left"),
            "{said}"
        );
        let job: Value = serde_json::from_str(said.rsplit("job: ").next().unwrap()).unwrap();
        assert_eq!(job["machine"]["driven"]["y"], 30.0, "{job}");
        // given back: the same; from the front instead: with the spindle turning along
        assert!(tool("turning", json!({"job": job})).is_ok());
        let wrong = json!({"suggest": true, "driven_tools": {"y": 3}});
        assert!(tool("turning", wrong).unwrap_err().contains("driven_tools"));
    }
}
