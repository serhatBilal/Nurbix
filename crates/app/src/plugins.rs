//! Plugins: Python scripts run as separate processes (the program does not embed Python). A
//! plugin is a folder in `nurbix/plugins` under the user's configuration folder holding
//! `plugin.json` (`{"name": …, "description": …, "script": "main.py"}`) and its script; a file
//! named `disabled` in it switches it off.
//!
//! A run: the visible bodies are written to `input.step` in a fresh folder, the script is run
//! there with Python (`NURBIX_PYTHON`, else `python3`, else `python`) and the environment
//! variables `NURBIX_INPUT` (that file) and `NURBIX_OUTPUT` (an empty folder beside it); every
//! STEP, IGES, STL, OBJ or 3MF file the script leaves in the output folder is then imported.
//! What it prints is shown. A script that runs longer than `TIMEOUT` is stopped.

use serde::Deserialize;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

/// How long a plugin may run.
pub const TIMEOUT: Duration = Duration::from_secs(120);

#[derive(Clone, Debug, PartialEq)]
pub struct Plugin {
    pub name: String,
    pub description: String,
    /// The plugin's folder and its script.
    pub dir: PathBuf,
    pub script: PathBuf,
    pub enabled: bool,
}

#[derive(Deserialize)]
struct Manifest {
    name: String,
    #[serde(default)]
    description: String,
    script: String,
}

/// The folder plugins are kept in (`…/nurbix/plugins` in the configuration folder).
pub fn folder() -> Option<PathBuf> {
    let base = if let Some(d) = std::env::var_os("XDG_CONFIG_HOME").filter(|d| !d.is_empty()) {
        PathBuf::from(d)
    } else if let Some(d) = std::env::var_os("APPDATA").filter(|d| !d.is_empty()) {
        PathBuf::from(d)
    } else {
        let home = PathBuf::from(std::env::var_os("HOME").filter(|d| !d.is_empty())?);
        if cfg!(target_os = "macos") {
            home.join("Library").join("Application Support")
        } else {
            home.join(".config")
        }
    };
    Some(base.join("nurbix").join("plugins"))
}

/// The plugins in `dir`, by name; folders without a readable manifest or whose script is
/// missing are listed in the second list with the reason.
pub fn discover(dir: &Path) -> (Vec<Plugin>, Vec<String>) {
    let mut found = Vec::new();
    let mut bad = Vec::new();
    let Ok(entries) = std::fs::read_dir(dir) else {
        return (found, bad);
    };
    let mut dirs: Vec<PathBuf> = entries
        .filter_map(|e| e.ok().map(|e| e.path()))
        .filter(|p| p.is_dir())
        .collect();
    dirs.sort();
    for d in dirs {
        let label = d
            .file_name()
            .map(|n| n.to_string_lossy().into_owned())
            .unwrap_or_default();
        let manifest = std::fs::read_to_string(d.join("plugin.json"))
            .map_err(|e| e.to_string())
            .and_then(|t| serde_json::from_str::<Manifest>(&t).map_err(|e| e.to_string()));
        match manifest {
            Ok(m) => {
                let script = d.join(&m.script);
                if script.is_file() {
                    found.push(Plugin {
                        name: m.name,
                        description: m.description,
                        enabled: !d.join("disabled").exists(),
                        dir: d,
                        script,
                    });
                } else {
                    bad.push(format!("{label}: no script {}", m.script));
                }
            }
            Err(e) => bad.push(format!("{label}: plugin.json: {e}")),
        }
    }
    (found, bad)
}

/// Switches a plugin on or off (the `disabled` file in its folder).
pub fn set_enabled(p: &Plugin, on: bool) -> Result<(), String> {
    let flag = p.dir.join("disabled");
    if on {
        if flag.exists() {
            std::fs::remove_file(flag).map_err(|e| e.to_string())?;
        }
        Ok(())
    } else {
        std::fs::write(flag, b"").map_err(|e| e.to_string())
    }
}

/// The Python to run plugins with: `NURBIX_PYTHON`, else the first of `python3` and `python`
/// that answers `--version`.
pub fn python() -> Option<String> {
    if let Some(p) = std::env::var_os("NURBIX_PYTHON").filter(|p| !p.is_empty()) {
        return Some(p.to_string_lossy().into_owned());
    }
    ["python3", "python"]
        .into_iter()
        .find(|p| {
            std::process::Command::new(p)
                .arg("--version")
                .output()
                .is_ok_and(|o| o.status.success())
        })
        .map(str::to_string)
}

/// What a run left: the files to import, what the script printed, whether it succeeded, and
/// its folder (to delete once the files are imported: it holds a copy of the model).
#[derive(Clone, Debug, Default)]
pub struct Run {
    pub outputs: Vec<PathBuf>,
    pub log: String,
    pub ok: bool,
    pub work: PathBuf,
}

/// Runs `plugin` in the folder `work` (made if needed) with `input` (the model, may be empty)
/// as `input.step`.
pub fn run(plugin: &Plugin, work: &Path, input: &str, python: &str) -> Result<Run, String> {
    let out = work.join("output");
    std::fs::create_dir_all(&out).map_err(|e| e.to_string())?;
    let input_path = work.join("input.step");
    std::fs::write(&input_path, input).map_err(|e| e.to_string())?;
    // what it prints goes to files, not pipes: a script printing more than a pipe holds would
    // otherwise wait for a reader until it is stopped
    let (out_log, err_log) = (work.join("stdout.txt"), work.join("stderr.txt"));
    let file = |p: &Path| std::fs::File::create(p).map_err(|e| e.to_string());
    let mut child = std::process::Command::new(python)
        .arg(&plugin.script)
        .current_dir(work)
        .env("NURBIX_INPUT", &input_path)
        .env("NURBIX_OUTPUT", &out)
        .stdout(file(&out_log)?)
        .stderr(file(&err_log)?)
        .spawn()
        .map_err(|e| format!("could not start {python}: {e}"))?;
    let start = Instant::now();
    let status = loop {
        if let Some(s) = child.try_wait().map_err(|e| e.to_string())? {
            break Some(s);
        }
        if start.elapsed() > TIMEOUT {
            let _ = child.kill();
            break None;
        }
        std::thread::sleep(Duration::from_millis(20));
    };
    let _ = child.wait();
    let read =
        |p: &Path| String::from_utf8_lossy(&std::fs::read(p).unwrap_or_default()).into_owned();
    let mut log = read(&out_log);
    log.push_str(&read(&err_log));
    let ok = status.is_some_and(|s| s.success());
    if status.is_none() {
        log.push_str(&format!("\nstopped after {} s", TIMEOUT.as_secs()));
    }
    let mut outputs: Vec<PathBuf> = std::fs::read_dir(&out)
        .map_err(|e| e.to_string())?
        .filter_map(|e| e.ok().map(|e| e.path()))
        .filter(|p| {
            p.extension().is_some_and(|e| {
                let e = e.to_string_lossy().to_ascii_lowercase();
                ["step", "stp", "igs", "iges", "sat", "stl", "obj", "3mf"].contains(&e.as_str())
            })
        })
        .collect();
    outputs.sort();
    Ok(Run {
        outputs: if ok { outputs } else { Vec::new() },
        log,
        ok,
        work: work.to_path_buf(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn scratch(name: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("nurbix-plugins-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).unwrap();
        d
    }

    fn plugin(dir: &Path, folder: &str, manifest: &str, script: Option<&str>) {
        let d = dir.join(folder);
        std::fs::create_dir_all(&d).unwrap();
        std::fs::write(d.join("plugin.json"), manifest).unwrap();
        if let Some(s) = script {
            std::fs::write(d.join("main.py"), s).unwrap();
        }
    }

    #[test]
    fn plugins_are_found_switched_and_their_faults_told() {
        let dir = scratch("find");
        plugin(
            &dir,
            "a-good",
            r#"{"name": "Good", "description": "d", "script": "main.py"}"#,
            Some("print(1)"),
        );
        plugin(
            &dir,
            "b-noscript",
            r#"{"name": "No script", "script": "main.py"}"#,
            None,
        );
        plugin(&dir, "c-broken", "{not json", None);
        let (found, bad) = discover(&dir);
        assert_eq!(found.len(), 1);
        assert_eq!((found[0].name.as_str(), found[0].enabled), ("Good", true));
        assert_eq!(bad.len(), 2, "{bad:?}");
        assert!(bad[0].starts_with("b-noscript: no script"));
        assert!(bad[1].starts_with("c-broken: plugin.json"));
        set_enabled(&found[0], false).unwrap();
        assert!(!discover(&dir).0[0].enabled);
        set_enabled(&found[0], true).unwrap();
        assert!(discover(&dir).0[0].enabled);
        assert!(discover(&dir.join("none")).0.is_empty());
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn a_plugin_reads_the_model_and_its_output_is_imported() {
        let Some(py) = python() else {
            eprintln!("no Python here: plugin run not tried");
            return;
        };
        let dir = scratch("run");
        // reads the input's size, writes a tetrahedron as STL, and a stray text file
        let script = r#"
import os
data = open(os.environ["NURBIX_INPUT"]).read()
print("input", len(data))
out = os.environ["NURBIX_OUTPUT"]
p = [(0,0,0), (10,0,0), (0,10,0), (0,0,10)]
faces = [(0,2,1), (0,1,3), (1,2,3), (0,3,2)]
with open(os.path.join(out, "tetra.stl"), "w") as f:
    f.write("solid t\n")
    for a, b, c in faces:
        f.write("facet normal 0 0 0\nouter loop\n")
        for i in (a, b, c):
            f.write("vertex %g %g %g\n" % p[i])
        f.write("endloop\nendfacet\n")
    f.write("endsolid t\n")
open(os.path.join(out, "notes.txt"), "w").write("not a model")
"#;
        plugin(
            &dir.join("plugins"),
            "tetra",
            r#"{"name": "Tetra", "script": "main.py"}"#,
            Some(script),
        );
        let (found, _) = discover(&dir.join("plugins"));
        let r = run(&found[0], &dir.join("work"), "ISO-10303-21;", &py).unwrap();
        assert!(r.ok, "{}", r.log);
        assert!(r.log.contains("input 13"), "{}", r.log);
        assert_eq!(r.outputs.len(), 1);
        let imported = crate::files::import_file(&r.outputs[0]).unwrap();
        assert_eq!(imported.bodies.len(), 1);
        // a script printing far more than a pipe holds still finishes at once
        std::fs::write(
            found[0].script.clone(),
            "print('x' * 200_000)\nprint('done')",
        )
        .unwrap();
        let t = std::time::Instant::now();
        let r = run(&found[0], &dir.join("work3"), "", &py).unwrap();
        assert!(r.ok && r.log.len() > 200_000 && r.log.contains("done"));
        assert!(t.elapsed() < TIMEOUT / 4, "{:?}", t.elapsed());
        // a failing script imports nothing and says why
        std::fs::write(found[0].script.clone(), "raise SystemExit('nope')").unwrap();
        let r = run(&found[0], &dir.join("work2"), "", &py).unwrap();
        assert!(
            !r.ok && r.outputs.is_empty() && r.log.contains("nope"),
            "{}",
            r.log
        );
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
