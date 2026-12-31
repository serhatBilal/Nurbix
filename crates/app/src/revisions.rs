//! Revisions of a project file: each a copy of the project with a note, kept in a folder
//! beside it (`model.revisions/` next to `model.nbx`, holding `r0001.nbx`, `r0002.nbx`, … and
//! `index.json`), listed, opened and compared with the model.

use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::path::{Path, PathBuf};

/// One revision of a project.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Revision {
    pub number: u32,
    /// When it was made (seconds since 1970, UTC).
    pub time: u64,
    pub note: String,
    pub bodies: usize,
}

/// The folder a project's revisions are kept in.
pub fn folder(project: &Path) -> PathBuf {
    project.with_extension("revisions")
}

fn file_of(project: &Path, number: u32) -> PathBuf {
    folder(project).join(format!("r{number:04}.nbx"))
}

/// The revisions of a project, oldest first (none when it has none yet).
pub fn list(project: &Path) -> Vec<Revision> {
    std::fs::read_to_string(folder(project).join("index.json"))
        .ok()
        .and_then(|t| serde_json::from_str(&t).ok())
        .unwrap_or_default()
}

/// Keeps `text` (the project as saved) as the next revision with `note`.
pub fn add(project: &Path, text: &str, note: &str, time: u64) -> Result<Revision, String> {
    let bodies = serde_json::from_str::<Value>(text)
        .map_err(|e| e.to_string())?
        .get("bodies")
        .and_then(|b| b.as_array().map(|a| a.len()))
        .ok_or("not a Nurbix project")?;
    let mut all = list(project);
    let rev = Revision {
        number: all.iter().map(|r| r.number).max().unwrap_or(0) + 1,
        time,
        note: note.trim().to_string(),
        bodies,
    };
    std::fs::create_dir_all(folder(project)).map_err(|e| e.to_string())?;
    std::fs::write(file_of(project, rev.number), text).map_err(|e| e.to_string())?;
    all.push(rev.clone());
    let index = serde_json::to_string_pretty(&all).map_err(|e| e.to_string())?;
    std::fs::write(folder(project).join("index.json"), index).map_err(|e| e.to_string())?;
    Ok(rev)
}

/// The project text of revision `number`.
pub fn text_of(project: &Path, number: u32) -> Result<String, String> {
    std::fs::read_to_string(file_of(project, number)).map_err(|e| e.to_string())
}

/// Today's date (UTC), `2026-11-15`.
pub fn today() -> String {
    let now = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH);
    utc(now.map_or(0, |d| d.as_secs()))[..10].to_string()
}

/// `secs` since 1970 as a UTC date and time, `2026-11-15 10:55`.
pub fn utc(secs: u64) -> String {
    let (days, rem) = (secs / 86_400, secs % 86_400);
    // civil from days (H. Hinnant)
    let z = days as i64 + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let y = yoe + era * 400 + i64::from(m <= 2);
    format!(
        "{y:04}-{m:02}-{d:02} {:02}:{:02}",
        rem / 3600,
        rem % 3600 / 60
    )
}

/// What changed from the project `old` to `new`, a line each: bodies added, removed, renamed,
/// reshaped, moved, recoloured, mated or shown differently; parameters added, removed or
/// changed. Empty when nothing did.
pub fn compare(old: &str, new: &str) -> Result<Vec<String>, String> {
    let parse = |t: &str| serde_json::from_str::<Value>(t).map_err(|e| e.to_string());
    let (a, b) = (parse(old)?, parse(new)?);
    let bodies = |v: &Value| -> Vec<Value> {
        v.get("bodies")
            .and_then(|b| b.as_array().cloned())
            .unwrap_or_default()
    };
    let (ba, bb) = (bodies(&a), bodies(&b));
    let id = |v: &Value| v.get("id").and_then(Value::as_u64).unwrap_or(0);
    let name = |v: &Value| {
        v.get("name")
            .and_then(Value::as_str)
            .unwrap_or("?")
            .to_string()
    };
    let field = |v: &Value, k: &str| v.get(k).cloned().unwrap_or(Value::Null);
    let mut out = Vec::new();
    for x in &bb {
        match ba.iter().find(|y| id(y) == id(x)) {
            None => out.push(format!("added: {}", name(x))),
            Some(y) => {
                let mut what = Vec::new();
                if name(x) != name(y) {
                    what.push(format!("renamed from {}", name(y)));
                }
                if field(x, "geom") != field(y, "geom")
                    || field(x, "rolled_back") != field(y, "rolled_back")
                {
                    what.push("shape changed".to_string());
                }
                if ["pos", "rot", "xf"]
                    .iter()
                    .any(|k| field(x, k) != field(y, k))
                {
                    what.push("moved".to_string());
                }
                if field(x, "color") != field(y, "color")
                    || field(x, "density") != field(y, "density")
                {
                    what.push("colour or density changed".to_string());
                }
                if field(x, "mates") != field(y, "mates") || field(x, "mate") != field(y, "mate") {
                    what.push("mates changed".to_string());
                }
                if field(x, "visible") != field(y, "visible") {
                    what.push("shown or hidden".to_string());
                }
                if !what.is_empty() {
                    out.push(format!("{}: {}", name(x), what.join(", ")));
                }
            }
        }
    }
    for y in &ba {
        if !bb.iter().any(|x| id(x) == id(y)) {
            out.push(format!("removed: {}", name(y)));
        }
    }
    let params = |v: &Value| -> Vec<(String, String)> {
        v.get("parameters")
            .and_then(|p| serde_json::from_value(p.clone()).ok())
            .unwrap_or_default()
    };
    let (pa, pb) = (params(&a), params(&b));
    for (n, e) in &pb {
        match pa.iter().find(|p| &p.0 == n) {
            None => out.push(format!("parameter added: {n} = {e}")),
            Some((_, old)) if old != e => out.push(format!("parameter {n}: {old} → {e}")),
            _ => {}
        }
    }
    for (n, _) in &pa {
        if !pb.iter().any(|p| &p.0 == n) {
            out.push(format!("parameter removed: {n}"));
        }
    }
    for k in ["drawing", "references", "bindings"] {
        if field(&a, k) != field(&b, k) {
            out.push(format!("{k} changed"));
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn project(bodies: &[(u64, &str, f64, [f64; 3])], params: &[(&str, &str)]) -> String {
        let b: Vec<Value> = bodies
            .iter()
            .map(|(id, name, size, pos)| {
                serde_json::json!({
                    "id": id, "name": name, "geom": {"Box": {"sx": size, "sy": 1.0, "sz": 1.0}},
                    "pos": pos, "rot": [0.0, 0.0, 0.0], "color": [1.0, 1.0, 1.0], "visible": true
                })
            })
            .collect();
        serde_json::json!({"format": "nurbix", "version": 1, "bodies": b, "parameters": params})
            .to_string()
    }

    #[test]
    fn revisions_are_kept_beside_the_project_and_read_back() {
        let dir = std::env::temp_dir().join(format!("nurbix-rev-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let p = dir.join("frame.nbx");
        assert!(list(&p).is_empty());
        let one = project(&[(1, "Plate", 10.0, [0.0; 3])], &[]);
        let two = project(
            &[
                (1, "Plate", 10.0, [0.0; 3]),
                (2, "Pin", 2.0, [1.0, 0.0, 0.0]),
            ],
            &[],
        );
        let r1 = add(&p, &one, "  first  ", 1_763_204_100).unwrap();
        let r2 = add(&p, &two, "pin added", 1_763_204_160).unwrap();
        assert_eq!((r1.number, r2.number), (1, 2));
        assert_eq!((r1.bodies, r2.bodies), (1, 2));
        assert_eq!(r1.note, "first");
        assert_eq!(list(&p), vec![r1, r2]);
        assert!(folder(&p).ends_with("frame.revisions"));
        assert_eq!(text_of(&p, 1).unwrap(), one);
        assert!(text_of(&p, 9).is_err());
        assert!(add(&p, "not json", "x", 0).is_err());
        std::fs::remove_dir_all(&dir).unwrap();
        assert_eq!(utc(1_763_204_100), "2025-11-15 10:55");
        assert_eq!(utc(0), "1970-01-01 00:00");
    }

    #[test]
    fn comparing_names_what_changed_body_by_body() {
        let old = project(
            &[
                (1, "Plate", 10.0, [0.0; 3]),
                (2, "Pin", 2.0, [0.0; 3]),
                (3, "Nut", 1.0, [0.0; 3]),
            ],
            &[("w", "10"), ("h", "5")],
        );
        let new = project(
            &[
                (1, "Base plate", 12.0, [0.0; 3]),
                (2, "Pin", 2.0, [5.0, 0.0, 0.0]),
                (4, "Washer", 1.0, [0.0; 3]),
            ],
            &[("w", "12"), ("t", "2")],
        );
        let d = compare(&old, &new).unwrap();
        for want in [
            "Base plate: renamed from Plate, shape changed",
            "Pin: moved",
            "added: Washer",
            "removed: Nut",
            "parameter w: 10 → 12",
            "parameter added: t = 2",
            "parameter removed: h",
        ] {
            assert!(d.iter().any(|l| l == want), "{want} missing from {d:?}");
        }
        assert_eq!(d.len(), 7, "{d:?}");
        assert!(compare(&old, &old).unwrap().is_empty());
    }
}
