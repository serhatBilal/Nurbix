//! The user's preferences, kept between runs in `nurbix/prefs.json` under the configuration
//! folder: the language, the theme, the accent colour, the interface's scale, the recent files.
//! Each is a key of one JSON object; writing one keeps the others.

use std::path::PathBuf;

/// The preferences file.
pub fn path() -> Option<PathBuf> {
    // (a test or a second copy of the program can keep its own)
    if let Some(d) = std::env::var_os("NURBIX_PREFS").filter(|d| !d.is_empty()) {
        return Some(PathBuf::from(d));
    }
    let dir = if let Some(d) = std::env::var_os("XDG_CONFIG_HOME").filter(|d| !d.is_empty()) {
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
    Some(dir.join("nurbix").join("prefs.json"))
}

/// Another file kept beside the preferences.
pub fn beside(name: &str) -> Option<PathBuf> {
    let at = path()?.with_file_name(name);
    // (on a Mac the tools were under .config before: they stay where they are)
    if cfg!(target_os = "macos") && !at.exists() {
        let home = std::env::var_os("HOME").map(PathBuf::from);
        let old = home.map(|h| h.join(".config").join("nurbix").join(name));
        if let Some(old) = old.filter(|o| o.exists()) {
            return Some(old);
        }
    }
    Some(at)
}

fn read_all() -> serde_json::Value {
    path()
        .and_then(|p| std::fs::read_to_string(p).ok())
        .and_then(|t| serde_json::from_str::<serde_json::Value>(&t).ok())
        .filter(|v| v.is_object())
        .unwrap_or_else(|| serde_json::json!({}))
}

/// The value kept under `key`.
pub fn get(key: &str) -> Option<serde_json::Value> {
    read_all().get(key).cloned()
}

/// Keep `value` under `key` (the other keys stay).
pub fn set(key: &str, value: serde_json::Value) {
    let Some(path) = path() else { return };
    let mut v = read_all();
    v[key] = value;
    if let Some(dir) = path.parent() {
        let _ = std::fs::create_dir_all(dir);
    }
    if let Ok(text) = serde_json::to_string_pretty(&v) {
        let _ = std::fs::write(path, text);
    }
}

/// The files opened lately, the latest first.
pub fn recent() -> Vec<PathBuf> {
    get("recent")
        .and_then(|v| {
            v.as_array().map(|a| {
                a.iter()
                    .filter_map(|x| x.as_str().map(PathBuf::from))
                    .collect()
            })
        })
        .unwrap_or_default()
}

/// `p` put first among the recent files (at most ten kept).
pub fn add_recent(p: &std::path::Path) {
    let mut list = recent();
    list.retain(|q| q != p);
    list.insert(0, p.to_path_buf());
    list.truncate(10);
    set(
        "recent",
        serde_json::Value::Array(
            list.iter()
                .map(|q| serde_json::Value::String(q.display().to_string()))
                .collect(),
        ),
    );
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn values_are_kept_side_by_side_and_recent_files_lead_with_the_latest() {
        let dir = std::env::temp_dir().join(format!("nurbix-prefs-{}", std::process::id()));
        let file = dir.join("prefs.json");
        // (only this test sets it)
        std::env::set_var("NURBIX_PREFS", &file);
        set("theme", serde_json::json!("light"));
        set("scale", serde_json::json!(1.25));
        assert_eq!(get("theme"), Some(serde_json::json!("light")));
        assert_eq!(get("scale"), Some(serde_json::json!(1.25)));
        for name in ["a.nbx", "b.nbx", "a.nbx"] {
            add_recent(std::path::Path::new(name));
        }
        assert_eq!(
            recent(),
            vec![PathBuf::from("a.nbx"), PathBuf::from("b.nbx")]
        );
        std::env::remove_var("NURBIX_PREFS");
        std::fs::remove_dir_all(&dir).ok();
    }
}
