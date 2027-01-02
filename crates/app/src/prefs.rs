//! The user's preferences, kept between runs in `nurbix/prefs.json` under the configuration
//! folder: the language, the theme, the accent colour, the interface's scale, the recent files.
//! Each is a key of one JSON object; writing one keeps the others.

use std::path::{Path, PathBuf};
use std::sync::Mutex;

/// The preferences file.
pub fn path() -> Option<PathBuf> {
    // (the tests leave those of the person at this computer alone)
    if cfg!(test) {
        let own = format!("nurbix-prefs-{}", std::process::id());
        return Some(std::env::temp_dir().join(own).join("prefs.json"));
    }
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

fn read_in(file: &Path) -> serde_json::Value {
    std::fs::read_to_string(file)
        .ok()
        .and_then(|t| serde_json::from_str::<serde_json::Value>(&t).ok())
        .filter(|v| v.is_object())
        .unwrap_or_else(|| serde_json::json!({}))
}

fn set_in(file: &Path, key: &str, value: serde_json::Value) {
    // (one after the other, and the file always whole: what two write at once both stays)
    static WRITING: Mutex<()> = Mutex::new(());
    let _one = WRITING.lock().unwrap_or_else(|e| e.into_inner());
    let mut v = read_in(file);
    v[key] = value;
    if let Some(dir) = file.parent() {
        let _ = std::fs::create_dir_all(dir);
    }
    if let Ok(text) = serde_json::to_string_pretty(&v) {
        let _ = crate::autosave::write_whole(file, &text);
    }
}

/// The value kept under `key`.
pub fn get(key: &str) -> Option<serde_json::Value> {
    read_in(&path()?).get(key).cloned()
}

/// Keep `value` under `key` (the other keys stay).
pub fn set(key: &str, value: serde_json::Value) {
    if let Some(file) = path() {
        set_in(&file, key, value);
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
pub fn add_recent(p: &Path) {
    let list = led_by(recent(), p);
    set(
        "recent",
        serde_json::Value::Array(
            list.iter()
                .map(|q| serde_json::Value::String(q.display().to_string()))
                .collect(),
        ),
    );
}

fn led_by(mut list: Vec<PathBuf>, p: &Path) -> Vec<PathBuf> {
    list.retain(|q| q != p);
    list.insert(0, p.to_path_buf());
    list.truncate(10);
    list
}

#[cfg(test)]
mod tests {
    use super::*;

    /// (a file of its own: the other tests write the one they share meanwhile)
    fn file(name: &str) -> PathBuf {
        let own = format!("nurbix-prefs-{}-{name}", std::process::id());
        std::env::temp_dir().join(own).join("prefs.json")
    }

    #[test]
    fn values_are_kept_side_by_side_whoever_writes_them() {
        let file = file("side");
        set_in(&file, "theme", serde_json::json!("light"));
        std::thread::scope(|s| {
            for k in 0..8 {
                let file = &file;
                s.spawn(move || {
                    for n in 0..20 {
                        set_in(file, &format!("value {k}"), serde_json::json!(n));
                        // (never found half written)
                        assert_eq!(read_in(file)["theme"], "light");
                    }
                });
            }
        });
        let all = read_in(&file);
        for k in 0..8 {
            assert_eq!(all[format!("value {k}")], 19);
        }
        std::fs::remove_dir_all(file.parent().unwrap()).ok();
    }

    #[test]
    fn recent_files_lead_with_the_latest() {
        let mut list = Vec::new();
        for name in ["a.nbx", "b.nbx", "a.nbx"] {
            list = led_by(list, Path::new(name));
        }
        assert_eq!(list, ["a.nbx", "b.nbx"].map(PathBuf::from));
        for k in 0..20 {
            list = led_by(list, Path::new(&format!("{k}.nbx")));
        }
        assert_eq!((list.len(), &list[0]), (10, &PathBuf::from("19.nbx")));
    }
}
