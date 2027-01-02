//! Autosave and recovery. While the project has unsaved changes it is written, every couple of
//! minutes, to `nurbix/autosave/` in the configuration folder: one file per running Nurbix,
//! beside a lock file that Nurbix holds for as long as it runs. Saving the project removes
//! the file; quitting with unsaved changes leaves it (written once more), and so does a crash.
//! At start, a file whose lock nobody holds is offered back.
//!
//! `NURBIX_AUTOSAVE_DIR` puts the files elsewhere; `NURBIX_AUTOSAVE=0` turns autosave off and
//! `NURBIX_AUTOSAVE=1` on also for screenshots and demos (where it is off otherwise);
//! `NURBIX_AUTOSAVE_SECS` sets the interval (120 s by default); `NURBIX_RECOVER=first` takes the
//! newest leftover back without asking (for checks).

use std::fs::{self, File};
use std::io;
use std::path::{Path, PathBuf};
use std::time::Duration;

/// Where the autosaved projects are kept.
pub fn folder() -> Option<PathBuf> {
    if let Some(d) = std::env::var_os("NURBIX_AUTOSAVE_DIR").filter(|d| !d.is_empty()) {
        return Some(PathBuf::from(d));
    }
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
    Some(base.join("nurbix").join("autosave"))
}

/// Whether autosave is on (`NURBIX_AUTOSAVE=0` turns it off).
pub fn enabled() -> bool {
    std::env::var("NURBIX_AUTOSAVE").map_or(true, |v| v.trim() != "0")
}

/// Whether autosave was asked for even where it is off by default (screenshots, demos):
/// `NURBIX_AUTOSAVE=1`.
pub fn forced() -> bool {
    std::env::var("NURBIX_AUTOSAVE").is_ok_and(|v| v.trim() == "1")
}

/// How long unsaved changes wait before they are written.
pub fn interval() -> Duration {
    let secs = std::env::var("NURBIX_AUTOSAVE_SECS")
        .ok()
        .and_then(|v| v.trim().parse::<u64>().ok())
        .unwrap_or(120)
        .max(1);
    Duration::from_secs(secs)
}

fn now() -> u64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0, |d| d.as_secs())
}

/// Writes `text` to `path` through a file beside it, so a crash or a power cut mid-write
/// leaves the old file whole.
pub fn write_whole(path: &Path, text: &str) -> io::Result<()> {
    use std::io::Write;
    // (a link is written through, not replaced by a file)
    let path = &fs::canonicalize(path).unwrap_or_else(|_| path.to_path_buf());
    let mut name = path.file_name().unwrap_or_default().to_os_string();
    name.push(format!(".{}.tmp", std::process::id()));
    let tmp = path.with_file_name(name);
    let written = (|| {
        let mut f = fs::File::create(&tmp)?;
        f.write_all(text.as_bytes())?;
        f.sync_all()?;
        if let Ok(old) = fs::metadata(path) {
            let _ = fs::set_permissions(&tmp, old.permissions());
        }
        drop(f);
        fs::rename(&tmp, path)
    })();
    match written {
        // a folder that takes no new files still lets the file itself be written
        Err(e) if e.kind() == io::ErrorKind::PermissionDenied => {
            let _ = fs::remove_file(&tmp);
            fs::write(path, text)
        }
        Err(e) => {
            let _ = fs::remove_file(&tmp);
            Err(e)
        }
        Ok(()) => Ok(()),
    }
}

/// What an autosave says about itself.
#[derive(Clone, Debug, PartialEq)]
pub struct Meta {
    /// The project file the work belongs to (none: never saved).
    pub original: Option<PathBuf>,
    /// When it was written (seconds since 1970, UTC).
    pub time: u64,
    pub bodies: usize,
}

impl Meta {
    fn to_json(&self) -> String {
        serde_json::json!({
            "original": self.original.as_ref().map(|p| p.to_string_lossy().into_owned()),
            "time": self.time,
            "bodies": self.bodies,
        })
        .to_string()
    }

    fn from_json(text: &str) -> Option<Meta> {
        let v: serde_json::Value = serde_json::from_str(text).ok()?;
        Some(Meta {
            original: v
                .get("original")
                .and_then(|o| o.as_str())
                .map(PathBuf::from),
            time: v.get("time")?.as_u64()?,
            bodies: v.get("bodies").and_then(|b| b.as_u64()).unwrap_or(0) as usize,
        })
    }
}

/// The autosave of this running Nurbix.
pub struct Session {
    project: PathBuf,
    meta: PathBuf,
    lock_path: PathBuf,
    /// Held while Nurbix runs: its lock tells other starts this autosave is alive.
    _lock: File,
}

impl Session {
    /// A new autosave in `dir`, its lock taken.
    pub fn start(dir: &Path) -> io::Result<Session> {
        fs::create_dir_all(dir)?;
        let nanos = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_or(0, |d| d.subsec_nanos());
        let id = format!("{}-{}-{nanos}", std::process::id(), now());
        let lock_path = dir.join(format!("{id}.lock"));
        let lock = File::create(&lock_path)?;
        lock.try_lock().map_err(io::Error::other)?;
        Ok(Session {
            project: dir.join(format!("{id}.nbx")),
            meta: dir.join(format!("{id}.json")),
            lock_path,
            _lock: lock,
        })
    }

    /// Writes the project `text` (the project file's text) and what it belongs to.
    pub fn write(&self, text: &str, meta: &Meta) -> io::Result<()> {
        self.writer().write(text, meta)
    }

    /// The work was saved: nothing to recover.
    pub fn clear(&self) {
        let _ = fs::remove_file(&self.project);
        let _ = fs::remove_file(&self.meta);
    }

    /// Nurbix ends: the lock goes; the autosave stays when `keep` (unsaved work).
    pub fn end(self, keep: bool) {
        if !keep {
            self.clear();
        }
        let lock_path = self.lock_path.clone();
        drop(self);
        let _ = fs::remove_file(lock_path);
    }

    /// The file it keeps locked as long as this Nurbix runs: its name alone in the usual
    /// folder, as it is told to others.
    pub fn lock_name(&self) -> String {
        let usual = self.lock_path.parent() == folder().as_deref();
        let name = self.lock_path.file_name().filter(|_| usual);
        let name = name.unwrap_or(self.lock_path.as_os_str());
        name.to_string_lossy().into_owned()
    }

    /// A job that writes `text` off the interface thread.
    pub fn writer(&self) -> Writer {
        Writer {
            project: self.project.clone(),
            meta: self.meta.clone(),
        }
    }
}

/// Where a background write goes (see [`Session::writer`]).
pub struct Writer {
    project: PathBuf,
    meta: PathBuf,
}

impl Writer {
    pub fn write(&self, text: &str, meta: &Meta) -> io::Result<()> {
        write_whole(&self.project, text)?;
        write_whole(&self.meta, &meta.to_json())
    }
}

/// Unsaved work of a Nurbix that is no longer running.
#[derive(Clone, Debug)]
pub struct Leftover {
    pub project: PathBuf,
    pub meta: Meta,
    files: [PathBuf; 3],
}

impl Leftover {
    /// The project's text.
    pub fn text(&self) -> io::Result<String> {
        fs::read_to_string(&self.project)
    }

    /// Removes it.
    pub fn discard(&self) {
        for f in &self.files {
            let _ = fs::remove_file(f);
        }
    }
}

/// Whether the Nurbix that holds `lock` is running (a lock file that is gone or free: not).
fn held(lock: &Path) -> bool {
    match File::options().write(true).open(lock) {
        Ok(f) => f.try_lock().is_err(),
        Err(_) => false,
    }
}

/// The autosaves in `dir` whose Nurbix no longer runs (their lock is gone or free), newest
/// first. Locks and descriptions left without a project are removed.
pub fn leftovers(dir: &Path) -> Vec<Leftover> {
    let Ok(entries) = fs::read_dir(dir) else {
        return Vec::new();
    };
    let mut out = Vec::new();
    for e in entries.flatten() {
        let path = e.path();
        let ext = path.extension().and_then(|x| x.to_str()).unwrap_or("");
        let (project, meta_path, lock_path) = (
            path.with_extension("nbx"),
            path.with_extension("json"),
            path.with_extension("lock"),
        );
        match ext {
            "nbx" => {}
            // a lock or description without its project: tidied away once its Nurbix is gone
            "lock" | "json" if !project.exists() => {
                if !held(&lock_path) {
                    let _ = fs::remove_file(&path);
                }
                continue;
            }
            _ => continue,
        }
        if held(&lock_path) {
            continue;
        }
        match fs::read_to_string(&meta_path)
            .ok()
            .and_then(|t| Meta::from_json(&t))
        {
            Some(meta) => out.push(Leftover {
                project: project.clone(),
                meta,
                files: [project, meta_path, lock_path],
            }),
            None => {
                for f in [&project, &meta_path, &lock_path] {
                    let _ = fs::remove_file(f);
                }
            }
        }
    }
    out.sort_by_key(|l| std::cmp::Reverse(l.meta.time));
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn scratch(name: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("nurbix-autosave-{name}-{}", std::process::id()));
        let _ = fs::remove_dir_all(&d);
        d
    }

    #[test]
    fn a_running_session_is_not_offered_and_an_ended_one_is() {
        let dir = scratch("alive");
        let s = Session::start(&dir).unwrap();
        let meta = Meta {
            original: Some(PathBuf::from("/work/bracket.nbx")),
            time: 1_700_000_000,
            bodies: 3,
        };
        s.write("{\"bodies\":[]}", &meta).unwrap();
        // its lock is held: another start leaves it alone
        assert!(leftovers(&dir).is_empty());
        // quitting with unsaved work keeps it; nobody holds the lock now
        s.end(true);
        let found = leftovers(&dir);
        assert_eq!(found.len(), 1);
        assert_eq!(found[0].meta, meta);
        assert_eq!(found[0].text().unwrap(), "{\"bodies\":[]}");
        found[0].discard();
        assert!(leftovers(&dir).is_empty());
        assert_eq!(fs::read_dir(&dir).unwrap().count(), 0);
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn saved_or_cleanly_ended_work_leaves_nothing() {
        let dir = scratch("clean");
        let s = Session::start(&dir).unwrap();
        let meta = Meta {
            original: None,
            time: 5,
            bodies: 0,
        };
        s.writer().write("x", &meta).unwrap();
        s.clear();
        s.write("y", &meta).unwrap();
        s.end(false);
        assert!(leftovers(&dir).is_empty());
        assert_eq!(fs::read_dir(&dir).unwrap().count(), 0);
        // a lock left without its project is tidied away
        fs::write(dir.join("1-2-3.lock"), "").unwrap();
        assert!(leftovers(&dir).is_empty());
        assert_eq!(fs::read_dir(&dir).unwrap().count(), 0);
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn newest_work_comes_first_and_an_unsaved_project_has_no_file() {
        let dir = scratch("order");
        for t in [10, 30, 20] {
            let s = Session::start(&dir).unwrap();
            let meta = Meta {
                original: None,
                time: t,
                bodies: 1,
            };
            s.write("p", &meta).unwrap();
            s.end(true);
        }
        let times: Vec<u64> = leftovers(&dir).iter().map(|l| l.meta.time).collect();
        assert_eq!(times, [30, 20, 10]);
        assert!(leftovers(&dir).iter().all(|l| l.meta.original.is_none()));
        let _ = fs::remove_dir_all(&dir);
    }
}
