//! The session log and crash reports, kept beside the preferences in `nurbix/logs`:
//!
//! - `nurbix.log`: this session's log (the program's messages, other libraries' warnings, the
//!   version, system and graphics adapter); the previous session's is `nurbix.prev.log`.
//! - `crash-<date>-<time>.txt`: written when the program fails (a panic): what failed and
//!   where, the version and system, and the log's last lines. On the main thread of the window
//!   a message box says where it is (on Linux when `zenity` is there); the next start shows it
//!   in the program too, until seen. Nothing is sent anywhere.

use std::collections::VecDeque;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::{Mutex, OnceLock};

/// Lines of the log a crash report carries.
const RECENT: usize = 200;

/// The folder of the logs and crash reports.
pub fn dir() -> Option<PathBuf> {
    Some(crate::prefs::path()?.parent()?.join("logs"))
}

/// `secs` since 1970 as `YYYY-MM-DD HH:MM:SS` (UTC).
fn stamp(secs: u64) -> String {
    let days = (secs / 86_400) as i64;
    let rem = secs % 86_400;
    // days to a civil date (H. Hinnant's algorithm)
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let y = yoe + era * 400 + i64::from(m <= 2);
    format!(
        "{y:04}-{m:02}-{d:02} {:02}:{:02}:{:02}",
        rem / 3600,
        rem % 3600 / 60,
        rem % 60
    )
}

fn now() -> u64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0, |d| d.as_secs())
}

/// The version and system, for the log's head and crash reports.
pub fn about_system() -> String {
    format!(
        "Nurbix {} on {} {} ({})",
        crate::cli::version(),
        std::env::consts::OS,
        std::env::consts::ARCH,
        std::env::consts::FAMILY
    )
}

struct FileLog {
    file: Mutex<Option<std::fs::File>>,
    recent: Mutex<VecDeque<String>>,
}

static LOG: OnceLock<FileLog> = OnceLock::new();

impl log::Log for FileLog {
    fn enabled(&self, m: &log::Metadata) -> bool {
        // the program's own messages from Info, the libraries' (graphics, windowing) warnings
        if m.target().starts_with("nurbix") {
            m.level() <= log::Level::Info
        } else {
            m.level() <= log::Level::Warn
        }
    }

    fn log(&self, r: &log::Record) {
        if !self.enabled(r.metadata()) {
            return;
        }
        let line = format!(
            "{} {:5} {}: {}",
            stamp(now()),
            r.level(),
            r.target(),
            r.args()
        );
        if let Ok(mut f) = self.file.lock() {
            if let Some(f) = f.as_mut() {
                // (written at once: a crash right after must find it in the file)
                let _ = writeln!(f, "{line}");
            }
        }
        if let Ok(mut q) = self.recent.lock() {
            if q.len() == RECENT {
                q.pop_front();
            }
            q.push_back(line);
        }
    }

    fn flush(&self) {
        if let Ok(mut f) = self.file.lock() {
            if let Some(f) = f.as_mut() {
                let _ = f.flush();
            }
        }
    }
}

/// The log's last lines.
fn recent_lines() -> Vec<String> {
    LOG.get()
        .and_then(|l| l.recent.lock().ok().map(|q| q.iter().cloned().collect()))
        .unwrap_or_default()
}

/// The text of a crash report.
pub fn report_text(what: &str, place: &str, thread: &str, recent: &[String]) -> String {
    let mut s = String::new();
    s.push_str("Nurbix crash report\n");
    s.push_str(&format!("time (UTC): {}\n", stamp(now())));
    s.push_str(&format!("{}\n", about_system()));
    s.push_str(&format!("thread: {thread}\n"));
    s.push_str(&format!("at: {place}\n"));
    s.push_str(&format!("error: {what}\n"));
    s.push_str("\nlast lines of the log:\n");
    for l in recent {
        s.push_str(l);
        s.push('\n');
    }
    s
}

/// Writes a crash report into `dir`; its path.
pub fn write_report(dir: &Path, text: &str) -> Option<PathBuf> {
    std::fs::create_dir_all(dir).ok()?;
    let name = format!("crash-{}.txt", stamp(now()).replace([' ', ':'], "-"));
    let path = dir.join(name);
    std::fs::write(&path, text).ok()?;
    Some(path)
}

/// The latest crash report in `dir` newer (by name, which sorts by time) than `seen`.
pub fn latest_report(dir: &Path, seen: Option<&str>) -> Option<PathBuf> {
    let mut names: Vec<String> = std::fs::read_dir(dir)
        .ok()?
        .flatten()
        .filter_map(|e| e.file_name().into_string().ok())
        .filter(|n| n.starts_with("crash-") && n.ends_with(".txt"))
        .collect();
    names.sort();
    let last = names.pop()?;
    (seen.is_none_or(|s| last.as_str() > s)).then(|| dir.join(last))
}

/// The crash report the user has not been told of at a start yet.
pub fn unseen_report() -> Option<PathBuf> {
    let seen = crate::prefs::get("crash_seen");
    latest_report(&dir()?, seen.as_ref().and_then(|v| v.as_str()))
}

/// The user was told of `report`.
pub fn mark_seen(report: &Path) {
    if let Some(n) = report.file_name().and_then(|n| n.to_str()) {
        crate::prefs::set("crash_seen", serde_json::json!(n));
    }
}

/// Show the folder holding `path` in the system's file manager.
pub fn reveal(path: &Path) {
    let folder = path.parent().unwrap_or(path);
    let program = if cfg!(windows) {
        "explorer"
    } else if cfg!(target_os = "macos") {
        "open"
    } else {
        "xdg-open"
    };
    let _ = std::process::Command::new(program)
        .arg(folder)
        .stdin(std::process::Stdio::null())
        .stdout(std::process::Stdio::null())
        .stderr(std::process::Stdio::null())
        .spawn();
}

/// Starts the session log and the crash handler; `window` when the program opens its window
/// (a failure on its main thread then gets a message box).
pub fn init(window: bool) {
    let file = dir().and_then(|d| {
        std::fs::create_dir_all(&d).ok()?;
        let log = d.join("nurbix.log");
        let _ = std::fs::rename(&log, d.join("nurbix.prev.log"));
        std::fs::File::create(log).ok()
    });
    let logger = LOG.get_or_init(|| FileLog {
        file: Mutex::new(file),
        recent: Mutex::new(VecDeque::with_capacity(RECENT)),
    });
    if log::set_logger(logger).is_ok() {
        log::set_max_level(log::LevelFilter::Info);
    }
    log::info!("{}", about_system());

    let default = std::panic::take_hook();
    std::panic::set_hook(Box::new(move |info| {
        default(info);
        let what = info
            .payload()
            .downcast_ref::<&str>()
            .map(|s| s.to_string())
            .or_else(|| info.payload().downcast_ref::<String>().cloned())
            .unwrap_or_else(|| "(no message)".into());
        let place = info
            .location()
            .map_or_else(|| "?".into(), |l| format!("{}:{}", l.file(), l.line()));
        let thread = std::thread::current();
        let thread_name = thread.name().unwrap_or("unnamed").to_string();
        log::error!("panic on thread {thread_name} at {place}: {what}");
        let text = report_text(&what, &place, &thread_name, &recent_lines());
        let path = dir().and_then(|d| write_report(&d, &text));
        // the window's own thread failing ends the program: say so, and where the report is
        if window && thread_name == "main" {
            let where_ = path
                .as_ref()
                .map_or_else(String::new, |p| p.display().to_string());
            let _ = rfd::MessageDialog::new()
                .set_level(rfd::MessageLevel::Error)
                .set_title("Nurbix")
                .set_description(crate::i18n::tf!(
                    "Nurbix met an error and has to close. Unsaved work is offered back at the next start. The report is in:\n{}\nSend this file to report the problem.",
                    where_
                ))
                .set_buttons(rfd::MessageButtons::Ok)
                .show();
        }
    }));
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dates_are_written_in_utc() {
        assert_eq!(stamp(0), "1970-01-01 00:00:00");
        assert_eq!(stamp(951_782_400), "2000-02-29 00:00:00");
        assert_eq!(stamp(1_795_653_296), "2026-11-26 00:34:56");
    }

    #[test]
    fn a_report_says_what_failed_where_and_is_found_until_seen() {
        let text = report_text(
            "index out of bounds",
            "crates/brep/src/tess.rs:42",
            "main",
            &["line one".into(), "line two".into()],
        );
        for want in [
            "index out of bounds",
            "crates/brep/src/tess.rs:42",
            "thread: main",
            "line two",
            env!("CARGO_PKG_VERSION"),
        ] {
            assert!(text.contains(want), "{want}");
        }
        let dir = std::env::temp_dir().join(format!("nurbix-crash-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        assert_eq!(latest_report(&dir, None), None);
        let path = write_report(&dir, &text).expect("written");
        assert_eq!(std::fs::read_to_string(&path).unwrap(), text);
        let name = path.file_name().unwrap().to_str().unwrap().to_string();
        assert!(name.starts_with("crash-") && !name.contains(' ') && !name.contains(':'));
        assert_eq!(latest_report(&dir, None), Some(path.clone()));
        assert_eq!(latest_report(&dir, Some(&name)), None);
        assert_eq!(latest_report(&dir, Some("crash-1999")), Some(path));
        std::fs::remove_dir_all(&dir).ok();
    }
}
