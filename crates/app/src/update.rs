//! Update notices: at most once a day, at start, Nurbix asks GitHub for its latest published
//! release and, when that is newer than the running version, says so (a chip on the ribbon
//! opening the release page). It only tells: nothing is downloaded or installed. The request
//! goes through the system's `curl` (Windows 10 and later, macOS and most Linux systems have
//! it; without it there is simply no notice), so no network library is linked. It can be
//! turned off in Settings; the licence (LICENSE, section 6) says what it sends.
//!
//! The answer is read on a background thread; the preferences are written on the interface's
//! thread only.

use std::sync::mpsc::{channel, Receiver};

/// GitHub's description of the latest published release (drafts and pre-releases are not).
const LATEST_API: &str = "https://api.github.com/repos/serhatBilal/Nurbix/releases/latest";

/// A release newer than the running program.
#[derive(Clone, Debug, PartialEq)]
pub struct Release {
    /// Its version, without the tag's `v` ("0.2.0").
    pub version: String,
    /// Its page on GitHub.
    pub url: String,
}

/// The numbers of a version ("v1.2.3-beta.1" → [1, 2, 3] and whether it is a pre-release).
fn numbers(v: &str) -> Option<([u64; 3], bool)> {
    let v = v.trim().trim_start_matches(['v', 'V']);
    let (core, pre) = match v.split_once(['-', '+']) {
        Some((c, rest)) => (c, !rest.is_empty() && v.as_bytes()[c.len()] == b'-'),
        None => (v, false),
    };
    let mut out = [0u64; 3];
    let parts: Vec<&str> = core.split('.').collect();
    if parts.is_empty() || parts.len() > 3 {
        return None;
    }
    for (k, p) in parts.iter().enumerate() {
        out[k] = p.parse().ok()?;
    }
    Some((out, pre))
}

/// Whether the release tagged `tag` is newer than the version `current`.
pub fn newer(current: &str, tag: &str) -> bool {
    match (numbers(current), numbers(tag)) {
        (Some((c, c_pre)), Some((t, t_pre))) => t > c || (t == c && c_pre && !t_pre),
        _ => false,
    }
}

/// The release GitHub's answer describes (none for a draft, a pre-release, or a page that
/// is not GitHub's).
pub fn parse(json: &str) -> Option<Release> {
    let v: serde_json::Value = serde_json::from_str(json).ok()?;
    if v["draft"].as_bool() == Some(true) || v["prerelease"].as_bool() == Some(true) {
        return None;
    }
    let tag = v["tag_name"].as_str()?;
    numbers(tag)?;
    let url = v["html_url"].as_str()?;
    // only a GitHub page is ever opened from the answer
    if !url.starts_with("https://github.com/") || url.chars().any(char::is_whitespace) {
        return None;
    }
    Some(Release {
        version: tag.trim().trim_start_matches(['v', 'V']).to_string(),
        url: url.to_string(),
    })
}

/// Whether update notices are on (they are unless turned off in Settings).
pub fn enabled() -> bool {
    crate::prefs::get("check_updates")
        .and_then(|v| v.as_bool())
        .unwrap_or(true)
}

pub fn set_enabled(on: bool) {
    crate::prefs::set("check_updates", serde_json::json!(on));
}

/// The days since 1970 (for "once a day").
fn today() -> u64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0, |d| d.as_secs() / 86_400)
}

/// The newer release found on an earlier day and not dismissed (shown without asking again).
pub fn known() -> Option<Release> {
    let v = crate::prefs::get("update_found")?;
    let r = Release {
        version: v["version"].as_str()?.to_string(),
        url: v["url"].as_str()?.to_string(),
    };
    let dismissed = crate::prefs::get("update_dismissed");
    (newer(env!("CARGO_PKG_VERSION"), &r.version)
        && r.url.starts_with("https://github.com/")
        && dismissed.as_ref().and_then(|d| d.as_str()) != Some(r.version.as_str()))
    .then_some(r)
}

/// Keep `r` so it is shown at the next starts too, until updated or dismissed.
pub fn remember(r: &Release) {
    crate::prefs::set(
        "update_found",
        serde_json::json!({"version": r.version, "url": r.url}),
    );
}

/// Stop showing `version`'s notice.
pub fn dismiss(version: &str) {
    crate::prefs::set("update_dismissed", serde_json::json!(version));
}

/// Ask GitHub on a background thread, unless notices are off or GitHub was asked today
/// (`now`: ask anyway, as About's button does). The receiver gets the newer release, or
/// `None` (no newer one, or no answer).
pub fn start(now: bool) -> Option<Receiver<Option<Release>>> {
    let day = today();
    if !now {
        if !enabled() {
            return None;
        }
        if crate::prefs::get("update_checked_day").and_then(|v| v.as_u64()) == Some(day) {
            return None;
        }
    }
    crate::prefs::set("update_checked_day", serde_json::json!(day));
    let (tx, rx) = channel();
    std::thread::spawn(move || {
        let found = fetch()
            .and_then(|json| parse(&json))
            .filter(|r| newer(env!("CARGO_PKG_VERSION"), &r.version));
        let _ = tx.send(found);
    });
    Some(rx)
}

/// GitHub's answer, through `curl`.
fn fetch() -> Option<String> {
    let mut cmd = std::process::Command::new("curl");
    cmd.args([
        "--fail",
        "--silent",
        "--location",
        "--max-time",
        "10",
        "--header",
        "Accept: application/vnd.github+json",
        "--user-agent",
        concat!("nurbix-update-check/", env!("CARGO_PKG_VERSION")),
        LATEST_API,
    ])
    .stdin(std::process::Stdio::null())
    .stderr(std::process::Stdio::null());
    no_console(&mut cmd);
    let out = cmd.output().ok()?;
    out.status
        .success()
        .then(|| String::from_utf8(out.stdout).ok())
        .flatten()
}

/// (On Windows a command started from the window would flash a console.)
#[cfg(windows)]
fn no_console(cmd: &mut std::process::Command) {
    use std::os::windows::process::CommandExt;
    const CREATE_NO_WINDOW: u32 = 0x0800_0000;
    cmd.creation_flags(CREATE_NO_WINDOW);
}

#[cfg(not(windows))]
fn no_console(_: &mut std::process::Command) {}

/// Open a release page in the system's browser (only a GitHub page).
pub fn open_page(url: &str) {
    if url.starts_with("https://github.com/") {
        crate::links::open(url);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn versions_are_compared_by_their_numbers() {
        assert!(newer("0.1.0", "v0.2.0"));
        assert!(newer("0.1.0", "0.1.1"));
        assert!(newer("0.9.9", "v1.0"));
        assert!(newer("0.1.0", "0.10.0"));
        assert!(!newer("0.2.0", "v0.2.0"));
        assert!(!newer("0.2.0", "v0.1.9"));
        // a pre-release of the running version's numbers is not newer, its release is
        assert!(!newer("0.2.0", "v0.2.0-beta.1"));
        assert!(newer("0.2.0-beta.1", "v0.2.0"));
        assert!(!newer("0.1.0", "nightly"));
        assert!(!newer("0.1.0", "v1.2.3.4"));
    }

    #[test]
    fn only_a_published_release_on_github_is_taken() {
        let answer = |tag: &str, url: &str, pre: bool| {
            serde_json::json!({"tag_name": tag, "html_url": url, "draft": false, "prerelease": pre})
                .to_string()
        };
        let url = "https://github.com/serhatBilal/Nurbix/releases/tag/v0.2.0";
        assert_eq!(
            parse(&answer("v0.2.0", url, false)),
            Some(Release {
                version: "0.2.0".into(),
                url: url.into()
            })
        );
        assert_eq!(parse(&answer("v0.2.0", url, true)), None);
        assert_eq!(
            parse(&answer("v0.2.0", "https://evil.example/x", false)),
            None
        );
        assert_eq!(
            parse(&answer("v0.2.0", "https://github.com/a b", false)),
            None
        );
        assert_eq!(parse(&answer("latest", url, false)), None);
        assert_eq!(parse("{\"message\": \"Not Found\"}"), None);
        assert_eq!(parse("not json"), None);
    }
}
