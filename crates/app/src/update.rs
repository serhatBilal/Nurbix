//! Update notices: at most once a day, at start, Nurbix asks GitHub for its published releases
//! and, when one is newer than the running version, says so (a chip on the ribbon opening the
//! release page). The channel follows what is installed: a release (0.2.0) is told only of
//! newer releases, a pre-release (0.2.0-beta.1) also of newer pre-releases (0.2.0-beta.2,
//! 0.2.0-rc.1). Merged changes reach no one until a release is tagged and published. It only tells: nothing is downloaded or installed. The request
//! goes through the system's `curl` (Windows 10 and later, macOS and most Linux systems have
//! it; without it there is simply no notice), so no network library is linked. It can be
//! turned off in Settings; the licence (LICENSE, section 6) says what it sends.
//!
//! The answer is read on a background thread; the preferences are written on the interface's
//! thread only.

use std::sync::mpsc::{channel, Receiver};

/// GitHub's list of the newest releases, pre-releases included (its "latest" leaves them out,
/// so a beta would never hear of the next beta); drafts are not shown to anyone signed out.
const RELEASES_API: &str = "https://api.github.com/repos/serhatBilal/Nurbix/releases?per_page=30";

/// A release newer than the running program.
#[derive(Clone, Debug, PartialEq)]
pub struct Release {
    /// Its version, without the tag's `v` ("0.2.0").
    pub version: String,
    /// Its page on GitHub.
    pub url: String,
}

/// One identifier of a pre-release ("beta", 2); numbers sort before words (semver 11.4).
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Ident {
    Num(u64),
    Word(String),
}

/// A version as Semantic Versioning orders it: the three numbers, then the pre-release
/// identifiers (none sorts after any: 1.0.0-rc.1 < 1.0.0); build metadata (+…) is ignored.
#[derive(Clone, Debug, PartialEq, Eq)]
struct Version {
    core: [u64; 3],
    pre: Vec<Ident>,
}

impl Ord for Version {
    fn cmp(&self, o: &Self) -> std::cmp::Ordering {
        self.core
            .cmp(&o.core)
            .then_with(|| match (self.pre.is_empty(), o.pre.is_empty()) {
                (true, true) => std::cmp::Ordering::Equal,
                (true, false) => std::cmp::Ordering::Greater,
                (false, true) => std::cmp::Ordering::Less,
                // identifier by identifier; a longer list wins when the shared ones are equal
                (false, false) => self.pre.cmp(&o.pre),
            })
    }
}

impl PartialOrd for Version {
    fn partial_cmp(&self, o: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(o))
    }
}

/// A version from a tag or the program's own ("v1.2.3-beta.1"); `None` for anything else.
fn version(v: &str) -> Option<Version> {
    let v = v.trim().trim_start_matches(['v', 'V']);
    let v = v.split_once('+').map_or(v, |(v, _)| v);
    let (core, pre) = match v.split_once('-') {
        Some((c, p)) => (c, Some(p)),
        None => (v, None),
    };
    let mut out = [0u64; 3];
    let parts: Vec<&str> = core.split('.').collect();
    if parts.len() > 3 {
        return None;
    }
    for (k, p) in parts.iter().enumerate() {
        out[k] = p.parse().ok()?;
    }
    let mut ids = Vec::new();
    if let Some(pre) = pre {
        for id in pre.split('.') {
            if id.is_empty() || !id.chars().all(|c| c.is_ascii_alphanumeric() || c == '-') {
                return None;
            }
            ids.push(match id.parse() {
                Ok(n) if id.chars().all(|c| c.is_ascii_digit()) => Ident::Num(n),
                _ => Ident::Word(id.to_string()),
            });
        }
    }
    Some(Version {
        core: out,
        pre: ids,
    })
}

/// Whether the release tagged `tag` is newer than the version `current`.
pub fn newer(current: &str, tag: &str) -> bool {
    match (version(current), version(tag)) {
        (Some(c), Some(t)) => t > c,
        _ => false,
    }
}

/// The release to tell the user of, from GitHub's list: the newest published one that is
/// newer than `current`, pre-releases only when `current` is one itself. Drafts, tags that
/// are no versions and pages that are not GitHub's are passed over.
pub fn pick(json: &str, current: &str) -> Option<Release> {
    let list: serde_json::Value = serde_json::from_str(json).ok()?;
    let beta = !version(current)?.pre.is_empty();
    let mut best: Option<(Version, Release)> = None;
    for r in list.as_array()? {
        if r["draft"].as_bool() != Some(false) {
            continue;
        }
        if r["prerelease"].as_bool() != Some(false) && !beta {
            continue;
        }
        let (Some(tag), Some(url)) = (r["tag_name"].as_str(), r["html_url"].as_str()) else {
            continue;
        };
        // only a GitHub page is ever opened from the answer
        if !url.starts_with("https://github.com/") || url.chars().any(char::is_whitespace) {
            continue;
        }
        let Some(v) = version(tag) else { continue };
        if !newer(current, tag) || best.as_ref().is_some_and(|(b, _)| *b >= v) {
            continue;
        }
        let release = Release {
            version: tag.trim().trim_start_matches(['v', 'V']).to_string(),
            url: url.to_string(),
        };
        best = Some((v, release));
    }
    best.map(|(_, r)| r)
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
        let found = fetch().and_then(|json| pick(&json, env!("CARGO_PKG_VERSION")));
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
        RELEASES_API,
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
    fn versions_are_compared_as_semantic_versioning_orders_them() {
        assert!(newer("0.1.0", "v0.2.0"));
        assert!(newer("0.1.0", "0.1.1"));
        assert!(newer("0.9.9", "v1.0"));
        assert!(newer("0.1.0", "0.10.0"));
        assert!(!newer("0.2.0", "v0.2.0"));
        assert!(!newer("0.2.0", "v0.1.9"));
        // a pre-release of the running version's numbers is not newer, its release is
        assert!(!newer("0.2.0", "v0.2.0-beta.1"));
        assert!(newer("0.2.0-beta.1", "v0.2.0"));
        // pre-releases among themselves: numbers by value, words by letters, longer later
        assert!(newer("0.1.0-beta.1", "v0.1.0-beta.2"));
        assert!(newer("0.1.0-beta.9", "v0.1.0-beta.10"));
        assert!(newer("0.1.0-beta.2", "v0.1.0-rc.1"));
        assert!(newer("0.1.0-alpha", "v0.1.0-alpha.1"));
        assert!(newer("0.1.0-alpha.9", "v0.1.0-alpha.beta"));
        assert!(!newer("0.1.0-beta.2", "v0.1.0-beta.2+build.5"));
        assert!(!newer("0.1.0-beta.2", "v0.1.0-beta.1"));
        assert!(!newer("0.1.0", "nightly"));
        assert!(!newer("0.1.0", "v1.2.3.4"));
        assert!(!newer("0.1.0", "v0.2.0-"));
    }

    fn release(tag: &str, pre: bool) -> serde_json::Value {
        serde_json::json!({
            "tag_name": tag,
            "html_url": format!("https://github.com/serhatBilal/Nurbix/releases/tag/{tag}"),
            "draft": false,
            "prerelease": pre,
        })
    }

    fn pick_from(list: &[serde_json::Value], current: &str) -> Option<String> {
        pick(&serde_json::Value::from(list.to_vec()).to_string(), current).map(|r| r.version)
    }

    #[test]
    fn a_release_hears_of_releases_only() {
        let list = [
            release("v0.3.0-beta.1", true),
            release("v0.2.1", false),
            release("v0.2.0", false),
        ];
        assert_eq!(pick_from(&list, "0.2.0"), Some("0.2.1".into()));
        assert_eq!(pick_from(&list[..1], "0.2.0"), None);
        assert_eq!(pick_from(&list, "0.2.1"), None);
    }

    #[test]
    fn a_pre_release_hears_of_the_next_pre_release_and_of_releases() {
        // GitHub lists the newest first, but nothing relies on the order
        let list = [
            release("v0.1.0-beta.1", true),
            release("v0.1.0-beta.3", true),
            release("v0.1.0-beta.2", true),
        ];
        assert_eq!(
            pick_from(&list, "0.1.0-beta.1"),
            Some("0.1.0-beta.3".into())
        );
        assert_eq!(pick_from(&list, "0.1.0-beta.3"), None);
        let list = [release("v0.1.0-rc.1", true), release("v0.1.0", false)];
        assert_eq!(pick_from(&list, "0.1.0-beta.2"), Some("0.1.0".into()));
    }

    #[test]
    fn only_a_published_release_on_github_is_taken() {
        let mut draft = release("v0.2.0", false);
        draft["draft"] = true.into();
        let mut elsewhere = release("v0.2.0", false);
        elsewhere["html_url"] = "https://evil.example/x".into();
        let mut spaced = release("v0.2.0", false);
        spaced["html_url"] = "https://github.com/a b".into();
        for bad in [draft, elsewhere, spaced, release("latest", false)] {
            assert_eq!(pick_from(&[bad], "0.1.0"), None);
        }
        assert_eq!(pick("{\"message\": \"Not Found\"}", "0.1.0"), None);
        assert_eq!(pick("not json", "0.1.0"), None);
        let url = "https://github.com/serhatBilal/Nurbix/releases/tag/v0.2.0";
        assert_eq!(
            pick(
                &serde_json::Value::from(vec![release("v0.2.0", false)]).to_string(),
                "0.1.0"
            ),
            Some(Release {
                version: "0.2.0".into(),
                url: url.into()
            })
        );
    }
}
