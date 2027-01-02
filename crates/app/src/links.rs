//! The program's addresses, and opening a link in the system's browser or mail program. Only
//! known kinds of links are opened: GitHub pages, the program's own site and `mailto:` (a link
//! taken from the network, as an update notice's, can never start anything else).

/// The program's web site and support address, once they exist (then the Help menu links
/// them, the problem report can be mailed and update notices can move to the site).
pub const SITE: Option<&str> = None;
pub const SUPPORT_EMAIL: Option<&str> = None;

/// Where a new issue is opened.
pub const ISSUE: &str = "https://github.com/serhatBilal/Nurbix/issues/new";

/// Whether `url` is of a kind the program opens.
pub fn allowed(url: &str) -> bool {
    if url.chars().any(|c| c.is_whitespace() || c.is_control()) {
        return false;
    }
    url.starts_with("https://github.com/")
        || url.starts_with("mailto:")
        || SITE
            .is_some_and(|s| url == s || url.starts_with(&format!("{}/", s.trim_end_matches('/'))))
}

/// Open `url` with the system (browser, mail program); false when it is not allowed.
pub fn open(url: &str) -> bool {
    allowed(url) && start(url.as_ref())
}

/// Shows a web page this program wrote, in the browser; false where that cannot be.
pub fn open_page(path: &std::path::Path) -> bool {
    let page = path
        .extension()
        .is_some_and(|e| e.eq_ignore_ascii_case("html"));
    let whole = std::path::absolute(path)
        .ok()
        .filter(|p| page && p.is_file());
    whole.is_some_and(|p| start(p.as_os_str()))
}

/// Shows a folder in the system's file manager.
pub fn open_folder(path: &std::path::Path) -> bool {
    path.is_dir() && start(path.as_os_str())
}

fn start(url: &std::ffi::OsStr) -> bool {
    let mut cmd = if cfg!(windows) {
        // (explorer opens https: and mailto: links with their programs)
        let mut c = std::process::Command::new("explorer");
        c.arg(url);
        c
    } else if cfg!(target_os = "macos") {
        let mut c = std::process::Command::new("open");
        c.arg(url);
        c
    } else {
        let mut c = std::process::Command::new("xdg-open");
        c.arg(url);
        c
    };
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        cmd.creation_flags(0x0800_0000); // no console window
    }
    cmd.stdin(std::process::Stdio::null())
        .stdout(std::process::Stdio::null())
        .stderr(std::process::Stdio::null())
        .spawn()
        .is_ok()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_known_kinds_of_links_are_opened() {
        assert!(allowed(
            "https://github.com/serhatBilal/Nurbix/releases/tag/v0.2.0"
        ));
        assert!(allowed("mailto:help@example.com?subject=x"));
        assert!(!allowed("https://evil.example/"));
        assert!(!allowed("file:///etc/passwd"));
        assert!(!allowed("https://github.com/a b"));
        assert!(!allowed("calc.exe"));
    }
}
