//! The commit the program is built from, for `nurbix --version` and Help ▸ About; on Windows
//! also the executable's icon and version information.

fn main() {
    windows_resources();
    let commit = std::process::Command::new("git")
        .args(["rev-parse", "--short=9", "HEAD"])
        .output()
        .ok()
        .filter(|o| o.status.success())
        .map(|o| String::from_utf8_lossy(&o.stdout).trim().to_string())
        .filter(|c| !c.is_empty())
        .unwrap_or_else(|| "unknown".into());
    println!("cargo:rustc-env=NURBIX_COMMIT={commit}");
    // a new commit moves a ref (or the packed refs); a checkout moves HEAD
    for p in [
        "../../.git/HEAD",
        "../../.git/refs/heads",
        "../../.git/packed-refs",
    ] {
        println!("cargo:rerun-if-changed={p}");
    }
}

/// The icon and version information of the Windows executable (shown by Explorer and the
/// taskbar). Built on Windows only: the resource compiler is Windows's.
#[cfg(windows)]
fn windows_resources() {
    println!("cargo:rerun-if-changed=../../assets/icons/nurbix.ico");
    if std::env::var("CARGO_CFG_TARGET_OS").as_deref() != Ok("windows") {
        return;
    }
    let mut res = winresource::WindowsResource::new();
    res.set_icon("../../assets/icons/nurbix.ico")
        .set("ProductName", "Nurbix")
        .set("FileDescription", "Nurbix CAD")
        .set("LegalCopyright", "Copyright (c) 2025-2026 Serhat Bilal");
    if let Err(e) = res.compile() {
        println!("cargo:warning=the executable's icon was not embedded: {e}");
    }
}

#[cfg(not(windows))]
fn windows_resources() {}
