//! Printing: a PDF given to the system's print service (CUPS on Linux and macOS, through its
//! `lp`), or, where there is none (Windows, a machine without printers), to the program that
//! shows PDF files.

use crate::i18n::{tf, tr};
use std::io::Write as _;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};

/// The printers there are, and the one used when none is named.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Printers {
    pub names: Vec<String>,
    pub usual: Option<String>,
}

/// What is printed how.
#[derive(Clone, Debug)]
pub struct Order {
    pub printer: String,
    pub copies: u32,
    /// The paper, by the name printers know it by.
    pub paper: String,
    /// Made to fit the paper; else as large as it is.
    pub fit: bool,
    pub title: String,
}

/// The commands of the print service.
pub struct Service {
    lp: PathBuf,
    lpstat: PathBuf,
}

impl Default for Service {
    fn default() -> Self {
        Service {
            lp: "lp".into(),
            lpstat: "lpstat".into(),
        }
    }
}

impl Service {
    /// The printers it knows; none when there is no such service.
    pub fn printers(&self) -> Option<Printers> {
        if cfg!(windows) {
            return None;
        }
        let said = |args: &[&str]| {
            let out = (Command::new(&self.lpstat).args(args))
                // (in English whatever the system speaks: the answer is read)
                .env("LC_ALL", "C")
                .stdin(Stdio::null())
                .stderr(Stdio::null())
                .output()
                .ok()?;
            Some(String::from_utf8_lossy(&out.stdout).into_owned())
        };
        let mut names = said(&["-e"])?;
        if names.trim().is_empty() {
            // (before CUPS 1.7 it lists none so)
            let all = said(&["-p"]).unwrap_or_default();
            let of = |l: &str| {
                Some(format!(
                    "{}\n",
                    l.strip_prefix("printer ")?.split(' ').next()?
                ))
            };
            names = all.lines().filter_map(of).collect();
        }
        Some(listed(&names, &said(&["-d"]).unwrap_or_default()))
    }

    /// Print `pdf`; what the service says when it does not take it.
    pub fn send(&self, order: &Order, pdf: &[u8]) -> Result<(), String> {
        let mut child = (Command::new(&self.lp).args(order.args()))
            .stdin(Stdio::piped())
            .stdout(Stdio::null())
            .stderr(Stdio::piped())
            .spawn()
            .map_err(|e| e.to_string())?;
        // (refused before it was read to its end: then the service says why)
        if let Some(mut to) = child.stdin.take() {
            let _ = to.write_all(pdf);
        }
        let out = child.wait_with_output().map_err(|e| e.to_string())?;
        if out.status.success() {
            return Ok(());
        }
        let said = String::from_utf8_lossy(&out.stderr).trim().to_string();
        Err(if said.is_empty() {
            tr("the printer did not take it").into()
        } else {
            said
        })
    }
}

impl Order {
    fn args(&self) -> Vec<String> {
        let mut a: Vec<String> = Vec::new();
        let mut add = |k: &str, v: String| a.extend([k.to_string(), v]);
        add("-d", self.printer.clone());
        add("-n", self.copies.clamp(1, 99).to_string());
        add("-t", self.title.replace(char::is_control, " "));
        add("-o", format!("media={}", self.paper));
        // a drawing stands alone on its paper
        add("-o", "sides=one-sided".into());
        if self.fit {
            add("-o", "fit-to-page".into());
            add("-o", "print-scaling=fit".into());
        } else {
            add("-o", "print-scaling=none".into());
        }
        a.extend(["--".into(), "-".into()]);
        a
    }
}

/// The printers told by `lpstat -e` (a name a line) and `lpstat -d` (`system default
/// destination: name`).
fn listed(names: &str, usual: &str) -> Printers {
    let mut all: Vec<String> = Vec::new();
    for n in names.lines().map(str::trim).filter(|n| !n.is_empty()) {
        if !all.iter().any(|a| a == n) {
            all.push(n.to_string());
        }
    }
    let usual = usual.lines().find_map(|l| l.split_once("destination: "));
    let usual = usual.map(|(_, n)| n.trim().to_string());
    Printers {
        usual: usual.filter(|n| all.contains(n)),
        names: all,
    }
}

/// The name printers know a paper by, of the name it has here.
pub fn media(paper: &str) -> &str {
    match paper {
        "ANSI A" => "Letter",
        "ANSI B" => "Tabloid",
        "ANSI C" => "AnsiC",
        "ANSI D" => "AnsiD",
        "ANSI E" => "AnsiE",
        p => p,
    }
}

/// Give `pdf` to the program for PDF files: on Windows to be printed at once, else (or when it
/// cannot print so) shown, to be printed from there. What was done, in words.
pub fn hand_over(name: &str, pdf: &[u8]) -> Result<String, String> {
    let path = kept(name, pdf).map_err(|e| e.to_string())?;
    if cfg!(windows) && asked_to_print(&path) {
        return Ok(tr("Given to the program for PDF files to be printed").into());
    }
    show(&path).map_err(|e| tf!("{} is written, but nothing shows it: {}", path.display(), e))?;
    Ok(tf!(
        "The drawing is shown by the program for PDF files: print it from there ({})",
        path.display()
    ))
}

/// Have a file shown by the program its kind belongs to.
pub fn show(path: &Path) -> std::io::Result<()> {
    let program = match std::env::consts::OS {
        "windows" => "explorer",
        "macos" => "open",
        _ => "xdg-open",
    };
    quiet(Command::new(program).arg(path)).spawn().map(drop)
}

/// Ask Windows to print the file with the program its kind belongs to.
fn asked_to_print(path: &Path) -> bool {
    // (the path goes in a variable: nothing in it is taken for a command)
    let how = "Start-Process -FilePath $env:NURBIX_PRINTS -Verb Print -ErrorAction Stop";
    let mut c = Command::new("powershell");
    c.args(["-NoProfile", "-NonInteractive", "-Command", how])
        .env("NURBIX_PRINTS", path);
    quiet(&mut c).status().is_ok_and(|s| s.success())
}

/// Without a window and a voice of its own.
fn quiet(c: &mut Command) -> &mut Command {
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        c.creation_flags(0x0800_0000);
    }
    c.stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
}

/// The file as one of its own in the folder for temporary files, never over another.
fn kept(name: &str, pdf: &[u8]) -> std::io::Result<PathBuf> {
    let plain = |c: char| {
        if c.is_alphanumeric() || " -_.".contains(c) {
            c
        } else {
            '-'
        }
    };
    let name: String = name.chars().take(80).map(plain).collect();
    let now = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH);
    let now = now.map_or(0, |d| d.as_nanos());
    let folder = std::env::temp_dir().join(format!("nurbix-{}-{now:x}", std::process::id()));
    // (fails when it is there already)
    let mut make = std::fs::DirBuilder::new();
    #[cfg(unix)]
    {
        use std::os::unix::fs::DirBuilderExt;
        make.mode(0o700);
    }
    make.create(&folder)?;
    let path = folder.join(format!("{}.pdf", name.trim_start_matches(['.', '-'])));
    std::fs::write(&path, pdf)?;
    Ok(path)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn printers_are_read_from_what_the_service_says() {
        let p = listed(
            "Office_A3\nOffice_A3\n plotter \n\n",
            "system default destination: plotter\n",
        );
        assert_eq!(p.names, ["Office_A3", "plotter"]);
        assert_eq!(p.usual.as_deref(), Some("plotter"));
        let none = listed("", "no system default destination\n");
        assert_eq!(none, Printers::default());
        // a printer that is gone is not the usual one
        assert_eq!(listed("a\n", "system default destination: b").usual, None);
        assert_eq!((media("A3"), media("ANSI B")), ("A3", "Tabloid"));
    }

    /// Service commands of our own that write down what they are given.
    #[cfg(unix)]
    #[test]
    fn a_drawing_goes_to_the_printer_named() {
        use std::os::unix::fs::PermissionsExt;
        let dir = std::env::temp_dir().join(format!("nurbix-lp-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let script = |name: &str, says: &str| {
            let p = dir.join(name);
            std::fs::write(&p, format!("#!/bin/sh\ncd '{}'\n{says}\n", dir.display())).unwrap();
            std::fs::set_permissions(&p, std::fs::Permissions::from_mode(0o755)).unwrap();
            p
        };
        let mut service = Service {
            lp: script("lp", "printf '%s\\n' \"$@\" > args; cat > got"),
            lpstat: script(
                "lpstat",
                "case $1 in -e) echo laser;; -d) echo \"system default destination: laser\";; esac",
            ),
        };
        // (a script just written may be held open for a moment by a test starting a program)
        let mut found = None;
        for _ in 0..50 {
            found = service.printers();
            if found.is_some() {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(20));
        }
        assert_eq!(found.unwrap().usual.as_deref(), Some("laser"));
        let mut order = Order {
            printer: "laser".into(),
            copies: 2,
            paper: "A3".into(),
            fit: false,
            title: "plate; rm -rf /\n".into(),
        };
        // (more than a pipe holds)
        let pdf = vec![b'%'; 300_000];
        let mut sent = service.send(&order, &pdf);
        for _ in 0..50 {
            if sent.is_ok() {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(20));
            sent = service.send(&order, &pdf);
        }
        sent.unwrap();
        let read = |n: &str| std::fs::read_to_string(dir.join(n)).unwrap();
        assert_eq!(std::fs::read(dir.join("got")).unwrap(), pdf);
        let args = read("args");
        let args: Vec<&str> = args.lines().collect();
        assert_eq!(
            args,
            [
                "-d",
                "laser",
                "-n",
                "2",
                "-t",
                "plate; rm -rf / ",
                "-o",
                "media=A3",
                "-o",
                "sides=one-sided",
                "-o",
                "print-scaling=none",
                "--",
                "-"
            ]
        );
        order.fit = true;
        assert!(order.args().contains(&"fit-to-page".to_string()));
        // what it says when it does not take it
        service.lp = script("lp2", "echo 'lp: no such printer' >&2; exit 1");
        let mut said = String::new();
        for _ in 0..50 {
            said = service.send(&order, &pdf).unwrap_err();
            if said.starts_with("lp:") {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(20));
        }
        assert_eq!(said, "lp: no such printer");
        // and where there is none of it
        service.lpstat = dir.join("missing");
        assert_eq!(service.printers(), None);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn a_file_to_show_is_never_over_another() {
        let (a, b) = (
            kept("../a b?.x", b"1").unwrap(),
            kept("../a b?.x", b"2").unwrap(),
        );
        assert_ne!(a, b);
        assert_eq!(a.file_name().unwrap().to_str(), Some("a b-.x.pdf"));
        assert_eq!(std::fs::read(&a).unwrap(), b"1");
        for p in [a, b] {
            std::fs::remove_dir_all(p.parent().unwrap()).unwrap();
        }
    }
}
