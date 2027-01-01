//! The controls of one's own: how a machine wants its programs, each a text file in `controllers`
//! beside the preferences (see [`nurbix_mesh::control`]). A project keeps a copy of the one its
//! job is written for.

use nurbix_mesh::control::{Control, Trouble};
use nurbix_mesh::post::{Dialect, Machine, Post};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// What a file of one ends with.
pub const ENDING: &str = "control";

/// The control programs are written for: one Nurbix knows, or one's own.
#[derive(Clone, Debug, PartialEq)]
pub enum Chosen {
    Known(Dialect),
    Own(Control),
}

impl From<Dialect> for Chosen {
    fn from(d: Dialect) -> Chosen {
        Chosen::Known(d)
    }
}

impl Chosen {
    /// How programs are written for it, its other settings as they come.
    pub fn post(&self) -> Result<Post, String> {
        Ok(match self {
            Chosen::Known(dialect) => Post {
                dialect: *dialect,
                ..Post::default()
            },
            Chosen::Own(c) => Post {
                dialect: c.base,
                control: Some(Arc::new(c.style().map_err(|w| wrong(c, &w))?)),
                ..Post::default()
            },
        })
    }

    pub fn machine(&self) -> Machine {
        match self {
            Chosen::Known(d) => d.machine(),
            Chosen::Own(c) => c.base.machine(),
        }
    }

    /// [`Chosen::find`], for a machine of a kind.
    pub fn for_a(machine: Machine, what: &str) -> Result<Chosen, String> {
        let found = match (Chosen::find(what)?, machine) {
            // (a make has both)
            (Chosen::Known(d), Machine::Lathe) => Chosen::Known(d.turning().unwrap_or(d)),
            (found, _) => found,
        };
        match found.machine() {
            m if m == machine => Ok(found),
            Machine::Mill => Err(format!("'{what}' is the controller of a milling machine")),
            Machine::Wire => Err(format!(
                "'{what}' is the controller of a wire erosion machine"
            )),
            Machine::Lathe => Err(format!("'{what}' is the controller of a lathe")),
        }
    }

    /// One Nurbix knows by its key, one of the library by its name, or a file of one.
    pub fn find(what: &str) -> Result<Chosen, String> {
        if let Some(d) = Dialect::from_key(what) {
            return Ok(Chosen::Known(d));
        }
        let same = |o: &&Own| o.control.name.eq_ignore_ascii_case(what.trim());
        if let Some(o) = all().iter().find(same) {
            return Ok(Chosen::Own(o.control.clone()));
        }
        let path = Path::new(what);
        if path.is_file() {
            return read(path).map(Chosen::Own);
        }
        Err(format!(
            "no controller '{what}': neither one of Nurbix's, nor one of yours, nor the file of one"
        ))
    }
}

/// A control of the library.
#[derive(Clone, Debug, PartialEq)]
pub struct Own {
    pub path: PathBuf,
    pub control: Control,
}

/// What is wrong with a control, in a line.
pub fn wrong(c: &Control, w: &[Trouble]) -> String {
    let first = w.first().map_or(String::new(), |t| {
        format!("{}: {}", t.part.about().name, t.what)
    });
    format!("the control '{}' cannot be used: {first}", c.name)
}

/// Where the library is.
pub fn folder() -> Option<PathBuf> {
    Some(crate::prefs::path()?.parent()?.join("controllers"))
}

pub fn read(path: &Path) -> Result<Control, String> {
    let said = |e: String| format!("{}: {e}", path.display());
    let text = std::fs::read(path).map_err(|e| said(e.to_string()))?;
    if text.len() > 1 << 20 {
        return Err(said("too long for a control".into()));
    }
    Control::read(&String::from_utf8_lossy(&text)).map_err(said)
}

fn read_in(dir: &Path) -> Vec<Own> {
    let files = std::fs::read_dir(dir).into_iter().flatten().flatten();
    let mut out: Vec<Own> = files
        .map(|f| f.path())
        .filter(|p| p.extension().is_some_and(|e| e == ENDING))
        .filter_map(|path| {
            let control = read(&path).ok()?;
            Some(Own { path, control })
        })
        .collect();
    out.sort_by_key(|o| (o.control.name.to_lowercase(), o.path.clone()));
    out
}

type Kept = Option<(Instant, Arc<Vec<Own>>)>;
static KEPT: Mutex<Kept> = Mutex::new(None);

/// The library, by name (looked at again every other second).
pub fn all() -> Arc<Vec<Own>> {
    let mut kept = KEPT.lock().unwrap_or_else(|e| e.into_inner());
    if let Some((when, list)) = &*kept {
        if when.elapsed() < Duration::from_secs(2) {
            return list.clone();
        }
    }
    let list = Arc::new(folder().map(|d| read_in(&d)).unwrap_or_default());
    *kept = Some((Instant::now(), list.clone()));
    list
}

fn changed() {
    *KEPT.lock().unwrap_or_else(|e| e.into_inner()) = None;
}

/// A file name for `name` that is not taken in `dir`.
fn file_for(dir: &Path, name: &str) -> PathBuf {
    let plain = |c: char| match c.is_alphanumeric() || matches!(c, '-' | '_') {
        true => c,
        false => '-',
    };
    let stem: String = name.trim().chars().map(plain).take(60).collect();
    let stem = match stem.trim_matches('-') {
        "" => "controller",
        s => s,
    };
    let file = |k: u32| match k {
        0 => dir.join(format!("{stem}.{ENDING}")),
        _ => dir.join(format!("{stem}-{}.{ENDING}", k + 1)),
    };
    (0..)
        .map(file)
        .find(|p| !p.exists())
        .unwrap_or_else(|| file(0))
}

fn put(path: &Path, c: &Control) -> Result<(), String> {
    // (never half a file: written beside it, then put in its place)
    let beside = path.with_extension("new");
    std::fs::write(&beside, c.write())
        .and_then(|()| std::fs::rename(&beside, path))
        .map_err(|e| format!("{}: {e}", path.display()))
}

/// `c` kept in the library: in the file it came from, or in one of its own.
pub fn keep(c: &Control, path: Option<&Path>) -> Result<PathBuf, String> {
    let dir = folder().ok_or("no configuration folder")?;
    std::fs::create_dir_all(&dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    let to = path.map_or_else(|| file_for(&dir, &c.name), Path::to_path_buf);
    put(&to, c)?;
    changed();
    Ok(to)
}

/// A control of the library thrown away.
pub fn remove(path: &Path) -> Result<(), String> {
    std::fs::remove_file(path).map_err(|e| format!("{}: {e}", path.display()))?;
    changed();
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use nurbix_mesh::control::Part;

    #[test]
    fn a_folder_of_controls_is_read_by_their_names() {
        let dir = std::env::temp_dir().join(format!("nurbix-controls-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        for (name, like) in [
            ("Freze / 2", Dialect::Fanuc),
            ("Ana tezgah", Dialect::Heidenhain),
        ] {
            let mut c = Control::new(name, like);
            c.set(Part::Decimals, "2");
            put(&file_for(&dir, name), &c).unwrap();
            // (another of the same name has a file of its own)
            assert_ne!(file_for(&dir, name), file_for(&dir, "x"));
            assert!(file_for(&dir, name)
                .ends_with(format!("{}-2.{ENDING}", name.replace([' ', '/'], "-"))));
        }
        std::fs::write(dir.join("broken.control"), "like = nothing").unwrap();
        std::fs::write(dir.join("other.txt"), "name = A\nlike = fanuc").unwrap();
        let list = read_in(&dir);
        let names: Vec<&str> = list.iter().map(|o| o.control.name.as_str()).collect();
        assert_eq!(names, ["Ana tezgah", "Freze / 2"]);
        let found = Chosen::find(&list[1].path.to_string_lossy()).unwrap();
        assert_eq!(found, Chosen::Own(list[1].control.clone()));
        let post = found.post().unwrap();
        assert_eq!(post.style().name, "Freze / 2");
        assert!(Chosen::find("no such thing").is_err());
        let wire = Chosen::find("robocut").unwrap();
        assert!(wire == Chosen::Known(Dialect::Robocut));
        assert!(Chosen::for_a(Machine::Wire, "robocut").is_ok());
        assert!(Chosen::for_a(Machine::Mill, "robocut").is_err());
        assert!(Chosen::for_a(Machine::Wire, "haas").is_err());
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn a_control_that_cannot_be_used_says_why() {
        let mut c = Control::new("Mine", Dialect::Haas);
        c.set(Part::Line, "<G1> {x}");
        let said = Chosen::Own(c).post().unwrap_err();
        assert!(
            said.starts_with("the control 'Mine' cannot be used: Cutting move: "),
            "{said}"
        );
    }
}
