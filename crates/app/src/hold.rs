//! Who has a project open, for folders several people share. While Nurbix has a project open, a
//! small file lies beside it (`.model.nbx.lock`) that tells who, on which computer and since
//! when. Who opens the project meanwhile is told so, and saves under another name or takes it
//! over. The file is written again every minute: one left behind by a computer that went off is
//! known by its age, and one left by a Nurbix that crashed here at once.
//!
//! The project's file itself is looked at every few seconds. One that somebody else saved since
//! it was opened is told of, and never written over without a question. All of this is done in
//! a thread of its own, as a folder on a network may take its time.

use crate::remarks::{self, Talk};
use serde::{Deserialize, Serialize};
use std::fs::{self, File};
use std::hash::{BuildHasher, Hash, Hasher};
use std::io::{self, ErrorKind, Write};
use std::path::{Path, PathBuf};
use std::sync::mpsc::{channel, Receiver, RecvTimeoutError, Sender};
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

/// How often the folder is looked at, the lock written again, and after how long without that
/// it is taken for one left behind.
#[derive(Clone, Copy, Debug)]
pub struct Pace {
    pub look: Duration,
    pub beat: Duration,
    pub dead: Duration,
}

impl Default for Pace {
    fn default() -> Pace {
        Pace {
            look: Duration::from_secs(4),
            beat: Duration::from_secs(60),
            dead: Duration::from_secs(300),
        }
    }
}

/// Who has a project open.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Holder {
    pub who: String,
    pub machine: String,
    /// Seconds since 1970.
    pub since: u64,
    /// This opening of it, and no other.
    id: String,
    /// The installation, and the file (among those of its autosave) it keeps locked while it
    /// runs: on the same computer they tell at once whether it still does.
    #[serde(default)]
    home: String,
    #[serde(default)]
    runs: Option<String>,
}

fn secs(t: SystemTime) -> u64 {
    t.duration_since(UNIX_EPOCH).map_or(0, |d| d.as_secs())
}

pub fn now() -> u64 {
    secs(SystemTime::now())
}

/// A number nobody else has.
pub fn random() -> u64 {
    let state = std::collections::hash_map::RandomState::new();
    state.hash_one(SystemTime::now())
}

/// The name others see: the one given in the settings, or that of the computer's account.
pub fn name() -> String {
    let kept = crate::prefs::get("name").and_then(|v| v.as_str().map(str::to_string));
    let of = |k: &str| std::env::var(k).ok();
    (kept.into_iter())
        .chain(of("USERNAME").into_iter().chain(of("USER")))
        .map(|n| n.trim().to_string())
        .find(|n| !n.is_empty())
        .unwrap_or_else(|| "?".into())
}

pub fn set_name(name: &str) {
    crate::prefs::set("name", serde_json::json!(name.trim()));
}

/// Whether others are told that a project is open here.
pub fn told() -> bool {
    crate::prefs::get("tell_open").and_then(|v| v.as_bool()) != Some(false)
}

pub fn set_told(on: bool) {
    crate::prefs::set("tell_open", serde_json::json!(on));
}

/// The computer's name.
pub fn machine() -> String {
    static NAME: std::sync::OnceLock<String> = std::sync::OnceLock::new();
    let find = || {
        let asked = || {
            let out = std::process::Command::new("hostname").output().ok()?;
            String::from_utf8(out.stdout).ok()
        };
        (std::env::var("COMPUTERNAME").ok())
            .or_else(|| fs::read_to_string("/proc/sys/kernel/hostname").ok())
            .or_else(asked)
            .map(|n| n.trim().to_string())
            .filter(|n| !n.is_empty())
            .unwrap_or_else(|| "?".into())
    };
    NAME.get_or_init(find).clone()
}

/// This installation, by a number made up for it once.
fn home() -> String {
    let kept = crate::prefs::get("installation").and_then(|v| v.as_str().map(str::to_string));
    kept.unwrap_or_else(|| {
        let new = format!("{:016x}", random());
        crate::prefs::set("installation", serde_json::json!(new));
        new
    })
}

impl Holder {
    /// The one at this computer; `runs`, the file kept locked while this Nurbix runs.
    pub fn here(runs: Option<String>) -> Holder {
        Holder {
            who: name(),
            machine: machine(),
            since: now(),
            id: format!("{:016x}", random()),
            home: home(),
            runs,
        }
    }

    /// Whether it is this computer's.
    pub fn is_here(&self) -> bool {
        self.machine == machine() && self.home == home()
    }
}

/// The lock's file, beside the project's.
pub fn mark_of(project: &Path) -> PathBuf {
    let whole = fs::canonicalize(project).unwrap_or_else(|_| project.to_path_buf());
    let name = whole.file_name().unwrap_or_default().to_string_lossy();
    whole.with_file_name(format!(".{name}.lock"))
}

/// Who has `project` open, as far as its lock tells (not whether it is one left behind).
fn read_mark(mark: &Path) -> io::Result<Option<Holder>> {
    match fs::read_to_string(mark) {
        // (empty while it is being written)
        Ok(t) => Ok(serde_json::from_str(&t).ok()),
        Err(e) => Err(e),
    }
}

/// Whether the Nurbix of this computer that keeps the file `name` locked is running; none if
/// that cannot be told.
fn runs(name: &str) -> Option<bool> {
    let file = crate::autosave::folder()?.join(name);
    match File::options().write(true).open(file) {
        Ok(f) => Some(f.try_lock().is_err()),
        Err(e) if e.kind() == ErrorKind::NotFound => Some(false),
        Err(_) => None,
    }
}

/// How long ago `mark` was written, by the clock of its folder.
fn age(mark: &Path) -> Option<Duration> {
    let written = fs::metadata(mark).ok()?.modified().ok()?;
    let probe = mark.with_extension(format!("{:08x}.tmp", random() as u32));
    let there = File::create_new(&probe).ok().and_then(|mut f| {
        f.write_all(b".").ok()?;
        drop(f);
        fs::metadata(&probe).ok()?.modified().ok()
    });
    let _ = fs::remove_file(&probe);
    let there = there.unwrap_or_else(SystemTime::now);
    Some(there.duration_since(written).unwrap_or_default())
}

/// Who else has `project` open right now: for those that only write it once, the command line
/// and the assistant's tools.
pub fn others(project: &Path) -> Option<Holder> {
    let mark = mark_of(project);
    let h = read_mark(&mark).ok()??;
    let gone = h.is_here() && h.runs.as_deref().and_then(runs) == Some(false);
    (!gone && age(&mark)? < Pace::default().dead).then_some(h)
}

/// A lock as somebody else's Nurbix writes it, for the demo.
pub fn pretend(project: &Path, who: &str, machine: &str) {
    let h = Holder {
        who: who.into(),
        machine: machine.into(),
        since: now() - 2500,
        id: "0".into(),
        home: String::new(),
        runs: None,
    };
    let text = serde_json::to_string(&h).unwrap_or_default();
    let _ = fs::write(mark_of(project), text);
}

/// How a project is held.
#[derive(Clone, Debug, Default, PartialEq)]
pub enum Hold {
    /// Nobody was told.
    #[default]
    Off,
    Mine,
    /// Somebody else has it open; `lost`: and took it over from here.
    Theirs {
        by: Holder,
        lost: bool,
    },
    /// The other one has closed it.
    Free(Holder),
    /// Its file is write-protected, or nothing can be written in its folder.
    Protected,
}

/// A file that is another than the one opened or saved here.
#[derive(Clone, Debug, PartialEq)]
pub struct Newer {
    /// When it was written (seconds since 1970).
    pub time: u64,
    /// The one who had the project open then, if somebody had.
    pub who: Option<String>,
}

/// How things are with a project's file.
#[derive(Clone, Debug, Default)]
pub struct Now {
    pub hold: Hold,
    pub newer: Option<Newer>,
    /// The comments on it.
    pub talks: Arc<Vec<Talk>>,
}

/// A file as it was: by its date and length, and by what is in it.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Stamp(SystemTime, u64);

fn stamp(path: &Path) -> io::Result<Stamp> {
    let m = fs::metadata(path)?;
    Ok(Stamp(m.modified()?, m.len()))
}

fn sum(bytes: &[u8]) -> u64 {
    let mut h = std::collections::hash_map::DefaultHasher::new();
    bytes.hash(&mut h);
    h.finish()
}

/// What the model in the window was last the same as.
pub enum Base<'a> {
    /// This text, just read or written.
    Text(&'a str),
    /// What the file held at this time (unsaved work taken back later).
    At(u64),
}

pub(crate) struct Desk {
    project: PathBuf,
    mark: PathBuf,
    me: Holder,
    /// Whether the lock is used at all.
    tell: bool,
    pace: Pace,
    hold: Hold,
    newer: Option<Newer>,
    /// What the file held when it was opened or saved here.
    sum: Option<u64>,
    /// As it was when last looked at.
    stamp: Option<Stamp>,
    opened: u64,
    beaten: Instant,
    /// The other's lock as last seen, and when it last changed.
    theirs: Option<(Option<SystemTime>, Instant)>,
    comments: remarks::Folder,
}

impl Desk {
    fn take(&mut self, by_force: bool) {
        let protected = fs::metadata(&self.project).is_ok_and(|m| m.permissions().readonly());
        if protected {
            self.hold = Hold::Protected;
            return;
        }
        // (who tells nobody is still told of others; taking over cannot be done in silence)
        if !self.tell && !by_force {
            self.hold = Hold::Off;
            self.look_at_mark();
            return;
        }
        let text = serde_json::to_string_pretty(&self.me).unwrap_or_default();
        for turn in 0..8 {
            let made = File::create_new(&self.mark).and_then(|mut f| {
                let done = f.write_all(text.as_bytes());
                if done.is_err() {
                    drop(f);
                    let _ = fs::remove_file(&self.mark);
                }
                done
            });
            let Err(e) = made else {
                self.beaten = Instant::now();
                self.theirs = None;
                self.hold = Hold::Mine;
                return;
            };
            match read_mark(&self.mark) {
                Ok(Some(h)) if h.id == self.me.id => {
                    self.hold = Hold::Mine;
                    return;
                }
                Ok(Some(h)) if !by_force && !self.left_behind(&h) => {
                    self.theirs(h, false);
                    return;
                }
                // (just being written: a moment later it can be read)
                Ok(None) if turn < 4 => std::thread::sleep(Duration::from_millis(60)),
                Ok(_) => {
                    if fs::remove_file(&self.mark).is_err() {
                        self.hold = Hold::Protected;
                        return;
                    }
                }
                // (gone in between: once more)
                Err(_) if e.kind() == ErrorKind::AlreadyExists => {}
                Err(_) => {
                    self.hold = Hold::Protected;
                    return;
                }
            }
        }
    }

    fn theirs(&mut self, by: Holder, lost: bool) {
        let written = fs::metadata(&self.mark).and_then(|m| m.modified()).ok();
        if self.theirs.as_ref().is_none_or(|t| t.0 != written) {
            self.theirs = Some((written, Instant::now()));
        }
        self.hold = Hold::Theirs { by, lost };
    }

    /// Whether the lock of `h` is one nobody took away: that Nurbix runs no more.
    fn left_behind(&self, h: &Holder) -> bool {
        if h.machine == self.me.machine && h.home == self.me.home {
            if let Some(on) = h.runs.as_deref().and_then(runs) {
                return !on;
            }
        }
        match &self.theirs {
            // (watched from here it needs no clock but this one)
            Some((_, seen)) => seen.elapsed() > self.pace.dead,
            None => age(&self.mark).is_some_and(|a| a > self.pace.dead),
        }
    }

    /// The lock looked at, and written again when it is time.
    fn look_at_mark(&mut self) {
        match (&self.hold, read_mark(&self.mark)) {
            (Hold::Protected, _) => {}
            (Hold::Off, Ok(Some(h))) => {
                let written = fs::metadata(&self.mark).and_then(|m| m.modified()).ok();
                // (one left behind is judged once, not at every look)
                if self.theirs.as_ref().is_none_or(|t| t.0 != written) {
                    self.theirs = None;
                    if self.left_behind(&h) {
                        self.theirs = Some((written, Instant::now()));
                    } else {
                        self.theirs(h, false);
                    }
                }
            }
            (Hold::Off, _) => {}
            (Hold::Mine, Ok(Some(h))) if h.id == self.me.id => {
                if self.beaten.elapsed() >= self.pace.beat {
                    // (over itself, so that nobody finds it empty)
                    let text = serde_json::to_string_pretty(&self.me).unwrap_or_default();
                    let again = File::options().write(true).open(&self.mark);
                    let _ = again.and_then(|mut f| f.write_all(text.as_bytes()));
                    self.beaten = Instant::now();
                }
            }
            (Hold::Mine, Ok(Some(h))) => self.theirs(h, true),
            (Hold::Mine, Ok(None)) => {}
            // (taken away by a cleaner or a program that keeps folders alike)
            (Hold::Mine, Err(e)) if e.kind() == ErrorKind::NotFound => self.take(false),
            (Hold::Mine, Err(_)) => {}
            (Hold::Theirs { lost, .. }, Ok(Some(h))) => {
                let lost = *lost;
                self.theirs(h.clone(), lost);
                if self.left_behind(&h) {
                    self.hold = Hold::Free(h);
                }
            }
            (Hold::Theirs { by, .. }, Err(e)) if e.kind() == ErrorKind::NotFound => {
                self.hold = Hold::Free(by.clone());
            }
            (Hold::Theirs { .. }, _) => {}
            (Hold::Free(_), Ok(Some(h))) => {
                if !self.left_behind(&h) {
                    self.theirs = None;
                    self.theirs(h, false);
                }
            }
            (Hold::Free(_), _) => {}
        }
    }

    /// The project's file looked at: whether it is still the one opened or saved here.
    fn look_at_file(&mut self) {
        let Ok(now) = stamp(&self.project) else {
            return;
        };
        if self.stamp == Some(now) {
            return;
        }
        let Ok(bytes) = fs::read(&self.project) else {
            return;
        };
        let there = sum(&bytes);
        let time = secs(now.0);
        // (written again while it was read: the next look tells)
        if stamp(&self.project).ok() != Some(now) {
            return;
        }
        self.stamp = Some(now);
        let same = match self.sum {
            Some(s) => s == there,
            None => time <= self.opened,
        };
        if same {
            self.sum = Some(there);
            self.newer = None;
            return;
        }
        let who = match &self.hold {
            Hold::Theirs { by, .. } | Hold::Free(by) => Some(by.who.clone()),
            _ => None,
        };
        self.newer = Some(Newer { time, who });
    }

    pub(crate) fn look(&mut self) -> Now {
        self.look_at_mark();
        self.look_at_file();
        self.comments.look();
        self.now()
    }

    fn now(&self) -> Now {
        Now {
            hold: self.hold.clone(),
            newer: self.newer.clone(),
            talks: self.comments.talks.clone(),
        }
    }

    fn let_go(&mut self) {
        if self.hold == Hold::Mine {
            if let Ok(Some(h)) = read_mark(&self.mark) {
                if h.id == self.me.id {
                    let _ = fs::remove_file(&self.mark);
                }
            }
            self.hold = Hold::Off;
        }
    }
}

fn inner<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

/// A project open here: its lock, and what becomes of its file.
pub struct Watch {
    pub project: PathBuf,
    desk: Arc<Mutex<Desk>>,
    now: Arc<Mutex<Now>>,
    stop: Option<Sender<()>>,
    done: Receiver<()>,
}

impl Watch {
    /// `project` is open from now on; `told` is called when something has changed.
    pub fn new(
        project: &Path,
        me: Holder,
        base: Base,
        (tell, pace): (bool, Pace),
        told: impl Fn() + Send + 'static,
    ) -> Watch {
        let (sum, opened) = match base {
            Base::Text(t) => (Some(sum(t.as_bytes())), now()),
            Base::At(t) => (None, t),
        };
        let mut desk = Desk {
            project: project.to_path_buf(),
            mark: mark_of(project),
            me,
            tell,
            pace,
            hold: Hold::Off,
            newer: None,
            sum,
            stamp: None,
            opened,
            beaten: Instant::now(),
            theirs: None,
            comments: remarks::Folder::of(project),
        };
        desk.take(false);
        desk.comments.look();
        let now = Arc::new(Mutex::new(desk.now()));
        let desk = Arc::new(Mutex::new(desk));
        let (stop, stopped) = channel::<()>();
        let (finished, done) = channel();
        let (its, shown) = (desk.clone(), now.clone());
        std::thread::spawn(move || {
            let mut wait = Duration::from_millis(10);
            while let Err(RecvTimeoutError::Timeout) = stopped.recv_timeout(wait) {
                let new = inner(&its).look();
                let mut old = inner(&shown);
                let changed = old.hold != new.hold
                    || old.newer != new.newer
                    || !Arc::ptr_eq(&old.talks, &new.talks);
                *old = new;
                drop(old);
                if changed {
                    told();
                }
                wait = pace.look;
            }
            inner(&its).let_go();
            let _ = finished.send(());
        });
        Watch {
            project: project.to_path_buf(),
            desk,
            now,
            stop: Some(stop),
            done,
        }
    }

    /// As last seen.
    pub fn now(&self) -> Now {
        inner(&self.now).clone()
    }

    pub(crate) fn with(&self, work: impl FnOnce(&mut Desk)) -> Now {
        let new = {
            let mut desk = inner(&self.desk);
            work(&mut desk);
            desk.now()
        };
        *inner(&self.now) = new.clone();
        new
    }

    /// Looked at right now, before the file is written. One the other has closed is taken.
    pub fn look(&self) -> Now {
        self.with(|d| {
            d.look();
            if matches!(d.hold, Hold::Free(_)) {
                d.take(false);
            }
        })
    }

    /// Taken over from whoever has it.
    pub fn take_over(&self) -> Now {
        self.with(|d| {
            d.take(true);
            d.look_at_file();
        })
    }

    /// `text` was written here: the file is this model's again.
    pub fn wrote(&self, text: &str) {
        self.with(|d| {
            d.sum = Some(sum(text.as_bytes()));
            d.stamp = None;
            d.newer = None;
        });
    }

    /// A comment's event written beside the project.
    pub fn say(&self, what: remarks::What, about: Option<String>) -> Result<String, String> {
        let mut out = Err(String::new());
        self.with(|d| out = d.comments.say(what, about, &name(), now()));
        out
    }
}

impl Drop for Watch {
    fn drop(&mut self) {
        self.stop = None;
        // (a folder that answers no more does not keep the window open)
        let _ = self.done.recv_timeout(Duration::from_secs(2));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const QUICK: Pace = Pace {
        look: Duration::from_millis(20),
        beat: Duration::from_millis(40),
        dead: Duration::from_millis(400),
    };

    fn place(name: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("nurbix-{name}-{}", std::process::id()));
        let _ = fs::remove_dir_all(&d);
        fs::create_dir_all(&d).unwrap();
        d
    }

    /// Somebody at a computer of their own.
    fn person(who: &str) -> Holder {
        Holder {
            who: who.into(),
            machine: format!("{who}-pc"),
            since: now(),
            id: format!("{:016x}", random()),
            home: who.into(),
            runs: None,
        }
    }

    fn open(project: &Path, who: &str, text: &str) -> Watch {
        Watch::new(project, person(who), Base::Text(text), (true, QUICK), || {})
    }

    fn until(w: &Watch, what: &str, is: impl Fn(&Now) -> bool) -> Now {
        let start = Instant::now();
        while !is(&w.now()) {
            assert!(
                start.elapsed() < Duration::from_secs(20),
                "{what}: {:?}",
                w.now()
            );
            std::thread::sleep(Duration::from_millis(5));
        }
        w.now()
    }

    fn by(n: &Now) -> Option<&str> {
        match &n.hold {
            Hold::Theirs { by, .. } | Hold::Free(by) => Some(&by.who),
            _ => None,
        }
    }

    #[test]
    fn the_second_to_open_a_project_is_told_who_has_it() {
        let dir = place("hold");
        let project = dir.join("part.nbx");
        fs::write(&project, "one").unwrap();
        let ada = open(&project, "Ada", "one");
        assert_eq!(ada.now().hold, Hold::Mine);
        assert_eq!(others(&project).unwrap().who, "Ada");
        let bo = open(&project, "Bo", "one");
        assert!(matches!(bo.now().hold, Hold::Theirs { lost: false, .. }));
        assert_eq!(by(&bo.now()), Some("Ada"));
        // (a lock that goes on being written is not taken for one left behind)
        std::thread::sleep(Duration::from_millis(900));
        assert!(matches!(bo.now().hold, Hold::Theirs { .. }));
        // Ada saves: that is no news for Ada, but for Bo
        fs::write(&project, "two!").unwrap();
        ada.wrote("two!");
        let n = until(&bo, "a newer file", |n| n.newer.is_some());
        assert_eq!(n.newer.unwrap().who.as_deref(), Some("Ada"));
        assert_eq!(ada.look().newer, None);
        // Ada closes it: free, and taken when Bo is about to save; the newer file stays told
        drop(ada);
        assert!(others(&project).is_none());
        until(&bo, "free", |n| matches!(n.hold, Hold::Free(_)));
        let n = bo.look();
        assert!(n.hold == Hold::Mine && n.newer.is_some(), "{n:?}");
        // Cy takes it over from Bo, who hears of it
        let cy = open(&project, "Cy", "two!");
        assert_eq!(by(&cy.now()), Some("Bo"));
        assert_eq!(cy.take_over().hold, Hold::Mine);
        let n = until(&bo, "lost", |n| n.hold != Hold::Mine);
        assert!(matches!(&n.hold, Hold::Theirs { by, lost: true } if by.who == "Cy"));
        // (and Bo's leaving does not take Cy's lock away)
        drop(bo);
        assert_eq!(others(&project).unwrap().who, "Cy");
        drop(cy);
        assert_eq!(fs::read_dir(&dir).unwrap().count(), 1);
        fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn a_lock_left_behind_is_known_by_its_age_or_by_its_program() {
        let dir = place("left");
        let project = dir.join("part.nbx");
        fs::write(&project, "one").unwrap();
        let mark = mark_of(&project);
        // a computer that went off: its lock is not written any more
        fs::write(&mark, serde_json::to_string(&person("Ada")).unwrap()).unwrap();
        let bo = open(&project, "Bo", "one");
        assert_eq!(by(&bo.now()), Some("Ada"));
        until(&bo, "left behind", |n| matches!(n.hold, Hold::Free(_)));
        assert_eq!(bo.look().hold, Hold::Mine);
        drop(bo);
        // a Nurbix of this computer that crashed: its own file is locked no more
        let held = dir.join("session.lock");
        let file = File::create(&held).unwrap();
        file.try_lock().unwrap();
        let crashed = Holder {
            runs: Some(held.to_string_lossy().into_owned()),
            ..person("Cy")
        };
        fs::write(&mark, serde_json::to_string(&crashed).unwrap()).unwrap();
        let again = |base| Watch::new(&project, person("Cy"), base, (true, Pace::default()), || {});
        let w = again(Base::Text("one"));
        assert_eq!(by(&w.now()), Some("Cy"));
        drop(w);
        drop(file);
        assert_eq!(again(Base::Text("one")).now().hold, Hold::Mine);
        // half a lock is waited for a moment, then it is one left behind
        fs::write(&mark, "{").unwrap();
        assert_eq!(open(&project, "Bo", "one").now().hold, Hold::Mine);
        fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn work_taken_back_later_knows_a_file_saved_since() {
        let dir = place("since");
        let project = dir.join("part.nbx");
        fs::write(&project, "one").unwrap();
        let at = |t| Watch::new(&project, person("Ada"), Base::At(t), (true, QUICK), || {});
        assert!(at(now() + 5).look().newer.is_none());
        assert!(at(now() - 60).look().newer.is_some());
        // (told to nobody: no lock, but the file is looked after all the same)
        let quiet = Watch::new(
            &project,
            person("Bo"),
            Base::Text("zero"),
            (false, QUICK),
            || {},
        );
        let n = quiet.look();
        assert!(n.hold == Hold::Off && n.newer.is_some());
        assert!(!mark_of(&project).exists());
        // (but told of others, and of their leaving)
        fs::write(
            mark_of(&project),
            serde_json::to_string(&person("Ada")).unwrap(),
        )
        .unwrap();
        assert!(matches!(quiet.look().hold, Hold::Theirs { .. }));
        until(&quiet, "left", |n| matches!(n.hold, Hold::Free(_)));
        fs::remove_file(mark_of(&project)).unwrap();
        assert_eq!(quiet.look().hold, Hold::Off);
        assert!(!mark_of(&project).exists());
        drop(quiet);
        fs::remove_dir_all(&dir).unwrap();
    }
}
