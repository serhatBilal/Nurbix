//! A 3D mouse (a SpaceMouse and the like): the cap that is pushed, lifted and twisted to move
//! the view while the other hand works with the mouse. A thread of its own listens to it, on
//! Linux through the spacenavd service, on Windows and macOS to the device itself; the views
//! take what it says once a frame ([`step`]).
//!
//! The axes everywhere here: to the right, up, towards the viewer; turns about them are
//! right-handed.

use eframe::egui;
use std::collections::BTreeMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Mutex, MutexGuard, OnceLock, RwLock};

/// What the devices say when the cap is pushed as far as it goes.
const FULL: f64 = 350.0;

/// How the cap stands, 1 being all the way.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Cap {
    slide: [f64; 3],
    turn: [f64; 3],
}

#[derive(Default)]
struct State {
    cap: Cap,
    /// The buttons pressed and not taken yet, by their numbers here (see [`button_name`]).
    pressed: Vec<u8>,
    found: bool,
}

static STATE: Mutex<State> = Mutex::new(State {
    cap: Cap {
        slide: [0.0; 3],
        turn: [0.0; 3],
    },
    pressed: Vec::new(),
    found: false,
});
static CTX: OnceLock<egui::Context> = OnceLock::new();
static READER: OnceLock<std::thread::Thread> = OnceLock::new();
/// Listened to without the window being the one in front (tests).
static ALWAYS: AtomicBool = AtomicBool::new(false);

fn state() -> MutexGuard<'static, State> {
    STATE.lock().unwrap_or_else(|e| e.into_inner())
}

fn wake() {
    if let Some(ctx) = CTX.get() {
        ctx.request_repaint();
    }
}

/// The cap has been moved: the views go on by themselves until it is let go.
fn moved(cap: Cap) {
    let mut s = state();
    let still = s.cap == Cap::default();
    s.found = true;
    s.cap = cap;
    drop(s);
    if still {
        wake();
    }
}

fn pressed(button: u8) {
    let mut s = state();
    s.found = true;
    s.pressed.push(button);
    drop(s);
    wake();
}

fn set_found(on: bool) {
    let mut s = state();
    let was = std::mem::replace(&mut s.found, on);
    s.cap = Cap::default();
    drop(s);
    if was != on {
        wake();
    }
}

/// Listens from now on. In a `test` only where a service is named for it.
pub fn start(ctx: &egui::Context, test: bool) {
    ALWAYS.store(test, Ordering::Relaxed);
    if test && std::env::var_os("SPNAV_SOCKET").is_none() || CTX.set(ctx.clone()).is_err() {
        return;
    }
    let thread = std::thread::Builder::new().name("3d mouse".into());
    if let Ok(t) = thread.spawn(|| loop {
        reader::listen();
        // (looked for again when the window comes to the front: see `look`)
        std::thread::park();
    }) {
        let _ = READER.set(t.thread().clone());
    }
}

/// Looks for a device plugged in meanwhile.
pub fn look() {
    if let Some(t) = READER.get() {
        t.unpark();
    }
}

/// Whether there is one.
pub fn found() -> bool {
    state().found
}

/// How it is to move the view, kept in the preferences.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Choice {
    pub speed: f64,
    /// Turns keep the horizon level.
    pub level: bool,
    /// The view is moved, not the model.
    pub view: bool,
}

const FIRST: Choice = Choice {
    speed: 1.0,
    level: false,
    view: false,
};
static CHOICE: RwLock<Choice> = RwLock::new(FIRST);
/// The buttons given to other commands than they come with: number and the command's name in
/// the preferences, empty for none.
static BUTTONS: RwLock<BTreeMap<u8, String>> = RwLock::new(BTreeMap::new());

pub fn choice() -> Choice {
    *CHOICE.read().unwrap_or_else(|e| e.into_inner())
}

pub fn choose(c: Choice) {
    *CHOICE.write().unwrap_or_else(|e| e.into_inner()) = c;
    let kept = serde_json::json!({"speed": c.speed, "level": c.level, "view": c.view});
    crate::prefs::set("3d mouse", kept);
}

/// The choices kept in the preferences, put in force (at start).
pub fn load() {
    if let Some(v) = crate::prefs::get("3d mouse") {
        let speed = v["speed"].as_f64().unwrap_or(FIRST.speed);
        *CHOICE.write().unwrap_or_else(|e| e.into_inner()) = Choice {
            speed: speed.clamp(0.1, 5.0),
            level: v["level"].as_bool().unwrap_or(FIRST.level),
            view: v["view"].as_bool().unwrap_or(FIRST.view),
        };
    }
    if let Some(serde_json::Value::Object(all)) = crate::prefs::get("3d mouse buttons") {
        let read = |(n, id): (&String, &serde_json::Value)| {
            Some((n.parse().ok()?, id.as_str()?.to_string()))
        };
        let all = all.iter().filter_map(read).collect();
        *BUTTONS.write().unwrap_or_else(|e| e.into_inner()) = all;
    }
}

/// What button `n` was given: a command's name, or empty for none.
pub fn given(n: u8) -> Option<String> {
    let all = BUTTONS.read().unwrap_or_else(|e| e.into_inner());
    all.get(&n).cloned()
}

pub fn any_given() -> bool {
    let all = BUTTONS.read().unwrap_or_else(|e| e.into_inner());
    !all.is_empty()
}

/// Gives button `n` to a command (empty: to none; `None`: to the one it comes with).
pub fn give(n: u8, id: Option<&str>) {
    let mut all = BUTTONS.write().unwrap_or_else(|e| e.into_inner());
    match id {
        Some(id) => all.insert(n, id.into()),
        None => all.remove(&n),
    };
    keep(&all);
}

pub fn reset_buttons() {
    let mut all = BUTTONS.write().unwrap_or_else(|e| e.into_inner());
    all.clear();
    keep(&all);
}

fn keep(all: &BTreeMap<u8, String>) {
    let kept: serde_json::Map<_, _> = all
        .iter()
        .map(|(n, id)| (n.to_string(), id.as_str().into()))
        .collect();
    crate::prefs::set("3d mouse buttons", kept.into());
}

/// What is written on button `n`. The numbers are those of the keys the newer devices report.
pub fn button_name(n: u8) -> String {
    let text = match n {
        1 => "Menu",
        2 => "Fit",
        3 => "T",
        4 => "L",
        5 => "R",
        6 => "F",
        9 => "Roll",
        11 => "Iso",
        23 => "Esc",
        24 => "Alt",
        25 => "Shift",
        26 => "Ctrl",
        27 => "Lock",
        36 => "Enter",
        37 => "Del",
        77 => "11",
        78 => "12",
        103 => "V1",
        104 => "V2",
        105 => "V3",
        175 => "Tab",
        176 => "Space",
        13..=22 => return (n - 12).to_string(),
        _ => return format!("#{n}"),
    };
    text.into()
}

/// The buttons pressed since the last call.
pub fn take_pressed() -> Vec<u8> {
    std::mem::take(&mut state().pressed)
}

/// How far the view goes in a frame.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Moves {
    /// To the right and up, in heights of the view; towards the viewer as the logarithm of
    /// how many times larger it is seen.
    pub slide: [f64; 3],
    /// Radians about the axes.
    pub turn: [f64; 3],
}

/// Whether what it says is for this window: the one in front.
pub fn heard(ctx: &egui::Context) -> bool {
    ALWAYS.load(Ordering::Relaxed) || ctx.input(|i| i.focused)
}

/// What the cap does to the model in the frame that is being drawn, if it is not at rest.
pub fn step(ctx: &egui::Context) -> Option<Moves> {
    let cap = state().cap;
    if cap == Cap::default() {
        return None;
    }
    if !heard(ctx) {
        return None;
    }
    ctx.request_repaint();
    let dt = ctx.input(|i| i.stable_dt).min(0.1);
    Some(moves(cap, choice(), dt as f64))
}

/// The moves in `dt` seconds.
fn moves(cap: Cap, c: Choice, dt: f64) -> Moves {
    // (a light touch is finer than its share)
    let eased = |v: f64| v * (0.35 + 0.65 * v.abs().min(1.0));
    let by = if c.view { -c.speed } else { c.speed } * dt;
    let [x, y, z] = cap.slide.map(|v| eased(v) * by);
    Moves {
        slide: [x * 1.3, y * 1.3, z * 2.0],
        turn: cap.turn.map(|v| eased(v) * by * 2.4),
    }
}

/// The cap from what a device says of its axes: to the right, towards the viewer, down.
#[cfg(any(windows, target_os = "macos", test))]
fn device_axes(v: [f64; 3]) -> [f64; 3] {
    [v[0], -v[2], v[1]].map(|v| (v / FULL).clamp(-4.0, 4.0))
}

/// What a report of the device itself says: the cap in `cap`, the buttons held in `held`;
/// gives the ones pressed with it.
#[cfg(any(windows, target_os = "macos", test))]
fn report(data: &[u8], cap: &mut Cap, held: &mut Vec<u8>) -> Vec<u8> {
    let axes = |at: usize| {
        let v = data.get(at..at + 6)?;
        let v = [0, 2, 4].map(|k| i16::from_le_bytes([v[k], v[k + 1]]) as f64);
        Some(device_axes(v))
    };
    match data.first() {
        Some(1) => {
            cap.slide = axes(1).unwrap_or(cap.slide);
            // (some send all six at once)
            cap.turn = axes(7).unwrap_or(cap.turn);
        }
        Some(2) => cap.turn = axes(1).unwrap_or(cap.turn),
        Some(3) => {
            let bits = data[1..].iter().take(16).enumerate();
            let now: Vec<u8> = bits
                .flat_map(|(k, b)| {
                    let on = (0..8u8).filter(move |i| b >> i & 1 == 1);
                    on.map(move |i| 8 * k as u8 + i + 1)
                })
                .collect();
            let new = now.iter().filter(|n| !held.contains(n)).copied().collect();
            *held = now;
            return new;
        }
        _ => {}
    }
    Vec::new()
}

/// The device itself.
#[cfg(any(windows, target_os = "macos"))]
mod reader {
    use super::{report, Cap};
    use std::collections::BTreeSet;
    use std::ffi::CString;
    use std::sync::Mutex;

    /// The devices listened to.
    static OPEN: Mutex<BTreeSet<CString>> = Mutex::new(BTreeSet::new());

    fn open() -> std::sync::MutexGuard<'static, BTreeSet<CString>> {
        OPEN.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// Listens to every device there is that is not listened to yet, each in a thread of its
    /// own (a receiver is there beside a device on its cable, and says nothing).
    pub fn listen() {
        let api = match hidapi::HidApi::new() {
            Ok(api) => api,
            Err(e) => return log::warn!("3D mouse: {e}"),
        };
        for d in api.device_list() {
            // (3Dconnexion's own number and the one it had from Logitech; usage: a controller
            // of several axes)
            let maker = matches!(d.vendor_id(), 0x256f | 0x046d);
            if !maker || (d.usage_page(), d.usage()) != (1, 8) || open().contains(d.path()) {
                continue;
            }
            let device = match d.open_device(&api) {
                Ok(device) => device,
                Err(e) => {
                    log::warn!("3D mouse {:04x}: {e}", d.product_id());
                    continue;
                }
            };
            log::info!("3D mouse {:04x}", d.product_id());
            let path = d.path().to_owned();
            open().insert(path.clone());
            super::set_found(true);
            let thread = std::thread::Builder::new().name("3d mouse device".into());
            let _ = thread.spawn(move || {
                read(&device);
                let mut open = open();
                open.remove(&path);
                super::set_found(!open.is_empty());
            });
        }
    }

    /// Until it is unplugged.
    fn read(device: &hidapi::HidDevice) {
        let (mut cap, mut held) = (Cap::default(), Vec::new());
        let mut data = [0u8; 64];
        while let Ok(n) = device.read_timeout(&mut data, -1) {
            let was = cap;
            for b in report(&data[..n], &mut cap, &mut held) {
                super::pressed(b);
            }
            if cap != was {
                super::moved(cap);
            }
        }
    }
}

/// The words of the spacenavd service, version 1: a request to change the version is one
/// number, everything else eight.
#[cfg(any(all(unix, not(target_os = "macos")), test))]
mod service {
    use super::{Cap, FULL};

    const TAG: i32 = 0x7faa_0000;
    pub const VERSION: i32 = TAG | 0x5500 | 1;
    pub const BUTTONS: i32 = TAG | 0x2003;

    #[derive(Debug, PartialEq)]
    pub enum Said {
        Version,
        /// How many buttons the device has; none without a device.
        Buttons(Option<i32>),
        Cap(Cap),
        Pressed(i32),
        /// Another device, or none any more.
        Device,
        Other,
    }

    /// What has come and is not read yet.
    #[derive(Default)]
    pub struct Heard(pub Vec<u8>);

    impl Heard {
        pub fn next(&mut self) -> Option<Said> {
            let word = |v: &[u8], k: usize| {
                let b = v.get(4 * k..4 * k + 4)?;
                Some(i32::from_ne_bytes([b[0], b[1], b[2], b[3]]))
            };
            if word(&self.0, 0)? & !0xff == VERSION & !0xff {
                self.0.drain(..4);
                return Some(Said::Version);
            }
            let mut w = [0i32; 8];
            for (k, w) in w.iter_mut().enumerate() {
                *w = word(&self.0, k)?;
            }
            self.0.drain(..32);
            let axes = |v: &[i32]| {
                // (its third axis points away from the viewer)
                [v[0], v[1], -v[2]].map(|v| (v as f64 / FULL).clamp(-4.0, 4.0))
            };
            Some(match w[0] {
                BUTTONS => Said::Buttons((w[7] >= 0).then_some(w[1])),
                0 => Said::Cap(Cap {
                    slide: axes(&w[1..4]),
                    turn: axes(&w[4..7]),
                }),
                1 => Said::Pressed(w[1]),
                3 => Said::Device,
                _ => Said::Other,
            })
        }
    }

    /// The number here of button `b` of a device with `all` buttons, which the service counts
    /// from 0 in an order of its own.
    pub fn button(all: i32, b: i32) -> u8 {
        let b = b.clamp(0, 200) as u8;
        // the SpaceMouse Pro and the Enterprise
        let pro = [13, 14, 15, 16, 1, 2, 3, 5, 6, 9, 27, 23, 24, 25, 26];
        let enterprise = [
            13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 77, 78, 1, 2, 3, 5, 6, 9, 23, 24, 25, 26, 27,
            36, 37, 175, 176, 103, 104, 105, 11,
        ];
        let named = match all {
            15 => pro.get(b as usize),
            31 => enterprise.get(b as usize),
            _ => None,
        };
        named.copied().unwrap_or(b + 1)
    }
}

/// Through the spacenavd service.
#[cfg(all(unix, not(target_os = "macos")))]
mod reader {
    use super::service::{button, Heard, Said, BUTTONS, VERSION};
    use std::io::{Read, Write};
    use std::os::unix::net::UnixStream;
    use std::time::Duration;

    fn connect() -> Option<UnixStream> {
        if let Some(p) = std::env::var_os("SPNAV_SOCKET") {
            return UnixStream::connect(p).ok();
        }
        let own = std::env::var_os("XDG_RUNTIME_DIR").map(std::path::PathBuf::from);
        let own = own.and_then(|d| UnixStream::connect(d.join("spnav.sock")).ok());
        own.or_else(|| UnixStream::connect("/var/run/spnav.sock").ok())
    }

    /// Until the service ends.
    pub fn listen() {
        if let Some(mut s) = connect() {
            if let Err(e) = read(&mut s) {
                log::info!("3D mouse: {e}");
            }
            super::set_found(false);
        }
    }

    fn read(s: &mut UnixStream) -> std::io::Result<()> {
        let ask = |s: &mut UnixStream| {
            let mut words = [0u8; 32];
            words[..4].copy_from_slice(&BUTTONS.to_ne_bytes());
            s.write_all(&words)
        };
        s.write_all(&VERSION.to_ne_bytes())?;
        s.set_read_timeout(Some(Duration::from_millis(300)))?;
        let (mut heard, mut waiting) = (Heard::default(), true);
        let mut buttons = 0;
        let mut data = [0u8; 1024];
        loop {
            let n = match s.read(&mut data) {
                Ok(0) => return Ok(()),
                Ok(n) => n,
                Err(e) if e.kind() == std::io::ErrorKind::Interrupted => continue,
                Err(_) if waiting => {
                    // an old one, which took the number for how strongly to answer: as it was
                    waiting = false;
                    s.set_read_timeout(None)?;
                    s.write_all(&1.0f32.to_ne_bytes())?;
                    continue;
                }
                Err(e) => return Err(e),
            };
            heard.0.extend_from_slice(&data[..n]);
            while let Some(said) = heard.next() {
                match said {
                    Said::Version => {
                        waiting = false;
                        s.set_read_timeout(None)?;
                        ask(s)?;
                    }
                    Said::Buttons(n) => {
                        buttons = n.unwrap_or(0);
                        super::set_found(n.is_some());
                    }
                    Said::Cap(cap) => super::moved(cap),
                    Said::Pressed(b) => super::pressed(button(buttons, b)),
                    Said::Device => ask(s)?,
                    Said::Other => {}
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::service::{button, Heard, Said, BUTTONS, VERSION};
    use super::*;

    #[test]
    fn the_device_and_the_service_say_the_same() {
        // pushed to the right, lifted and twisted counterclockwise (seen from above): the
        // device's axes point right, towards the hand and down, the service's right, up, away
        let words = |w: [i16; 3]| w.iter().flat_map(|v| v.to_le_bytes()).collect::<Vec<u8>>();
        let (mut cap, mut held) = (Cap::default(), Vec::new());
        let slide = [vec![1u8], words([350, 70, -175])].concat();
        let turn = [vec![2u8], words([0, 35, -350])].concat();
        assert!(report(&slide, &mut cap, &mut held).is_empty());
        report(&turn, &mut cap, &mut held);
        let want = Cap {
            slide: [1.0, 0.5, 0.2],
            turn: [0.0, 1.0, 0.1],
        };
        assert_eq!(cap, want);
        // all six in one report
        let mut cap = Cap::default();
        let all = [vec![1u8], words([350, 70, -175]), words([0, 35, -350])].concat();
        report(&all, &mut cap, &mut held);
        assert_eq!(cap, want);
        let frame = |w: [i32; 8]| w.iter().flat_map(|v| v.to_ne_bytes()).collect::<Vec<u8>>();
        let mut heard = Heard(VERSION.to_ne_bytes().to_vec());
        heard.0.extend(frame([0, 350, 175, -70, 0, 350, -35, 16]));
        heard.0.extend(frame([BUTTONS, 15, 0, 0, 0, 0, 0, 0]));
        heard.0.extend(frame([BUTTONS, 0, 0, 0, 0, 0, 0, -1]));
        heard.0.extend(&frame([1, 5, 1, 0, 0, 0, 0, 0])[..20]);
        assert_eq!(heard.next(), Some(Said::Version));
        assert_eq!(heard.next(), Some(Said::Cap(want)));
        assert_eq!(heard.next(), Some(Said::Buttons(Some(15))));
        assert_eq!(heard.next(), Some(Said::Buttons(None)));
        // (the rest has not come yet)
        assert_eq!(heard.next(), None);
        heard.0.extend([0; 12]);
        assert_eq!(heard.next(), Some(Said::Pressed(5)));
    }

    #[test]
    fn buttons_are_known_by_what_is_written_on_them() {
        let (mut cap, mut held) = (Cap::default(), Vec::new());
        // "Fit" of any device, then "1" as well: only what is new is pressed
        assert_eq!(report(&[3, 2, 0, 0, 0], &mut cap, &mut held), [2]);
        assert_eq!(report(&[3, 2, 0x10, 0, 0], &mut cap, &mut held), [13]);
        assert!(report(&[3, 0, 0, 0, 0], &mut cap, &mut held).is_empty());
        assert_eq!(button_name(13), "1");
        // the service counts a Pro's from its "1"
        assert_eq!((button(15, 0), button(15, 5)), (13, 2));
        assert_eq!((button(31, 13), button(31, 30)), (2, 11));
        assert_eq!((button(2, 0), button(2, 1)), (1, 2));
    }

    #[test]
    fn twice_as_long_goes_twice_as_far() {
        let cap = Cap {
            slide: [0.5, 0.0, -1.0],
            turn: [0.0, 1.0, 0.0],
        };
        let a = moves(cap, FIRST, 0.016);
        let b = moves(cap, FIRST, 0.032);
        assert!((b.slide[2] - 2.0 * a.slide[2]).abs() < 1e-12 && a.slide[2] < 0.0);
        assert!((b.turn[1] - 2.0 * a.turn[1]).abs() < 1e-12 && a.turn[1] > 0.0);
        let back = Choice {
            view: true,
            ..FIRST
        };
        assert_eq!(moves(cap, back, 0.016).slide[0], -a.slide[0]);
    }
}
