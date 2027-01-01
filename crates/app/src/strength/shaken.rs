//! Studies of what changes in time: loads or supports swinging at a range of frequencies,
//! running their course, or shaking as a spectrum says. See [`nurbix_fea::response`].

use super::*;
use nurbix_fea::response::{Drive, Reduced};
use nurbix_fea::{Modes, Problem};

/// The acceleration of gravity (mm/s²).
const G: f64 = 9806.65;
/// The most modes an answer is made of.
const MOST: usize = 40;
/// How many pictures the movement in time is shown in.
const FRAMES: usize = 90;

/// How the loads or the shake go in time.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum Pulse {
    /// There at once, and it stays.
    #[default]
    Sudden,
    Square,
    HalfSine,
    Triangle,
    /// Growing evenly, gone at once.
    Sawtooth,
    /// Times (ms) and shares of the whole.
    Table(Vec<[f64; 2]>),
}

impl Pulse {
    pub fn all() -> [Pulse; 6] {
        let table = Pulse::Table(vec![[0.0, 0.0], [5.0, 1.0], [20.0, 0.0]]);
        [
            Pulse::Sudden,
            Pulse::Square,
            Pulse::HalfSine,
            Pulse::Triangle,
            Pulse::Sawtooth,
            table,
        ]
    }

    pub fn label(&self) -> &'static str {
        match self {
            Pulse::Sudden => "there at once, and stays",
            Pulse::Square => "on and off",
            Pulse::HalfSine => "half a sine",
            Pulse::Triangle => "up and down evenly",
            Pulse::Sawtooth => "up evenly, off at once",
            Pulse::Table(_) => "a table",
        }
    }

    /// Times and shares, `lasts` being the pulse's time.
    fn course(&self, lasts: f64) -> Vec<[f64; 2]> {
        match self {
            Pulse::Sudden => vec![[0.0, 1.0]],
            Pulse::Square => vec![[0.0, 1.0], [lasts, 1.0], [lasts, 0.0]],
            // (chords as far outside as inside the curve would be: 0.03 % at the top)
            Pulse::HalfSine => (0..=64)
                .map(|k| f64::from(k) / 64.0)
                .map(|t| [t * lasts, (t * std::f64::consts::PI).sin()])
                .collect(),
            Pulse::Triangle => vec![[0.0, 0.0], [0.5 * lasts, 1.0], [lasts, 0.0]],
            Pulse::Sawtooth => vec![[0.0, 0.0], [lasts, 1.0], [lasts, 0.0]],
            Pulse::Table(t) => t.clone(),
        }
    }
}

/// What a study of vibration asks besides what holds the body and acts on it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Shaking {
    /// The damping of every mode, in percent of the critical one.
    pub damping: f64,
    /// What holds the body shakes along this, in g, and the loads are left out.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub base: Option<[f64; 3]>,
    /// The frequencies looked at (Hz); up to 0: as far as the modes asked for go.
    pub range: [f64; 2],
    pub pulse: Pulse,
    /// How long a pulse lasts, and how long the body is looked at; 0: some swings after it (ms).
    pub lasts: f64,
    pub until: f64,
    /// The levels of a random shake: Hz, and g²/Hz or the loads' share² per Hz.
    pub levels: Vec<[f64; 2]>,
}

impl Default for Shaking {
    fn default() -> Shaking {
        Shaking {
            damping: 2.0,
            base: None,
            range: [0.0, 0.0],
            pulse: Pulse::Sudden,
            lasts: 11.0,
            until: 0.0,
            // (the usual screening test of electronics: 6 g in all)
            levels: vec![[20.0, 0.01], [80.0, 0.04], [350.0, 0.04], [2000.0, 0.007]],
        }
    }
}

impl Shaking {
    pub(super) fn check(&self, study: &Study) -> Result<(), String> {
        let d = self.damping;
        if !(d > 0.0 && d < 100.0) {
            return Err("the damping has to be more than nothing and less than critical".into());
        }
        if !study.acts.iter().any(|a| a.what.holds()) {
            return Err("nothing holds the body: hold a face".into());
        }
        let loads = study
            .acts
            .iter()
            .any(|a| !a.what.holds() && !a.what.is_heat());
        match self.base {
            Some(b) if b == [0.0; 3] => Err("say which way it is shaken".into()),
            None if !loads => {
                Err("nothing acts on the body: put a load on it, or let what holds it shake".into())
            }
            _ if study.model != As::Solid => {
                Err("vibration is worked out of solids only: take it as a solid".into())
            }
            _ if study.join != Join::Alone => {
                Err("vibration is worked out of one body alone".into())
            }
            _ => Ok(()),
        }
    }

    /// The whole shake a spectrum is of: its root mean square.
    pub fn whole(&self) -> f64 {
        let under = |w: &[[f64; 2]]| {
            let ([f0, s0], [f1, s1]) = (w[0], w[1]);
            let by = (s1 / s0).ln() / (f1 / f0).ln();
            match (by + 1.0).abs() < 1e-9 {
                true => s0 * f0 * (f1 / f0).ln(),
                false => s0 * f0 / (by + 1.0) * ((f1 / f0).powf(by + 1.0) - 1.0),
            }
        };
        self.levels
            .windows(2)
            .map(under)
            .sum::<f64>()
            .max(0.0)
            .sqrt()
    }
}

/// The modes an answer needs: as many as asked for, and on until they reach `up` (Hz).
fn modes_to(p: &Problem, count: usize, up: f64) -> Result<Modes, String> {
    let mut count = count.clamp(1, MOST);
    loop {
        let found = nurbix_fea::modes(p.mesh, p.material, &p.fixed, &p.slides, count, 1e-4)?;
        let top = found.modes.last().map_or(0.0, |m| m.frequency);
        if top >= up || count == MOST || found.modes.len() < count {
            return Ok(found);
        }
        count = (2 * count).min(MOST);
    }
}

/// The swing `re cos − im sin` begun where it is at its farthest.
fn from_farthest(re: &[Vec3], im: &[Vec3]) -> [Vec<Vec3>; 2] {
    let sum = |a: &[Vec3], b: &[Vec3]| a.iter().zip(b).map(|(a, b)| a.dot(*b)).sum::<f64>();
    let turn = 0.5 * (-2.0 * sum(re, im)).atan2(sum(re, re) - sum(im, im));
    let (s, c) = turn.sin_cos();
    let both = || re.iter().zip(im);
    [
        both().map(|(a, b)| *a * c - *b * s).collect(),
        both().map(|(a, b)| *a * s + *b * c).collect(),
    ]
}

/// The colours and the largest figures of an answer.
fn told(out: &mut Outcome, skin: &mut Skin, study: &Study, von: Vec<f64>, moved: Vec<f64>) {
    let most = |v: &[f64]| v.iter().copied().fold(0.0, f64::max);
    largest(out, study, most(&von), most(&moved));
    let safe = (von.iter())
        .map(|v| (study.stuff.yields / v.max(1e-12)).min(100.0))
        .collect();
    skin.fields.push((Measure::Stress, von));
    skin.fields.push((Measure::Moved, moved));
    skin.fields.push((Measure::Safety, safe));
}

/// Works the answer out for the corners `nodes` of `skin`.
pub(super) fn work(
    study: &Study,
    p: &Problem,
    (mut skin, nodes): (Skin, &[u32]),
    out: &mut Outcome,
    go: &dyn Fn(f64) -> bool,
) -> Result<(), String> {
    let s = &study.shaking;
    let drive = match s.base {
        Some(b) => Drive::Shake(v3(b) * G),
        None => Drive::Loads,
    };
    // how high the modes have to go: what swings slower than they do is followed at once
    let up = match study.kind {
        Kind::Harmonic => 1.5 * s.range[1],
        Kind::Random => s.levels.last().map_or(0.0, |l| 1.5 * l[0]),
        _ => match s.pulse {
            Pulse::Sudden | Pulse::Table(_) => 0.0,
            _ => 4000.0 / s.lasts.max(1e-9),
        },
    };
    let modes = modes_to(p, study.count, up)?;
    if !go(0.6) {
        return Err("stopped".into());
    }
    let first = (modes.modes.first()).map_or(0.0, |m| m.frequency);
    let top = (modes.modes.last()).map_or(0.0, |m| m.frequency);
    let all: Vec<String> = (modes.modes.iter().take(6))
        .map(|m| short(m.frequency))
        .collect();
    out.figure("natural frequencies", format!("{} Hz", all.join(", ")));
    if top < up {
        out.notes.push(format!(
            "the modes it is made of go up to {} Hz: above two thirds of that it is only near",
            short(top)
        ));
    }
    let r = Reduced::new(p, &modes, drive, 0.01 * s.damping, nodes)?;
    match study.kind {
        Kind::Harmonic => {
            let (from, mut to) = (s.range[0].max(0.0), s.range[1]);
            if to <= 0.0 {
                to = match modes.modes.len() {
                    1 => 1.5 * top,
                    _ => top / 1.5,
                }
                .max(1.2 * first);
            }
            if to <= from {
                return Err("the range of frequencies ends before it begins".into());
            }
            out.curve = r.sweep(from, to, 240);
            let worst = (out.curve.iter()).fold([from, 0.0, 0.0], |a, b| match b[2] > a[2] {
                true => *b,
                false => a,
            });
            let at = r.at(worst[0]);
            out.figure("worst frequency", format!("{} Hz", short(worst[0])));
            let still = r.at(0.0).moved.into_iter().fold(0.0, f64::max);
            skin.moves = from_farthest(&at.re, &at.im).into();
            told(out, &mut skin, study, at.von_mises, at.moved);
            if still > 0.0 {
                let times = worst[1] / still;
                out.figure(
                    "beside a still load",
                    format!("{} times as far", short(times)),
                );
            }
        }
        Kind::Random => {
            let n = r.noise(&s.levels)?;
            let whole = s.whole();
            let unit = if s.base.is_some() { " g" } else { "" };
            out.figure("whole shake (RMS)", format!("{}{unit}", short(whole)));
            let rms = |v: &[f64]| v.iter().copied().fold(0.0, f64::max);
            out.figure(
                "stress most of the time (RMS)",
                format!("{} MPa", short(rms(&n.von_mises))),
            );
            // (three times the root mean square is passed for 0.3 % of the time)
            let three = |v: Vec<f64>| v.into_iter().map(|v| 3.0 * v).collect();
            told(out, &mut skin, study, three(n.von_mises), three(n.moved));
            out.notes.push(THRICE.into());
        }
        _ => {
            let lasts = match &s.pulse {
                Pulse::Sudden => 0.0,
                Pulse::Table(t) => t.last().map_or(0.0, |t| t[0]),
                _ if s.lasts <= 0.0 => return Err("say how long the pulse lasts".into()),
                _ => s.lasts,
            };
            let until = match s.until > 0.0 {
                true => s.until,
                false => lasts + 8000.0 / first.max(1e-9),
            };
            let course: Vec<[f64; 2]> = (s.pulse.course(s.lasts).iter())
                .map(|c| [1e-3 * c[0], c[1]])
                .collect();
            let run = r.run(&course, 1e-3 * until, FRAMES)?;
            out.curve = run.curve.iter().map(|c| [1e3 * c[0], c[1], c[2]]).collect();
            let worst = (out.curve.iter()).fold([0.0; 3], |a, b| match b[2] > a[2] {
                true => *b,
                false => a,
            });
            told(out, &mut skin, study, run.von_mises, run.moved);
            out.figure("most at", format!("{} ms", short(worst[0])));
            out.times = run.frames.iter().map(|f| 1e3 * f.0).collect();
            out.worst = (0..out.times.len())
                .min_by(|a, b| {
                    let off = |k: usize| (out.times[k] - worst[0]).abs();
                    off(*a).total_cmp(&off(*b))
                })
                .unwrap_or(0);
            skin.moves = run.frames.into_iter().map(|f| f.1).collect();
            if run.step > 0.125 {
                out.notes.push("so long a time is looked at only now and then: the fastest swings may go a little farther than told".into());
            }
        }
    }
    out.skins.push(skin);
    Ok(())
}

const THRICE: &str = "the colours and the largest figures are three times the root mean square: a random shake goes beyond that for 0.3 % of the time";
