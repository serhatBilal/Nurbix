//! The tools at hand and how they cut: kept for the user as a library, and in a project with
//! the machining job that uses them.

use nurbix_mesh::finish::Cutter;
use nurbix_mesh::stock::{Shape, Tool};
use serde::{Deserialize, Serialize};

/// What a tool is.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum ToolKind {
    Flat,
    Ball,
    /// A flat end mill with round corners (`corner`).
    Bull,
    /// A V-bit of included angle `angle`.
    VBit,
    /// A drill with a point of included angle `angle`.
    Drill,
    /// A right-hand tap of `pitch`.
    Tap,
    /// A reamer or a boring bar: in and out at the feed.
    Reamer,
    /// A touch probe with a ball of `diameter`: it turns off nothing and never turns itself. Its
    /// feeds are those of its first touch and of its second one.
    Probe,
}

impl ToolKind {
    pub const ALL: [ToolKind; 8] = [
        ToolKind::Flat,
        ToolKind::Ball,
        ToolKind::Bull,
        ToolKind::VBit,
        ToolKind::Drill,
        ToolKind::Tap,
        ToolKind::Reamer,
        ToolKind::Probe,
    ];

    pub fn label(self) -> &'static str {
        match self {
            ToolKind::Flat => "flat end mill",
            ToolKind::Ball => "ball end mill",
            ToolKind::Bull => "bull-nose end mill",
            ToolKind::VBit => "V-bit",
            ToolKind::Drill => "drill",
            ToolKind::Tap => "tap",
            ToolKind::Reamer => "reamer",
            ToolKind::Probe => "touch probe",
        }
    }

    /// Whether it cuts sideways too.
    pub fn mills(self) -> bool {
        matches!(self, ToolKind::Flat | ToolKind::Ball | ToolKind::Bull)
    }

    /// Whether it only goes in and out of holes.
    pub fn holes(self) -> bool {
        matches!(self, ToolKind::Drill | ToolKind::Tap | ToolKind::Reamer)
    }
}

/// A tool of the library and how it cuts.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ToolDef {
    /// Its pocket in the tool changer (`T` number).
    pub number: u32,
    pub name: String,
    pub kind: ToolKind,
    pub diameter: f64,
    /// A bull-nose's corner radius.
    #[serde(default)]
    pub corner: f64,
    /// A V-bit's or a drill point's included angle (degrees).
    #[serde(default)]
    pub angle: f64,
    /// Feeds (mm/min) and speed (rpm).
    pub feed: f64,
    pub plunge: f64,
    pub spindle: f64,
    /// Depth of cut and stepover (a share of the diameter) for end mills.
    #[serde(default)]
    pub stepdown: f64,
    #[serde(default)]
    pub stepover: f64,
    /// A tap's way per turn.
    #[serde(default)]
    pub pitch: f64,
    /// How far above its tip it cuts (0: not known, three diameters taken).
    #[serde(default)]
    pub flute: f64,
    /// How far it sticks out of its holder, and how wide that is (0: not known, not checked).
    #[serde(default)]
    pub reach: f64,
    #[serde(default)]
    pub holder: f64,
    /// Of high-speed steel, not of carbide (none: not said, see [`ToolDef::of_hss`]).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub hss: Option<bool>,
    /// How many teeth cut (0: not said, see [`ToolDef::cuts`]).
    #[serde(default)]
    pub teeth: u32,
}

impl Default for ToolDef {
    fn default() -> Self {
        ToolDef {
            number: 1,
            name: String::new(),
            kind: ToolKind::Flat,
            diameter: 6.0,
            corner: 0.0,
            angle: 0.0,
            feed: 800.0,
            plunge: 200.0,
            spindle: 12000.0,
            stepdown: 2.0,
            stepover: 0.4,
            pitch: 0.0,
            flute: 0.0,
            reach: 0.0,
            holder: 0.0,
            hss: None,
            teeth: 0,
        }
    }
}

impl ToolDef {
    /// The kind of cutter a 3-axis finish takes it as, if it is an end mill.
    pub fn cutter(&self) -> Option<Cutter> {
        match self.kind {
            ToolKind::Flat => Some(Cutter::Flat),
            ToolKind::Ball => Some(Cutter::Ball),
            ToolKind::Bull => Some(Cutter::Bull),
            _ => None,
        }
    }

    /// The tool as the stock simulation has it.
    pub fn solid(&self) -> Tool {
        Tool {
            shape: match self.kind {
                ToolKind::Ball | ToolKind::Probe => Shape::Ball,
                ToolKind::Bull => Shape::Bull(self.corner),
                ToolKind::VBit => Shape::Point(if self.angle > 0.0 { self.angle } else { 90.0 }),
                ToolKind::Drill => Shape::Point(self.point()),
                ToolKind::Flat | ToolKind::Tap | ToolKind::Reamer => Shape::Flat,
            },
            // (parts are drawn with the holes threads are cut in, not with the threads)
            diameter: match self.kind {
                ToolKind::Tap => (self.diameter - self.pitch.max(0.0)).max(0.1 * self.diameter),
                _ => self.diameter,
            },
            flute: match self.kind {
                _ if self.flute > 0.0 => self.flute,
                k if k.mills() => 3.0 * self.diameter,
                _ => 0.0,
            },
            reach: self.reach,
            holder: self.holder,
        }
    }

    /// Whether it is of high-speed steel: as said, or as most of its kind are. (A drill taken for
    /// carbide that is not would burn; the other way round it is only slow.)
    pub fn of_hss(&self) -> bool {
        (self.hss).unwrap_or(matches!(
            self.kind,
            ToolKind::Drill | ToolKind::Tap | ToolKind::Reamer
        ))
    }

    /// How many teeth it cuts with: as said, as its name says ("3 flutes"), or as most have.
    pub fn cuts(&self) -> u32 {
        if self.teeth > 0 {
            return self.teeth;
        }
        let words: Vec<&str> = self.name.split_whitespace().collect();
        let said = words.windows(2).find_map(|w| {
            let n = w[0].parse::<u32>().ok()?;
            let word = w[1].to_lowercase();
            let teeth = ["flute", "teeth", "tooth", "ağız", "ağızlı", "diş"];
            (teeth.iter().any(|t| word.starts_with(t)) && (1..=40).contains(&n)).then_some(n)
        });
        said.unwrap_or(match self.kind {
            ToolKind::Ball | ToolKind::Drill | ToolKind::VBit => 2,
            ToolKind::Flat | ToolKind::Bull | ToolKind::Tap => 3,
            ToolKind::Reamer => 6,
            ToolKind::Probe => 1,
        })
    }

    /// The angle of a drill's point (degrees).
    pub fn point(&self) -> f64 {
        if self.angle > 0.0 {
            self.angle
        } else {
            118.0
        }
    }

    /// [`ToolDef::describe`] in the interface's language.
    pub fn told(&self) -> String {
        self.said(crate::i18n::tr(self.kind.label()))
    }

    /// One line saying what it is: "T3 D6 flat end mill".
    pub fn describe(&self) -> String {
        self.said(self.kind.label())
    }

    fn said(&self, kind: &str) -> String {
        let mut s = format!("T{} D{}", self.number, num(self.diameter));
        if self.kind == ToolKind::Tap && self.pitch > 0.0 {
            s = format!(
                "T{} M{}×{}",
                self.number,
                num(self.diameter),
                num(self.pitch)
            );
        }
        s += &format!(" {kind}");
        if !self.name.trim().is_empty() {
            s += &format!(" ({})", self.name.trim());
        }
        s
    }
}

/// A number with up to three decimals, trailing zeros dropped.
pub fn num(v: f64) -> String {
    let s = format!("{v:.3}");
    s.trim_end_matches('0').trim_end_matches('.').to_string()
}

/// A touch probe as most are: a ball of 6 mm on a stylus of 50 under a body of 40.
pub fn probe(number: u32) -> ToolDef {
    ToolDef {
        number,
        kind: ToolKind::Probe,
        diameter: 6.0,
        feed: 200.0,
        plunge: 40.0,
        spindle: 0.0,
        stepdown: 0.0,
        stepover: 0.0,
        reach: 50.0,
        holder: 40.0,
        ..ToolDef::default()
    }
}

/// A start: common tools with moderate data for aluminium on a small machine.
pub fn default_library() -> Vec<ToolDef> {
    let mill = |number, name: &str, kind, diameter, [feed, plunge, spindle]: [f64; 3]| ToolDef {
        number,
        name: name.into(),
        kind,
        diameter,
        feed,
        plunge,
        spindle,
        ..ToolDef::default()
    };
    let drill = |number, name: &str, diameter, feed, spindle| ToolDef {
        angle: 118.0,
        stepdown: 0.0,
        stepover: 0.0,
        ..mill(
            number,
            name,
            ToolKind::Drill,
            diameter,
            [feed, feed, spindle],
        )
    };
    let flat = ToolKind::Flat;
    vec![
        mill(1, "3 flutes", flat, 6.0, [800.0, 200.0, 12000.0]),
        ToolDef {
            stepdown: 0.5,
            stepover: 0.15,
            ..mill(2, "", ToolKind::Ball, 3.0, [1000.0, 250.0, 18000.0])
        },
        ToolDef {
            stepdown: 1.0,
            ..mill(3, "2 flutes", flat, 3.0, [600.0, 150.0, 18000.0])
        },
        ToolDef {
            corner: 1.0,
            stepdown: 3.0,
            ..mill(4, "", ToolKind::Bull, 10.0, [1000.0, 250.0, 10000.0])
        },
        ToolDef {
            angle: 90.0,
            stepdown: 0.0,
            stepover: 0.0,
            ..mill(
                5,
                "engraving",
                ToolKind::VBit,
                12.0,
                [600.0, 200.0, 16000.0],
            )
        },
        drill(6, "for M8 taps", 6.8, 120.0, 2500.0),
        ToolDef {
            stepdown: 3.0,
            ..mill(7, "3 flutes", flat, 12.0, [1000.0, 250.0, 8000.0])
        },
        drill(8, "for M5 taps", 4.2, 150.0, 4000.0),
        ToolDef {
            pitch: 1.25,
            stepdown: 0.0,
            stepover: 0.0,
            ..mill(9, "", ToolKind::Tap, 8.0, [625.0, 625.0, 500.0])
        },
        probe(10),
    ]
}

/// The library as saved, or the default one.
pub fn load_library() -> Vec<ToolDef> {
    crate::prefs::beside("tools.json")
        .and_then(|p| std::fs::read_to_string(p).ok())
        .and_then(|t| serde_json::from_str(&t).ok())
        .unwrap_or_else(default_library)
}

pub fn save_library(tools: &[ToolDef]) -> Result<(), String> {
    let path = crate::prefs::beside("tools.json").ok_or("no configuration folder")?;
    if let Some(dir) = path.parent() {
        std::fs::create_dir_all(dir).map_err(|e| e.to_string())?;
    }
    let text = serde_json::to_string_pretty(tools).map_err(|e| e.to_string())?;
    std::fs::write(path, text).map_err(|e| e.to_string())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_library_is_written_and_read_back() {
        let tools = default_library();
        let text = serde_json::to_string(&tools).unwrap();
        assert!(text.contains("\"kind\":\"v-bit\"") && text.contains("\"kind\":\"bull\""));
        let back: Vec<ToolDef> = serde_json::from_str(&text).unwrap();
        assert_eq!(back, tools);
        // an entry written without the optional fields reads with them naught
        let old = r#"[{"number":9,"name":"x","kind":"ball","diameter":2.0,"feed":500.0,"plunge":100.0,"spindle":20000.0}]"#;
        let t: Vec<ToolDef> = serde_json::from_str(old).unwrap();
        assert_eq!((t[0].stepover, t[0].corner), (0.0, 0.0));
        assert_eq!(t[0].describe(), "T9 D2 ball end mill (x)");
        let tap = tools.iter().find(|t| t.kind == ToolKind::Tap).unwrap();
        assert_eq!(tap.describe(), "T9 M8×1.25 tap");
        // each number once
        let mut numbers: Vec<u32> = tools.iter().map(|t| t.number).collect();
        numbers.dedup();
        assert_eq!(numbers.len(), tools.len());
    }
}
