//! Turning tools: how each looks to the plane through the axis and how it cuts. Kept for the
//! user as a library of their own, and in a project with the turning job that uses them.

use crate::tooling::num;
use nurbix_mesh::turn::Shape;
use serde::{Deserialize, Serialize};

/// What a lathe tool is.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum LatheKind {
    /// An insert for the outside and the face.
    Turning,
    /// A boring bar.
    Boring,
    /// Grooving blades, outside and for a bore.
    Groove,
    InnerGroove,
    Parting,
    /// 60° threading tools, outside and for a bore.
    Thread,
    InnerThread,
    Drill,
}

impl LatheKind {
    pub fn label(self) -> &'static str {
        match self {
            LatheKind::Turning => "turning insert",
            LatheKind::Boring => "boring bar",
            LatheKind::Groove => "grooving blade",
            LatheKind::InnerGroove => "inside grooving blade",
            LatheKind::Parting => "parting blade",
            LatheKind::Thread => "threading tool",
            LatheKind::InnerThread => "inside threading tool",
            LatheKind::Drill => "drill",
        }
    }

    pub fn insert(self) -> bool {
        matches!(self, LatheKind::Turning | LatheKind::Boring)
    }

    pub fn blade(self) -> bool {
        matches!(
            self,
            LatheKind::Groove | LatheKind::InnerGroove | LatheKind::Parting
        )
    }

    /// Whether it goes into a hole made before.
    pub fn inner(self) -> bool {
        matches!(
            self,
            LatheKind::Boring | LatheKind::InnerGroove | LatheKind::InnerThread
        )
    }
}

/// A lathe tool and how it cuts.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LatheTool {
    /// Its place in the turret.
    pub number: u32,
    #[serde(default)]
    pub name: String,
    pub kind: LatheKind,
    /// An insert's nose radius, entering angle and point angle (degrees); a drill's point.
    #[serde(default)]
    pub nose: f64,
    #[serde(default)]
    pub lead: f64,
    #[serde(default)]
    pub point: f64,
    /// A blade's width, its corners' radius, how deep it cuts (0: not known).
    #[serde(default)]
    pub width: f64,
    #[serde(default)]
    pub corner: f64,
    #[serde(default)]
    pub depth: f64,
    /// A drill's diameter, and whether it is of carbide (else of high-speed steel).
    #[serde(default)]
    pub diameter: f64,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub carbide: bool,
    /// The narrowest hole it goes into and how far (0: not known).
    #[serde(default)]
    pub least: f64,
    #[serde(default)]
    pub reach: f64,
    /// Cutting speed (m/min), feeds along and down into the work (mm a turn), depth of cut.
    pub speed: f64,
    pub feed: f64,
    pub plunge: f64,
    #[serde(default)]
    pub cut: f64,
}

impl Default for LatheTool {
    fn default() -> Self {
        LatheTool {
            number: 1,
            name: String::new(),
            kind: LatheKind::Turning,
            nose: 0.0,
            lead: 0.0,
            point: 0.0,
            width: 0.0,
            corner: 0.0,
            depth: 0.0,
            diameter: 0.0,
            carbide: false,
            least: 0.0,
            reach: 0.0,
            speed: 150.0,
            feed: 0.2,
            plunge: 0.1,
            cut: 0.0,
        }
    }
}

impl LatheTool {
    /// The tool as the simulation has it.
    pub fn shape(&self) -> Shape {
        match self.kind {
            LatheKind::Turning | LatheKind::Boring => Shape::Insert {
                nose: self.nose.clamp(0.0, 25.0),
                lead: if self.lead > 0.0 {
                    self.lead.clamp(15.0, 120.0)
                } else {
                    95.0
                },
                point: if self.point > 0.0 {
                    self.point.clamp(10.0, 150.0)
                } else {
                    80.0
                },
            },
            LatheKind::Groove | LatheKind::InnerGroove | LatheKind::Parting => Shape::Blade {
                width: self.width.max(0.1),
                corner: self.corner.clamp(0.0, 0.5 * self.width.max(0.1)),
            },
            // (a threading tool: its point alone)
            LatheKind::Thread | LatheKind::InnerThread => Shape::Insert {
                nose: 0.0,
                lead: 60.0,
                point: 60.0,
            },
            LatheKind::Drill => Shape::Drill {
                diameter: self.diameter.max(0.1),
                point: self.drill_point(),
            },
        }
    }

    /// The angle of a drill's point (degrees).
    pub fn drill_point(&self) -> f64 {
        if self.point > 0.0 {
            self.point
        } else {
            118.0
        }
    }

    /// One line saying what it is, as a program can hold it: "T1 80 deg turning insert R0.8".
    pub fn describe(&self) -> String {
        self.said(self.kind.label()).replace('°', " deg")
    }

    /// [`LatheTool::describe`] in the interface's language.
    pub fn told(&self) -> String {
        self.said(crate::i18n::tr(self.kind.label()))
    }

    fn said(&self, kind: &str) -> String {
        let mut s = match self.kind {
            k if k.insert() => format!(
                "T{} {}° {kind} R{}",
                self.number,
                num(self.point),
                num(self.nose)
            ),
            k if k.blade() => format!("T{} {} mm {kind}", self.number, num(self.width)),
            LatheKind::Drill => format!("T{} D{} {kind}", self.number, num(self.diameter)),
            _ => format!("T{} {kind}", self.number),
        };
        if !self.name.trim().is_empty() {
            s += &format!(" ({})", self.name.trim());
        }
        s
    }
}

/// A start: common tools with moderate data for steel on a small lathe.
pub fn default_lathe_tools() -> Vec<LatheTool> {
    let insert = |number, kind, [nose, lead, point]: [f64; 3]| LatheTool {
        number,
        kind,
        nose,
        lead,
        point,
        ..LatheTool::default()
    };
    let blade = |number, kind, width, depth| LatheTool {
        number,
        kind,
        width,
        corner: 0.2,
        depth,
        speed: 90.0,
        feed: 0.08,
        plunge: 0.06,
        ..LatheTool::default()
    };
    let drill = |number, diameter: f64| LatheTool {
        number,
        kind: LatheKind::Drill,
        diameter,
        point: 118.0,
        reach: 5.0 * diameter,
        speed: 25.0,
        feed: 0.012 * diameter,
        plunge: 0.012 * diameter,
        ..LatheTool::default()
    };
    vec![
        LatheTool {
            speed: 160.0,
            feed: 0.25,
            plunge: 0.15,
            cut: 2.0,
            ..insert(1, LatheKind::Turning, [0.8, 95.0, 80.0])
        },
        LatheTool {
            speed: 200.0,
            feed: 0.12,
            plunge: 0.08,
            cut: 0.5,
            ..insert(2, LatheKind::Turning, [0.4, 93.0, 35.0])
        },
        blade(3, LatheKind::Groove, 3.0, 12.0),
        blade(4, LatheKind::Parting, 3.0, 30.0),
        LatheTool {
            speed: 90.0,
            ..insert(5, LatheKind::Thread, [0.0, 60.0, 60.0])
        },
        drill(6, 10.0),
        drill(7, 16.0),
        drill(8, 24.0),
        LatheTool {
            least: 14.0,
            reach: 50.0,
            speed: 140.0,
            feed: 0.12,
            plunge: 0.08,
            cut: 1.0,
            ..insert(9, LatheKind::Boring, [0.4, 95.0, 55.0])
        },
        LatheTool {
            least: 16.0,
            reach: 40.0,
            ..blade(10, LatheKind::InnerGroove, 2.0, 4.0)
        },
        LatheTool {
            least: 14.0,
            reach: 40.0,
            speed: 80.0,
            ..insert(11, LatheKind::InnerThread, [0.0, 60.0, 60.0])
        },
    ]
}

/// The library as saved, or the default one.
pub fn load_lathe_tools() -> Vec<LatheTool> {
    crate::prefs::beside("lathe-tools.json")
        .and_then(|p| std::fs::read_to_string(p).ok())
        .and_then(|t| serde_json::from_str(&t).ok())
        .unwrap_or_else(default_lathe_tools)
}

pub fn save_lathe_tools(tools: &[LatheTool]) -> Result<(), String> {
    let path = crate::prefs::beside("lathe-tools.json").ok_or("no configuration folder")?;
    if let Some(dir) = path.parent() {
        std::fs::create_dir_all(dir).map_err(|e| e.to_string())?;
    }
    let text = serde_json::to_string_pretty(tools).map_err(|e| e.to_string())?;
    std::fs::write(path, text).map_err(|e| e.to_string())
}
