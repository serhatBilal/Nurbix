//! Machine elements made from their sizes: gears of all kinds, bearings, keys, retaining rings,
//! pins and shaft seals, and the seats cut for them. Each stands on z = 0 about the z axis; its
//! values are in Properties and can be tied to parameters.

use nurbix_brep::Part;
use serde::{Deserialize, Serialize};

pub mod bearing;
pub mod gears;
pub mod insert;
pub mod mesh_of;
pub mod shaft;
pub mod wear;

pub use bearing::Bearing;
pub use gears::{Bevel, Gear, Rack, RingGear, Worm, WormWheel};
pub use shaft::{Circlip, Key, Pin, Seal, Seat};

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Element {
    Gear(Gear),
    RingGear(RingGear),
    Rack(Rack),
    Bevel(Bevel),
    Worm(Worm),
    WormWheel(WormWheel),
    Bearing(Bearing),
    Key(Key),
    Circlip(Circlip),
    Pin(Pin),
    Seal(Seal),
    /// What is cut away for a key or a ring.
    Seat(Seat),
}

/// What a value counts: how it is shown, and the least it may be.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Of {
    /// mm, at least this.
    Long(f64),
    /// mm, of either sign.
    Any,
    Count(f64),
    Degrees(f64, f64),
    /// In modules.
    Shift,
}

/// The number as it stands in a name.
pub(crate) fn num(v: f64) -> String {
    crate::expr::show(v)
}

/// A number of teeth or threads.
pub(crate) fn whole(v: f64) -> u32 {
    v.round().clamp(0.0, 1e6) as u32
}

impl Element {
    /// What it is, for lists and Properties.
    pub fn kind(&self) -> &'static str {
        match self {
            Element::Gear(_) => "Gear",
            Element::RingGear(_) => "Ring gear",
            Element::Rack(_) => "Rack",
            Element::Bevel(_) => "Bevel gear",
            Element::Worm(_) => "Worm",
            Element::WormWheel(_) => "Worm wheel",
            Element::Bearing(_) => "Bearing",
            Element::Key(_) => "Parallel key",
            Element::Circlip(_) => "Retaining ring",
            Element::Pin(_) => "Dowel pin",
            Element::Seal(_) => "Shaft seal",
            Element::Seat(s) => s.kind(),
        }
    }

    /// How it is called or ordered: "Gear m2 z24", "6205", "DIN 6885 A 8x7x40".
    pub fn name(&self) -> String {
        match self {
            Element::Gear(g) => g.name(),
            Element::RingGear(g) => g.name(),
            Element::Rack(g) => g.name(),
            Element::Bevel(g) => g.name(),
            Element::Worm(g) => g.name(),
            Element::WormWheel(g) => g.name(),
            Element::Bearing(b) => b.name(),
            Element::Key(k) => k.name(),
            Element::Circlip(c) => c.name(),
            Element::Pin(p) => p.name(),
            Element::Seal(s) => s.name(),
            Element::Seat(s) => s.kind().into(),
        }
    }

    pub fn part(&self) -> Result<Part, String> {
        match self {
            Element::Gear(g) => g.part(),
            Element::RingGear(g) => g.part(),
            Element::Rack(g) => g.part(),
            Element::Bevel(g) => g.part(),
            Element::Worm(g) => g.part(),
            Element::WormWheel(g) => g.part(),
            Element::Bearing(b) => b.part(),
            Element::Key(k) => k.part(),
            Element::Circlip(c) => c.part(),
            Element::Pin(p) => p.part(),
            Element::Seal(s) => s.part(),
            Element::Seat(s) => s.part(),
        }
    }

    /// Its values by the names Properties shows them under.
    pub fn values(&mut self) -> Vec<(&'static str, &mut f64, Of)> {
        match self {
            Element::Gear(g) => g.values(),
            Element::RingGear(g) => g.values(),
            Element::Rack(g) => g.values(),
            Element::Bevel(g) => g.values(),
            Element::Worm(g) => g.values(),
            Element::WormWheel(g) => g.values(),
            Element::Bearing(_) => Vec::new(),
            Element::Key(k) => vec![("Length", &mut k.length, Of::Long(1.0))],
            Element::Circlip(_) => Vec::new(),
            Element::Pin(p) => vec![("Length", &mut p.length, Of::Long(1.0))],
            Element::Seal(s) => vec![
                ("Shaft", &mut s.shaft, Of::Long(1.0)),
                ("Outer diameter", &mut s.outer, Of::Long(1.0)),
                ("Width", &mut s.width, Of::Long(1.0)),
            ],
            Element::Seat(s) => s.values(),
        }
    }

    /// What is on or off about it.
    pub fn flags(&mut self) -> Vec<(&'static str, &mut bool)> {
        match self {
            Element::Gear(g) => vec![("Herringbone", &mut g.double), ("Keyway", &mut g.key)],
            Element::RingGear(g) => vec![("Herringbone", &mut g.double)],
            Element::Bevel(g) => vec![("Keyway", &mut g.key)],
            Element::Worm(g) => vec![("Left-hand", &mut g.left), ("Keyway", &mut g.key)],
            Element::WormWheel(g) => vec![("Left-hand", &mut g.left), ("Keyway", &mut g.key)],
            _ => Vec::new(),
        }
    }

    /// The size out of a table, and all there are to choose from.
    pub fn sizes(&mut self) -> Option<(&mut String, Vec<String>)> {
        match self {
            Element::Bearing(b) => {
                let all = b.kind.sizes();
                Some((&mut b.size, all))
            }
            Element::Key(k) => Some((&mut k.size, Key::sizes())),
            Element::Circlip(c) => {
                let all = Circlip::sizes(c.inside);
                Some((&mut c.size, all))
            }
            Element::Pin(p) => Some((&mut p.size, Pin::sizes())),
            _ => None,
        }
    }

    pub fn value_mut(&mut self, field: &str) -> Option<&mut f64> {
        self.values()
            .into_iter()
            .find(|v| v.0 == field)
            .map(|v| v.1)
    }

    /// Whether it is a tool to be cut from a body.
    pub fn is_tool(&self) -> bool {
        matches!(self, Element::Seat(_))
    }
}

#[cfg(test)]
mod tests;
