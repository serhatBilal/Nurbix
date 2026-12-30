//! The gears of [`Element`](super::Element): sizes as a drawing gives them (mm and degrees),
//! made by `nurbix_brep::gear`.

use super::shaft::keyway_of;
use super::{num, whole, Of};
use crate::i18n::tf;
use nurbix_brep::gear::{self, bevel, wheel, Basic, Blank, Lay, Teeth};
use nurbix_brep::Part;
use serde::{Deserialize, Serialize};

fn said(e: gear::GearError) -> String {
    e.to_string()
}

/// A gear with teeth outside.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Gear {
    pub teeth: f64,
    pub module: f64,
    pub width: f64,
    /// Degrees, more than 0 for a right hand.
    pub helix: f64,
    /// Two halves of opposite hand.
    pub double: bool,
    pub shift: f64,
    pub angle: f64,
    /// How much a tooth is thinner than its place, and the tips shorter (mm).
    pub thinner: f64,
    pub shorter: f64,
    pub bore: f64,
    /// A keyway in the bore, after its diameter.
    pub key: bool,
    pub hub: f64,
    pub hub_length: f64,
}

impl Default for Gear {
    fn default() -> Self {
        Gear {
            teeth: 24.0,
            module: 2.0,
            width: 20.0,
            helix: 0.0,
            double: false,
            shift: 0.0,
            angle: 20.0,
            thinner: 0.0,
            shorter: 0.0,
            bore: 0.0,
            key: false,
            hub: 0.0,
            hub_length: 0.0,
        }
    }
}

fn lay(helix: f64, double: bool) -> Lay {
    match (helix.to_radians(), double) {
        (0.0, _) => Lay::Straight,
        (b, true) => Lay::Double(b),
        (b, false) => Lay::Helical(b),
    }
}

fn basic(angle: f64) -> Basic {
    Basic {
        angle: angle.to_radians(),
        ..Default::default()
    }
}

/// "β15°" after the name, for teeth that lean.
fn lean(helix: f64) -> String {
    match helix == 0.0 {
        true => String::new(),
        false => format!(" β{}°", num(helix.abs())),
    }
}

impl Gear {
    pub fn cut(&self) -> Teeth {
        Teeth {
            count: whole(self.teeth),
            module: self.module,
            lay: lay(self.helix, self.double),
            basic: basic(self.angle),
            shift: self.shift,
            thinner: self.thinner,
            shorter: self.shorter,
        }
    }

    pub fn name(&self) -> String {
        tf!(
            "Gear m{} z{}{}",
            num(self.module),
            whole(self.teeth),
            lean(self.helix)
        )
    }

    pub fn part(&self) -> Result<Part, String> {
        let b = Blank {
            width: self.width,
            bore: self.bore,
            hub: self.hub,
            out: [0.0, self.hub_length],
            key: if self.key {
                keyway_of(self.bore)?
            } else {
                [0.0; 2]
            },
        };
        gear::gear(&self.cut(), &b).map_err(said)
    }

    pub(super) fn values(&mut self) -> Vec<(&'static str, &mut f64, Of)> {
        vec![
            ("Teeth", &mut self.teeth, Of::Count(3.0)),
            ("Module", &mut self.module, Of::Long(0.05)),
            ("Face width", &mut self.width, Of::Long(0.1)),
            ("Helix angle (°)", &mut self.helix, Of::Degrees(-45.0, 45.0)),
            ("Profile shift", &mut self.shift, Of::Shift),
            (
                "Pressure angle (°)",
                &mut self.angle,
                Of::Degrees(10.0, 35.0),
            ),
            ("Teeth thinner by", &mut self.thinner, Of::Any),
            ("Tips shorter by", &mut self.shorter, Of::Any),
            ("Bore", &mut self.bore, Of::Long(0.0)),
            ("Hub diameter", &mut self.hub, Of::Long(0.0)),
            ("Hub length", &mut self.hub_length, Of::Long(0.0)),
        ]
    }
}

/// A ring with teeth inside.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct RingGear {
    pub teeth: f64,
    pub module: f64,
    pub width: f64,
    pub helix: f64,
    pub double: bool,
    pub shift: f64,
    pub angle: f64,
    pub thinner: f64,
    pub shorter: f64,
    /// The outer diameter; 0: three modules of material below the roots.
    pub rim: f64,
}

impl Default for RingGear {
    fn default() -> Self {
        RingGear {
            teeth: 60.0,
            module: 2.0,
            width: 20.0,
            helix: 0.0,
            double: false,
            shift: 0.0,
            angle: 20.0,
            thinner: 0.0,
            shorter: 0.0,
            rim: 0.0,
        }
    }
}

impl RingGear {
    pub fn cut(&self) -> Teeth {
        Teeth {
            count: whole(self.teeth),
            module: self.module,
            lay: lay(self.helix, self.double),
            basic: basic(self.angle),
            shift: self.shift,
            thinner: self.thinner,
            shorter: self.shorter,
        }
    }

    pub fn name(&self) -> String {
        tf!(
            "Ring gear m{} z{}{}",
            num(self.module),
            whole(self.teeth),
            lean(self.helix)
        )
    }

    pub fn part(&self) -> Result<Part, String> {
        let t = self.cut();
        let rim = match self.rim > 0.0 {
            true => self.rim,
            false => (2.0 * (t.ring_radii().1 + 3.0 * self.module)).ceil(),
        };
        gear::ring(&t, self.width, rim).map_err(said)
    }

    pub(super) fn values(&mut self) -> Vec<(&'static str, &mut f64, Of)> {
        vec![
            ("Teeth", &mut self.teeth, Of::Count(12.0)),
            ("Module", &mut self.module, Of::Long(0.05)),
            ("Face width", &mut self.width, Of::Long(0.1)),
            ("Helix angle (°)", &mut self.helix, Of::Degrees(-45.0, 45.0)),
            ("Profile shift", &mut self.shift, Of::Shift),
            (
                "Pressure angle (°)",
                &mut self.angle,
                Of::Degrees(10.0, 35.0),
            ),
            ("Teeth thinner by", &mut self.thinner, Of::Any),
            ("Tips shorter by", &mut self.shorter, Of::Any),
            ("Outer diameter", &mut self.rim, Of::Long(0.0)),
        ]
    }
}

/// A rack, its teeth towards +y.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Rack {
    pub teeth: f64,
    pub module: f64,
    pub width: f64,
    pub helix: f64,
    pub angle: f64,
    pub thinner: f64,
    /// From the pitch line to the back.
    pub back: f64,
}

impl Default for Rack {
    fn default() -> Self {
        Rack {
            teeth: 20.0,
            module: 2.0,
            width: 20.0,
            helix: 0.0,
            angle: 20.0,
            thinner: 0.0,
            back: 10.0,
        }
    }
}

impl Rack {
    pub fn cut(&self) -> Teeth {
        Teeth {
            lay: lay(self.helix, false),
            basic: basic(self.angle),
            thinner: self.thinner,
            ..Teeth::new(whole(self.teeth), self.module)
        }
    }

    pub fn name(&self) -> String {
        tf!(
            "Rack m{} z{}{}",
            num(self.module),
            whole(self.teeth),
            lean(self.helix)
        )
    }

    pub fn part(&self) -> Result<Part, String> {
        gear::rack(&self.cut(), self.width, self.back).map_err(said)
    }

    pub(super) fn values(&mut self) -> Vec<(&'static str, &mut f64, Of)> {
        vec![
            ("Teeth", &mut self.teeth, Of::Count(1.0)),
            ("Module", &mut self.module, Of::Long(0.05)),
            ("Face width", &mut self.width, Of::Long(0.1)),
            ("Helix angle (°)", &mut self.helix, Of::Degrees(-45.0, 45.0)),
            (
                "Pressure angle (°)",
                &mut self.angle,
                Of::Degrees(10.0, 35.0),
            ),
            ("Teeth thinner by", &mut self.thinner, Of::Any),
            ("Pitch line to back", &mut self.back, Of::Long(0.1)),
        ]
    }
}

/// A straight bevel gear; the point where the axes meet is its origin.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Bevel {
    pub teeth: f64,
    /// The teeth of the gear it runs with, and the angle between their axes.
    pub mate: f64,
    pub between: f64,
    /// At the large end.
    pub module: f64,
    pub width: f64,
    pub shift: f64,
    pub angle: f64,
    pub thinner: f64,
    pub bore: f64,
    pub key: bool,
    pub hub: f64,
    pub hub_length: f64,
}

impl Default for Bevel {
    fn default() -> Self {
        Bevel {
            teeth: 20.0,
            mate: 40.0,
            between: 90.0,
            module: 2.0,
            width: 12.0,
            shift: 0.0,
            angle: 20.0,
            thinner: 0.0,
            bore: 0.0,
            key: false,
            hub: 0.0,
            hub_length: 0.0,
        }
    }
}

impl Bevel {
    pub fn cut(&self) -> bevel::Bevel {
        let [cone, _] = bevel::cones(
            whole(self.teeth).max(1),
            whole(self.mate).max(1),
            self.between.to_radians(),
        );
        bevel::Bevel {
            teeth: Teeth {
                shift: self.shift,
                basic: basic(self.angle),
                thinner: self.thinner,
                ..Teeth::new(whole(self.teeth), self.module)
            },
            cone,
        }
    }

    pub fn name(&self) -> String {
        tf!(
            "Bevel gear m{} z{}:{}",
            num(self.module),
            whole(self.teeth),
            whole(self.mate)
        )
    }

    pub fn part(&self) -> Result<Part, String> {
        if !(10.0..=170.0).contains(&self.between) {
            return Err("the axes of bevel gears meet at 10 to 170 degrees".into());
        }
        let g = self.cut();
        let b = Blank {
            width: self.width,
            bore: self.bore,
            hub: self.hub,
            out: [0.0, self.hub_length],
            key: if self.key {
                keyway_of(self.bore)?
            } else {
                [0.0; 2]
            },
        };
        // two and a half modules below the roots, less where the bore needs the room
        let low = g.long() * g.tip_and_root()[1].sin() / (g.tip_and_root()[1] - g.cone).cos();
        let small = 1.0 - self.width / g.long();
        let room = (low - (0.5 * self.bore + self.module) / small.max(0.1)) / g.cone.cos();
        let rim = (2.5 * self.module).min(room).max(0.2 * self.module);
        bevel::bevel(&g, &b, rim).map_err(said)
    }

    pub(super) fn values(&mut self) -> Vec<(&'static str, &mut f64, Of)> {
        vec![
            ("Teeth", &mut self.teeth, Of::Count(5.0)),
            ("Teeth of the other", &mut self.mate, Of::Count(5.0)),
            (
                "Angle of the axes (°)",
                &mut self.between,
                Of::Degrees(10.0, 170.0),
            ),
            ("Module", &mut self.module, Of::Long(0.05)),
            ("Face width", &mut self.width, Of::Long(0.1)),
            ("Profile shift", &mut self.shift, Of::Shift),
            (
                "Pressure angle (°)",
                &mut self.angle,
                Of::Degrees(10.0, 35.0),
            ),
            ("Teeth thinner by", &mut self.thinner, Of::Any),
            ("Bore", &mut self.bore, Of::Long(0.0)),
            ("Hub diameter", &mut self.hub, Of::Long(0.0)),
            ("Hub length", &mut self.hub_length, Of::Long(0.0)),
        ]
    }
}

/// A worm with involute threads.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Worm {
    pub starts: f64,
    /// Along its axis.
    pub module: f64,
    /// The pitch diameter.
    pub diameter: f64,
    pub left: bool,
    pub length: f64,
    pub angle: f64,
    pub thinner: f64,
    pub bore: f64,
    pub key: bool,
}

impl Default for Worm {
    fn default() -> Self {
        Worm {
            starts: 1.0,
            module: 2.0,
            diameter: 22.4,
            left: false,
            length: 36.0,
            angle: 20.0,
            thinner: 0.0,
            bore: 0.0,
            key: false,
        }
    }
}

impl Worm {
    pub fn cut(&self) -> Teeth {
        Teeth {
            basic: basic(self.angle),
            thinner: self.thinner,
            ..wheel::worm(whole(self.starts), self.module, self.diameter, self.left)
        }
    }

    pub fn name(&self) -> String {
        tf!(
            "Worm m{} z{} d{}",
            num(self.module),
            whole(self.starts),
            num(self.diameter)
        )
    }

    pub fn part(&self) -> Result<Part, String> {
        let b = Blank {
            width: self.length,
            bore: self.bore,
            key: if self.key {
                keyway_of(self.bore)?
            } else {
                [0.0; 2]
            },
            ..Default::default()
        };
        gear::gear(&self.cut(), &b).map_err(said)
    }

    pub(super) fn values(&mut self) -> Vec<(&'static str, &mut f64, Of)> {
        vec![
            ("Threads", &mut self.starts, Of::Count(1.0)),
            ("Module", &mut self.module, Of::Long(0.05)),
            ("Pitch diameter", &mut self.diameter, Of::Long(0.5)),
            ("Length", &mut self.length, Of::Long(0.1)),
            (
                "Pressure angle (°)",
                &mut self.angle,
                Of::Degrees(10.0, 35.0),
            ),
            ("Teeth thinner by", &mut self.thinner, Of::Any),
            ("Bore", &mut self.bore, Of::Long(0.0)),
        ]
    }
}

/// The wheel of a worm.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct WormWheel {
    pub teeth: f64,
    /// Its worm's threads, module, pitch diameter and hand.
    pub starts: f64,
    pub module: f64,
    pub diameter: f64,
    pub left: bool,
    /// Between the axes; 0: without profile shift.
    pub apart: f64,
    pub width: f64,
    pub angle: f64,
    pub thinner: f64,
    pub bore: f64,
    pub key: bool,
    pub hub: f64,
    pub hub_length: f64,
}

impl Default for WormWheel {
    fn default() -> Self {
        WormWheel {
            teeth: 40.0,
            starts: 1.0,
            module: 2.0,
            diameter: 22.4,
            left: false,
            apart: 0.0,
            width: 16.0,
            angle: 20.0,
            thinner: 0.0,
            bore: 0.0,
            key: false,
            hub: 0.0,
            hub_length: 0.0,
        }
    }
}

impl WormWheel {
    pub fn cut(&self) -> wheel::Wheel {
        let own = 0.5 * (self.diameter + self.module * whole(self.teeth) as f64);
        wheel::Wheel {
            worm: Teeth {
                basic: basic(self.angle),
                ..wheel::worm(whole(self.starts), self.module, self.diameter, self.left)
            },
            count: whole(self.teeth),
            apart: if self.apart > 0.0 { self.apart } else { own },
            thinner: self.thinner,
        }
    }

    pub fn name(&self) -> String {
        tf!("Worm wheel m{} z{}", num(self.module), whole(self.teeth))
    }

    pub fn part(&self) -> Result<Part, String> {
        let b = Blank {
            width: self.width,
            bore: self.bore,
            hub: self.hub,
            out: [0.0, self.hub_length],
            key: if self.key {
                keyway_of(self.bore)?
            } else {
                [0.0; 2]
            },
        };
        wheel::wheel(&self.cut(), &b).map_err(said)
    }

    pub(super) fn values(&mut self) -> Vec<(&'static str, &mut f64, Of)> {
        vec![
            ("Teeth", &mut self.teeth, Of::Count(8.0)),
            ("Threads of the worm", &mut self.starts, Of::Count(1.0)),
            ("Module", &mut self.module, Of::Long(0.05)),
            ("Worm's pitch diameter", &mut self.diameter, Of::Long(0.5)),
            ("Distance of the axes", &mut self.apart, Of::Long(0.0)),
            ("Face width", &mut self.width, Of::Long(0.1)),
            (
                "Pressure angle (°)",
                &mut self.angle,
                Of::Degrees(10.0, 35.0),
            ),
            ("Teeth thinner by", &mut self.thinner, Of::Any),
            ("Bore", &mut self.bore, Of::Long(0.0)),
            ("Hub diameter", &mut self.hub, Of::Long(0.0)),
            ("Hub length", &mut self.hub_length, Of::Long(0.0)),
        ]
    }
}
