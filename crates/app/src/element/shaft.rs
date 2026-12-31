//! What sits on shafts and in bores: parallel keys (DIN 6885), retaining rings (DIN 471 and
//! 472), dowel pins (ISO 2338), shaft seals (DIN 3760), and the keyways and grooves for them.

use super::{num, Of};
use nurbix_brep::profile::{
    circle_loop, extrude_local, revolve, Loop2, Profile, ProfileAxis, Seg2,
};
use nurbix_brep::{Frame, Part};
use nurbix_nurbs::Vec3;
use serde::{Deserialize, Serialize};
use std::f64::consts::{FRAC_PI_2, TAU};

/// The solid of a section (distance from the z axis, height), counter-clockwise.
pub(crate) fn turned(section: &[[f64; 2]]) -> Result<Part, String> {
    let n = section.len();
    let segs = (0..n)
        .map(|i| Seg2::Line {
            a: section[i],
            b: section[(i + 1) % n],
        })
        .collect();
    turned_of(Profile {
        outer: Loop2 { segs },
        holes: Vec::new(),
    })
}

pub(crate) fn turned_of(p: Profile) -> Result<Part, String> {
    let (x, z) = (Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 1.0));
    let plane = Frame {
        o: Vec3::ZERO,
        x,
        y: z,
        z: x.cross(z),
    };
    revolve(&p, &plane, ProfileAxis::Y, TAU).map_err(|e| e.to_string())
}

/// DIN 6885, sheet 1: shafts over and up to a diameter; width, height, depth in the shaft and
/// in the hub.
const KEYS: [([f64; 2], [f64; 4]); 19] = [
    ([6.0, 8.0], [2.0, 2.0, 1.2, 1.0]),
    ([8.0, 10.0], [3.0, 3.0, 1.8, 1.4]),
    ([10.0, 12.0], [4.0, 4.0, 2.5, 1.8]),
    ([12.0, 17.0], [5.0, 5.0, 3.0, 2.3]),
    ([17.0, 22.0], [6.0, 6.0, 3.5, 2.8]),
    ([22.0, 30.0], [8.0, 7.0, 4.0, 3.3]),
    ([30.0, 38.0], [10.0, 8.0, 5.0, 3.3]),
    ([38.0, 44.0], [12.0, 8.0, 5.0, 3.3]),
    ([44.0, 50.0], [14.0, 9.0, 5.5, 3.8]),
    ([50.0, 58.0], [16.0, 10.0, 6.0, 4.3]),
    ([58.0, 65.0], [18.0, 11.0, 7.0, 4.4]),
    ([65.0, 75.0], [20.0, 12.0, 7.5, 4.9]),
    ([75.0, 85.0], [22.0, 14.0, 9.0, 5.4]),
    ([85.0, 95.0], [25.0, 14.0, 9.0, 5.4]),
    ([95.0, 110.0], [28.0, 16.0, 10.0, 6.4]),
    ([110.0, 130.0], [32.0, 18.0, 11.0, 7.4]),
    ([130.0, 150.0], [36.0, 20.0, 12.0, 8.4]),
    ([150.0, 170.0], [40.0, 22.0, 13.0, 9.4]),
    ([170.0, 200.0], [45.0, 25.0, 15.0, 10.4]),
];

/// The usual lengths of keys.
pub const KEY_LENGTHS: [f64; 30] = [
    6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0, 20.0, 22.0, 25.0, 28.0, 32.0, 36.0, 40.0, 45.0, 50.0,
    56.0, 63.0, 70.0, 80.0, 90.0, 100.0, 110.0, 125.0, 140.0, 160.0, 180.0, 200.0, 220.0, 250.0,
];

/// The longest usual length of at most `l` (the shortest when none is).
pub fn key_length_within(l: f64) -> f64 {
    KEY_LENGTHS
        .iter()
        .rev()
        .copied()
        .find(|k| *k <= l + 1e-9)
        .unwrap_or(KEY_LENGTHS[0])
}

/// The key's width, height and depths for a shaft of this diameter.
pub fn key_for(shaft: f64) -> Option<[f64; 4]> {
    KEYS.iter()
        .find(|k| shaft > k.0[0] + 1e-9 && shaft <= k.0[1] + 1e-9)
        .map(|k| k.1)
}

/// A hub's keyway: its width, and its bottom's height over the bore's far side.
pub fn keyway_of(bore: f64) -> Result<[f64; 2], String> {
    match key_for(bore) {
        Some([b, _, _, t2]) => Ok([b, bore + t2]),
        None => Err("there is no parallel key for this bore (over 6 up to 200 mm)".into()),
    }
}

/// An outline as long as `l` along x and as wide as `b`, its ends round.
fn slot(l: f64, b: f64) -> Profile {
    let (r, h) = (0.5 * b, 0.5 * (l - b));
    let segs = vec![
        Seg2::Line {
            a: [-h, -r],
            b: [h, -r],
        },
        Seg2::Arc {
            center: [h, 0.0],
            r,
            a0: -FRAC_PI_2,
            a1: FRAC_PI_2,
        },
        Seg2::Line {
            a: [h, r],
            b: [-h, r],
        },
        Seg2::Arc {
            center: [-h, 0.0],
            r,
            a0: FRAC_PI_2,
            a1: 3.0 * FRAC_PI_2,
        },
    ];
    Profile {
        outer: Loop2 { segs },
        holes: Vec::new(),
    }
}

/// A parallel key with round ends (form A), along x, its bottom on z = 0.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Key {
    /// Width and height: "8x7".
    pub size: String,
    pub length: f64,
}

impl Key {
    pub fn sizes() -> Vec<String> {
        KEYS.iter()
            .map(|k| format!("{}x{}", num(k.1[0]), num(k.1[1])))
            .collect()
    }

    pub fn for_shaft(d: f64, length: f64) -> Option<Key> {
        let [b, h, ..] = key_for(d)?;
        Some(Key {
            size: format!("{}x{}", num(b), num(h)),
            length,
        })
    }

    /// Width, height, and its depths in the shaft and in the hub.
    pub fn dims(&self) -> Option<[f64; 4]> {
        KEYS.iter()
            .map(|k| k.1)
            .find(|k| format!("{}x{}", num(k[0]), num(k[1])) == self.size)
    }

    pub fn name(&self) -> String {
        format!("DIN 6885 A {}x{}", self.size, num(self.length))
    }

    pub fn part(&self) -> Result<Part, String> {
        let [b, h, ..] = self.dims().ok_or("no such size")?;
        if self.length <= b {
            return Err("the key is shorter than it is wide".into());
        }
        extrude_local(&slot(self.length, b), h).map_err(|e| e.to_string())
    }
}

/// DIN 471, for shafts: the shaft, the ring's thickness, the groove's diameter and width.
const OUTSIDE: [[f64; 4]; 21] = [
    [10.0, 1.0, 9.6, 1.1],
    [12.0, 1.0, 11.5, 1.1],
    [15.0, 1.0, 14.3, 1.1],
    [17.0, 1.0, 16.2, 1.1],
    [20.0, 1.2, 19.0, 1.3],
    [25.0, 1.2, 23.9, 1.3],
    [30.0, 1.5, 28.6, 1.6],
    [35.0, 1.5, 33.0, 1.6],
    [40.0, 1.75, 37.5, 1.85],
    [45.0, 1.75, 42.5, 1.85],
    [50.0, 2.0, 47.0, 2.15],
    [55.0, 2.0, 52.0, 2.15],
    [60.0, 2.0, 57.0, 2.15],
    [65.0, 2.5, 62.0, 2.65],
    [70.0, 2.5, 67.0, 2.65],
    [75.0, 2.5, 72.0, 2.65],
    [80.0, 2.5, 76.5, 2.65],
    [85.0, 3.0, 81.5, 3.15],
    [90.0, 3.0, 86.5, 3.15],
    [95.0, 3.0, 91.5, 3.15],
    [100.0, 3.0, 96.5, 3.15],
];

/// DIN 472, for bores.
const INSIDE: [[f64; 4]; 29] = [
    [26.0, 1.2, 27.2, 1.3],
    [28.0, 1.2, 29.4, 1.3],
    [30.0, 1.2, 31.4, 1.3],
    [32.0, 1.2, 33.7, 1.3],
    [35.0, 1.5, 37.0, 1.6],
    [37.0, 1.5, 39.0, 1.6],
    [40.0, 1.75, 42.5, 1.85],
    [42.0, 1.75, 44.5, 1.85],
    [47.0, 1.75, 49.5, 1.85],
    [50.0, 2.0, 53.0, 2.15],
    [52.0, 2.0, 55.0, 2.15],
    [55.0, 2.0, 58.0, 2.15],
    [62.0, 2.0, 65.0, 2.15],
    [68.0, 2.5, 71.0, 2.65],
    [72.0, 2.5, 75.0, 2.65],
    [75.0, 2.5, 78.0, 2.65],
    [80.0, 2.5, 83.5, 2.65],
    [85.0, 3.0, 88.5, 3.15],
    [90.0, 3.0, 93.5, 3.15],
    [95.0, 3.0, 98.5, 3.15],
    [100.0, 3.0, 103.5, 3.15],
    [110.0, 4.0, 114.0, 4.15],
    [120.0, 4.0, 124.0, 4.15],
    [125.0, 4.0, 129.0, 4.15],
    [130.0, 4.0, 134.0, 4.15],
    [140.0, 4.0, 144.0, 4.15],
    [150.0, 4.0, 155.0, 4.15],
    [160.0, 4.0, 165.0, 4.15],
    [180.0, 4.0, 185.0, 4.15],
];

/// A retaining ring, as it sits in its groove; its opening looks along +x.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Circlip {
    /// The shaft's or the bore's diameter.
    pub size: String,
    /// In a bore (DIN 472), else on a shaft (DIN 471).
    pub inside: bool,
}

fn rings(inside: bool) -> &'static [[f64; 4]] {
    if inside {
        &INSIDE
    } else {
        &OUTSIDE
    }
}

/// The ring for a shaft or a bore: its thickness, the groove's diameter and width.
pub fn ring_for(d: f64, inside: bool) -> Option<[f64; 3]> {
    rings(inside)
        .iter()
        .find(|r| (r[0] - d).abs() < 1e-6)
        .map(|r| [r[1], r[2], r[3]])
}

impl Circlip {
    pub fn sizes(inside: bool) -> Vec<String> {
        rings(inside).iter().map(|r| num(r[0])).collect()
    }

    pub fn dims(&self) -> Option<[f64; 3]> {
        ring_for(self.size.parse().ok()?, self.inside)
    }

    pub fn name(&self) -> String {
        let s = self.dims().map_or(0.0, |d| d[0]);
        format!(
            "DIN {} {}x{}",
            if self.inside { 472 } else { 471 },
            self.size,
            num(s)
        )
    }

    pub fn part(&self) -> Result<Part, String> {
        let [s, groove, _] = self.dims().ok_or("no such size")?;
        let r = 0.5 * groove;
        // (the ring's breadth and its eyes' height, near enough to the sheet's)
        let (b, a) = (0.9 + 0.081 * groove, 2.6 + 0.08 * groove);
        let hole = (0.5 * (1.4 + 0.012 * groove)).min(1.5);
        let way = if self.inside { -1.0 } else { 1.0 };
        let (broad, tall) = (r + way * b, r + way * a);
        let gap = (1.0 + 0.03 * groove) / r;
        let eye = gap + 1.05 * a / r;
        let at = |r: f64, a: f64| [r * a.cos(), r * a.sin()];
        let arc = |r: f64, a0: f64, a1: f64| Seg2::Arc {
            center: [0.0; 2],
            r,
            a0,
            a1,
        };
        let line = |a: [f64; 2], b: [f64; 2]| Seg2::Line { a, b };
        // counter-clockwise round the material of a ring on a shaft; one in a bore is walked
        // the other way round and turned about below
        let segs = vec![
            line(at(r, gap), at(tall, gap)),
            arc(tall, gap, eye),
            line(at(tall, eye), at(broad, eye)),
            arc(broad, eye, TAU - eye),
            line(at(broad, TAU - eye), at(tall, TAU - eye)),
            arc(tall, TAU - eye, TAU - gap),
            line(at(tall, TAU - gap), at(r, TAU - gap)),
            arc(r, TAU - gap, gap),
        ];
        let mid = 0.5 * (r + tall);
        let holes = [0.5 * (gap + eye), TAU - 0.5 * (gap + eye)]
            .map(|a| circle_loop(at(mid, a), hole, false));
        extrude_local(
            &Profile {
                outer: Loop2 { segs },
                holes: holes.to_vec(),
            },
            s,
        )
        .map_err(|e| e.to_string())
    }
}

/// ISO 2338: diameter and the chamfer of its ends.
const PINS: [[f64; 2]; 13] = [
    [1.0, 0.2],
    [1.5, 0.3],
    [2.0, 0.35],
    [2.5, 0.4],
    [3.0, 0.5],
    [4.0, 0.63],
    [5.0, 0.8],
    [6.0, 1.2],
    [8.0, 1.6],
    [10.0, 2.0],
    [12.0, 2.5],
    [16.0, 3.0],
    [20.0, 3.5],
];

/// A dowel pin, standing up from z = 0.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Pin {
    pub size: String,
    pub length: f64,
}

impl Pin {
    pub fn sizes() -> Vec<String> {
        PINS.iter().map(|p| num(p[0])).collect()
    }

    pub fn name(&self) -> String {
        format!("ISO 2338 {}x{}", self.size, num(self.length))
    }

    pub fn part(&self) -> Result<Part, String> {
        let [d, c] = *PINS
            .iter()
            .find(|p| num(p[0]) == self.size)
            .ok_or("no such size")?;
        let (r, l) = (0.5 * d, self.length);
        // (the sheet's chamfer is long and flat: 15 degrees)
        let in_ = c * 15f64.to_radians().tan();
        if l <= 2.0 * c {
            return Err("the pin is shorter than its chamfers".into());
        }
        turned(&[
            [0.0, 0.0],
            [r - in_, 0.0],
            [r, c],
            [r, l - c],
            [r - in_, l],
            [0.0, l],
        ])
    }
}

/// A radial shaft seal, simplified: its case and its lip as one ring, the lip at the shaft.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Seal {
    pub shaft: f64,
    pub outer: f64,
    pub width: f64,
}

/// Usual seals: shaft, outer diameter, width.
const SEALS: [[f64; 3]; 21] = [
    [10.0, 22.0, 7.0],
    [12.0, 24.0, 7.0],
    [15.0, 30.0, 7.0],
    [17.0, 32.0, 7.0],
    [20.0, 35.0, 7.0],
    [25.0, 40.0, 7.0],
    [30.0, 47.0, 7.0],
    [35.0, 50.0, 8.0],
    [40.0, 55.0, 8.0],
    [45.0, 62.0, 8.0],
    [50.0, 68.0, 8.0],
    [55.0, 72.0, 8.0],
    [60.0, 80.0, 8.0],
    [65.0, 85.0, 10.0],
    [70.0, 90.0, 10.0],
    [75.0, 95.0, 10.0],
    [80.0, 100.0, 10.0],
    [85.0, 110.0, 12.0],
    [90.0, 110.0, 12.0],
    [95.0, 120.0, 12.0],
    [100.0, 120.0, 12.0],
];

impl Seal {
    pub fn for_shaft(d: f64) -> Seal {
        let near = SEALS
            .iter()
            .min_by(|a, b| (a[0] - d).abs().total_cmp(&(b[0] - d).abs()));
        let [_, outer, width] = near.copied().unwrap_or(SEALS[0]);
        Seal {
            shaft: d,
            outer: outer.max(d + 8.0),
            width,
        }
    }

    pub fn name(&self) -> String {
        format!(
            "DIN 3760 A {}x{}x{}",
            num(self.shaft),
            num(self.outer),
            num(self.width)
        )
    }

    pub fn part(&self) -> Result<Part, String> {
        let (ri, ro, b) = (0.5 * self.shaft, 0.5 * self.outer, self.width);
        let w = ro - ri;
        if ri <= 0.0 || w < 1.0 || b <= 0.0 {
            return Err("the seal's outer diameter must be larger than the shaft".into());
        }
        turned(&[
            [ro, 0.0],
            [ro, b],
            [ro - 0.25 * w, b],
            [ro - 0.25 * w, 0.3 * b],
            [ri + 0.4 * w, 0.3 * b],
            [ri + 0.3 * w, 0.85 * b],
            [ri + 0.12 * w, 0.85 * b],
            [ri, 0.6 * b],
            [ri + 0.12 * w, 0.4 * b],
            [ri + 0.12 * w, 0.0],
        ])
    }
}

/// What is cut away for a key or a retaining ring.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Seat {
    /// In a shaft: along x, the shaft's surface at z = 0 and its axis below; `shaft` its
    /// diameter.
    Keyway {
        shaft: f64,
        width: f64,
        depth: f64,
        length: f64,
    },
    /// In a bore, all through it: along x, the bore's axis at z = 0.
    Broach {
        bore: f64,
        width: f64,
        depth: f64,
        length: f64,
    },
    /// Round a shaft or in a bore of `diameter`, down to (out to) `floor`, up from z = 0.
    Groove {
        diameter: f64,
        floor: f64,
        width: f64,
    },
}

impl Seat {
    pub fn kind(&self) -> &'static str {
        match self {
            Seat::Keyway { .. } | Seat::Broach { .. } => "Keyway",
            Seat::Groove { .. } => "Groove",
        }
    }

    pub(super) fn values(&mut self) -> Vec<(&'static str, &mut f64, Of)> {
        match self {
            Seat::Keyway {
                width,
                depth,
                length,
                ..
            }
            | Seat::Broach {
                width,
                depth,
                length,
                ..
            } => vec![
                ("Length", length, Of::Long(0.5)),
                ("Width", width, Of::Long(0.1)),
                ("Depth", depth, Of::Long(0.1)),
            ],
            Seat::Groove { floor, width, .. } => vec![
                ("Groove diameter", floor, Of::Long(0.5)),
                ("Width", width, Of::Long(0.1)),
            ],
        }
    }

    pub fn part(&self) -> Result<Part, String> {
        match *self {
            Seat::Keyway {
                shaft,
                width,
                depth,
                length,
            } => {
                let r = 0.5 * shaft;
                if length <= width || width >= shaft || depth >= r {
                    return Err("the keyway does not fit the shaft".into());
                }
                let p = extrude_local(&slot(length, width), depth + 0.1 * r)
                    .map_err(|e| e.to_string())?;
                Ok(p.transformed(&nurbix_brep::Xform::translation(Vec3::new(
                    0.0, 0.0, -depth,
                ))))
            }
            Seat::Broach {
                bore,
                width,
                depth,
                length,
            } => {
                let r = 0.5 * bore;
                if width >= 0.8 * bore || width <= 0.0 || depth <= 0.0 || length <= 0.0 {
                    return Err("the keyway does not fit the bore".into());
                }
                let (h, w) = (0.5 * length, 0.5 * width);
                let p = [[-h, -w], [h, -w], [h, w], [-h, w]];
                let segs = (0..4)
                    .map(|k| Seg2::Line {
                        a: p[k],
                        b: p[(k + 1) % 4],
                    })
                    .collect();
                let p = Profile {
                    outer: Loop2 { segs },
                    holes: Vec::new(),
                };
                let p = extrude_local(&p, 0.6 * r + depth).map_err(|e| e.to_string())?;
                Ok(p.transformed(&nurbix_brep::Xform::translation(Vec3::new(
                    0.0,
                    0.0,
                    0.4 * r,
                ))))
            }
            Seat::Groove {
                diameter,
                floor,
                width,
            } => {
                let (r, f) = (0.5 * diameter, 0.5 * floor);
                let over = 0.1 * r;
                let [a, b] = if f < r { [f, r + over] } else { [r - over, f] };
                if f <= 0.0 || (f - r).abs() < 1e-6 || width <= 0.0 {
                    return Err(
                        "the groove's diameter must differ from the shaft's or the bore's".into(),
                    );
                }
                turned(&[[a, 0.0], [b, 0.0], [b, width], [a, width]])
            }
        }
    }
}
