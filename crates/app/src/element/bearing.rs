//! Rolling bearings of the usual sizes (ISO 15 and ISO 355), drawn with their rings and rolling
//! bodies and without the cage, and the loads they bear for how long (ISO 76 and ISO 281, from
//! the sizes of the rolling bodies as they are drawn).

use super::shaft::{turned, turned_of};
use nurbix_brep::profile::{Loop2, Profile, Seg2};
use nurbix_brep::{Frame, Part, Xform};
use nurbix_nurbs::Vec3;
use serde::{Deserialize, Serialize};
use std::f64::consts::{PI, TAU};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum BearingKind {
    DeepGroove,
    /// Of a contact angle of 40 degrees.
    AngularContact,
    /// Cylindrical rollers, the inner ring without ribs (NU).
    Cylindrical,
    /// Tapered rollers.
    Tapered,
}

/// The outer diameter and the width for the bores 10, 12, 15, 17 and 20 to 100 by fives.
type Row = [[f64; 2]; 21];

const LIGHT: Row = [
    [26.0, 8.0],
    [28.0, 8.0],
    [32.0, 9.0],
    [35.0, 10.0],
    [42.0, 12.0],
    [47.0, 12.0],
    [55.0, 13.0],
    [62.0, 14.0],
    [68.0, 15.0],
    [75.0, 16.0],
    [80.0, 16.0],
    [90.0, 18.0],
    [95.0, 18.0],
    [100.0, 18.0],
    [110.0, 20.0],
    [115.0, 20.0],
    [125.0, 22.0],
    [130.0, 22.0],
    [140.0, 24.0],
    [145.0, 24.0],
    [150.0, 24.0],
];
const MEDIUM: Row = [
    [30.0, 9.0],
    [32.0, 10.0],
    [35.0, 11.0],
    [40.0, 12.0],
    [47.0, 14.0],
    [52.0, 15.0],
    [62.0, 16.0],
    [72.0, 17.0],
    [80.0, 18.0],
    [85.0, 19.0],
    [90.0, 20.0],
    [100.0, 21.0],
    [110.0, 22.0],
    [120.0, 23.0],
    [125.0, 24.0],
    [130.0, 25.0],
    [140.0, 26.0],
    [150.0, 28.0],
    [160.0, 30.0],
    [170.0, 32.0],
    [180.0, 34.0],
];
const HEAVY: Row = [
    [35.0, 11.0],
    [37.0, 12.0],
    [42.0, 13.0],
    [47.0, 14.0],
    [52.0, 15.0],
    [62.0, 17.0],
    [72.0, 19.0],
    [80.0, 21.0],
    [90.0, 23.0],
    [100.0, 25.0],
    [110.0, 27.0],
    [120.0, 29.0],
    [130.0, 31.0],
    [140.0, 33.0],
    [150.0, 35.0],
    [160.0, 37.0],
    [170.0, 39.0],
    [180.0, 41.0],
    [190.0, 43.0],
    [200.0, 45.0],
    [215.0, 47.0],
];
/// ISO 355, series 302, bores 17 to 100: the whole width, the inner ring's and the outer's.
const TAPERED: [[f64; 3]; 18] = [
    [13.25, 12.0, 11.0],
    [15.25, 14.0, 12.0],
    [16.25, 15.0, 13.0],
    [17.25, 16.0, 14.0],
    [18.25, 17.0, 15.0],
    [19.75, 18.0, 16.0],
    [20.75, 19.0, 16.0],
    [21.75, 20.0, 17.0],
    [22.75, 21.0, 18.0],
    [23.75, 22.0, 19.0],
    [24.75, 23.0, 20.0],
    [26.25, 24.0, 21.0],
    [27.25, 25.0, 22.0],
    [28.25, 26.0, 22.0],
    [30.5, 28.0, 24.0],
    [32.5, 30.0, 26.0],
    [34.5, 32.0, 27.0],
    [37.0, 34.0, 29.0],
];

fn bore(k: usize) -> f64 {
    [10.0, 12.0, 15.0, 17.0]
        .get(k)
        .copied()
        .unwrap_or(5.0 * k as f64)
}

impl BearingKind {
    pub const ALL: [BearingKind; 4] = [
        BearingKind::DeepGroove,
        BearingKind::AngularContact,
        BearingKind::Cylindrical,
        BearingKind::Tapered,
    ];

    pub fn label(self) -> &'static str {
        match self {
            BearingKind::DeepGroove => "Deep groove ball bearing",
            BearingKind::AngularContact => "Angular contact ball bearing (40°)",
            BearingKind::Cylindrical => "Cylindrical roller bearing (NU)",
            BearingKind::Tapered => "Tapered roller bearing",
        }
    }

    /// The series: what its names begin with, its sizes, and the first bore it comes in.
    fn series(self) -> Vec<(&'static str, &'static Row, usize)> {
        match self {
            BearingKind::DeepGroove => {
                vec![("60", &LIGHT, 0), ("62", &MEDIUM, 0), ("63", &HEAVY, 0)]
            }
            BearingKind::AngularContact => vec![("72", &MEDIUM, 0), ("73", &HEAVY, 0)],
            BearingKind::Cylindrical => vec![("NU 2", &MEDIUM, 4), ("NU 3", &HEAVY, 4)],
            BearingKind::Tapered => vec![("302", &MEDIUM, 3)],
        }
    }

    pub fn sizes(self) -> Vec<String> {
        let all = self.series().into_iter();
        all.flat_map(|(name, _, from)| (from..21).map(move |k| format!("{name}{k:02}")))
            .collect()
    }

    /// The sizes for a shaft, or for a bore they sit in.
    pub fn fitting(self, d: f64, in_bore: bool) -> Vec<String> {
        let fits = |s: &String| {
            let b = Bearing {
                kind: self,
                size: s.clone(),
            };
            b.dims().is_some_and(|[own, outer, _]| {
                ((if in_bore { outer } else { own }) - d).abs() < 1e-6
            })
        };
        self.sizes().into_iter().filter(fits).collect()
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Bearing {
    pub kind: BearingKind,
    /// As it is ordered: "6205", "NU 205", "30205".
    pub size: String,
}

/// The rolling bodies: how thick, how long (balls: as thick), how many, on which circle.
#[derive(Clone, Copy, Debug)]
struct Rollers {
    thick: f64,
    long: f64,
    count: usize,
    circle: f64,
}

/// What a bearing bears.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rating {
    /// Turning, for a million turns with nine in ten lasting, and standing still (N).
    pub moving: f64,
    pub still: f64,
}

/// The value at `x` of a table of rising first numbers.
fn along(t: &[[f64; 2]], x: f64) -> f64 {
    let k = t.iter().position(|p| p[0] >= x);
    match k {
        None => t[t.len() - 1][1],
        Some(0) => t[0][1],
        Some(k) => {
            let (a, b) = (t[k - 1], t[k]);
            a[1] + (b[1] - a[1]) * (x - a[0]) / (b[0] - a[0])
        }
    }
}

const TAPER: f64 = 14.04;

impl Bearing {
    pub fn name(&self) -> String {
        self.size.clone()
    }

    fn found(&self) -> Option<(&'static Row, usize)> {
        let all = self.kind.series().into_iter();
        let mut hit = all.filter_map(|(name, row, from)| {
            let k: usize = self.size.strip_prefix(name)?.parse().ok()?;
            ((from..21).contains(&k)).then_some((row, k))
        });
        hit.next()
    }

    /// The bore, the outer diameter and the width.
    pub fn dims(&self) -> Option<[f64; 3]> {
        let (row, k) = self.found()?;
        let [outer, width] = row[k];
        let width = if self.kind == BearingKind::Tapered {
            TAPERED[k - 3][0]
        } else {
            width
        };
        Some([bore(k), outer, width])
    }

    fn rollers(&self) -> Option<Rollers> {
        let [d, outer, width] = self.dims()?;
        let circle = 0.5 * (d + outer);
        let share = |thick: f64, of: f64| ((of * PI * circle / thick).round() as usize).max(3);
        Some(match self.kind {
            BearingKind::DeepGroove => {
                let thick = 0.3 * (outer - d);
                Rollers {
                    thick,
                    long: thick,
                    count: share(thick, 0.6),
                    circle,
                }
            }
            BearingKind::AngularContact => {
                let thick = 0.29 * (outer - d);
                Rollers {
                    thick,
                    long: thick,
                    count: share(thick, 0.85),
                    circle,
                }
            }
            BearingKind::Cylindrical => {
                let thick = 0.27 * (outer - d);
                Rollers {
                    thick,
                    long: 0.6 * width,
                    count: share(thick, 0.82),
                    circle,
                }
            }
            BearingKind::Tapered => {
                let thick = 0.24 * (outer - d);
                Rollers {
                    thick,
                    long: 0.62 * width,
                    count: share(thick, 0.88),
                    circle,
                }
            }
        })
    }

    fn contact(&self) -> f64 {
        match self.kind {
            BearingKind::DeepGroove | BearingKind::Cylindrical => 0.0,
            BearingKind::AngularContact => 40f64.to_radians(),
            BearingKind::Tapered => TAPER.to_radians(),
        }
    }

    /// The basic load ratings, near to a maker's: the catalogue's own hold.
    pub fn rating(&self) -> Option<Rating> {
        let r = self.rollers()?;
        let (n, c) = (r.count as f64, self.contact().cos());
        let ratio = r.thick * c / r.circle;
        Some(match self.kind {
            BearingKind::DeepGroove | BearingKind::AngularContact => {
                let fc = along(
                    &[
                        [0.05, 46.7],
                        [0.06, 49.1],
                        [0.07, 51.1],
                        [0.08, 52.8],
                        [0.09, 54.3],
                        [0.10, 55.5],
                        [0.12, 57.5],
                        [0.14, 58.8],
                        [0.16, 59.6],
                        [0.18, 59.9],
                        [0.20, 59.9],
                        [0.22, 59.6],
                        [0.24, 59.0],
                        [0.26, 58.2],
                        [0.28, 57.1],
                        [0.30, 56.0],
                    ],
                    ratio,
                );
                let f0 = along(
                    &[
                        [0.0, 14.7],
                        [0.05, 15.7],
                        [0.09, 16.5],
                        [0.12, 15.9],
                        [0.16, 14.9],
                        [0.20, 14.0],
                        [0.24, 13.0],
                        [0.28, 12.1],
                        [0.32, 11.2],
                    ],
                    ratio,
                );
                let size = match r.thick <= 25.4 {
                    true => r.thick.powf(1.8),
                    false => 3.647 * r.thick.powf(1.4),
                };
                Rating {
                    moving: 1.3 * fc * c.powf(0.7) * n.powf(2.0 / 3.0) * size,
                    still: f0 * n * r.thick * r.thick * c,
                }
            }
            BearingKind::Cylindrical | BearingKind::Tapered => {
                let fc = along(
                    &[
                        [0.02, 60.8],
                        [0.04, 70.7],
                        [0.06, 76.9],
                        [0.08, 81.2],
                        [0.10, 84.2],
                        [0.12, 86.4],
                        [0.14, 87.7],
                        [0.16, 88.5],
                        [0.18, 88.8],
                        [0.20, 88.7],
                        [0.22, 88.2],
                        [0.24, 87.5],
                        [0.26, 86.4],
                        [0.28, 85.2],
                        [0.30, 83.8],
                    ],
                    ratio,
                );
                let long = (r.long * c).powf(7.0 / 9.0);
                Rating {
                    moving: 1.1 * fc * long * n.powf(0.75) * r.thick.powf(29.0 / 27.0),
                    still: 44.0 * (1.0 - ratio) * n * r.long * r.thick * c,
                }
            }
        })
    }

    /// The even load that wears it as `radial` and `axial` (N) do together; an error when it
    /// cannot take the axial one.
    pub fn even_load(&self, radial: f64, axial: f64) -> Result<f64, String> {
        let c = self.rating().ok_or("no such size")?;
        let (r, a) = (radial.abs(), axial.abs());
        let (e, x, y) = match self.kind {
            BearingKind::Cylindrical if a > 0.0 => {
                return Err("a bearing without ribs on its inner ring takes no axial load".into())
            }
            BearingKind::Cylindrical => return Ok(r),
            BearingKind::DeepGroove => {
                let of = 14.0 * a / c.still;
                let e = [
                    [0.172, 0.19],
                    [0.345, 0.22],
                    [0.689, 0.26],
                    [1.03, 0.28],
                    [1.38, 0.30],
                    [2.07, 0.34],
                    [3.45, 0.38],
                    [5.17, 0.42],
                    [6.89, 0.44],
                ];
                let y = [
                    [0.172, 2.30],
                    [0.345, 1.99],
                    [0.689, 1.71],
                    [1.03, 1.55],
                    [1.38, 1.45],
                    [2.07, 1.31],
                    [3.45, 1.15],
                    [5.17, 1.04],
                    [6.89, 1.00],
                ];
                (along(&e, of), 0.56, along(&y, of))
            }
            BearingKind::AngularContact => (1.14, 0.35, 0.57),
            BearingKind::Tapered => {
                let t = self.contact().tan();
                (1.5 * t, 0.4, 0.4 / t)
            }
        };
        Ok(if a <= e * r {
            r
        } else {
            (x * r + y * a).max(r)
        })
    }

    /// Hours that nine in ten last at `speed` turns a minute.
    pub fn hours(&self, radial: f64, axial: f64, speed: f64) -> Result<f64, String> {
        let p = self.even_load(radial, axial)?;
        let c = self.rating().ok_or("no such size")?.moving;
        let power = match self.kind {
            BearingKind::DeepGroove | BearingKind::AngularContact => 3.0,
            _ => 10.0 / 3.0,
        };
        Ok((c / p.max(1e-9)).powf(power) * 1e6 / (60.0 * speed.abs().max(1e-9)))
    }

    pub fn part(&self) -> Result<Part, String> {
        let ([d, outer, width], r) = self.dims().zip(self.rollers()).ok_or("no such size")?;
        let (ri, ro, rm) = (0.5 * d, 0.5 * outer, 0.5 * r.circle);
        let mut faces = Vec::new();
        let mut add = |p: Part| faces.extend(p.faces);
        let step = TAU / r.count as f64;
        let z = Vec3::new(0.0, 0.0, 1.0);
        match self.kind {
            BearingKind::DeepGroove | BearingKind::AngularContact => {
                // the grooves a little wider than the balls, which stand a hair free of them
                let (ball, g) = (0.49 * r.thick, 0.52 * r.thick);
                let mid = 0.5 * width;
                // (the ring for angular contact has one low shoulder)
                let high = 0.3 * r.thick;
                let low = if self.kind == BearingKind::AngularContact {
                    0.46 * r.thick
                } else {
                    high
                };
                let ring = |way: f64, wall: f64, below: f64, above: f64| {
                    let c = rm - way * 0.02 * r.thick;
                    // the groove's ends, where the shoulders stand
                    let at = |s: f64| {
                        let x = rm + way * s - c;
                        (x, (g * g - x * x).sqrt())
                    };
                    let ((xa, za), (xb, zb)) = (at(below), at(above));
                    let (a, b) = ((-za).atan2(xa), zb.atan2(xb));
                    let (a, b) = if way < 0.0 {
                        (a.rem_euclid(TAU), b.rem_euclid(TAU))
                    } else {
                        (a, b)
                    };
                    let (p, q) = ([c + xa, mid - za], [c + xb, mid + zb]);
                    let line = |a: [f64; 2], b: [f64; 2]| Seg2::Line { a, b };
                    let arc = Seg2::Arc {
                        center: [c, mid],
                        r: g,
                        a0: a,
                        a1: b,
                    };
                    // from the foot of the wall round to it again
                    let mut segs = vec![
                        line([wall, 0.0], [p[0], 0.0]),
                        line([p[0], 0.0], p),
                        arc,
                        line(q, [q[0], width]),
                        line([q[0], width], [wall, width]),
                        line([wall, width], [wall, 0.0]),
                    ];
                    if way > 0.0 {
                        // the outer ring's material lies the other way: walked back
                        segs = Loop2 { segs }.reversed().segs;
                    }
                    turned_of(Profile {
                        outer: Loop2 { segs },
                        holes: Vec::new(),
                    })
                };
                add(ring(-1.0, ri, high, high)?);
                add(ring(1.0, ro, low, high)?);
                for k in 0..r.count {
                    let a = step * k as f64;
                    let at = Vec3::new(rm * a.cos(), rm * a.sin(), mid);
                    add(nurbix_brep::primitives::sphere_part(ball)
                        .transformed(&Xform::translation(at)));
                }
            }
            BearingKind::Cylindrical => {
                let (half, own) = (0.5 * r.thick, 0.49 * r.thick);
                let (a, b) = (0.5 * (width - r.long), 0.5 * (width + r.long));
                let race = rm + half;
                let rib = race - 0.3 * r.thick;
                add(turned(&[
                    [ri, 0.0],
                    [rm - half, 0.0],
                    [rm - half, width],
                    [ri, width],
                ])?);
                add(turned(&[
                    [ro, 0.0],
                    [ro, width],
                    [rib, width],
                    [rib, b],
                    [race, b],
                    [race, a],
                    [rib, a],
                    [rib, 0.0],
                ])?);
                for k in 0..r.count {
                    let t = step * k as f64;
                    let at = Vec3::new(rm * t.cos(), rm * t.sin(), a + 0.01 * r.long);
                    add(nurbix_brep::primitives::cylinder_part(own, 0.98 * r.long)
                        .transformed(&Xform::translation(at)));
                }
            }
            BearingKind::Tapered => {
                let (_, k) = self.found().ok_or("no such size")?;
                let [_, inner, cup] = TAPERED[k - 3];
                // the races and the rollers point to one place on the axis, below the bearing
                let out = TAPER.to_radians();
                let mut half = 0.0f64;
                for _ in 0..40 {
                    half = (0.5 * r.thick * (out - half).sin() / rm).atan();
                }
                let (mean, in_) = (out - half, out - 2.0 * half);
                let mid = 0.5 * width;
                let point = mid - rm / mean.tan();
                let at = |angle: f64, z: f64| (z - point) * angle.tan();
                let lift = width - cup;
                add(turned(&[
                    [ro, lift],
                    [ro, width],
                    [at(out, width), width],
                    [at(out, lift), lift],
                ])?);
                let (a, b) = (
                    mid - 0.5 * r.long * mean.cos(),
                    mid + 0.5 * r.long * mean.cos(),
                );
                // (the rib stands along the rollers' ends, which lean with them)
                let rib = b + 0.5 * r.thick * mean.sin();
                let big = at(in_, rib) + 0.25 * r.thick;
                let top = inner.max(rib + 0.3);
                let slope = 0.25 * r.thick * mean.tan();
                add(turned(&[
                    [ri, 0.0],
                    [at(in_, a), 0.0],
                    [at(in_, a), a],
                    [at(in_, rib), rib],
                    [big, rib - slope],
                    [big, top],
                    [ri, top],
                ])?);
                // a roller, its axis leaning: a stretch of the cone from the point
                let (s0, s1) = (
                    (a - point) / mean.cos() + 0.02 * r.long,
                    (b - point) / mean.cos() - 0.02 * r.long,
                );
                let slim = (half.tan() * 0.98, s0, s1);
                let roller = turned(&[
                    [0.0, slim.1],
                    [slim.0 * slim.1, slim.1],
                    [slim.0 * slim.2, slim.2],
                    [0.0, slim.2],
                ])?;
                for k in 0..r.count {
                    let t = step * k as f64;
                    let out = Vec3::new(t.cos(), t.sin(), 0.0);
                    let axis = out * mean.sin() + z * mean.cos();
                    let to = Frame::new(z * point, axis, out);
                    add(roller.transformed(&Xform::from_frames(&Frame::world(), &to)));
                }
            }
        }
        Ok(Part {
            name: self.name(),
            faces,
            ..Default::default()
        })
    }
}
