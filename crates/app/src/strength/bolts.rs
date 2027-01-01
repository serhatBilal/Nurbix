//! Bolts between the bodies of a study. A bolt is put on the wall of the hole its head stands
//! over; the hole at its other end, and whether it has a nut there or is screwed in, is found.
//! It is not meshed: it pulls its two seats together and is as stiff as it is (see
//! [`nurbix_fea::contact::Bolt`]).

use super::solid::Meshed;
use super::*;
use nurbix_fea::contact::{seat, Bolt};

/// Young's modulus of a bolt (MPa), and the friction its torque is told for: as delivered,
/// lightly oiled.
const STEEL: f64 = 205e3;
const NUT: f64 = 0.2;

/// How strong a bolt is, by what is stamped on its head.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum Class {
    #[serde(rename = "4.6")]
    C46,
    #[serde(rename = "5.8")]
    C58,
    #[default]
    #[serde(rename = "8.8")]
    C88,
    #[serde(rename = "10.9")]
    C109,
    #[serde(rename = "12.9")]
    C129,
    #[serde(rename = "A2-70")]
    A270,
    #[serde(rename = "A4-80")]
    A480,
}

impl Class {
    pub const ALL: [Class; 7] = [
        Class::C46,
        Class::C58,
        Class::C88,
        Class::C109,
        Class::C129,
        Class::A270,
        Class::A480,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Class::C46 => "4.6",
            Class::C58 => "5.8",
            Class::C88 => "8.8",
            Class::C109 => "10.9",
            Class::C129 => "12.9",
            Class::A270 => "A2-70",
            Class::A480 => "A4-80",
        }
    }

    /// What it yields at (MPa; ISO 898-1 and ISO 3506-1), `d` across.
    pub fn yields(self, d: f64) -> f64 {
        match self {
            Class::C46 => 240.0,
            Class::C58 => 420.0,
            Class::C88 if d > 16.0 => 660.0,
            Class::C88 => 640.0,
            Class::C109 => 940.0,
            Class::C129 => 1100.0,
            Class::A270 => 450.0,
            Class::A480 => 600.0,
        }
    }
}

/// A bolt as it is put in a study.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Screw {
    /// Its thread's diameter (mm).
    pub size: f64,
    #[serde(default)]
    pub class: Class,
    /// What it is tightened to (N); 0: seven tenths of what it yields at.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub force: f64,
    /// How wide its head (or the washer under it) and its nut bear; 0: by its size.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub seat: f64,
}

impl Screw {
    /// A bolt for a hole `d` wide.
    pub fn for_hole(d: f64) -> Screw {
        let usual = [
            3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 12.0, 16.0, 20.0, 24.0, 30.0, 36.0,
        ];
        let fits = usual.into_iter().rfind(|s| *s * 1.02 <= d + 1e-9);
        Screw {
            size: fits.unwrap_or(d),
            class: Class::C88,
            force: 0.0,
            seat: 0.0,
        }
    }

    /// The area its thread bears with (ISO 898-1).
    pub fn area(&self) -> f64 {
        let named = crate::sizes::find(&format!("M{}", self.size));
        let pitch = named.map_or(0.15 * self.size, |s| s.pitch);
        0.25 * std::f64::consts::PI * (self.size - 0.9382 * pitch).max(0.5 * self.size).powi(2)
    }

    /// What it yields at (N).
    pub fn bears(&self) -> f64 {
        self.area() * self.class.yields(self.size)
    }

    pub fn preload(&self) -> f64 {
        match self.force > 0.0 {
            true => self.force,
            false => 0.7 * self.bears(),
        }
    }

    /// About the torque that gives its preload (N·m).
    pub fn torque(&self) -> f64 {
        NUT * self.preload() * self.size * 1e-3
    }

    fn wide(&self) -> f64 {
        match self.seat > 0.0 {
            true => self.seat,
            false => 1.5 * self.size,
        }
    }
}

/// A bolt worked out: N when tight and with the loads on, and the share of its yield strength
/// that is.
#[derive(Clone, Debug, PartialEq)]
pub struct Told {
    /// Which of the study's conditions it is.
    pub act: usize,
    pub tight: f64,
    pub loaded: f64,
    pub used: f64,
    /// Whether it is screwed into the last body.
    pub screwed: bool,
}

/// A bolt with its two ends found.
pub(super) struct Placed {
    pub act: usize,
    pub screw: Screw,
    pub screwed: bool,
    pub bolt: Bolt,
}

/// A round hole's wall: its axis, its radius and its stretch along the axis.
struct Wall {
    at: Vec3,
    dir: Vec3,
    r: f64,
    ends: [f64; 2],
}

fn wall(part: &Part, face: usize) -> Option<Wall> {
    let f = part.faces.get(face)?;
    let Surface::Cylinder {
        frame, radius: r, ..
    } = &f.surface
    else {
        return None;
    };
    // a hole's wall looks to its axis
    let (u, v) = (0.0, 0.0);
    let out = f.surface.normal(u, v) * if f.same_sense { 1.0 } else { -1.0 };
    let p = f.surface.point(u, v) - frame.o;
    if out.dot(p - frame.z * p.dot(frame.z)) > 0.0 {
        return None;
    }
    let along = (f.loops.iter().flat_map(|l| l.polyline(0.05 * r)))
        .map(|p| (p - frame.o).dot(frame.z))
        .fold([f64::MAX, f64::MIN], |a, t| [a[0].min(t), a[1].max(t)]);
    (along[1] > along[0]).then_some(Wall {
        at: frame.o,
        dir: frame.z,
        r: *r,
        ends: along,
    })
}

/// The bolts of a study, on the meshes of its bodies (`sets`: their parts and conditions).
pub(super) fn place(sets: &[Set], made: &[Meshed]) -> Result<Vec<Placed>, String> {
    let mut out = Vec::new();
    for (i, set) in sets.iter().enumerate() {
        for (act, face, what) in &set.acts {
            if let What::Bolt(s) = what {
                out.push(one(sets, made, i, *act, *face, *s)?);
            }
        }
    }
    Ok(out)
}

fn one(
    sets: &[Set],
    made: &[Meshed],
    own: usize,
    act: usize,
    face: usize,
    screw: Screw,
) -> Result<Placed, String> {
    let d = screw.size;
    if d <= 0.0 {
        return Err("a bolt needs a size".into());
    }
    let head = wall(&sets[own].part, face)
        .ok_or("a bolt goes through a round hole: pick the wall of the hole under its head")?;
    if 2.0 * head.r < d * 1.001 {
        return Err("the hole under the bolt's head is not wider than the bolt".into());
    }
    // the holes in line with it in the other bodies, the farthest of them
    let middle = |w: &Wall| w.at + w.dir * (0.5 * (w.ends[0] + w.ends[1]));
    let from = middle(&head);
    let far = (sets.iter().enumerate())
        .filter(|(k, _)| *k != own)
        .flat_map(|(k, s)| (0..s.part.faces.len()).map(move |f| (k, f)))
        .filter_map(|(k, f)| Some((k, f, wall(&sets[k].part, f)?)))
        .filter(|(_, _, w)| {
            let off = w.at - head.at;
            let aside = (off - head.dir * off.dot(head.dir)).length();
            let along = w.dir.cross(head.dir).length() < 1e-3;
            along && aside < 0.02 * d && w.r > 0.35 * d && w.r < 0.75 * d
        })
        .max_by(|a, b| {
            let to = |w: &Wall| (middle(w) - from).length();
            to(&a.2).total_cmp(&to(&b.2))
        });
    let Some((k, f, last)) = far else {
        return Err("no hole lies in line with the bolt in a body that touches".into());
    };
    let dir = {
        let d = middle(&last) - from;
        head.dir * d.dot(head.dir).signum()
    };
    // places along the bolt, from its head on
    let at = |p: Vec3| (p - head.at).dot(dir);
    let stretch = |w: &Wall| {
        let e = w.ends.map(|t| at(w.at + w.dir * t));
        [e[0].min(e[1]), e[0].max(e[1])]
    };
    let (under, over) = (stretch(&head), stretch(&last));
    let screwed = 2.0 * last.r <= 1.005 * d;
    let grip = match screwed {
        true => over[0] - under[0],
        false => over[1] - under[0],
    };
    let wide = 0.5 * screw.wide();
    let near = |p: Vec3| (p - head.at - dir * at(p)).length();
    // the flat ring round a hole's end that looks away from the bolt's middle
    let ring = |k: usize, end: f64, out: f64, hole: f64| -> Result<Vec<(u32, f64)>, String> {
        let part = &sets[k].part;
        let flat: Vec<(usize, f64)> = (part.faces.iter().enumerate())
            .filter_map(|(n, f)| match &f.surface {
                Surface::Plane(fr) => {
                    let up = fr.z * if f.same_sense { 1.0 } else { -1.0 };
                    let t = at(fr.o);
                    let there = (t - end) * out > -1e-3 * d && (t - end) * out < 0.5 * d;
                    (up.dot(dir) * out > 0.9999 && there).then_some((n, t))
                }
                _ => None,
            })
            .collect();
        let first = (flat.iter().map(|f| (f.1 - end) * out)).fold(f64::MAX, f64::min);
        let on: Vec<BoundaryFaces> = (flat.iter())
            .filter(|f| ((f.1 - end) * out - first).abs() < 1e-3 * d)
            .filter_map(|f| made[k].faces(f.0).ok())
            .collect();
        let on: Vec<nurbix_fea::BoundaryFace> = on.into_iter().flatten().collect();
        let (shares, area) = seat(&made[k].mesh, &on, &|p| near(p) < wide);
        let whole = std::f64::consts::PI * (wide * wide - hole * hole);
        match area > 0.5 * whole && whole > 0.0 {
            true => Ok(shares),
            false => Err("the bolt's head or nut finds no flat seat round its hole".into()),
        }
    };
    let top = ring(own, under[0], -1.0, head.r)?;
    let bottom = match screwed {
        // (the first turns carry it: as far in as the bolt is wide)
        true => {
            let on = made[k].faces(f)?;
            let to = over[0] + d;
            let (shares, area) = seat(&made[k].mesh, &on, &|p| at(p) < to);
            if area <= 0.0 {
                return Err("the bolt finds no thread to hold it".into());
            }
            shares
        }
        false => ring(k, over[1], 1.0, last.r)?,
    };
    Ok(Placed {
        act,
        screw,
        screwed,
        bolt: Bolt {
            seats: [(own, top), (k, bottom)],
            axis: dir,
            preload: screw.preload(),
            // (its head, its nut and the thread in it give as half a diameter each does)
            stiffness: STEEL * screw.area() / (grip + d),
        },
    })
}

type BoundaryFaces = Vec<nurbix_fea::BoundaryFace>;
