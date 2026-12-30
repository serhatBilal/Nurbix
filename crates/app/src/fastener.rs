//! Standard parts (Create ▸ Standard part…): ISO metric hex bolts, socket head cap screws, hex
//! nuts and plain washers, made from their sizes as exact solids, simplified (no chamfers, no
//! thread form). Their own coordinates: the axis is z and the seating face lies at z = 0; a
//! bolt's head stands above it and its shank goes down, a nut or a washer stands above it.

use crate::sketch::{build_sketch, SketchData, SketchOp, SketchPlane};
use nurbix_brep::Part;
use nurbix_mesh::csg::BoolOp;
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum FastenerKind {
    /// ISO 4017, threaded to the head.
    HexBolt,
    /// ISO 4762.
    SocketScrew,
    /// ISO 4032.
    HexNut,
    /// ISO 7089.
    Washer,
}

impl FastenerKind {
    pub const ALL: [FastenerKind; 4] = [
        FastenerKind::HexBolt,
        FastenerKind::SocketScrew,
        FastenerKind::HexNut,
        FastenerKind::Washer,
    ];

    pub fn name(self) -> &'static str {
        match self {
            FastenerKind::HexBolt => "Hex bolt (ISO 4017)",
            FastenerKind::SocketScrew => "Socket head cap screw (ISO 4762)",
            FastenerKind::HexNut => "Hex nut (ISO 4032)",
            FastenerKind::Washer => "Plain washer (ISO 7089)",
        }
    }

    pub fn standard(self) -> &'static str {
        match self {
            FastenerKind::HexBolt => "ISO 4017",
            FastenerKind::SocketScrew => "ISO 4762",
            FastenerKind::HexNut => "ISO 4032",
            FastenerKind::Washer => "ISO 7089",
        }
    }

    /// Whether it has a length (a bolt or a screw).
    pub fn has_length(self) -> bool {
        matches!(self, FastenerKind::HexBolt | FastenerKind::SocketScrew)
    }
}

/// The sizes of one thread size's standard parts.
pub struct Dims {
    pub name: &'static str,
    /// Nominal diameter and pitch.
    pub d: f64,
    pub pitch: f64,
    /// Hex bolt head: width across flats, height.
    pub hex: [f64; 2],
    /// Socket head: diameter, height, socket across flats, socket depth.
    pub cap: [f64; 4],
    /// Hex nut: width across flats, height.
    pub nut: [f64; 2],
    /// Washer: inner and outer diameter, thickness.
    pub washer: [f64; 3],
}

const fn dims(
    name: &'static str,
    d: f64,
    pitch: f64,
    hex: [f64; 2],
    cap: [f64; 4],
    nut: [f64; 2],
    washer: [f64; 3],
) -> Dims {
    Dims {
        name,
        d,
        pitch,
        hex,
        cap,
        nut,
        washer,
    }
}

pub const DIMS: [Dims; 11] = [
    dims(
        "M3",
        3.0,
        0.5,
        [5.5, 2.0],
        [5.5, 3.0, 2.5, 1.3],
        [5.5, 2.4],
        [3.2, 7.0, 0.5],
    ),
    dims(
        "M4",
        4.0,
        0.7,
        [7.0, 2.8],
        [7.0, 4.0, 3.0, 2.0],
        [7.0, 3.2],
        [4.3, 9.0, 0.8],
    ),
    dims(
        "M5",
        5.0,
        0.8,
        [8.0, 3.5],
        [8.5, 5.0, 4.0, 2.5],
        [8.0, 4.7],
        [5.3, 10.0, 1.0],
    ),
    dims(
        "M6",
        6.0,
        1.0,
        [10.0, 4.0],
        [10.0, 6.0, 5.0, 3.0],
        [10.0, 5.2],
        [6.4, 12.0, 1.6],
    ),
    dims(
        "M8",
        8.0,
        1.25,
        [13.0, 5.3],
        [13.0, 8.0, 6.0, 4.0],
        [13.0, 6.8],
        [8.4, 16.0, 1.6],
    ),
    dims(
        "M10",
        10.0,
        1.5,
        [16.0, 6.4],
        [16.0, 10.0, 8.0, 5.0],
        [16.0, 8.4],
        [10.5, 20.0, 2.0],
    ),
    dims(
        "M12",
        12.0,
        1.75,
        [18.0, 7.5],
        [18.0, 12.0, 10.0, 6.0],
        [18.0, 10.8],
        [13.0, 24.0, 2.5],
    ),
    dims(
        "M14",
        14.0,
        2.0,
        [21.0, 8.8],
        [21.0, 14.0, 12.0, 7.0],
        [21.0, 12.8],
        [15.0, 28.0, 2.5],
    ),
    dims(
        "M16",
        16.0,
        2.0,
        [24.0, 10.0],
        [24.0, 16.0, 14.0, 8.0],
        [24.0, 14.8],
        [17.0, 30.0, 3.0],
    ),
    dims(
        "M20",
        20.0,
        2.5,
        [30.0, 12.5],
        [30.0, 20.0, 17.0, 10.0],
        [30.0, 18.0],
        [21.0, 37.0, 3.0],
    ),
    dims(
        "M24",
        24.0,
        3.0,
        [36.0, 15.0],
        [36.0, 24.0, 19.0, 12.0],
        [36.0, 21.5],
        [25.0, 44.0, 4.0],
    ),
];

/// The usual lengths of bolts and screws.
pub const LENGTHS: [f64; 27] = [
    6.0, 8.0, 10.0, 12.0, 16.0, 20.0, 25.0, 30.0, 35.0, 40.0, 45.0, 50.0, 55.0, 60.0, 65.0, 70.0,
    80.0, 90.0, 100.0, 110.0, 120.0, 130.0, 140.0, 150.0, 160.0, 180.0, 200.0,
];

/// The shortest usual length of at least `l` (the longest when none is).
pub fn length_at_least(l: f64) -> f64 {
    LENGTHS
        .iter()
        .copied()
        .find(|&x| x >= l - 1e-9)
        .unwrap_or(LENGTHS[LENGTHS.len() - 1])
}

/// A length of `kind` (size `d`) long enough for a hole: through a plate (`depth` its thickness,
/// a counterbore's depth less), the plate, a washer, a nut and two threads more (a socket
/// screw: one diameter past the plate); into a tapped hole, the longest usual length its
/// thread takes; else three diameters.
pub fn length_for(
    kind: FastenerKind,
    d: &Dims,
    hole: &crate::hole::HoleSpec,
    depth: Option<f64>,
) -> f64 {
    use crate::hole::HoleKind;
    let sunk = match hole.kind {
        HoleKind::Counterbore => hole.cbore[1],
        _ => 0.0,
    };
    match (hole.kind, hole.depth, depth) {
        (HoleKind::Tapped, _, _) => LENGTHS
            .iter()
            .rev()
            .copied()
            .find(|&l| l <= hole.thread[2] + 1e-9)
            .unwrap_or(LENGTHS[0]),
        (_, None, Some(through)) if kind == FastenerKind::SocketScrew => {
            length_at_least(through - sunk + d.d)
        }
        (_, None, Some(through)) => {
            length_at_least(through - sunk + d.washer[2] + d.nut[1] + 2.0 * d.pitch)
        }
        _ => length_at_least(3.0 * d.d),
    }
}

/// Seat `at` (where a part facing `up` would sit) moved past the standard parts among `bodies`
/// already seated there on the same axis facing the same way: a bolt put in after a washer
/// sits on the washer.
pub fn seat_on(
    bodies: &[crate::model::Body],
    at: nurbix_nurbs::Vec3,
    up: nurbix_nurbs::Vec3,
) -> nurbix_nurbs::Vec3 {
    use nurbix_nurbs::Vec3;
    let z = Vec3::new(0.0, 0.0, 1.0);
    let mut at = at;
    for _ in 0..8 {
        let mut moved = false;
        for b in bodies.iter().filter(|b| b.visible) {
            let crate::model::Geometry::Fastener(f) = &b.geom else {
                continue;
            };
            let wx = b.world_xform();
            let (seat, axis) = (wx.point(Vec3::ZERO), wx.dir(z));
            let q = at - seat;
            let h = f.height();
            let tol = 1e-6 * h.max(1.0);
            let coaxial = axis.dot(up) > 1.0 - 1e-6 && (q - axis * q.dot(axis)).length() < tol;
            let t = q.dot(axis);
            if coaxial && t > -tol && t < h - tol {
                at = seat + axis * h;
                moved = true;
            }
        }
        if !moved {
            break;
        }
    }
    at
}

/// Where a part of `kind` sits in a hole and the way its own z looks there; `depth` is how far
/// the hole's bore reaches, when known.
pub fn seat_in(
    kind: FastenerKind,
    note: &crate::hole::HoleNote,
    spec: &crate::hole::HoleSpec,
    depth: Option<f64>,
) -> (nurbix_nurbs::Vec3, nurbix_nurbs::Vec3) {
    use crate::hole::HoleKind;
    let out = note.dir * -1.0;
    match kind {
        // a nut at the far side of a plate it goes through
        FastenerKind::HexNut => match (spec.depth, depth) {
            (None, Some(t)) => (note.mouth + note.dir * t, note.dir),
            _ => (note.mouth, out),
        },
        FastenerKind::Washer => (note.mouth, out),
        // a head sinks into its counterbore
        _ => match spec.kind {
            HoleKind::Counterbore => (note.mouth + note.dir * spec.cbore[1], out),
            _ => (note.mouth, out),
        },
    }
}

/// How deep the bore of a hole reaches from its mouth, as its cylinder says.
pub fn depth_of(
    built: &crate::model::Built,
    wx: &nurbix_brep::Xform,
    note: &crate::hole::HoleNote,
) -> Option<f64> {
    use nurbix_nurbs::Vec3;
    let tol = 1e-6 * (built.bounds.1 - built.bounds.0).length().max(1.0);
    let part = built.part.as_ref()?;
    nurbix_brep::drawing_features(part, &built.mesh, wx)
        .iter()
        .filter_map(|f| match f {
            nurbix_mesh::drawing::Feature::Cylinder {
                a,
                b,
                radius,
                hole: true,
                ..
            } if (radius - note.bore).abs() < 1e-6 * note.bore.max(1e-9) => {
                let t = |v: Vec3| (v - note.mouth).dot(note.dir);
                let off = |v: Vec3| {
                    let q = v - note.mouth;
                    (q - note.dir * q.dot(note.dir)).length()
                };
                (off(*a) < tol && off(*b) < tol).then(|| t(*a).max(t(*b)))
            }
            _ => None,
        })
        .reduce(f64::max)
}

/// A standard part: what it is, its thread size ("M8") and, for a bolt or a screw, its length
/// under the head.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Fastener {
    pub kind: FastenerKind,
    pub size: String,
    pub length: f64,
}

impl Fastener {
    pub fn dims(&self) -> Option<&'static Dims> {
        DIMS.iter().find(|x| x.name == self.size)
    }

    /// How it is ordered: "ISO 4017 M8x30", "ISO 4032 M8".
    pub fn name(&self) -> String {
        let n = crate::expr::show(self.length);
        match self.kind.has_length() {
            true => format!("{} {}x{n}", self.kind.standard(), self.size),
            false => format!("{} {}", self.kind.standard(), self.size),
        }
    }

    /// How far it stands above its seating face: a bolt's head, a nut, a washer.
    pub fn height(&self) -> f64 {
        let Some(d) = self.dims() else {
            return 0.0;
        };
        match self.kind {
            FastenerKind::HexBolt => d.hex[1],
            FastenerKind::SocketScrew => d.cap[1],
            FastenerKind::HexNut => d.nut[1],
            FastenerKind::Washer => d.washer[2],
        }
    }

    /// Its solid, in its own coordinates.
    pub fn part(&self) -> Option<Part> {
        let d = self.dims()?;
        let r = d.d / 2.0;
        let len = self.length.max(1e-3);
        let union = |a: Part, b: Part| nurbix_brep::boolean(&a, &b, BoolOp::Union).ok();
        match self.kind {
            FastenerKind::HexBolt => {
                // the shank reaches into the head, so the two overlap
                let head = prism(&[Outline::Hex(d.hex[0])], 0.0, d.hex[1])?;
                let shank = prism(&[Outline::Circle(r)], -len, d.hex[1] / 2.0)?;
                union(head, shank)
            }
            FastenerKind::SocketScrew => {
                let [dk, k, s, t] = d.cap;
                let head = prism(&[Outline::Circle(dk / 2.0)], 0.0, k)?;
                let shank = prism(&[Outline::Circle(r)], -len, k / 2.0)?;
                let socket = prism(&[Outline::Hex(s)], k - t, k + 1.0)?;
                nurbix_brep::boolean(&union(head, shank)?, &socket, BoolOp::Subtract).ok()
            }
            FastenerKind::HexNut => {
                prism(&[Outline::Hex(d.nut[0]), Outline::Circle(r)], 0.0, d.nut[1])
            }
            FastenerKind::Washer => {
                let [d1, d2, h] = d.washer;
                prism(
                    &[Outline::Circle(d2 / 2.0), Outline::Circle(d1 / 2.0)],
                    0.0,
                    h,
                )
            }
        }
    }
}

/// An outline about the z axis: a hexagon of the width across its flats (two flats parallel
/// to x), or a circle of the radius.
enum Outline {
    Hex(f64),
    Circle(f64),
}

/// The prism of `outlines` (the later ones holes in the first) from height `z0` up to `z1`.
fn prism(outlines: &[Outline], z0: f64, z1: f64) -> Option<Part> {
    let mut data = SketchData::new(SketchPlane::Custom {
        origin: [0.0, 0.0, z0],
        normal: [0.0, 0.0, 1.0],
        x: [1.0, 0.0, 0.0],
    });
    let sk = &mut data.sk;
    for o in outlines {
        match *o {
            Outline::Hex(s) => {
                let rr = s / 3f64.sqrt();
                let p: Vec<_> = (0..6)
                    .map(|i| {
                        let t = std::f64::consts::FRAC_PI_3 * i as f64;
                        sk.add_point(rr * t.cos(), rr * t.sin())
                    })
                    .collect();
                for i in 0..6 {
                    sk.add_line(p[i], p[(i + 1) % 6]);
                }
            }
            Outline::Circle(r) => {
                let c = sk.add_point(0.0, 0.0);
                sk.add_circle(c, r);
            }
        }
    }
    build_sketch(&data, SketchOp::Extrude { depth: z1 - z0 })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{build, Geometry};
    use std::f64::consts::PI;

    fn volume(f: &Fastener) -> f64 {
        build(&Geometry::Fastener(f.clone())).volume
    }

    fn hex_area(s: f64) -> f64 {
        3f64.sqrt() / 2.0 * s * s
    }

    #[test]
    fn standard_parts_have_their_sizes() {
        let bolt = Fastener {
            kind: FastenerKind::HexBolt,
            size: "M8".into(),
            length: 30.0,
        };
        assert_eq!(bolt.name(), "ISO 4017 M8x30");
        let want = hex_area(13.0) * 5.3 + PI * 16.0 * 30.0;
        assert!(
            (volume(&bolt) / want - 1.0).abs() < 1e-2,
            "{}",
            volume(&bolt)
        );
        let screw = Fastener {
            kind: FastenerKind::SocketScrew,
            ..bolt.clone()
        };
        let want = PI * 6.5 * 6.5 * 8.0 + PI * 16.0 * 30.0 - hex_area(6.0) * 4.0;
        assert!(
            (volume(&screw) / want - 1.0).abs() < 1e-2,
            "{}",
            volume(&screw)
        );
        let nut = Fastener {
            kind: FastenerKind::HexNut,
            ..bolt.clone()
        };
        assert_eq!(nut.name(), "ISO 4032 M8");
        let want = (hex_area(13.0) - PI * 16.0) * 6.8;
        assert!((volume(&nut) / want - 1.0).abs() < 1e-2, "{}", volume(&nut));
        let washer = Fastener {
            kind: FastenerKind::Washer,
            ..bolt.clone()
        };
        let want = PI * (64.0 - 4.2 * 4.2) * 1.6;
        assert!(
            (volume(&washer) / want - 1.0).abs() < 1e-2,
            "{}",
            volume(&washer)
        );
        // every size makes every part
        for d in &DIMS {
            for kind in FastenerKind::ALL {
                let f = Fastener {
                    kind,
                    size: d.name.into(),
                    length: 3.0 * d.d,
                };
                assert!(f.part().is_some(), "{}", f.name());
            }
        }
        assert_eq!(length_at_least(27.0), 30.0);
        assert_eq!(length_at_least(500.0), 200.0);
    }

    #[test]
    fn lengths_suit_their_holes_and_parts_stack() {
        use crate::hole::{Fit, HoleKind, HoleSpec, SIZES};
        let k = |n: &str| SIZES.iter().position(|s| s.name == n).unwrap();
        let d = |n: &str| DIMS.iter().find(|x| x.name == n).unwrap();
        // through a 10 thick plate: 10 + washer 1.6 + nut 5.2 + 2 threads → 20
        let m6 = HoleSpec::standard(HoleKind::Simple, k("M6"), Fit::Normal, None, 100.0);
        assert_eq!(
            length_for(FastenerKind::HexBolt, d("M6"), &m6, Some(10.0)),
            20.0
        );
        // a socket screw in a counterbore through 20: 20 − 8.6 + 8 → 20
        let cb = HoleSpec::standard(HoleKind::Counterbore, k("M8"), Fit::Normal, None, 100.0);
        assert_eq!(
            length_for(FastenerKind::SocketScrew, d("M8"), &cb, Some(20.0)),
            20.0
        );
        // into a tapped hole threaded 14 deep: 12
        let t = HoleSpec::standard(HoleKind::Tapped, k("M8"), Fit::Normal, Some(14.0), 100.0);
        assert_eq!(
            length_for(FastenerKind::SocketScrew, d("M8"), &t, None),
            12.0
        );
        // a washer on the face; a bolt seated there after it stands on it
        use nurbix_nurbs::Vec3;
        let washer = crate::model::Body {
            id: 1,
            name: "w".into(),
            geom: Geometry::Fastener(Fastener {
                kind: FastenerKind::Washer,
                size: "M6".into(),
                length: 0.0,
            }),
            xf: nurbix_brep::Xform::IDENTITY,
            rot: [0.0; 3],
            pos: [5.0, 5.0, 10.0],
            color: [0.5; 3],
            density: 1.0,
            mates: Vec::new(),
            visible: true,
            rev: 0,
            tail: Default::default(),
            used: false,
            callouts: Vec::new(),
            member: None,
        };
        let up = Vec3::new(0.0, 0.0, 1.0);
        let at = seat_on(std::slice::from_ref(&washer), Vec3::new(5.0, 5.0, 10.0), up);
        assert!((at - Vec3::new(5.0, 5.0, 11.6)).length() < 1e-9, "{at:?}");
        // elsewhere, or facing the other way: where it was
        let away = Vec3::new(20.0, 5.0, 10.0);
        assert_eq!(seat_on(std::slice::from_ref(&washer), away, up), away);
        let below = seat_on(
            std::slice::from_ref(&washer),
            Vec3::new(5.0, 5.0, 10.0),
            up * -1.0,
        );
        assert!((below - Vec3::new(5.0, 5.0, 10.0)).length() < 1e-12);
    }
}
