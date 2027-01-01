//! Standard parts (Create ▸ Standard part…): bolts, screws, set screws, studs, nuts, washers
//! and pins of the ISO, EN and DIN sheets, and the inch ones of ASME B18, made from their sizes
//! as exact solids. Their own coordinates: the axis is z and the seating face lies at z = 0; a
//! bolt's head stands above it and its shank goes down, a nut or a washer stands above it; a
//! countersunk or a set screw, a rod or a pin hangs below it from its top.

use crate::element::shaft::{turned, turned_of};
use crate::sizes::{Series, Size};
use nurbix_brep::profile::{extrude, Loop2, Profile, Seg2};
use nurbix_brep::{Frame, Part};
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::f64::consts::{FRAC_PI_2, FRAC_PI_3};
use std::sync::{Arc, Mutex};

#[path = "fastener_tables.rs"]
mod tables;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum FastenerKind {
    HexBolt,
    HexBoltShank,
    FlangeBolt,
    SocketScrew,
    CountersunkScrew,
    ButtonScrew,
    EyeBolt,
    SetScrewFlat,
    SetScrewCone,
    SetScrewCup,
    StudSteel,
    StudIron,
    StudAluminium,
    ThreadedRod,
    HexNut,
    ThinNut,
    LockNut,
    FlangeNut,
    CapNut,
    Washer,
    LargeWasher,
    SpringWasher,
    ClevisPin,
    SpringPin,
    TaperPin,
    InchHexScrew,
    InchSocketScrew,
    InchFlatScrew,
    InchButtonScrew,
    InchSetScrew,
    InchHexNut,
    InchJamNut,
    InchWasher,
}

/// What a kind is listed under.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Group {
    Screws,
    SetScrews,
    Nuts,
    Washers,
    Pins,
}

impl Group {
    pub const ALL: [Group; 5] = [
        Group::Screws,
        Group::SetScrews,
        Group::Nuts,
        Group::Washers,
        Group::Pins,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Group::Screws => "Bolts and screws",
            Group::SetScrews => "Set screws, studs and rods",
            Group::Nuts => "Nuts",
            Group::Washers => "Washers",
            Group::Pins => "Pins",
        }
    }
}

/// What is known of a kind.
struct Info {
    kind: FastenerKind,
    /// Its name in scripts.
    id: &'static str,
    name: &'static str,
    /// Its sheet, and the sheet of its sizes with a fine thread.
    standard: &'static str,
    fine: &'static str,
    group: Group,
    inch: bool,
    rows: &'static [tables::Row],
}

const fn info(
    kind: FastenerKind,
    id: &'static str,
    name: &'static str,
    standards: [&'static str; 2],
    group: Group,
    rows: &'static [tables::Row],
) -> Info {
    Info {
        kind,
        id,
        name,
        standard: standards[0],
        fine: standards[1],
        group,
        inch: false,
        rows,
    }
}

const fn inch(i: Info) -> Info {
    Info { inch: true, ..i }
}

/// The kinds in the order of [`FastenerKind`].
static KINDS: [Info; 33] = {
    use tables as t;
    use FastenerKind as K;
    use Group::{Nuts, Pins, Screws, SetScrews, Washers};
    [
        info(
            K::HexBolt,
            "hex_bolt",
            "Hex bolt, threaded to the head",
            ["ISO 4017", "ISO 8676"],
            Screws,
            t::HEX,
        ),
        info(
            K::HexBoltShank,
            "hex_bolt_shank",
            "Hex bolt with a plain shank",
            ["ISO 4014", "ISO 8765"],
            Screws,
            t::HEX,
        ),
        info(
            K::FlangeBolt,
            "flange_bolt",
            "Hex flange bolt",
            ["EN 1665", ""],
            Screws,
            t::FLANGE_BOLT,
        ),
        info(
            K::SocketScrew,
            "socket_screw",
            "Socket head cap screw",
            ["ISO 4762", "ISO 12474"],
            Screws,
            t::SOCKET,
        ),
        info(
            K::CountersunkScrew,
            "countersunk_screw",
            "Countersunk socket screw",
            ["ISO 10642", ""],
            Screws,
            t::COUNTERSUNK,
        ),
        info(
            K::ButtonScrew,
            "button_screw",
            "Button head socket screw",
            ["ISO 7380-1", ""],
            Screws,
            t::BUTTON,
        ),
        info(
            K::EyeBolt,
            "eye_bolt",
            "Lifting eye bolt",
            ["DIN 580", ""],
            Screws,
            t::EYE,
        ),
        info(
            K::SetScrewFlat,
            "set_screw_flat",
            "Set screw, flat point",
            ["ISO 4026", ""],
            SetScrews,
            t::SET_FLAT,
        ),
        info(
            K::SetScrewCone,
            "set_screw_cone",
            "Set screw, cone point",
            ["ISO 4027", ""],
            SetScrews,
            t::SET_CONE,
        ),
        info(
            K::SetScrewCup,
            "set_screw_cup",
            "Set screw, cup point",
            ["ISO 4029", ""],
            SetScrews,
            t::SET_CUP,
        ),
        info(
            K::StudSteel,
            "stud_steel",
            "Stud, 1 d into steel",
            ["DIN 938", "DIN 938"],
            SetScrews,
            t::STUD_1,
        ),
        info(
            K::StudIron,
            "stud_iron",
            "Stud, 1.25 d into cast iron",
            ["DIN 939", "DIN 939"],
            SetScrews,
            t::STUD_125,
        ),
        info(
            K::StudAluminium,
            "stud_aluminium",
            "Stud, 2 d into aluminium",
            ["DIN 835", "DIN 835"],
            SetScrews,
            t::STUD_2,
        ),
        info(
            K::ThreadedRod,
            "threaded_rod",
            "Threaded rod",
            ["DIN 976-1", "DIN 976-1"],
            SetScrews,
            t::ROD,
        ),
        info(
            K::HexNut,
            "hex_nut",
            "Hex nut",
            ["ISO 4032", "ISO 8673"],
            Nuts,
            t::NUT,
        ),
        info(
            K::ThinNut,
            "thin_nut",
            "Thin hex nut",
            ["ISO 4035", "ISO 8675"],
            Nuts,
            t::THIN_NUT,
        ),
        info(
            K::LockNut,
            "lock_nut",
            "Lock nut with an insert",
            ["ISO 7040", "ISO 10512"],
            Nuts,
            t::LOCK_NUT,
        ),
        info(
            K::FlangeNut,
            "flange_nut",
            "Hex flange nut",
            ["EN 1661", ""],
            Nuts,
            t::FLANGE_NUT,
        ),
        info(
            K::CapNut,
            "cap_nut",
            "Domed cap nut",
            ["DIN 1587", "DIN 1587"],
            Nuts,
            t::CAP_NUT,
        ),
        info(
            K::Washer,
            "washer",
            "Plain washer",
            ["ISO 7089", ""],
            Washers,
            t::WASHER,
        ),
        info(
            K::LargeWasher,
            "large_washer",
            "Large washer",
            ["ISO 7093-1", ""],
            Washers,
            t::LARGE_WASHER,
        ),
        info(
            K::SpringWasher,
            "spring_washer",
            "Spring lock washer",
            ["DIN 127 B", ""],
            Washers,
            t::SPRING_WASHER,
        ),
        info(
            K::ClevisPin,
            "clevis_pin",
            "Clevis pin with a split pin hole",
            ["ISO 2341 B", ""],
            Pins,
            t::CLEVIS,
        ),
        info(
            K::SpringPin,
            "spring_pin",
            "Slotted spring pin",
            ["ISO 8752", ""],
            Pins,
            t::SPRING_PIN,
        ),
        info(
            K::TaperPin,
            "taper_pin",
            "Taper pin 1:50",
            ["ISO 2339 B", ""],
            Pins,
            t::TAPER_PIN,
        ),
        inch(info(
            K::InchHexScrew,
            "inch_hex_screw",
            "Hex cap screw",
            ["ASME B18.2.1", "ASME B18.2.1"],
            Screws,
            t::IN_HEX,
        )),
        inch(info(
            K::InchSocketScrew,
            "inch_socket_screw",
            "Socket head cap screw",
            ["ASME B18.3 SHCS", "ASME B18.3 SHCS"],
            Screws,
            t::IN_SOCKET,
        )),
        inch(info(
            K::InchFlatScrew,
            "inch_flat_screw",
            "Flat head socket screw",
            ["ASME B18.3 FHCS", "ASME B18.3 FHCS"],
            Screws,
            t::IN_FLAT,
        )),
        inch(info(
            K::InchButtonScrew,
            "inch_button_screw",
            "Button head socket screw",
            ["ASME B18.3 BHCS", "ASME B18.3 BHCS"],
            Screws,
            t::IN_BUTTON,
        )),
        inch(info(
            K::InchSetScrew,
            "inch_set_screw",
            "Set screw, cup point",
            ["ASME B18.3 SSS", "ASME B18.3 SSS"],
            SetScrews,
            t::IN_SET,
        )),
        inch(info(
            K::InchHexNut,
            "inch_hex_nut",
            "Hex nut",
            ["ASME B18.2.2", "ASME B18.2.2"],
            Nuts,
            t::IN_NUT,
        )),
        inch(info(
            K::InchJamNut,
            "inch_jam_nut",
            "Hex jam nut",
            ["ASME B18.2.2 jam", "ASME B18.2.2 jam"],
            Nuts,
            t::IN_JAM_NUT,
        )),
        inch(info(
            K::InchWasher,
            "inch_washer",
            "Plain washer, narrow",
            ["ASME B18.21.1 type A", ""],
            Washers,
            t::IN_WASHER,
        )),
    ]
};

impl FastenerKind {
    pub fn all() -> impl Iterator<Item = FastenerKind> {
        KINDS.iter().map(|i| i.kind)
    }

    fn info(self) -> &'static Info {
        &KINDS[self as usize]
    }

    pub fn name(self) -> &'static str {
        self.info().name
    }

    pub fn id(self) -> &'static str {
        self.info().id
    }

    pub fn from_id(id: &str) -> Option<FastenerKind> {
        KINDS.iter().find(|i| i.id == id).map(|i| i.kind)
    }

    pub fn standard(self) -> &'static str {
        self.info().standard
    }

    pub fn group(self) -> Group {
        self.info().group
    }

    pub fn is_inch(self) -> bool {
        self.info().inch
    }

    /// Whether it has a length: all but nuts, washers and the eye bolt.
    pub fn has_length(self) -> bool {
        !matches!(self.group(), Group::Nuts | Group::Washers) && self != FastenerKind::EyeBolt
    }

    /// Whether it has a thread (washers and pins have none).
    pub fn has_thread(self) -> bool {
        !matches!(self.group(), Group::Washers | Group::Pins)
    }

    /// Whether it hangs in its hole flush with the face.
    fn is_flush(self) -> bool {
        use FastenerKind as K;
        matches!(
            self,
            K::CountersunkScrew
                | K::InchFlatScrew
                | K::SetScrewFlat
                | K::SetScrewCone
                | K::SetScrewCup
                | K::InchSetScrew
        )
    }

    /// The kind of the other system of units that does the same, or this one.
    pub fn in_system(self, inch: bool) -> FastenerKind {
        use FastenerKind as K;
        const PAIRS: [(K, K); 9] = [
            (K::HexBolt, K::InchHexScrew),
            (K::HexBoltShank, K::InchHexScrew),
            (K::SocketScrew, K::InchSocketScrew),
            (K::CountersunkScrew, K::InchFlatScrew),
            (K::ButtonScrew, K::InchButtonScrew),
            (K::SetScrewCup, K::InchSetScrew),
            (K::HexNut, K::InchHexNut),
            (K::ThinNut, K::InchJamNut),
            (K::Washer, K::InchWasher),
        ];
        if self.is_inch() == inch {
            return self;
        }
        let same = PAIRS.iter().find_map(|&(m, i)| match inch {
            true => (m == self).then_some(i),
            false => (i == self).then_some(m),
        });
        same.unwrap_or(match inch {
            true => K::InchHexScrew,
            false => K::HexBolt,
        })
    }

    /// Its sizes, as they are ordered ("M8", "M8x1", "1/4-20 UNC"; a washer's or a pin's
    /// "M8", "1/4", "8").
    pub fn sizes(self) -> Vec<&'static str> {
        let i = self.info();
        if !self.has_thread() {
            return i.rows.iter().map(|r| r.0).collect();
        }
        let has = |s: &&Size| self.fits(s);
        let threads = crate::sizes::SIZES.iter().filter(has);
        threads.map(|s| s.name).collect()
    }

    /// Whether it is made with the thread `s`.
    fn fits(self, s: &Size) -> bool {
        let i = self.info();
        let series = match s.series {
            Series::Metric => !i.inch,
            Series::MetricFine => !i.inch && !i.fine.is_empty(),
            Series::Unc | Series::Unf => i.inch,
            _ => false,
        };
        series && i.rows.iter().any(|r| r.0 == nominal(s))
    }

    /// Its size for a hole made for the thread size `hole`; a coarse one's where the hole's
    /// fine thread does not matter.
    pub fn size_for(self, hole: &str) -> Option<&'static str> {
        let s = crate::sizes::find(hole)?;
        let i = self.info();
        let n = nominal(s);
        if i.inch != s.series.is_inch() {
            return None;
        }
        if !self.has_thread() {
            return i.rows.iter().find(|r| r.0 == n).map(|r| r.0);
        }
        self.fits(s).then_some(s.name)
    }

    /// The usual lengths (mm).
    pub fn lengths(self) -> &'static [f64] {
        match (self.is_inch(), self.group()) {
            (true, _) => &tables::LENGTHS_INCH,
            (_, Group::Pins) => &tables::LENGTHS_PIN,
            (_, Group::SetScrews) if self.is_flush() => &tables::LENGTHS_SET,
            _ => &tables::LENGTHS,
        }
    }

    /// The shortest usual length of at least `l` (the longest when none is).
    pub fn length_at_least(self, l: f64) -> f64 {
        let all = self.lengths();
        let long = all.iter().copied().find(|&x| x >= l - 1e-9);
        long.unwrap_or(all[all.len() - 1])
    }

    /// How a length is written: in mm, or an inch part's in inches.
    pub fn show_length(self, l: f64) -> String {
        match self.is_inch() {
            true => inches(l),
            false => crate::expr::show(l),
        }
    }
}

/// The diameter a thread size is of, as the sheets call it: "M8" of "M8x1", "1/4" of
/// "1/4-20 UNC".
fn nominal(s: &Size) -> &'static str {
    match s.series {
        Series::Metric => s.name,
        Series::MetricFine => s.name.split('x').next().unwrap_or(s.name),
        Series::Unc | Series::Unf => s.name.split('-').next().unwrap_or(s.name),
        _ => s.name,
    }
}

/// `l` mm in inches: "1 1/2" where it is a whole number of 64ths, else a decimal.
fn inches(l: f64) -> String {
    let v = l / 25.4;
    let parts = (v * 64.0).round();
    if (v * 64.0 - parts).abs() > 1e-6 || parts < 1.0 {
        return format!("{} in", crate::expr::show((v * 1e4).round() / 1e4));
    }
    let (mut n, mut of) = (parts as u64, 64);
    while n.is_multiple_of(2) && of > 1 {
        (n, of) = (n / 2, of / 2);
    }
    match (n / of, n % of) {
        (0, r) => format!("{r}/{of}"),
        (w, 0) => format!("{w}"),
        (w, r) => format!("{w} {r}/{of}"),
    }
}

/// How much of a part is made.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Form {
    /// Its outer sizes alone, without chamfers.
    #[default]
    Simple,
    /// Chamfers, points and flats; the thread as a plain shank.
    Shaped,
    /// Its thread too, as a solid.
    Threaded,
}

impl Form {
    pub const ALL: [Form; 3] = [Form::Simple, Form::Shaped, Form::Threaded];

    pub fn name(self) -> &'static str {
        match self {
            Form::Simple => "Outer sizes only",
            Form::Shaped => "Full shape",
            Form::Threaded => "With its thread",
        }
    }

    fn is_simple(&self) -> bool {
        *self == Form::Simple
    }
}

/// A length of `kind` in `size` long enough for a hole: through a plate (`depth` its thickness,
/// a counterbore's depth less), the plate, a washer, a nut and two threads more (a socket
/// screw: one diameter past the plate); into a tapped hole, the longest usual length its
/// thread takes; else three diameters.
pub fn length_for(
    kind: FastenerKind,
    size: &str,
    hole: &crate::hole::HoleSpec,
    depth: Option<f64>,
) -> f64 {
    use crate::hole::HoleKind;
    use FastenerKind as K;
    let part = Fastener::new(kind, size, 0.0);
    let Some(d) = part.dims() else {
        return kind.length_at_least(0.0);
    };
    let stud = matches!(
        kind,
        K::StudSteel | K::StudIron | K::StudAluminium | K::ThreadedRod
    );
    let sunk = match hole.kind {
        HoleKind::Counterbore if !kind.is_flush() => hole.cbore[1],
        _ => 0.0,
    };
    // a washer and a nut of the same thread, and two threads out of it
    let (nut, washer) = match kind.is_inch() {
        true => (K::InchHexNut, K::InchWasher),
        false => (K::HexNut, K::Washer),
    };
    let under = |k: FastenerKind| {
        let s = d.thread.and_then(|t| k.size_for(t.name));
        s.map_or(0.0, |s| Fastener::new(k, s, 0.0).height())
    };
    match (hole.kind, hole.depth, depth) {
        (HoleKind::Tapped, _, _) if !stud => {
            let all = kind.lengths().iter().rev().copied();
            let mut fits = all.filter(|&l| l <= hole.thread[2] + 1e-9);
            fits.next().unwrap_or(kind.lengths()[0])
        }
        (HoleKind::Tapped, _, _) => kind.length_at_least(3.0 * d.d),
        (_, None, Some(through)) => match kind.group() {
            Group::Pins => kind.length_at_least(through),
            _ if matches!(
                kind,
                K::HexBolt | K::HexBoltShank | K::FlangeBolt | K::InchHexScrew
            ) || stud =>
            {
                let ends = under(washer) + under(nut) + 2.0 * d.pitch();
                kind.length_at_least(through - sunk + ends)
            }
            _ => kind.length_at_least(through - sunk + d.d),
        },
        _ => kind.length_at_least(3.0 * d.d),
    }
}

/// Seat `at` (where a part facing `up` would sit) moved past the standard parts among `bodies`
/// already seated there on the same axis facing the same way: a bolt put in after a washer
/// sits on the washer.
pub fn seat_on(bodies: &[crate::model::Body], at: Vec3, up: Vec3) -> Vec3 {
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

/// Where a part of `kind` in `size` sits in a hole and the way its own z looks there; `depth`
/// is how far the hole's bore reaches, when known.
pub fn seat_in(
    kind: FastenerKind,
    size: &str,
    note: &crate::hole::HoleNote,
    spec: &crate::hole::HoleSpec,
    depth: Option<f64>,
) -> (Vec3, Vec3) {
    use crate::hole::HoleKind;
    let out = note.dir * -1.0;
    if kind.is_flush() {
        // a countersunk head goes down till its cone meets the hole's
        let head = Fastener::new(kind, size, 0.0).dims().map(|d| d.v[0]);
        let down = match (kind, spec.kind, head) {
            (
                FastenerKind::CountersunkScrew | FastenerKind::InchFlatScrew,
                HoleKind::Countersink,
                Some(head),
            ) => (spec.csink[0] - head) / 2.0 / (spec.csink[1] / 2.0).to_radians().tan(),
            _ => 0.0,
        };
        return (note.mouth + note.dir * down.max(0.0), out);
    }
    match kind.group() {
        // a nut at the far side of a plate it goes through
        Group::Nuts => match (spec.depth, depth) {
            (None, Some(t)) => (note.mouth + note.dir * t, note.dir),
            _ => (note.mouth, out),
        },
        Group::Washers => (note.mouth, out),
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

/// A standard part: what it is, its size ("M8", "1/4-20 UNC") and, for a bolt, a screw or a
/// pin, its length: under the head, of a flush screw over all, of a stud what stands out.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Fastener {
    pub kind: FastenerKind,
    pub size: String,
    pub length: f64,
    #[serde(default, skip_serializing_if = "Form::is_simple")]
    pub form: Form,
}

/// The numbers a part is made from (mm).
pub struct Dims {
    /// None for washers and pins.
    pub thread: Option<&'static Size>,
    /// Nominal diameter.
    pub d: f64,
    /// Its row of the tables.
    pub v: [f64; 6],
}

impl Dims {
    pub fn pitch(&self) -> f64 {
        self.thread.map_or(0.0, |t| t.pitch)
    }
}

impl Fastener {
    /// One in its full shape.
    pub fn new(kind: FastenerKind, size: &str, length: f64) -> Fastener {
        Fastener {
            kind,
            size: size.into(),
            length,
            form: Form::Shaped,
        }
    }

    pub fn dims(&self) -> Option<Dims> {
        let i = self.kind.info();
        let unit = if i.inch { 25.4 } else { 1.0 };
        let (thread, of) = match self.kind.has_thread() {
            true => {
                let s = crate::sizes::find(&self.size).filter(|s| self.kind.fits(s))?;
                (Some(s), nominal(s))
            }
            false => (None, self.size.as_str()),
        };
        let row = i.rows.iter().find(|r| r.0 == of)?;
        let mut v = [0.0; 6];
        for (to, from) in v.iter_mut().zip(row.1) {
            *to = from * unit;
        }
        let d = match (thread, self.kind.group()) {
            (Some(t), _) => t.d,
            // (a pin's size is its diameter)
            (None, Group::Pins) => of.parse().ok()?,
            // (a washer's is its screw's)
            (None, _) => {
                let mut all = crate::sizes::SIZES.iter();
                all.find(|s| nominal(s) == of).map_or(v[0], |s| s.d)
            }
        };
        Some(Dims { thread, d, v })
    }

    /// How it is ordered: "ISO 4017 M8x30", "ISO 4032 M8", "ASME B18.2.1 1/4-20 UNC x 1 1/2".
    pub fn name(&self) -> String {
        let i = self.kind.info();
        let is_fine = crate::sizes::find(&self.size).is_some_and(|s| {
            s.series == Series::MetricFine && self.kind.has_thread() && !i.fine.is_empty()
        });
        let standard = if is_fine { i.fine } else { i.standard };
        let l = self.kind.show_length(self.length);
        crate::sizes::in_a_name(&match (self.kind.has_length(), i.inch) {
            (false, _) => format!("{standard} {}", self.size),
            (true, false) => format!("{standard} {}x{l}", self.size),
            (true, true) => format!("{standard} {} x {l}", self.size),
        })
    }

    /// How far it stands above its seating face: a bolt's head, a nut, a washer; nothing of a
    /// part that hangs in its hole.
    pub fn height(&self) -> f64 {
        use FastenerKind as K;
        let Some(Dims { v, .. }) = self.dims() else {
            return 0.0;
        };
        match self.kind {
            k if k.is_flush() => 0.0,
            K::StudSteel | K::StudIron | K::StudAluminium | K::ThreadedRod => 0.0,
            K::SpringPin | K::TaperPin => 0.0,
            K::EyeBolt => v[4],
            K::LockNut | K::CapNut | K::Washer | K::LargeWasher | K::InchWasher => v[2],
            K::SpringWasher => v[2],
            _ => v[1],
        }
    }

    /// How long its thread is from its end.
    fn thread_length(&self, d: &Dims) -> f64 {
        use FastenerKind as K;
        let l = self.length;
        // (a millimetre sheet's plain shank: the thread is this long)
        let metric = match l {
            l if l <= 125.0 => 2.0 * d.d + 6.0,
            l if l <= 200.0 => 2.0 * d.d + 12.0,
            _ => 2.0 * d.d + 25.0,
        };
        let long = match self.kind {
            K::HexBoltShank | K::FlangeBolt => metric,
            K::StudSteel | K::StudIron | K::StudAluminium => metric,
            K::SocketScrew => 2.0 * d.d + 12.0,
            K::CountersunkScrew => 2.0 * d.d + 12.0,
            K::InchHexScrew if l <= 6.0 * 25.4 => 2.0 * d.d + 6.35,
            K::InchHexScrew => 2.0 * d.d + 12.7,
            K::InchSocketScrew | K::InchFlatScrew => d.v[4],
            K::EyeBolt => d.v[5],
            _ => l,
        };
        long.min(l)
    }

    /// The countersunk head's height, from the face down to the shank.
    fn sunk(&self, d: &Dims) -> f64 {
        let half = d.thread.map_or(90.0, |t| t.csink_angle()).to_radians() / 2.0;
        (d.v[0] - d.d) / 2.0 / half.tan()
    }

    /// The bevel at its thread's end: down to the bottom of the thread, at 45 degrees.
    fn point(&self, d: &Dims) -> f64 {
        let long = match self.kind {
            FastenerKind::EyeBolt => d.v[5],
            _ => self.length.max(1e-3),
        };
        (0.6134 * d.pitch()).min(0.4 * long)
    }

    /// A set screw's socket depth and the height of its point.
    fn set_screw(&self, d: &Dims) -> (f64, f64) {
        let (l, [tip, _, short, deep, ..]) = (self.length, d.v);
        // (a cone's point is 90 degrees, 120 in a screw no longer than it is wide; a flat or a
        // cup ends in a 45 degree chamfer)
        let cone = self.kind == FastenerKind::SetScrewCone && l <= d.d;
        let slope = if cone { 30f64.to_radians().tan() } else { 1.0 };
        let rise = (d.d - tip) / 2.0 * slope;
        (deep.min(short.max(0.5 * l)), rise)
    }

    /// The least length it can be made in.
    fn least(&self, d: &Dims) -> f64 {
        use FastenerKind as K;
        // (a cut thread is a turn long at least, and stops a turn and a half short of the head)
        let turns = match self.form {
            Form::Threaded => 2.5 * d.pitch(),
            _ => 0.0,
        };
        let c = self.point(d);
        match self.kind {
            K::CountersunkScrew | K::InchFlatScrew => self.sunk(d) + turns.max(2.0 * c),
            // (a simple one is a head and a rod)
            K::HexBolt | K::HexBoltShank | K::InchHexScrew | K::FlangeBolt => turns,
            K::SocketScrew | K::InchSocketScrew | K::ButtonScrew | K::InchButtonScrew => turns,
            K::StudSteel | K::StudIron | K::StudAluminium => turns,
            K::ThreadedRod => 0.0,
            K::SetScrewFlat | K::SetScrewCone | K::SetScrewCup | K::InchSetScrew => {
                let (socket, rise) = self.set_screw(d);
                (rise + c).max(socket + 0.1 * d.d)
            }
            K::ClevisPin => d.v[4] + d.v[3],
            K::SpringPin => 0.45 * d.d,
            _ => 0.0,
        }
    }

    /// Whether it can be made: its sheet has the size, and it is long enough.
    pub fn fits(&self) -> bool {
        let long = |d: &Dims| !self.kind.has_length() || self.length >= self.least(d).max(1e-3);
        self.dims().is_some_and(|d| long(&d))
    }

    /// Its solid, in its own coordinates.
    pub fn part(&self) -> Option<Part> {
        if !self.fits() {
            return None;
        }
        // (an assembly has the same screw in many places)
        static MADE: Mutex<Option<HashMap<String, Arc<Part>>>> = Mutex::new(None);
        let key = format!(
            "{:?} {} {} {:?}",
            self.kind,
            self.size,
            self.length.to_bits(),
            self.form
        );
        let kept = MADE
            .lock()
            .ok()?
            .as_ref()
            .and_then(|m| m.get(&key).cloned());
        if let Some(p) = kept {
            return Some((*p).clone());
        }
        let d = self.dims()?;
        let part = match self.form {
            Form::Simple => self.simple(&d),
            Form::Shaped | Form::Threaded => self.shaped(&d),
        }?;
        if let Ok(mut m) = MADE.lock() {
            let m = m.get_or_insert_with(HashMap::new);
            if m.len() > 200 {
                m.clear();
            }
            m.insert(key, Arc::new(part.clone()));
        }
        Some(part)
    }

    /// Its outer sizes: a head and a shank, a hexagon with a hole.
    fn simple(&self, d: &Dims) -> Option<Part> {
        use FastenerKind as K;
        let (r, v) = (d.d / 2.0, d.v);
        let l = self.length.max(1e-3);
        match self.kind {
            K::HexBolt | K::HexBoltShank | K::InchHexScrew => {
                // (the shank reaches into the head, so the two overlap)
                union(hex(v[0], 0.0, v[1])?, rod(r, -l, v[1] / 2.0)?)
            }
            K::SocketScrew | K::InchSocketScrew => {
                let head = union(rod(v[0] / 2.0, 0.0, v[1])?, rod(r, -l, v[1] / 2.0)?)?;
                cut(head, hex(v[2], v[1] - v[3], v[1] + 1.0)?)
            }
            K::HexNut | K::ThinNut | K::InchHexNut | K::InchJamNut => {
                let p = six(v[0]).with_circular_hole([0.0; 2], r);
                up_from(&p, 0.0, v[1])
            }
            K::Washer | K::LargeWasher | K::InchWasher => ring(v[0] / 2.0, v[1] / 2.0, v[2]),
            _ => self.shaped(d),
        }
    }

    /// Its full shape, with the thread cut where that is asked for.
    fn shaped(&self, d: &Dims) -> Option<Part> {
        use FastenerKind as K;
        let v = d.v;
        let r = d.d / 2.0;
        let l = match self.kind {
            K::EyeBolt => v[5],
            _ => self.length.max(1e-3),
        };
        let threaded = self.form == Form::Threaded;
        let c = self.point(d);
        let end = |z: f64| [[0.0, z], [r - c, z], [r, z + c]];
        // the thread's groove cut from the end at `z` along `up` (1 or -1)
        let groove = |part: Part, z: f64, up: f64, long: f64| -> Option<Part> {
            if !threaded {
                return Some(part);
            }
            let (from, along) = (Vec3::new(0.0, 0.0, z), Vec3::new(0.0, 0.0, up));
            let x = Vec3::new(1.0, 0.0, 0.0);
            let tool =
                nurbix_brep::thread::thread_tool(from, along, x, r, d.d, d.pitch(), long, true);
            cut(part, tool.ok()?)
        };
        // a screw threaded to its head stops short of it
        let run = |long: f64, room: f64| long.min(room - 1.5 * d.pitch()).max(d.pitch());
        let long = self.thread_length(d);
        match self.kind {
            K::HexBolt | K::HexBoltShank | K::InchHexScrew => {
                let head = bevelled(hex(v[0], 0.0, v[1] + 1.0)?, v[0], None, v[1])?;
                let mut s = end(-l).to_vec();
                s.extend([[r, v[1] / 2.0], [0.0, v[1] / 2.0]]);
                let part = union(head, turned(&s).ok()?)?;
                groove(part, -l, 1.0, run(long, l))
            }
            K::FlangeBolt => {
                let [s, k, dc, edge, ..] = v;
                let head = bevelled(hex(s, edge / 2.0, k + 1.0)?, s, None, k)?;
                let mut p = end(-l).to_vec();
                p.push([r, 0.0]);
                p.extend(flange(s, dc, edge));
                let part = union(head, turned(&p).ok()?)?;
                groove(part, -l, 1.0, run(long, l))
            }
            K::SocketScrew | K::InchSocketScrew => {
                let [dk, k, s, t, ..] = v;
                let e = d.d / 10.0;
                let mut p = end(-l).to_vec();
                p.extend([[r, 0.0], [dk / 2.0, 0.0], [dk / 2.0, k - e]]);
                p.extend([[dk / 2.0 - e, k], [0.0, k]]);
                let part = cut(turned(&p).ok()?, hex(s, k - t, k + 1.0)?)?;
                groove(part, -l, 1.0, run(long, l))
            }
            K::CountersunkScrew | K::InchFlatScrew => {
                let [sharp, dk, s, t, ..] = v;
                let k = self.sunk(d);
                let land = k * (sharp - dk) / (sharp - d.d);
                let mut p = end(-l).to_vec();
                p.extend([[r, -k], [dk / 2.0, -land], [dk / 2.0, 0.0], [0.0, 0.0]]);
                let part = cut(turned(&p).ok()?, hex(s, -t, 1.0)?)?;
                groove(part, -l, 1.0, run(long, l - k))
            }
            K::ButtonScrew | K::InchButtonScrew => {
                let [dk, k, s, t, ..] = v;
                let mut p = end(-l).to_vec();
                p.extend([[r, 0.0], [dk / 2.0, 0.0]]);
                let dome = Seg2::Arc {
                    center: [0.0, k - big(dk / 2.0, k)],
                    r: big(dk / 2.0, k),
                    a0: (big(dk / 2.0, k) - k).atan2(dk / 2.0),
                    a1: FRAC_PI_2,
                };
                let part = cut(domed(&p, dome)?, hex(s, k - t, k + 1.0)?)?;
                groove(part, -l, 1.0, run(long, l))
            }
            K::EyeBolt => {
                let [d2, e, d3, d4, h, thread] = v;
                let tube = (d3 - d4) / 4.0;
                let mut p = end(-thread).to_vec();
                p.extend([[r, 0.0], [d2 / 2.0, 0.0], [d2 / 2.0, 0.4 * e]]);
                p.extend([[0.35 * d2, e], [0.0, e]]);
                let turn = Vec3::new(1.0, 0.0, 0.0);
                let eye = nurbix_brep::primitives::torus_part((d3 + d4) / 4.0, tube)
                    .transformed(&nurbix_brep::Xform::rotation_about(turn, FRAC_PI_2))
                    .transformed(&nurbix_brep::Xform::translation(Vec3::new(
                        0.0,
                        0.0,
                        h - d3 / 2.0,
                    )));
                let part = union(turned(&p).ok()?, eye)?;
                groove(part, -thread, 1.0, run(thread, thread))
            }
            K::SetScrewFlat | K::SetScrewCone | K::SetScrewCup | K::InchSetScrew => {
                let [tip, s, ..] = v;
                let (q, (t, rise)) = (tip / 2.0, self.set_screw(d));
                let cup = matches!(self.kind, K::SetScrewCup | K::InchSetScrew);
                let hollow = if cup {
                    q / 60f64.to_radians().tan()
                } else {
                    0.0
                };
                let p = [
                    [0.0, hollow - l],
                    [q, -l],
                    [r, rise - l],
                    [r, -c],
                    [r - c, 0.0],
                    [0.0, 0.0],
                ];
                let part = cut(turned(&p).ok()?, hex(s, -t, 1.0)?)?;
                groove(part, -l, 1.0, l + d.pitch())
            }
            K::StudSteel | K::StudIron | K::StudAluminium => {
                let b1 = v[0];
                let mut p = end(-b1).to_vec();
                p.extend([[r, l - c], [r - c, l], [0.0, l]]);
                let part = groove(turned(&p).ok()?, -b1, 1.0, run(b1, b1 + d.pitch()))?;
                groove(part, l, -1.0, run(long, l))
            }
            K::ThreadedRod => {
                let mut p = end(-l).to_vec();
                p.extend([[r, -c], [r - c, 0.0], [0.0, 0.0]]);
                groove(turned(&p).ok()?, -l, 1.0, l + d.pitch())
            }
            K::HexNut | K::ThinNut | K::InchHexNut | K::InchJamNut => {
                let [s, m, ..] = v;
                let body = bevelled(hex(s, -1.0, m + 1.0)?, s, Some(0.0), m)?;
                self.bored(body, d, m)
            }
            K::LockNut => {
                let [s, m, h, ..] = v;
                let collar = 0.44 * s;
                let round = 0.2 * (h - m);
                let body = bevelled(hex(s, -1.0, m + 1.0)?, s, Some(0.0), m)?;
                let top = turned(&[
                    [0.0, m / 2.0],
                    [collar, m / 2.0],
                    [collar, h - round],
                    [collar - round, h],
                    [0.0, h],
                ]);
                self.bored(union(body, top.ok()?)?, d, h)
            }
            K::FlangeNut => {
                let [s, m, dc, edge, ..] = v;
                let body = bevelled(hex(s, edge / 2.0, m + 1.0)?, s, None, m)?;
                let mut p = vec![[0.0, 0.0]];
                p.extend(flange(s, dc, edge));
                self.bored(union(body, turned(&p).ok()?)?, d, m)
            }
            K::CapNut => {
                let [s, m, h, dk, t, ..] = v;
                let hole = self.hole_radius(d);
                let wide = self.countersink(d);
                let slope = 30f64.to_radians().tan();
                let (flat, corner) = (0.475 * s, 0.6 * s);
                let p = [
                    [0.0, t + hole * slope],
                    [hole, t],
                    [hole, wide - hole],
                    [wide, 0.0],
                    [flat, 0.0],
                    [corner, (corner - flat) * slope],
                    [corner, m],
                    [dk / 2.0, m],
                    [dk / 2.0, h - dk / 2.0],
                ];
                let dome = Seg2::Arc {
                    center: [0.0, h - dk / 2.0],
                    r: dk / 2.0,
                    a0: 0.0,
                    a1: FRAC_PI_2,
                };
                let body = both(domed(&p, dome)?, hex(s, -1.0, h + 1.0)?)?;
                self.tapped(body, d, t)
            }
            K::Washer | K::LargeWasher | K::InchWasher => ring(v[0] / 2.0, v[1] / 2.0, v[2]),
            K::SpringWasher => {
                let [d2, b, s, ..] = v;
                let whole = ring(d2 / 2.0 - b, d2 / 2.0, s)?;
                // the slit slants, as the coil's ends do
                let (gap, lean) = (0.3 * s, 0.36);
                let at = |y: f64, z: f64| [y + lean * (z - s / 2.0), z];
                let slit = Profile {
                    outer: polygon(&[
                        at(-gap / 2.0, -1.0),
                        at(gap / 2.0, -1.0),
                        at(gap / 2.0, s + 1.0),
                        at(-gap / 2.0, s + 1.0),
                    ]),
                    holes: Vec::new(),
                };
                cut(whole, along_x(&slit, 0.25 * d2, d2)?)
            }
            K::ClevisPin => {
                let [dk, k, e, d1, le, ..] = v;
                let pin = turned(&[
                    [0.0, -l],
                    [r - 0.4 * e, -l],
                    [r, e - l],
                    [r, 0.0],
                    [dk / 2.0, 0.0],
                    [dk / 2.0, 0.8 * k],
                    [dk / 2.0 - 0.2 * k, k],
                    [0.0, k],
                ]);
                let hole = Profile::circle([0.0, le - l], d1 / 2.0);
                cut(pin.ok()?, along_x(&hole, -d.d, 2.0 * d.d)?)
            }
            K::SpringPin => {
                let [wall, slot, ..] = v;
                let e = 0.15 * d.d;
                let tube = turned(&[
                    [r - wall, -l],
                    [r - 0.4 * wall, -l],
                    [r, e - l],
                    [r, -e],
                    [r - 0.4 * wall, 0.0],
                    [r - wall, 0.0],
                ]);
                let slot = Profile {
                    outer: polygon(&[
                        [-slot / 2.0, -l - 1.0],
                        [slot / 2.0, -l - 1.0],
                        [slot / 2.0, 1.0],
                        [-slot / 2.0, 1.0],
                    ]),
                    holes: Vec::new(),
                };
                cut(tube.ok()?, along_x(&slot, 0.0, d.d)?)
            }
            K::TaperPin => {
                let e = (0.08 * d.d).min(0.2 * l);
                let at = |z: f64| r + (z + l) / 100.0;
                turned(&[
                    [0.0, -l],
                    [r - e, -l],
                    [at(e - l), e - l],
                    [at(-e), -e],
                    [at(-e) - e, 0.0],
                    [0.0, 0.0],
                ])
                .ok()
            }
        }
    }

    /// The radius of a nut's hole: the thread's outside, or its tap hole where it is cut.
    fn hole_radius(&self, d: &Dims) -> f64 {
        match self.form {
            Form::Threaded => d.d / 2.0 - 0.541266 * d.pitch(),
            _ => d.d / 2.0,
        }
    }

    /// How far a nut's countersink reaches.
    fn countersink(&self, d: &Dims) -> f64 {
        0.54 * d.d
    }

    /// A nut's hole through `body`, `h` high, countersunk at both ends, and its thread.
    fn bored(&self, body: Part, d: &Dims, h: f64) -> Option<Part> {
        let (r, wide) = (self.hole_radius(d), self.countersink(d));
        let out = wide - r;
        let tool = turned(&[
            [0.0, -1.0],
            [wide + 1.0, -1.0],
            [r, out],
            [r, h - out],
            [wide + 1.0, h + 1.0],
            [0.0, h + 1.0],
        ]);
        self.tapped(cut(body, tool.ok()?)?, d, h + d.pitch())
    }

    /// The thread cut into a nut from z = 0, `long` deep.
    fn tapped(&self, body: Part, d: &Dims, long: f64) -> Option<Part> {
        if self.form != Form::Threaded {
            return Some(body);
        }
        let (up, x) = (Vec3::new(0.0, 0.0, 1.0), Vec3::new(1.0, 0.0, 0.0));
        let r = self.hole_radius(d);
        let tool =
            nurbix_brep::thread::thread_tool(Vec3::ZERO, up, x, r, d.d, d.pitch(), long, false);
        cut(body, tool.ok()?)
    }
}

/// The section of a flange of diameter `dc` under a hexagon `s` wide: from its lower edge over
/// its cone to the axis.
fn flange(s: f64, dc: f64, edge: f64) -> [[f64; 2]; 4] {
    let r = 0.4 * s;
    let up = edge + (dc / 2.0 - r) * 25f64.to_radians().tan();
    [[dc / 2.0, 0.0], [dc / 2.0, edge], [r, up], [0.0, up]]
}

/// The radius of the sphere through a circle of radius `r` and a point `k` above its middle.
fn big(r: f64, k: f64) -> f64 {
    (r * r + k * k) / (2.0 * k)
}

fn polygon(p: &[[f64; 2]]) -> Loop2 {
    let n = p.len();
    let segs = (0..n)
        .map(|i| Seg2::Line {
            a: p[i],
            b: p[(i + 1) % n],
        })
        .collect();
    Loop2 { segs }
}

/// The solid of the open section `p` closed by `dome` up to the axis.
fn domed(p: &[[f64; 2]], dome: Seg2) -> Option<Part> {
    let mut outer = polygon(p);
    outer.segs.pop();
    outer.segs.push(dome);
    outer.segs.push(Seg2::Line {
        a: dome.end(),
        b: p[0],
    });
    let holes = Vec::new();
    turned_of(Profile { outer, holes }).ok()
}

/// The prism of a profile in the yz plane from `x0` on, `long`.
fn along_x(p: &Profile, x0: f64, long: f64) -> Option<Part> {
    let plane = Frame {
        o: Vec3::new(x0, 0.0, 0.0),
        x: Vec3::new(0.0, 1.0, 0.0),
        y: Vec3::new(0.0, 0.0, 1.0),
        z: Vec3::new(1.0, 0.0, 0.0),
    };
    extrude(p, &plane, long).ok()
}

/// The hexagon `s` across its flats, two of them parallel to x.
fn six(s: f64) -> Profile {
    let rr = s / 3f64.sqrt();
    let p: Vec<[f64; 2]> = (0..6)
        .map(|i| {
            let t = FRAC_PI_3 * i as f64;
            [rr * t.cos(), rr * t.sin()]
        })
        .collect();
    let holes = Vec::new();
    let outer = polygon(&p);
    Profile { outer, holes }
}

fn hex(s: f64, z0: f64, z1: f64) -> Option<Part> {
    up_from(&six(s), z0, z1)
}

fn rod(r: f64, z0: f64, z1: f64) -> Option<Part> {
    up_from(&Profile::circle([0.0; 2], r), z0, z1)
}

fn ring(inner: f64, outer: f64, h: f64) -> Option<Part> {
    let p = Profile::circle([0.0; 2], outer).with_circular_hole([0.0; 2], inner);
    up_from(&p, 0.0, h)
}

fn up_from(p: &Profile, z0: f64, z1: f64) -> Option<Part> {
    let plane = Frame {
        o: Vec3::new(0.0, 0.0, z0),
        ..Frame::world()
    };
    extrude(p, &plane, z1 - z0).ok()
}

/// A hexagon's corners taken off by the 30 degree cone about the axis, at its top (`top`) and,
/// where it is given, at its bottom; it must reach past both.
fn bevelled(hexagon: Part, s: f64, bottom: Option<f64>, top: f64) -> Option<Part> {
    let (flat, corner) = (0.475 * s, 0.6 * s);
    let fall = (corner - flat) * 30f64.to_radians().tan();
    let mut p = match bottom {
        Some(z) => vec![[0.0, z], [flat, z], [corner, z + fall]],
        None => vec![[0.0, -top], [corner, -top]],
    };
    p.extend([[corner, top - fall], [flat, top], [0.0, top]]);
    both(hexagon, turned(&p).ok()?)
}

fn union(a: Part, b: Part) -> Option<Part> {
    nurbix_brep::boolean(&a, &b, BoolOp::Union).ok()
}

fn cut(a: Part, b: Part) -> Option<Part> {
    nurbix_brep::boolean(&a, &b, BoolOp::Subtract).ok()
}

fn both(a: Part, b: Part) -> Option<Part> {
    nurbix_brep::boolean(&a, &b, BoolOp::Intersect).ok()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{build, Geometry};
    use std::f64::consts::PI;
    use FastenerKind as K;

    fn of(kind: FastenerKind, size: &str, length: f64, form: Form) -> Fastener {
        Fastener {
            form,
            ..Fastener::new(kind, size, length)
        }
    }

    fn exact(f: &Fastener) -> f64 {
        let p = f.part().unwrap_or_else(|| panic!("{}", f.name()));
        solid(&p).1
    }

    /// Its triangles and its exact volume.
    fn solid(p: &Part) -> (nurbix_mesh::TriMesh, f64) {
        let params = nurbix_brep::TessParams::for_part(p);
        let (m, tags, rep) = nurbix_brep::tess::tessellate_part_tagged(p, &params);
        assert_eq!(rep.failed_faces, 0, "{:?}", rep.failures);
        let v = nurbix_brep::mass_props(p, &m, &tags).volume;
        (m, v)
    }

    fn hex_area(s: f64) -> f64 {
        3f64.sqrt() / 2.0 * s * s
    }

    #[test]
    fn plain_parts_have_their_outer_sizes() {
        let bolt = of(K::HexBolt, "M8", 30.0, Form::Simple);
        assert_eq!(bolt.name(), "ISO 4017 M8x30");
        let near = |f: Fastener, want: f64| {
            let v = exact(&f);
            assert!((v / want - 1.0).abs() < 1e-5, "{}: {v} {want}", f.name());
        };
        near(bolt, hex_area(13.0) * 5.3 + PI * 16.0 * 30.0);
        near(
            of(K::SocketScrew, "M8", 30.0, Form::Simple),
            PI * 6.5 * 6.5 * 8.0 + PI * 16.0 * 30.0 - hex_area(6.0) * 4.0,
        );
        let nut = of(K::HexNut, "M8", 0.0, Form::Simple);
        assert_eq!(nut.name(), "ISO 4032 M8");
        near(nut, (hex_area(13.0) - PI * 16.0) * 6.8);
        near(
            of(K::Washer, "M8", 0.0, Form::Simple),
            PI * (64.0 - 4.2 * 4.2) * 1.6,
        );
    }

    #[test]
    fn the_kinds_are_listed_in_order_with_names_of_their_own() {
        for (i, k) in KINDS.iter().enumerate() {
            assert_eq!(k.kind as usize, i, "{}", k.id);
            assert_eq!(FastenerKind::from_id(k.id), Some(k.kind));
            assert!(!k.kind.sizes().is_empty(), "{}", k.id);
            // every line of its table is a size of it
            let has = |r: &tables::Row| {
                let sizes = k.kind.sizes().into_iter();
                let mut all = sizes.filter_map(crate::sizes::find).map(nominal);
                !k.kind.has_thread() || all.any(|n| n == r.0)
            };
            let missing: Vec<_> = k.rows.iter().filter(|r| !has(r)).map(|r| r.0).collect();
            assert!(missing.is_empty(), "{}: {missing:?}", k.id);
            let other = k.kind.in_system(!k.inch);
            assert_eq!(other.is_inch(), !k.inch, "{}", k.id);
        }
        let names = [
            of(K::HexBolt, "M8x1", 30.0, Form::Shaped).name(),
            of(K::HexNut, "M8x1", 0.0, Form::Shaped).name(),
            of(K::InchHexScrew, "1/4-20 UNC", 38.1, Form::Shaped).name(),
            of(K::InchSocketScrew, "#10-32 UNF", 19.05, Form::Shaped).name(),
            of(K::InchWasher, "1/4", 0.0, Form::Shaped).name(),
            of(K::ClevisPin, "8", 40.0, Form::Shaped).name(),
        ];
        assert_eq!(
            names,
            [
                "ISO 8676 M8x1x30",
                "ISO 8673 M8x1",
                "ASME B18.2.1 1⁄4-20 UNC x 1 1⁄2",
                "ASME B18.3 SHCS #10-32 UNF x 3⁄4",
                "ASME B18.21.1 type A 1⁄4",
                "ISO 2341 B 8x40",
            ]
        );
        assert_eq!(inches(10.0), "0.3937 in");
        assert_eq!(K::HexBolt.length_at_least(27.0), 30.0);
        assert_eq!(K::HexBolt.length_at_least(500.0), 200.0);
    }

    /// The solid is closed, stands as high as it says and as deep as it is long.
    fn sound(f: &Fastener) {
        let p = f.part().unwrap_or_else(|| panic!("{}", f.name()));
        let d = f.dims().unwrap();
        let (mut m, v) = solid(&p);
        let (lo, hi) = m.bounds().unwrap();
        m.weld(1e-7 * (hi - lo).length());
        assert!(m.is_watertight(), "{} {:?}", f.name(), f.form);
        assert!(
            (m.signed_volume() / v - 1.0).abs() < 0.02,
            "{}: {} {v}",
            f.name(),
            m.signed_volume()
        );
        let stud = matches!(f.kind, K::StudSteel | K::StudIron | K::StudAluminium);
        let (up, down) = match f.kind {
            _ if stud => (f.length, d.v[0]),
            K::EyeBolt => (d.v[4], d.v[5]),
            _ if f.kind.has_length() => (f.height(), f.length),
            _ => (f.height(), 0.0),
        };
        // (a button's top is cut away by its socket, a dome is seen in chords)
        let tol = if f.kind.group() == Group::Screws || f.kind == K::CapNut {
            0.12 * d.d
        } else {
            1e-6
        };
        assert!((hi.z - up).abs() < tol, "{}: {} {up}", f.name(), hi.z);
        // (nor has a cup point its middle)
        assert!((lo.z + down).abs() < 1e-6, "{}: {} {down}", f.name(), lo.z);
    }

    fn sample(kind: FastenerKind, size: &str, form: Form) -> Fastener {
        let d = Fastener::new(kind, size, 1.0).dims().unwrap().d;
        let l = kind.length_at_least(if kind.is_flush() { 2.5 } else { 4.0 } * d);
        of(kind, size, l, form)
    }

    /// A size in the lengths of the sheet that fit it and in one between two of them (with the
    /// thread cut in the shortest of them, where it comes near the head).
    fn lengths(kind: FastenerKind, size: &str, form: Form) -> Vec<Fastener> {
        let wide = Fastener::new(kind, size, 1.0).dims().unwrap().d;
        let sheet = kind.lengths().iter().filter(|l| **l <= 12.0 * wide);
        let all = sheet.flat_map(|l| [*l, 1.07 * l]);
        all.map(|l| of(kind, size, l, form))
            .filter(Fastener::fits)
            .take(if form == Form::Threaded {
                3
            } else {
                usize::MAX
            })
            .collect()
    }

    #[test]
    fn a_part_too_short_for_its_shape_is_told_from_its_sizes() {
        for (kind, form, size, short, long) in [
            // (the head is 4.96 high, the bevel 0.77 and two and a half turns 3.13)
            (K::CountersunkScrew, Form::Shaped, "M8", 6.4, 6.6),
            (K::CountersunkScrew, Form::Threaded, "M8", 8.0, 8.2),
            (K::HexBolt, Form::Threaded, "M8", 3.0, 3.2),
            (K::SetScrewCone, Form::Shaped, "M8", 2.5, 8.0),
            (K::ClevisPin, Form::Shaped, "8", 5.0, 16.0),
            (K::SpringPin, Form::Shaped, "8", 3.5, 4.0),
        ] {
            let least = of(kind, size, long, form);
            assert!(!of(kind, size, short, form).fits(), "{kind:?} {short}");
            assert!(least.fits(), "{kind:?} {long}");
            sound(&least);
        }
        assert!(!of(K::HexBolt, "M99", 20.0, Form::Shaped).fits());
    }

    #[test]
    fn every_kind_is_a_closed_solid_in_its_least_and_its_greatest_size() {
        for kind in FastenerKind::all() {
            let sizes = kind.sizes();
            for size in [sizes[0], sizes[sizes.len() / 2], sizes[sizes.len() - 1]] {
                sound(&sample(kind, size, Form::Shaped));
            }
        }
    }

    #[test]
    fn a_thread_is_cut_from_a_bolt_and_its_nut() {
        for (kind, size, long) in [
            (K::HexBolt, "M8", 16.0),
            (K::InchSocketScrew, "1/4-20 UNC", 12.7),
        ] {
            let plain = of(kind, size, long, Form::Shaped);
            let cut = of(kind, size, long, Form::Threaded);
            sound(&cut);
            let d = plain.dims().unwrap();
            let gone = exact(&plain) - exact(&cut);
            // the groove's section, 0.32 of the pitch squared, half the pitch below the
            // surface, from the bevel at the end to a turn and a half short of the head
            let p = d.pitch();
            let ring = PI * (d.d - 0.47 * p) * 0.32 * p * (long - 1.5 * p - plain.point(&d));
            assert!((0.9..1.1).contains(&(gone / ring)), "{gone} {ring}");
        }
        let nut = of(K::HexNut, "M8", 0.0, Form::Threaded);
        let bored = of(K::HexNut, "M8", 0.0, Form::Shaped);
        sound(&nut);
        assert!(exact(&nut) > exact(&bored));
    }

    /// All of them (NURBIX_FORM: one form, NURBIX_KIND: one kind, NURBIX_LENGTHS: in every
    /// length), for a change in the tables or the shapes; in release, and told as it goes.
    #[test]
    #[ignore]
    fn every_size_of_every_kind_in_every_form() {
        let only = |key: &str, name: &str| std::env::var(key).is_ok_and(|v| v != name);
        let mut all = Vec::new();
        for kind in FastenerKind::all().filter(|k| !only("NURBIX_KIND", k.id())) {
            for form in Form::ALL {
                let skip = form == Form::Threaded && !kind.has_thread();
                if skip || only("NURBIX_FORM", &format!("{form:?}")) {
                    continue;
                }
                let sizes = kind.sizes().into_iter();
                match std::env::var_os("NURBIX_LENGTHS") {
                    Some(_) => all.extend(sizes.flat_map(|s| lengths(kind, s, form))),
                    None => all.extend(sizes.map(|s| sample(kind, s, form))),
                }
            }
        }
        let next = std::sync::atomic::AtomicUsize::new(0);
        let bad = Mutex::new(Vec::new());
        std::thread::scope(|s| {
            for _ in 0..8 {
                s.spawn(|| loop {
                    let i = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                    let Some(f) = all.get(i) else {
                        break;
                    };
                    let start = std::time::Instant::now();
                    let ok = std::panic::catch_unwind(|| sound(f)).is_ok();
                    let took = start.elapsed().as_secs_f64();
                    println!("{} {:?} {took:.2} s {ok}", f.name(), f.form);
                    if !ok {
                        bad.lock().unwrap().push(f.name());
                    }
                });
            }
        });
        let bad = bad.into_inner().unwrap();
        assert!(bad.is_empty(), "{} of {}: {bad:#?}", bad.len(), all.len());
    }

    #[test]
    fn lengths_suit_their_holes_and_parts_stack() {
        use crate::hole::{Fit, HoleKind, HoleSpec};
        let hole = |kind, size: &str, depth| {
            let k = crate::sizes::index(size).unwrap();
            HoleSpec::standard(kind, k, Fit::Normal, depth, 100.0)
        };
        // through a 10 thick plate: 10 + washer 1.6 + nut 5.2 + 2 threads → 20
        let m6 = hole(HoleKind::Simple, "M6", None);
        assert_eq!(length_for(K::HexBolt, "M6", &m6, Some(10.0)), 20.0);
        // a socket screw in a counterbore through 20: 20 − 8.6 + 8 → 20
        let cb = hole(HoleKind::Counterbore, "M8", None);
        assert_eq!(length_for(K::SocketScrew, "M8", &cb, Some(20.0)), 20.0);
        // into a tapped hole threaded 14 deep: 12
        let t = hole(HoleKind::Tapped, "M8", Some(14.0));
        assert_eq!(length_for(K::SocketScrew, "M8", &t, None), 12.0);
        // through half an inch: with a washer, a nut and two threads, an inch
        let quarter = hole(HoleKind::Simple, "1/4-20 UNC", None);
        assert_eq!(K::InchHexScrew.size_for(&quarter.size), Some("1/4-20 UNC"));
        assert_eq!(K::InchWasher.size_for(&quarter.size), Some("1/4"));
        assert_eq!(K::HexBolt.size_for(&quarter.size), None);
        let l = length_for(K::InchHexScrew, "1/4-20 UNC", &quarter, Some(12.7));
        assert!((l - 25.4).abs() < 1e-9, "{l}");
        // a countersunk head goes down to the hole's cone
        let sunk = hole(HoleKind::Countersink, "M8", None);
        let note = crate::hole::HoleNote {
            mouth: Vec3::ZERO,
            dir: Vec3::new(0.0, 0.0, -1.0),
            bore: 4.5,
            callout: String::new(),
            thread: None,
        };
        let (at, up) = seat_in(K::CountersunkScrew, "M8", &note, &sunk, None);
        assert!((at.z + 0.24).abs() < 1e-9 && up.z == 1.0, "{at:?}");
        // a washer on the face; a bolt seated there after it stands on it
        let washer = crate::model::Body {
            id: 1,
            name: "w".into(),
            geom: Geometry::Fastener(Fastener::new(K::Washer, "M6", 0.0)),
            xf: nurbix_brep::Xform::IDENTITY,
            rot: [0.0; 3],
            pos: [5.0, 5.0, 10.0],
            color: [0.5; 3],
            card: Default::default(),
            density: 1.0,
            mates: Vec::new(),
            visible: true,
            rev: 0,
            tail: Default::default(),
            used: false,
            callouts: Vec::new(),
            looks: Default::default(),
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
        assert!(build(&washer.geom).volume > 0.0);
    }
}
