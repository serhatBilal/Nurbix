//! Native project file (`.nbx`): JSON with parametric definitions; B-Rep solids are embedded as STEP.

use crate::assembly::{Assembly, Comp, Def, Joint, Member, Model, Piece, Place, Poses, State};
use crate::card::Card;
use crate::derived::Carried;
use crate::law::Law;
use crate::model::{Body, Coupling, Follow, Geometry, Mate, MateKind, Operand, Tie};
use crate::sketch::{SketchData, SketchOp, SketchPlane};
use nurbix_brep::continuity::Continuity;
use nurbix_brep::ProfileAxis;
use nurbix_brep::Xform;
use nurbix_mesh::csg::BoolOp;
use nurbix_mesh::TriMesh;
use nurbix_nurbs::Vec3;
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};
use std::sync::Arc;

/// The newest file version read. Files are written in the oldest that can hold them: only
/// components need version 2.
const VERSION: u32 = 2;

/// Whether neither end is set.
fn no_end(v: &[bool; 2]) -> bool {
    *v == [false; 2]
}

#[derive(Serialize, Deserialize)]
struct XformDto {
    r: [[f64; 3]; 3],
    t: [f64; 3],
    s: f64,
}

#[derive(Serialize, Deserialize)]
enum PlaneDto {
    Xy,
    Xz,
    Yz,
    Custom {
        origin: [f64; 3],
        normal: [f64; 3],
        x: [f64; 3],
    },
}

/// A face: its number, its middle and its name (hashed).
#[derive(Serialize, Deserialize, Clone, Copy)]
pub(crate) struct FaceDto {
    index: usize,
    at: [f64; 3],
    #[serde(default, skip_serializing_if = "Option::is_none")]
    name: Option<u64>,
}

/// A body's filling (see `crate::infill::Infill`).
#[derive(Serialize, Deserialize)]
struct LatticeDto {
    cell: String,
    size: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    stretch: Option<[f64; 3]>,
    thick: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    grows: Option<(usize, bool, f64)>,
    #[serde(default, skip_serializing_if = "is_zero_f")]
    round: f64,
    #[serde(default, skip_serializing_if = "is_zero_f")]
    skin: f64,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    open: Vec<FaceDto>,
}

fn lattice_to(l: &crate::infill::Infill) -> LatticeDto {
    LatticeDto {
        cell: l.cell.name().into(),
        size: l.size,
        stretch: (l.stretch != [1.0; 3]).then_some(l.stretch),
        thick: l.thick,
        grows: l.grows,
        round: l.round,
        skin: l.skin,
        open: l.open.iter().map(face_to).collect(),
    }
}

fn lattice_from(l: LatticeDto) -> Result<crate::infill::Infill, String> {
    Ok(crate::infill::Infill {
        cell: nurbix_mesh::lattice::Cell::named(&l.cell)?,
        size: l.size,
        stretch: l.stretch.unwrap_or([1.0; 3]),
        thick: l.thick,
        grows: l.grows,
        round: l.round,
        skin: l.skin,
        open: l.open.into_iter().map(face_from).collect(),
    })
}

/// A flat face something lies on (see `crate::place::Face`).
#[derive(Serialize, Deserialize)]
struct LainDto {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    body: Option<u64>,
    face: FaceDto,
    origin: [f64; 3],
    normal: [f64; 3],
    at: XformDto,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    to: Option<XformDto>,
}

/// What a sketch lies on (see `crate::place::Base`; a handful of them in a project).
#[allow(clippy::large_enum_variant)]
#[derive(Serialize, Deserialize)]
enum BaseDto {
    Face(LainDto),
    Plane(u64, [[f64; 3]; 3]),
}

// (a handful of them in a project)
#[allow(clippy::large_enum_variant)]
#[derive(Serialize, Deserialize)]
enum PlaneOfDto {
    Main(usize),
    Face(LainDto, [[f64; 3]; 3]),
    Ref(u64),
}

#[derive(Serialize, Deserialize)]
enum LineOfDto {
    Main(usize),
    Edge(Option<u64>, EdgeDto, [[f64; 3]; 2]),
    Round(Option<u64>, FaceDto, [[f64; 3]; 2]),
    Ref(u64),
}

/// What a reference is made from (see `crate::place::Recipe`); numbers with their expression.
#[derive(Serialize, Deserialize)]
enum RecipeDto {
    Offset(PlaneOfDto, f64, String),
    Turned(PlaneOfDto, LineOfDto, f64, String),
    Axis(LineOfDto),
}

fn lain_to(f: &crate::place::Face, live: &Live) -> LainDto {
    LainDto {
        body: f.body.filter(|id| live.contains(id)),
        face: face_to(&f.on.face),
        origin: f.on.origin,
        normal: f.on.normal,
        at: xf_to(&f.at),
        to: (!f.to.is_identity()).then(|| xf_to(&f.to)),
    }
}

fn lain_from(f: LainDto) -> crate::place::Face {
    crate::place::Face {
        body: f.body,
        on: crate::seat::On {
            face: face_from(f.face),
            origin: f.origin,
            normal: f.normal,
        },
        at: xf_from(&f.at),
        to: f.to.map_or(Xform::IDENTITY, |x| xf_from(&x)),
    }
}

fn recipe_to(r: &crate::place::Recipe, live: &Live) -> RecipeDto {
    use crate::place::{LineOf, PlaneOf, Recipe};
    let plane = |p: &PlaneOf| match p {
        PlaneOf::Main(k) => PlaneOfDto::Main(*k),
        PlaneOf::Face(f, p) => PlaneOfDto::Face(lain_to(f, live), *p),
        PlaneOf::Ref(id) => PlaneOfDto::Ref(*id),
    };
    let line = |l: &LineOf| match l {
        LineOf::Main(k) => LineOfDto::Main(*k),
        LineOf::Edge { body, edge, was } => {
            LineOfDto::Edge(body.filter(|id| live.contains(id)), edge_to(edge), *was)
        }
        LineOf::Round { body, face, was } => {
            LineOfDto::Round(body.filter(|id| live.contains(id)), face_to(face), *was)
        }
        LineOf::Ref(id) => LineOfDto::Ref(*id),
    };
    match r {
        Recipe::Offset(p, s) => RecipeDto::Offset(plane(p), s.value, s.expr.clone()),
        Recipe::Turned(p, l, s) => RecipeDto::Turned(plane(p), line(l), s.value, s.expr.clone()),
        Recipe::Axis(l) => RecipeDto::Axis(line(l)),
    }
}

fn recipe_from(r: RecipeDto) -> crate::place::Recipe {
    use crate::place::{LineOf, PlaneOf, Recipe, Size};
    let plane = |p| match p {
        PlaneOfDto::Main(k) => PlaneOf::Main(k),
        PlaneOfDto::Face(f, p) => PlaneOf::Face(lain_from(f), p),
        PlaneOfDto::Ref(id) => PlaneOf::Ref(id),
    };
    let line = |l| match l {
        LineOfDto::Main(k) => LineOf::Main(k),
        LineOfDto::Edge(body, edge, was) => LineOf::Edge {
            body,
            edge: edge_from(edge),
            was,
        },
        LineOfDto::Round(body, face, was) => LineOf::Round {
            body,
            face: face_from(face),
            was,
        },
        LineOfDto::Ref(id) => LineOf::Ref(id),
    };
    match r {
        RecipeDto::Offset(p, value, expr) => Recipe::Offset(plane(p), Size { value, expr }),
        RecipeDto::Turned(p, l, value, expr) => {
            Recipe::Turned(plane(p), line(l), Size { value, expr })
        }
        RecipeDto::Axis(l) => Recipe::Axis(line(l)),
    }
}

/// Where an extrusion ends (see `crate::seat::End`).
#[derive(Serialize, Deserialize, Default)]
enum EndDto {
    #[default]
    Blind,
    Symmetric,
    Through,
    UpTo(FaceDto),
}

impl EndDto {
    fn is_blind(&self) -> bool {
        matches!(self, EndDto::Blind)
    }
}

pub(crate) fn face_to(f: &crate::model::FaceRef) -> FaceDto {
    FaceDto {
        index: f.index,
        at: f.at,
        name: f.name,
    }
}

pub(crate) fn face_from(f: FaceDto) -> crate::model::FaceRef {
    crate::model::FaceRef {
        index: f.index,
        at: f.at,
        name: f.name,
    }
}

/// [`crate::model::Bevel`].
#[derive(Serialize, Deserialize, Clone, Copy)]
struct BevelDto {
    second: f64,
    /// `second` is an angle in degrees, not a width.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    angle: bool,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    swap: bool,
}

/// An edge: its number, its middle and direction, and the names of its faces.
#[derive(Serialize, Deserialize, Clone, Copy)]
struct EdgeDto {
    index: usize,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    sig: Option<([f64; 3], [f64; 3])>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    faces: Option<([u64; 2], u32)>,
}

fn edge_to(e: &nurbix_brep::EdgeRef) -> EdgeDto {
    EdgeDto {
        index: e.index,
        sig: e.sig,
        faces: e.faces,
    }
}

fn edge_from(e: EdgeDto) -> nurbix_brep::EdgeRef {
    nurbix_brep::EdgeRef {
        index: e.index,
        sig: e.sig,
        faces: e.faces,
    }
}

/// Another body as a feature uses it (see `crate::derived::Source`): the body, or once it is
/// gone the geometry it last had.
#[derive(Serialize, Deserialize)]
struct SourceDto {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    body: Option<u64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    of: Option<Box<OperandDto>>,
    to: XformDto,
}

fn source_to(s: &crate::derived::Source, live: &Live) -> SourceDto {
    let body = s.body.filter(|id| live.contains(id));
    SourceDto {
        body,
        of: body.is_none().then(|| Box::new(op_to(&s.of, live))),
        to: xf_to(&s.to),
    }
}

fn source_from(s: SourceDto) -> Result<crate::derived::Source, String> {
    let of = s.of.map(|o| op_from(*o)).transpose()?;
    Ok(crate::derived::Source::saved(s.body, of, xf_from(&s.to)))
}

/// The bodies written beside a geometry: what follows them need not carry a copy.
pub(crate) type Live = std::collections::HashSet<u64>;

/// A curve a surface goes through: an edge of a source, or a B-spline (degree, knots,
/// homogeneous control points).
#[derive(Serialize, Deserialize)]
enum CurveDto {
    Edge {
        from: usize,
        edge: EdgeDto,
    },
    Spline {
        degree: usize,
        knots: Vec<f64>,
        points: Vec<[f64; 4]>,
    },
}

/// What a body is made of others by (see `crate::derived::Make`); continuity as 0 to 3.
#[derive(Serialize, Deserialize)]
enum MakeDto {
    Part {
        #[serde(default, skip_serializing_if = "is_false")]
        mirrored: bool,
    },
    Mirror {
        point: [f64; 3],
        normal: [f64; 3],
        #[serde(default, skip_serializing_if = "Option::is_none")]
        face: Option<FaceDto>,
    },
    Offset {
        d: f64,
    },
    /// "Skin", "Coons" or "Gordon"
    Net {
        kind: String,
        curves: Vec<CurveDto>,
    },
    Fill {
        curves: Vec<CurveDto>,
        bulge: f64,
    },
    Blend {
        edges: [(usize, EdgeDto); 2],
        ends: [(usize, f64); 2],
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        ring: bool,
    },
    Knit {
        tol: f64,
        piece: usize,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        heal: Option<f64>,
    },
    Lattice(Box<LatticeDto>),
    Mold {
        pull: [f64; 3],
        #[serde(default, skip_serializing_if = "Option::is_none")]
        at: Option<f64>,
        margin: f64,
        core: bool,
    },
    Flat,
    /// The same seen from a face, or with a rule of its own for the bends.
    FlatFrom {
        #[serde(default, skip_serializing_if = "Option::is_none")]
        face: Option<FaceDto>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        rule: Option<crate::flat::RuleDto>,
        #[serde(default, skip_serializing_if = "is_zero")]
        strokes: usize,
    },
    Loft {
        faces: Vec<(usize, FaceDto)>,
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        ruled: bool,
        #[serde(default)]
        square: [Option<f64>; 2],
        #[serde(default, skip_serializing_if = "no_end")]
        beside: [bool; 2],
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        ring: bool,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        guides: Vec<CurveDto>,
    },
    LoftedSheet {
        ends: [(usize, Option<FaceDto>); 2],
        thickness: f64,
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        inside: bool,
        radius: f64,
        gap: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        slit: Option<f64>,
    },
    Frame(Box<FrameDto>),
    Fit(Box<FitDto>),
    Pipes(Box<PipesDto>),
    Hose(Box<HoseDto>),
    Harness(Box<HarnessDto>),
    Sweep(Box<SweepDto>),
    Trim {
        ahead: bool,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        other: Option<bool>,
    },
    Wires(WiresDto),
    Sheet {
        curves: Vec<CurveDto>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        dir: Option<[f64; 3]>,
        from: f64,
        to: f64,
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        solid: bool,
    },
}

/// Plates and welds (see `crate::fittings::Fit`).
#[derive(Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
enum FitDto {
    Gussets {
        corners: Vec<BetweenDto>,
        legs: [f64; 2],
        nose: f64,
        thickness: f64,
        notch: f64,
        /// 0: in the middle, -1 and 1: flush with one end of the corner.
        #[serde(default, skip_serializing_if = "is_none_i")]
        side: i8,
        #[serde(default, skip_serializing_if = "is_zero_f")]
        shift: f64,
        #[serde(default, skip_serializing_if = "is_zero_f")]
        turned: f64,
    },
    Ends {
        ends: Vec<(usize, FaceDto)>,
        thickness: f64,
        shape: EndPlateDto,
    },
    Weld {
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        skip: Vec<[(usize, usize); 2]>,
        leg: f64,
        reach: f64,
        /// Stretches this long, one every so much.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        run: Option<[f64; 2]>,
    },
}

#[derive(Serialize, Deserialize)]
struct BetweenDto {
    sides: [(usize, FaceDto); 2],
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    flip: bool,
}

#[derive(Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
enum EndPlateDto {
    Follow {
        over: f64,
    },
    Plate {
        size: [f64; 2],
        radius: f64,
        #[serde(default, skip_serializing_if = "is_zero_f")]
        turned: f64,
        hole: f64,
        holes: [usize; 2],
        edge: f64,
    },
    Plug {
        room: f64,
        sunk: f64,
    },
}

fn is_none_i(v: &i8) -> bool {
    *v == 0
}

/// A run of pipe (see `crate::piping::Pipes`).
#[derive(Serialize, Deserialize)]
struct PipesDto {
    sizes: Vec<PipeSizeDto>,
    lines: Vec<PipeLineDto>,
    #[serde(default, skip_serializing_if = "is_zero_f")]
    lead: f64,
    #[serde(default, skip_serializing_if = "is_zero_f")]
    gap: f64,
    #[serde(default, skip_serializing_if = "is_zero_f")]
    gasket: f64,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    welded: bool,
}

#[derive(Serialize, Deserialize)]
struct PipeSizeDto {
    /// In the tables; empty: measures of its own.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    name: String,
    od: f64,
    wall: f64,
    /// elbows, short or bent
    corner: String,
    radius: f64,
    #[serde(default, skip_serializing_if = "String::is_empty")]
    class: String,
}

#[derive(Serialize, Deserialize)]
struct PipeLineDto {
    size: usize,
    /// plain, flange, blind or cap
    ends: [String; 2],
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    stops: Vec<PipeStopDto>,
    /// From stop to stop as the crow flies, not along the axes.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    straight: bool,
    /// The lines of a source in the place of stops.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    along: Option<AlongDto>,
}

#[derive(Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
enum PipeStopDto {
    Opening(usize, EdgeDto),
    At([f64; 3]),
    On([f64; 3]),
}

/// A hose (see `crate::hosing::Hose`).
#[derive(Serialize, Deserialize)]
struct HoseDto {
    /// In the tables; empty: measures of its own.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    name: String,
    id: f64,
    od: f64,
    radius: f64,
    stops: Vec<PipeStopDto>,
    /// plain, pushed or nut, and how much of the hose that takes
    ends: [(String, f64); 2],
    #[serde(default, skip_serializing_if = "is_zero_f")]
    straight: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    length: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    droop: Option<f64>,
}

/// A cable harness (see `crate::harness::Harness`).
#[derive(Serialize, Deserialize)]
struct HarnessDto {
    plugs: Vec<PlugDto>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    bundles: Vec<BundleDto>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    wires: Vec<WireDto>,
    bend: f64,
    #[serde(default, skip_serializing_if = "is_zero_f")]
    straight: f64,
    #[serde(default, skip_serializing_if = "is_zero_f")]
    allowance: f64,
    #[serde(default, skip_serializing_if = "is_zero_f")]
    slack: f64,
}

#[derive(Serialize, Deserialize)]
struct PlugDto {
    name: String,
    #[serde(default, skip_serializing_if = "String::is_empty")]
    part: String,
    pins: usize,
    rows: usize,
    pitch: f64,
    /// bare, block or round
    look: String,
    long: f64,
    #[serde(default, skip_serializing_if = "is_zero_f")]
    turn: f64,
    seat: SeatDto,
}

#[derive(Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
enum SeatDto {
    Free([f64; 3], [f64; 3]),
    On(usize, [f64; 3], [f64; 3]),
    Opening(usize, EdgeDto),
}

#[derive(Serialize, Deserialize)]
struct BundleDto {
    spots: Vec<SpotDto>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    length: Option<f64>,
    /// none, tape, sleeve, conduit or shrink, and how thick it is
    #[serde(default, skip_serializing_if = "Option::is_none")]
    cover: Option<(String, f64)>,
}

#[derive(Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
enum SpotDto {
    Plug(usize),
    At([f64; 3]),
    Clip(usize, EdgeDto),
    On([f64; 3]),
}

#[derive(Serialize, Deserialize)]
struct WireDto {
    name: String,
    ends: [(usize, String); 2],
    size: f64,
    od: f64,
    #[serde(default, skip_serializing_if = "String::is_empty")]
    colour: String,
}

fn harness_to(h: &crate::harness::Harness) -> HarnessDto {
    use crate::harness::{Cover, Seat, Spot};
    let seat = |s: &Seat| match s {
        Seat::Free { at, way } => SeatDto::Free(*at, *way),
        Seat::On { from, at, way } => SeatDto::On(*from, *at, *way),
        Seat::Opening(k, e) => SeatDto::Opening(*k, edge_to(e)),
    };
    let spot = |s: &Spot| match s {
        Spot::Plug(k) => SpotDto::Plug(*k),
        Spot::At(p) => SpotDto::At(*p),
        Spot::Clip(k, e) => SpotDto::Clip(*k, edge_to(e)),
        Spot::On(p) => SpotDto::On(*p),
    };
    let plug = |p: &crate::harness::Plug| PlugDto {
        name: p.name.clone(),
        part: p.part.clone(),
        pins: p.pins,
        rows: p.rows,
        pitch: p.pitch,
        look: p.look.key().into(),
        long: p.long,
        turn: p.turn,
        seat: seat(&p.seat),
    };
    let bundle = |l: &crate::harness::Line| BundleDto {
        spots: l.spots.iter().map(spot).collect(),
        length: l.length,
        cover: (l.cover != Cover::Bare).then(|| (l.cover.key().into(), l.thick)),
    };
    let wire = |w: &crate::harness::Wire| WireDto {
        name: w.name.clone(),
        ends: w.ends.clone(),
        size: w.size,
        od: w.od,
        colour: w.colour.clone(),
    };
    HarnessDto {
        plugs: h.plugs.iter().map(plug).collect(),
        bundles: h.lines.iter().map(bundle).collect(),
        wires: h.wires.iter().map(wire).collect(),
        bend: h.bend,
        straight: h.straight,
        allowance: h.allowance,
        slack: h.slack,
    }
}

fn harness_from(h: HarnessDto) -> Result<crate::harness::Harness, String> {
    use crate::harness::{Cover, Harness, Line, Look, Plug, Seat, Spot, Wire};
    let seat = |s: SeatDto| match s {
        SeatDto::Free(at, way) => Seat::Free { at, way },
        SeatDto::On(from, at, way) => Seat::On { from, at, way },
        SeatDto::Opening(k, e) => Seat::Opening(k, edge_from(e)),
    };
    let spot = |s: SpotDto| match s {
        SpotDto::Plug(k) => Spot::Plug(k),
        SpotDto::At(p) => Spot::At(p),
        SpotDto::Clip(k, e) => Spot::Clip(k, edge_from(e)),
        SpotDto::On(p) => Spot::On(p),
    };
    let plug = |p: PlugDto| -> Result<Plug, String> {
        let look = Look::of(&p.look).ok_or(format!("unknown connector '{}'", p.look))?;
        Ok(Plug {
            look,
            seat: seat(p.seat),
            name: p.name,
            part: p.part,
            pins: p.pins,
            rows: p.rows,
            pitch: p.pitch,
            long: p.long,
            turn: p.turn,
        })
    };
    let bundle = |l: BundleDto| -> Result<Line, String> {
        let (cover, thick) = match l.cover {
            Some((key, thick)) => {
                let of = Cover::of(&key).ok_or(format!("unknown cover of a bundle '{key}'"))?;
                (of, thick)
            }
            None => (Cover::Bare, 0.0),
        };
        Ok(Line {
            spots: l.spots.into_iter().map(spot).collect(),
            length: l.length,
            cover,
            thick,
        })
    };
    let n = h.plugs.len();
    if h.wires.iter().any(|w| w.ends.iter().any(|e| e.0 >= n)) {
        return Err("a wire goes to a connector there is not".into());
    }
    let wire = |w: WireDto| Wire {
        name: w.name,
        ends: w.ends,
        size: w.size,
        od: w.od,
        colour: w.colour,
    };
    Ok(Harness {
        plugs: h.plugs.into_iter().map(plug).collect::<Result<_, _>>()?,
        lines: (h.bundles.into_iter())
            .map(bundle)
            .collect::<Result<_, _>>()?,
        wires: h.wires.into_iter().map(wire).collect(),
        bend: h.bend,
        straight: h.straight,
        allowance: h.allowance,
        slack: h.slack,
    })
}

fn stop_to(s: &crate::piping::Stop) -> PipeStopDto {
    use crate::piping::Stop;
    match s {
        Stop::Opening(k, e) => PipeStopDto::Opening(*k, edge_to(e)),
        Stop::At(p) => PipeStopDto::At(*p),
        Stop::On(p) => PipeStopDto::On(*p),
    }
}

fn stop_from(s: PipeStopDto) -> crate::piping::Stop {
    use crate::piping::Stop;
    match s {
        PipeStopDto::Opening(k, e) => Stop::Opening(k, edge_from(e)),
        PipeStopDto::At(p) => Stop::At(p),
        PipeStopDto::On(p) => Stop::On(p),
    }
}

fn hose_to(h: &crate::hosing::Hose) -> HoseDto {
    HoseDto {
        name: h.name.clone(),
        id: h.id,
        od: h.od,
        radius: h.radius,
        stops: h.stops.iter().map(stop_to).collect(),
        ends: h.ends.map(|e| (e.grip.key().to_string(), e.take)),
        straight: h.straight,
        length: h.length,
        droop: h.droop,
    }
}

fn hose_from(h: HoseDto) -> Result<crate::hosing::Hose, String> {
    use crate::hosing::{Grip, Hose, HoseEnd};
    let end = |(key, take): &(String, f64)| {
        let grip = Grip::of(key).ok_or(format!("unknown end of a hose '{key}'"))?;
        Ok::<_, String>(HoseEnd { grip, take: *take })
    };
    Ok(Hose {
        ends: [end(&h.ends[0])?, end(&h.ends[1])?],
        name: h.name,
        id: h.id,
        od: h.od,
        radius: h.radius,
        stops: h.stops.into_iter().map(stop_from).collect(),
        straight: h.straight,
        length: h.length,
        droop: h.droop,
    })
}

fn pipes_to(p: &crate::piping::Pipes) -> PipesDto {
    use crate::piping::Course;
    let size = |s: &crate::piping::PipeSize| PipeSizeDto {
        name: s.name.clone(),
        od: s.od,
        wall: s.wall,
        corner: s.corner.key().into(),
        radius: s.radius,
        class: s.class.clone(),
    };
    let line = |l: &crate::piping::Line| {
        let (stops, straight, along) = match &l.course {
            Course::Through { stops, square } => {
                (stops.iter().map(stop_to).collect(), !square, None)
            }
            Course::Lines(a) => (Vec::new(), false, Some(along_to(a))),
        };
        PipeLineDto {
            size: l.size,
            ends: l.ends.map(|e| e.key().to_string()),
            stops,
            straight,
            along,
        }
    };
    PipesDto {
        sizes: p.sizes.iter().map(size).collect(),
        lines: p.lines.iter().map(line).collect(),
        lead: p.lead,
        gap: p.gap,
        gasket: p.gasket,
        welded: p.welded,
    }
}

fn pipes_from(p: PipesDto) -> Result<crate::piping::Pipes, String> {
    use crate::piping::{Corner, Course, End, Line, PipeSize, Pipes};
    let size = |s: PipeSizeDto| {
        let corner = Corner::of(&s.corner);
        Ok(PipeSize {
            corner: corner.ok_or(format!("unknown corner of a pipe '{}'", s.corner))?,
            name: s.name,
            od: s.od,
            wall: s.wall,
            radius: s.radius,
            class: s.class,
        })
    };
    let end = |e: &String| End::of(e).ok_or(format!("unknown end of a pipe '{e}'"));
    let line = |l: PipeLineDto| {
        Ok(Line {
            size: l.size,
            ends: [end(&l.ends[0])?, end(&l.ends[1])?],
            course: match l.along {
                Some(a) => Course::Lines(along_from(a)),
                None => Course::Through {
                    stops: l.stops.into_iter().map(stop_from).collect(),
                    square: !l.straight,
                },
            },
        })
    };
    Ok(Pipes {
        sizes: p
            .sizes
            .into_iter()
            .map(size)
            .collect::<Result<_, String>>()?,
        lines: p
            .lines
            .into_iter()
            .map(line)
            .collect::<Result<_, String>>()?,
        lead: p.lead,
        gap: p.gap,
        gasket: p.gasket,
        welded: p.welded,
    })
}

/// Members along lines (see `crate::frames::Frames`).
#[derive(Serialize, Deserialize)]
struct FrameDto {
    groups: Vec<FrameGroupDto>,
    /// Members alike end one at the other's side, not mitred.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    butt: bool,
    /// Members are cut flat where they end, never to the shape of what they meet.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    flat: bool,
    #[serde(default, skip_serializing_if = "is_zero_f")]
    gap: f64,
    /// Its free ends end this much before their lines do.
    #[serde(default, skip_serializing_if = "is_zero_f")]
    back: f64,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    joints: Vec<FrameJointDto>,
}

#[derive(Serialize, Deserialize)]
struct FrameGroupDto {
    size: String,
    shape: ShapeDto,
    #[serde(default, skip_serializing_if = "is_zero_f")]
    turned: f64,
    #[serde(default)]
    anchor: [f64; 2],
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    mirrored: bool,
    lines: Vec<AlongDto>,
    /// all, upright, level or slanted
    which: String,
}

/// The lines of a source: all of them, or one.
#[derive(Serialize, Deserialize)]
struct AlongDto {
    from: usize,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    edge: Option<EdgeDto>,
}

fn along_to(a: &crate::frames::Along) -> AlongDto {
    use crate::frames::Along;
    AlongDto {
        from: a.source(),
        edge: match a {
            Along::All(_) => None,
            Along::Edge(_, e) => Some(edge_to(e)),
        },
    }
}

fn along_from(a: AlongDto) -> crate::frames::Along {
    use crate::frames::Along;
    match a.edge {
        None => Along::All(a.from),
        Some(e) => Along::Edge(a.from, edge_from(e)),
    }
}

#[derive(Serialize, Deserialize)]
struct FrameJointDto {
    /// The source, the line and its end.
    at: (usize, usize, usize),
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    butt: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    first: Option<(usize, usize)>,
}

/// A section by its measures (see `nurbix_brep::profiles::Shape`).
#[derive(Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
enum ShapeDto {
    Beam {
        h: f64,
        b: f64,
        tw: f64,
        tf: f64,
        r: f64,
    },
    Channel {
        h: f64,
        b: f64,
        tw: f64,
        tf: f64,
        lean: f64,
        at: f64,
        r: [f64; 2],
    },
    Angle {
        a: f64,
        b: f64,
        t: f64,
        r: [f64; 2],
    },
    Tee {
        h: f64,
        b: f64,
        tw: f64,
        tf: f64,
        lean: f64,
        r: [f64; 3],
    },
    Box {
        w: f64,
        h: f64,
        t: f64,
        r: [f64; 2],
    },
    Round {
        d: f64,
        t: f64,
    },
    Bar {
        w: f64,
        h: f64,
    },
    Slotted {
        n: [usize; 2],
        size: f64,
        slot: f64,
        lip: f64,
        wide: f64,
        deep: f64,
        bore: f64,
    },
    /// The outline and its holes.
    Own(Vec<Vec<SegDto>>),
}

/// A piece of an outline: a line, or an arc by its centre, radius and angles.
#[derive(Serialize, Deserialize)]
#[serde(untagged)]
enum SegDto {
    Arc([f64; 5]),
    Line([f64; 4]),
}

fn shape_to(s: &nurbix_brep::profiles::Shape) -> ShapeDto {
    use nurbix_brep::profiles::Shape as S;
    use nurbix_brep::Seg2;
    match *s {
        S::Beam { h, b, tw, tf, r } => ShapeDto::Beam { h, b, tw, tf, r },
        S::Channel {
            h,
            b,
            tw,
            tf,
            lean,
            at,
            r,
        } => ShapeDto::Channel {
            h,
            b,
            tw,
            tf,
            lean,
            at,
            r,
        },
        S::Angle { a, b, t, r } => ShapeDto::Angle { a, b, t, r },
        S::Tee {
            h,
            b,
            tw,
            tf,
            lean,
            r,
        } => ShapeDto::Tee {
            h,
            b,
            tw,
            tf,
            lean,
            r,
        },
        S::Box { w, h, t, r } => ShapeDto::Box { w, h, t, r },
        S::Round { d, t } => ShapeDto::Round { d, t },
        S::Bar { w, h } => ShapeDto::Bar { w, h },
        S::Slotted {
            n,
            size,
            slot,
            lip,
            wide,
            deep,
            bore,
        } => ShapeDto::Slotted {
            n,
            size,
            slot,
            lip,
            wide,
            deep,
            bore,
        },
        S::Own(ref p) => {
            let seg = |s: &Seg2| match *s {
                Seg2::Line { a, b } => SegDto::Line([a[0], a[1], b[0], b[1]]),
                Seg2::Arc { center, r, a0, a1 } => SegDto::Arc([center[0], center[1], r, a0, a1]),
            };
            let all = std::iter::once(&p.outer).chain(&p.holes);
            ShapeDto::Own(all.map(|l| l.segs.iter().map(seg).collect()).collect())
        }
    }
}

fn shape_from(s: ShapeDto) -> Result<nurbix_brep::profiles::Shape, String> {
    use nurbix_brep::profiles::Shape as S;
    use nurbix_brep::{Loop2, Profile, Seg2};
    Ok(match s {
        ShapeDto::Beam { h, b, tw, tf, r } => S::Beam { h, b, tw, tf, r },
        ShapeDto::Channel {
            h,
            b,
            tw,
            tf,
            lean,
            at,
            r,
        } => S::Channel {
            h,
            b,
            tw,
            tf,
            lean,
            at,
            r,
        },
        ShapeDto::Angle { a, b, t, r } => S::Angle { a, b, t, r },
        ShapeDto::Tee {
            h,
            b,
            tw,
            tf,
            lean,
            r,
        } => S::Tee {
            h,
            b,
            tw,
            tf,
            lean,
            r,
        },
        ShapeDto::Box { w, h, t, r } => S::Box { w, h, t, r },
        ShapeDto::Round { d, t } => S::Round { d, t },
        ShapeDto::Bar { w, h } => S::Bar { w, h },
        ShapeDto::Slotted {
            n,
            size,
            slot,
            lip,
            wide,
            deep,
            bore,
        } => S::Slotted {
            n,
            size,
            slot,
            lip,
            wide,
            deep,
            bore,
        },
        ShapeDto::Own(loops) => {
            let seg = |s: SegDto| match s {
                SegDto::Line([a, b, c, d]) => Seg2::Line {
                    a: [a, b],
                    b: [c, d],
                },
                SegDto::Arc([x, y, r, a0, a1]) => Seg2::Arc {
                    center: [x, y],
                    r,
                    a0,
                    a1,
                },
            };
            let mut all = loops.into_iter().map(|l| Loop2 {
                segs: l.into_iter().map(seg).collect(),
            });
            let outer = all.next().ok_or("a section without an outline")?;
            S::Own(Arc::new(Profile {
                outer,
                holes: all.collect(),
            }))
        }
    })
}

fn frame_to(f: &crate::frames::Frames) -> FrameDto {
    use crate::frames::{FrameGroup, Joint};
    use nurbix_brep::structure::Corner;
    let group = |g: &FrameGroup| FrameGroupDto {
        size: g.size.clone(),
        shape: shape_to(&g.is.shape),
        turned: g.is.turned,
        anchor: g.is.anchor,
        mirrored: g.is.mirrored,
        lines: g.lines.iter().map(along_to).collect(),
        which: g.which.key().into(),
    };
    let joint = |j: &Joint| FrameJointDto {
        at: (j.at.0 .0, j.at.0 .1, j.at.1),
        butt: j.corner == Corner::Butt,
        first: j.first,
    };
    FrameDto {
        groups: f.groups.iter().map(group).collect(),
        butt: f.corner == Corner::Butt,
        flat: !f.fitted,
        gap: f.gap,
        back: f.back,
        joints: f.joints.iter().map(joint).collect(),
    }
}

fn fit_to(f: &crate::fittings::Fit) -> FitDto {
    use crate::fittings::Fit;
    use nurbix_brep::plates::{EndShape, Side};
    let on = |(k, f): &crate::fittings::On| (*k, face_to(f));
    match f {
        Fit::Gussets { corners, how } => FitDto::Gussets {
            corners: (corners.iter())
                .map(|c| BetweenDto {
                    sides: c.sides.each_ref().map(on),
                    flip: c.flip,
                })
                .collect(),
            legs: how.legs,
            nose: how.nose,
            thickness: how.thickness,
            notch: how.notch,
            side: match how.side {
                Side::Middle => 0,
                Side::First => -1,
                Side::Last => 1,
            },
            shift: how.shift,
            turned: how.turned,
        },
        Fit::Ends { ends, how } => FitDto::Ends {
            ends: ends.iter().map(on).collect(),
            thickness: how.thickness,
            shape: match how.shape {
                EndShape::Follow { over } => EndPlateDto::Follow { over },
                EndShape::Plate {
                    size,
                    radius,
                    turned,
                    holes,
                } => EndPlateDto::Plate {
                    size,
                    radius,
                    turned,
                    hole: holes.d,
                    holes: holes.count,
                    edge: holes.edge,
                },
                EndShape::Plug { room, sunk } => EndPlateDto::Plug { room, sunk },
            },
        },
        Fit::Weld { skip, how } => FitDto::Weld {
            skip: skip.clone(),
            leg: how.leg,
            reach: how.reach,
            run: how.run,
        },
    }
}

fn fit_from(f: FitDto) -> crate::fittings::Fit {
    use crate::fittings::{Between, Fit};
    use nurbix_brep::plates::{EndPlate, EndShape, Gusset, Holes, Side};
    let on = |(k, f): (usize, FaceDto)| (k, face_from(f));
    match f {
        FitDto::Gussets {
            corners,
            legs,
            nose,
            thickness,
            notch,
            side,
            shift,
            turned,
        } => Fit::Gussets {
            corners: (corners.into_iter())
                .map(|c| Between {
                    sides: c.sides.map(on),
                    flip: c.flip,
                })
                .collect(),
            how: Gusset {
                legs,
                nose,
                thickness,
                notch,
                side: match side {
                    0 => Side::Middle,
                    s if s < 0 => Side::First,
                    _ => Side::Last,
                },
                shift,
                turned,
            },
        },
        FitDto::Ends {
            ends,
            thickness,
            shape,
        } => Fit::Ends {
            ends: ends.into_iter().map(on).collect(),
            how: EndPlate {
                thickness,
                shape: match shape {
                    EndPlateDto::Follow { over } => EndShape::Follow { over },
                    EndPlateDto::Plate {
                        size,
                        radius,
                        turned,
                        hole,
                        holes,
                        edge,
                    } => EndShape::Plate {
                        size,
                        radius,
                        turned,
                        holes: Holes {
                            d: hole,
                            count: holes,
                            edge,
                        },
                    },
                    EndPlateDto::Plug { room, sunk } => EndShape::Plug { room, sunk },
                },
            },
        },
        FitDto::Weld {
            skip,
            leg,
            reach,
            run,
        } => Fit::Weld {
            skip,
            how: nurbix_brep::beads::Beads { leg, reach, run },
        },
    }
}

fn frame_from(f: FrameDto) -> Result<crate::frames::Frames, String> {
    use crate::frames::{FrameGroup, Frames, Joint, Which};
    use nurbix_brep::structure::{Corner, Group};
    let corner = |butt: bool| if butt { Corner::Butt } else { Corner::Mitre };
    let group = |g: FrameGroupDto| -> Result<FrameGroup, String> {
        Ok(FrameGroup {
            size: g.size,
            is: Group {
                shape: shape_from(g.shape)?,
                turned: g.turned,
                anchor: g.anchor,
                mirrored: g.mirrored,
            },
            lines: g.lines.into_iter().map(along_from).collect(),
            which: Which::of(&g.which).ok_or("a group of lines of an unknown kind")?,
        })
    };
    let joint = |j: FrameJointDto| Joint {
        at: ((j.at.0, j.at.1), j.at.2.min(1)),
        corner: corner(j.butt),
        first: j.first,
    };
    Ok(Frames {
        groups: f.groups.into_iter().map(group).collect::<Result<_, _>>()?,
        corner: corner(f.butt),
        fitted: !f.flat,
        gap: f.gap,
        back: f.back,
        joints: f.joints.into_iter().map(joint).collect(),
    })
}

/// Lines to stand members on (see `crate::skeleton::Skeleton`).
#[derive(Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
enum SkeletonDto {
    Path {
        points: Vec<[f64; 3]>,
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        closed: bool,
    },
    Cage {
        size: [f64; 3],
        bays: [f64; 3],
        floor: bool,
        across: bool,
        braces: bool,
    },
    Truss {
        kind: String,
        span: f64,
        height: f64,
        rise: f64,
        panels: f64,
    },
}

fn skeleton_to(s: &crate::skeleton::Skeleton) -> SkeletonDto {
    use crate::skeleton::Skeleton as S;
    match s {
        S::Path { points, closed } => SkeletonDto::Path {
            points: points.clone(),
            closed: *closed,
        },
        S::Cage(c) => SkeletonDto::Cage {
            size: c.size,
            bays: c.bays,
            floor: c.floor,
            across: c.across,
            braces: c.braces,
        },
        S::Truss(t) => SkeletonDto::Truss {
            kind: t.kind.name().into(),
            span: t.span,
            height: t.height,
            rise: t.rise,
            panels: t.panels,
        },
    }
}

fn skeleton_from(s: SkeletonDto) -> Result<crate::skeleton::Skeleton, String> {
    use crate::skeleton::{Cage, Skeleton as S, Truss, TrussKind};
    Ok(match s {
        SkeletonDto::Path { points, closed } => S::Path { points, closed },
        SkeletonDto::Cage {
            size,
            bays,
            floor,
            across,
            braces,
        } => S::Cage(Cage {
            size,
            bays,
            floor,
            across,
            braces,
        }),
        SkeletonDto::Truss {
            kind,
            span,
            height,
            rise,
            panels,
        } => {
            let known = TrussKind::ALL.into_iter().find(|k| k.name() == kind);
            S::Truss(Truss {
                kind: known.ok_or("a truss of an unknown kind")?,
                span,
                height,
                rise,
                panels,
            })
        }
    })
}

/// A sweep (see `crate::derived::Sweep`): of a face, else of curves.
#[derive(Serialize, Deserialize)]
struct SweepDto {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    face: Option<(usize, FaceDto)>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    curves: Vec<CurveDto>,
    path: Vec<CurveDto>,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    back: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    up: Option<[f64; 3]>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    guide: Vec<CurveDto>,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    grows: bool,
    size: LawDto,
    turn: LawDto,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    dims: Vec<(usize, String, LawDto)>,
}

/// A law (see `crate::law::Law`).
#[derive(Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
enum LawDto {
    Constant(f64),
    Linear(f64, f64),
    Smooth(f64, f64),
    Through(Vec<[f64; 2]>),
    Formula(String),
}

impl From<&Law> for LawDto {
    fn from(l: &Law) -> LawDto {
        match l.clone() {
            Law::Constant(v) => LawDto::Constant(v),
            Law::Linear(a, b) => LawDto::Linear(a, b),
            Law::Smooth(a, b) => LawDto::Smooth(a, b),
            Law::Through(p) => LawDto::Through(p),
            Law::Formula(f) => LawDto::Formula(f),
        }
    }
}

impl From<LawDto> for Law {
    fn from(l: LawDto) -> Law {
        match l {
            LawDto::Constant(v) => Law::Constant(v),
            LawDto::Linear(a, b) => Law::Linear(a, b),
            LawDto::Smooth(a, b) => Law::Smooth(a, b),
            LawDto::Through(p) => Law::Through(p),
            LawDto::Formula(f) => Law::Formula(f),
        }
    }
}

/// Curves in space (see `crate::derived::Wires`).
#[derive(Serialize, Deserialize)]
enum WiresDto {
    /// The formulas (of a radius, an angle and a height with `round`), the range of t and the
    /// values of the names in them.
    Equation {
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        round: bool,
        says: [String; 3],
        range: [f64; 2],
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        values: Vec<(String, f64)>,
    },
    Through {
        points: Vec<[f64; 3]>,
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        closed: bool,
        #[serde(default)]
        ends: [Option<[f64; 3]>; 2],
    },
    Project {
        curves: Vec<CurveDto>,
        onto: usize,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        dir: Option<[f64; 3]>,
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        all: bool,
    },
    Intersect,
    Combine,
    Skeleton(SkeletonDto),
    Iso {
        face: FaceDto,
        along_u: bool,
        at: f64,
    },
}

fn make_to(m: &crate::derived::Make) -> MakeDto {
    use crate::derived::{Curve, Make as M, Wires};
    let curves = |cs: &[Curve]| {
        cs.iter()
            .map(|c| match c {
                Curve::Edge { from, edge } => CurveDto::Edge {
                    from: *from,
                    edge: edge_to(edge),
                },
                Curve::Fixed(c) => CurveDto::Spline {
                    degree: c.degree(),
                    knots: c.knots().to_vec(),
                    points: c
                        .control_points()
                        .iter()
                        .map(|p| [p.x, p.y, p.z, p.w])
                        .collect(),
                },
            })
            .collect()
    };
    match m {
        M::Part { mirrored } => MakeDto::Part {
            mirrored: *mirrored,
        },
        M::Mirror(p) => MakeDto::Mirror {
            point: p.point,
            normal: p.normal,
            face: p.face.as_ref().map(face_to),
        },
        M::Offset { d } => MakeDto::Offset { d: *d },
        M::Trim { ahead, other } => MakeDto::Trim {
            ahead: *ahead,
            other: *other,
        },
        M::Net { kind, curves: c } => MakeDto::Net {
            kind: kind.name().into(),
            curves: curves(c),
        },
        M::Fill { curves: c, bulge } => MakeDto::Fill {
            curves: curves(c),
            bulge: *bulge,
        },
        M::Blend { edges, ends, ring } => MakeDto::Blend {
            ring: *ring,
            edges: edges.map(|(k, e)| (k, edge_to(&e))),
            ends: ends.map(|(c, t)| (c.order(), t)),
        },
        M::Loft { faces, how, guides } => MakeDto::Loft {
            faces: faces.iter().map(|(k, f)| (*k, face_to(f))).collect(),
            ruled: how.ruled,
            square: how.square,
            beside: how.beside,
            ring: how.ring,
            guides: curves(guides),
        },
        M::Frame(f) => MakeDto::Frame(Box::new(frame_to(f))),
        M::Fit(f) => MakeDto::Fit(Box::new(fit_to(f))),
        M::Pipes(p) => MakeDto::Pipes(Box::new(pipes_to(p))),
        M::Hose(h) => MakeDto::Hose(Box::new(hose_to(h))),
        M::Harness(h) => MakeDto::Harness(Box::new(harness_to(h))),
        M::LoftedSheet { ends, how } => MakeDto::LoftedSheet {
            ends: (ends.each_ref()).map(|(k, f)| (*k, f.as_ref().map(face_to))),
            thickness: how.thickness,
            inside: !how.outside,
            radius: how.radius,
            gap: how.gap,
            slit: how.slit,
        },
        M::Sweep(s) => {
            let (face, of) = match &s.section {
                Carried::Face(k, f) => (Some((*k, face_to(f))), Vec::new()),
                Carried::Curves(c) => (None, curves(c)),
            };
            let dims = s.dims.iter();
            MakeDto::Sweep(Box::new(SweepDto {
                face,
                curves: of,
                path: curves(&s.path),
                back: s.back,
                up: s.up,
                guide: curves(&s.guide),
                grows: s.grows,
                size: (&s.size).into(),
                turn: (&s.turn).into(),
                dims: dims
                    .map(|d| (d.at, d.what.clone(), (&d.law).into()))
                    .collect(),
            }))
        }
        M::Wires(w) => MakeDto::Wires(match w {
            Wires::Through {
                points,
                closed,
                ends,
            } => WiresDto::Through {
                points: points.clone(),
                closed: *closed,
                ends: *ends,
            },
            Wires::Project {
                curves: c,
                onto,
                dir,
                all,
            } => WiresDto::Project {
                curves: curves(c),
                onto: *onto,
                dir: *dir,
                all: *all,
            },
            Wires::Equation(e) => WiresDto::Equation {
                round: e.round,
                says: e.says.clone(),
                range: [e.from, e.to],
                values: e.values.clone(),
            },
            Wires::Intersect => WiresDto::Intersect,
            Wires::Combine => WiresDto::Combine,
            Wires::Skeleton(s) => WiresDto::Skeleton(skeleton_to(s)),
            Wires::Iso { face, along_u, at } => WiresDto::Iso {
                face: face_to(face),
                along_u: *along_u,
                at: *at,
            },
        }),
        M::Sheet {
            curves: c,
            dir,
            from,
            to,
            solid,
        } => MakeDto::Sheet {
            curves: curves(c),
            dir: *dir,
            from: *from,
            to: *to,
            solid: *solid,
        },
        M::Knit { tol, piece, heal } => MakeDto::Knit {
            heal: *heal,
            tol: *tol,
            piece: *piece,
        },
        M::Mold {
            pull,
            at,
            margin,
            core,
        } => MakeDto::Mold {
            pull: *pull,
            at: *at,
            margin: *margin,
            core: *core,
        },
        M::Lattice(l) => MakeDto::Lattice(Box::new(lattice_to(l))),
        M::Flat(how) if *how == crate::flat::FlatHow::default() => MakeDto::Flat,
        M::Flat(how) => MakeDto::FlatFrom {
            strokes: how.strokes,
            face: how.face.as_ref().map(face_to),
            rule: how.rule.as_ref().map(crate::flat::rule_to),
        },
    }
}

fn mirror_from(
    point: [f64; 3],
    normal: [f64; 3],
    face: Option<FaceDto>,
) -> crate::derived::MirrorPlane {
    crate::derived::MirrorPlane {
        point,
        normal,
        face: face.map(face_from),
    }
}

fn make_from(m: MakeDto) -> Result<crate::derived::Make, String> {
    use crate::derived::{Curve, Make as M, Net, Wires};
    let curves = |cs: Vec<CurveDto>| -> Result<Vec<Curve>, String> {
        cs.into_iter()
            .map(|c| {
                Ok(match c {
                    CurveDto::Edge { from, edge } => Curve::Edge {
                        from,
                        edge: edge_from(edge),
                    },
                    CurveDto::Spline {
                        degree,
                        knots,
                        points,
                    } => {
                        let points = points
                            .iter()
                            .map(|p| nurbix_nurbs::Vec4::new(p[0], p[1], p[2], p[3]))
                            .collect();
                        Curve::Fixed(Arc::new(
                            nurbix_nurbs::NurbsCurve::from_homogeneous(degree, knots, points)
                                .map_err(|e| e.to_string())?,
                        ))
                    }
                })
            })
            .collect()
    };
    Ok(match m {
        MakeDto::Mirror {
            point,
            normal,
            face,
        } => M::Mirror(mirror_from(point, normal, face)),
        MakeDto::Part { mirrored } => M::Part { mirrored },
        MakeDto::Offset { d } => M::Offset { d },
        MakeDto::Trim { ahead, other } => M::Trim { ahead, other },
        MakeDto::Net { kind, curves: c } => M::Net {
            kind: Net::ALL
                .into_iter()
                .find(|n| n.name() == kind)
                .ok_or_else(|| format!("unknown surface '{kind}'"))?,
            curves: curves(c)?,
        },
        MakeDto::Fill { curves: c, bulge } => M::Fill {
            curves: curves(c)?,
            bulge,
        },
        MakeDto::Blend { edges, ends, ring } => M::Blend {
            ring,
            edges: edges.map(|(k, e)| (k, edge_from(e))),
            ends: ends.map(|(c, t)| (Continuity::of_order(c), t)),
        },
        MakeDto::Loft {
            faces,
            ruled,
            square,
            beside,
            ring,
            guides,
        } => M::Loft {
            faces: faces.into_iter().map(|(k, f)| (k, face_from(f))).collect(),
            how: nurbix_brep::sections::LoftHow {
                ruled,
                square,
                beside,
                ring,
            },
            guides: curves(guides)?,
        },
        MakeDto::Frame(f) => M::Frame(Box::new(frame_from(*f)?)),
        MakeDto::Fit(f) => M::Fit(Box::new(fit_from(*f))),
        MakeDto::Pipes(p) => M::Pipes(Box::new(pipes_from(*p)?)),
        MakeDto::Hose(h) => M::Hose(Box::new(hose_from(*h)?)),
        MakeDto::Harness(h) => M::Harness(Box::new(harness_from(*h)?)),
        MakeDto::LoftedSheet {
            ends,
            thickness,
            inside,
            radius,
            gap,
            slit,
        } => M::LoftedSheet {
            ends: ends.map(|(k, f)| (k, f.map(face_from))),
            how: nurbix_brep::loft_sheet::LoftedSheet {
                thickness,
                outside: !inside,
                radius,
                gap,
                slit,
            },
        },
        MakeDto::Sweep(s) => M::Sweep(Box::new(crate::derived::Sweep {
            section: match s.face {
                Some((k, f)) => Carried::Face(k, face_from(f)),
                None => Carried::Curves(curves(s.curves)?),
            },
            path: curves(s.path)?,
            back: s.back,
            up: s.up,
            guide: curves(s.guide)?,
            grows: s.grows,
            size: s.size.into(),
            turn: s.turn.into(),
            dims: s
                .dims
                .into_iter()
                .map(|(at, what, law)| crate::law::Driven {
                    at,
                    what,
                    law: law.into(),
                })
                .collect(),
        })),
        MakeDto::Wires(w) => M::Wires(match w {
            WiresDto::Equation {
                round,
                says,
                range: [from, to],
                values,
            } => Wires::Equation(Box::new(crate::equation::Equation {
                round,
                says,
                from,
                to,
                values,
            })),
            WiresDto::Through {
                points,
                closed,
                ends,
            } => Wires::Through {
                points,
                closed,
                ends,
            },
            WiresDto::Project {
                curves: c,
                onto,
                dir,
                all,
            } => Wires::Project {
                curves: curves(c)?,
                onto,
                dir,
                all,
            },
            WiresDto::Intersect => Wires::Intersect,
            WiresDto::Combine => Wires::Combine,
            WiresDto::Skeleton(s) => Wires::Skeleton(skeleton_from(s)?),
            WiresDto::Iso { face, along_u, at } => Wires::Iso {
                face: face_from(face),
                along_u,
                at,
            },
        }),
        MakeDto::Sheet {
            curves: c,
            dir,
            from,
            to,
            solid,
        } => M::Sheet {
            curves: curves(c)?,
            dir,
            from,
            to,
            solid,
        },
        MakeDto::Knit { tol, piece, heal } => M::Knit { tol, piece, heal },
        MakeDto::Mold {
            pull,
            at,
            margin,
            core,
        } => M::Mold {
            pull,
            at,
            margin,
            core,
        },
        MakeDto::Lattice(l) => M::Lattice(Box::new(lattice_from(*l)?)),
        MakeDto::Flat => M::Flat(Default::default()),
        MakeDto::FlatFrom {
            face,
            rule,
            strokes,
        } => M::Flat(crate::flat::FlatHow {
            strokes,
            face: face.map(face_from),
            rule: rule.and_then(crate::flat::rule_from),
        }),
    })
}

/// A direct edit of faces (see `crate::model::FaceEdit`).
#[derive(Serialize, Deserialize)]
enum FaceEditDto {
    /// A step left out for good, or of a body used up in another.
    LeftOut {
        step: Box<GeomDto>,
        for_good: bool,
    },
    /// A feature of one's own: its name and project, the size and values, the face it stands
    /// on (with a point and the normal of its plane), its place and where its X points.
    Placed {
        feature: String,
        project: String,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        size: Option<String>,
        values: Vec<(String, f64)>,
        on: (FaceDto, [f64; 3], [f64; 3]),
        at: [f64; 3],
        x: [f64; 3],
    },
    Offset {
        face: FaceDto,
        d: f64,
    },
    Move {
        faces: Vec<FaceDto>,
        shift: [f64; 3],
    },
    Draft {
        faces: Vec<FaceDto>,
        neutral: [f64; 3],
        pull: [f64; 3],
        angle: f64,
    },
    Delete {
        face: FaceDto,
    },
    FullRound {
        face: FaceDto,
        #[serde(default)]
        other: bool,
    },
    /// A screw boss: where, which way, its sizes, its hole and ribs.
    Boss {
        at: [f64; 3],
        dir: [f64; 3],
        diameter: f64,
        height: f64,
        draft: f64,
        hole_diameter: f64,
        hole_depth: f64,
        ribs: usize,
        rib_thickness: f64,
        rib_length: f64,
        rib_offset: f64,
    },
    /// A lip or groove on a rim face.
    Lip {
        face: FaceDto,
        width: f64,
        height: f64,
        groove: bool,
        gap: f64,
        outside: bool,
    },
    Thicken {
        d: f64,
    },
    /// Walls bent up on edges of a sheet.
    EdgeWalls {
        edges: Vec<EdgeDto>,
        angle: f64,
        radius: f64,
        length: f64,
        inset: [f64; 2],
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        within: bool,
        relief: f64,
    },
    /// A wall of a sheet bent along a line beside an edge; `lies` tells where in the bend the
    /// line is (0 its middle, 1 its beginning, 2 its end).
    Bent {
        edge: EdgeDto,
        away: f64,
        angle: f64,
        radius: f64,
        #[serde(default)]
        lies: u8,
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        other: bool,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        jog: Option<f64>,
        rule: crate::flat::RuleDto,
    },
    Tabs {
        edge: EdgeDto,
        count: usize,
        width: f64,
        length: f64,
        margin: f64,
        chamfer: f64,
    },
    /// What a punch forms in a wall of a sheet: a `dimple`, `bead`, `louver`, `bridge` or
    /// `collar`, its middle at `at`; one, or `count` of them `pitch` apart along and across it.
    Formed {
        face: FaceDto,
        kind: String,
        at: [f64; 3],
        #[serde(default)]
        turned: f64,
        #[serde(default)]
        length: f64,
        width: f64,
        height: f64,
        radius: f64,
        draft: f64,
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        down: bool,
        gap: f64,
        count: [usize; 2],
        pitch: [f64; 2],
    },
    Slots {
        face: FaceDto,
        through: SourceDto,
        room: f64,
    },
    /// The body made sheet metal.
    ToSheet {
        face: FaceDto,
        bends: Vec<EdgeDto>,
        thickness: f64,
        radius: f64,
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        outside: bool,
        gap: f64,
        relief: f64,
    },
    /// The body made larger or smaller, by one factor (the first) or with `each` by three.
    Scale {
        about: [f64; 3],
        by: [f64; 3],
        each: bool,
    },
    Flex {
        flex: crate::flexed::Flexed,
    },
    Extend {
        edge: EdgeDto,
        d: f64,
    },
    Trim {
        tool: SourceDto,
        inside: bool,
    },
    Match {
        edge: EdgeDto,
        to: SourceDto,
        onto: EdgeDto,
        continuity: usize,
        keep_far: bool,
    },
    /// A face shaped by its control points: at least so many each way, what its shared and
    /// free edges keep, and the points moved (their places and by how much).
    Sculpt {
        face: FaceDto,
        points: [usize; 2],
        shared: usize,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        free: Option<usize>,
        moves: Vec<(usize, usize, [f64; 3])>,
    },
    Mirror {
        point: [f64; 3],
        normal: [f64; 3],
        #[serde(default, skip_serializing_if = "Option::is_none")]
        face: Option<FaceDto>,
    },
}

#[derive(Serialize, Deserialize)]
#[allow(clippy::large_enum_variant)]
enum GeomDto {
    Box {
        sx: f64,
        sy: f64,
        sz: f64,
    },
    Cylinder {
        r: f64,
        h: f64,
    },
    Sphere {
        r: f64,
    },
    Cone {
        r: f64,
        h: f64,
    },
    Torus {
        major: f64,
        minor: f64,
    },
    Sketch {
        plane: PlaneDto,
        sketch: nurbix_solver::Sketch,
        depth: f64,
        /// Present for revolved sketches: (axis, angle in degrees).
        #[serde(default)]
        revolve: Option<(String, f64)>,
        /// Present for lofted sketches: (end scale, twist in degrees).
        #[serde(default)]
        loft: Option<(f64, f64)>,
        /// Present for shelled sketches: (wall, floor).
        #[serde(default)]
        shell: Option<(f64, f64)>,
        /// Present for piped sketches: (radius, wall).
        #[serde(default)]
        pipe: Option<(f64, f64)>,
        /// Present for weldments: the index of the standard section.
        #[serde(default)]
        weldment: Option<usize>,
        /// Present for drafted extrusions: angle in degrees.
        #[serde(default)]
        draft: Option<f64>,
        /// The loops left as flat faces.
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        flat: bool,
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        curves: bool,
        /// Present for roofs: the slope in degrees.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        roof: Option<f64>,
        /// Present for ribs: the thickness.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        rib: Option<f64>,
        /// Present for sketches wrapped round a face: how far off it.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        wrap: Option<f64>,
        /// True for swept sketches.
        #[serde(default)]
        sweep: bool,
        /// Swept sketches with a turning / scaling section: (twist degrees, end scale).
        #[serde(default)]
        sweep_twist: Option<(f64, f64)>,
        #[serde(default)]
        sweep_rise: Option<f64>,
        #[serde(default)]
        sweep_path3: Vec<[f64; 3]>,
        /// A sweep path along model edges (plane coordinates) and the points where it turns
        /// sharply.
        #[serde(default)]
        sweep_edge_path: Vec<[f64; 3]>,
        #[serde(default)]
        sweep_edge_corners: Vec<usize>,
        /// Present for helical sweeps: (pitch, turns).
        #[serde(default)]
        helix: Option<(f64, f64)>,
        /// A hole made to a standard, the sketch made from it.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        hole: Option<crate::hole::HoleSpec>,
        /// The face it lies on: the face, and a point and the normal of its plane.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        on: Option<(FaceDto, [f64; 3], [f64; 3])>,
        /// What it lies on when that is not the body it is used on.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        base: Option<BaseDto>,
        #[serde(default, skip_serializing_if = "EndDto::is_blind")]
        end: EndDto,
        /// The picture it is drawn over.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        picture: Option<PictureDto>,
    },
    /// Made from other bodies.
    Linked {
        from: Vec<SourceDto>,
        make: MakeDto,
    },
    /// STEP text of a single solid.
    Brep {
        step: String,
    },
    Mesh {
        vertices: Vec<[f64; 3]>,
        triangles: Vec<[u32; 3]>,
    },
    /// A freeform body: the points of its cage, its faces, sharp edges and sharp corners.
    Freeform {
        points: Vec<[f64; 3]>,
        faces: Vec<Vec<u32>>,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        sharp: Vec<[u32; 2]>,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        corners: Vec<u32>,
    },
    Fillet {
        base: Box<OperandDto>,
        edge: usize,
        /// Midpoint and direction of the edge, so the fillet can follow it after edits.
        #[serde(default)]
        edge_sig: Option<([f64; 3], [f64; 3])>,
        /// The two faces the edge lies between (their names, hashed) and which of the edges
        /// between them it is.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        edge_faces: Option<([u64; 2], u32)>,
        size: f64,
        /// End size of a variable-radius fillet.
        #[serde(default)]
        size_end: Option<f64>,
        chamfer: bool,
        /// A chamfer not alike on both faces.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        bevel: Option<BevelDto>,
        /// The faces' curvature runs on into the round.
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        smooth: bool,
        /// The edges that run on smoothly from `edge` are rounded too.
        #[serde(default)]
        chain: bool,
        /// More edges rounded in the same step.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        more: Vec<EdgeDto>,
    },
    Shell {
        base: Box<OperandDto>,
        thickness: f64,
        /// Open faces as (outward normal, plane offset).
        open: Vec<([f64; 3], f64)>,
        /// The names (hashed) of the open faces, beside `open`.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        open_names: Vec<Option<u64>>,
    },
    /// A direct edit of faces of `base`.
    FaceEdit {
        base: Box<OperandDto>,
        edit: FaceEditDto,
    },
    /// A standard part made from its size.
    Fastener {
        fastener: crate::fastener::Fastener,
    },
    /// A modelled thread's groove (a tool).
    Thread {
        thread: crate::thread::Thread,
    },
    /// A gear, a bearing, a key… made from its sizes.
    Element {
        element: Box<crate::element::Element>,
    },
    /// A sheet metal part: base sizes, bend radius, K-factor and the flanges of its edges
    /// (edge, insets at its two ends, bends as angle and straight length).
    SheetMetal {
        width: f64,
        length: f64,
        thickness: f64,
        radius: f64,
        k_factor: f64,
        /// The shop's bend table, in place of the K-factor.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        table: Option<crate::flat::TableDto>,
        flanges: Vec<FlangeDto>,
        /// The base drawn in a sketch: its outer loop, then its holes, each as segments (lines
        /// `[x0, y0, x1, y1]`, arcs `[cx, cy, r, a0, a1]`); none for the rectangle.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        base: Option<Vec<Vec<Vec<f64>>>>,
        /// The corner relief where two flanges meet (0 for none).
        #[serde(default, skip_serializing_if = "is_zero_f")]
        relief: f64,
    },
    /// Copies of the boolean step `seed` (counted from the bottom of the main line) of `base`,
    /// and of those in `more`.
    Pattern {
        base: Box<OperandDto>,
        seed: u32,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        more: Vec<u32>,
        kind: crate::pattern::PatternKind,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        skip: Vec<[i32; 2]>,
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        at_once: bool,
    },
    FilletCorner {
        base: Box<OperandDto>,
        vertex: [f64; 3],
        size: f64,
    },
    Boolean {
        a: Box<OperandDto>,
        b: Box<OperandDto>,
        op: String,
    },
}

#[derive(Serialize, Deserialize)]
struct OperandDto {
    geom: GeomDto,
    xf: XformDto,
}

#[derive(Serialize, Deserialize)]
struct BodyDto {
    id: u64,
    name: String,
    /// None: as its component's definition has it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    geom: Option<GeomDto>,
    xf: XformDto,
    pos: [f64; 3],
    #[serde(default)]
    rot: [f64; 3],
    color: [f32; 3],
    #[serde(default = "unit_density")]
    density: f64,
    /// The body's mate as files held it before a body could have several.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    mate: Option<MateDto>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    mates: Vec<MateDto>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    callouts: Vec<CalloutDto>,
    #[serde(default, skip_serializing_if = "crate::lookfile::LooksDto::is_empty")]
    looks: crate::lookfile::LooksDto,
    #[serde(default, skip_serializing_if = "Card::is_empty")]
    card: Card,
    visible: bool,
    /// Hidden because a boolean took the body in.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    used: bool,
    /// How many of the last features of `geom` are rolled back.
    #[serde(default, skip_serializing_if = "is_zero")]
    rolled_back: usize,
    /// The component it belongs to and its place there.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    member: Option<(u64, u32)>,
}

/// The components of a project (see `crate::assembly`).
#[derive(Serialize, Deserialize)]
struct AssemblyDto {
    definitions: Vec<DefDto>,
    components: Vec<CompDto>,
}

#[derive(Serialize, Deserialize)]
struct DefDto {
    id: u64,
    name: String,
    #[serde(default, skip_serializing_if = "Card::is_empty")]
    card: Card,
    /// Its bodies, in its own frame, each numbered by its place.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    bodies: Vec<BodyDto>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    bindings: Vec<Binding>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    parts: Vec<PlaceDto>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    mates: Vec<JointDto>,
    /// The file it is of, and a number for what was in it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    file: Option<(String, u64)>,
    /// The member of the family in that file.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    family_member: Option<String>,
    /// The definition whose file it came with, and its number there.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    within: Option<(u64, u64)>,
    /// The definition it follows.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    like: Option<LikeDto>,
}

#[derive(Serialize, Deserialize)]
struct LikeDto {
    definition: u64,
    #[serde(default, skip_serializing_if = "is_false")]
    mirrored: bool,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    parts: Vec<StandDto>,
}

/// The definition `definition` stands at `slot` for `of`.
#[derive(Serialize, Deserialize)]
struct StandDto {
    slot: u32,
    of: u64,
    definition: u64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    across: Option<([f64; 3], [f64; 3])>,
}

fn like_to(l: &crate::variant::Like) -> LikeDto {
    let parts = l.parts.iter().map(|(slot, s)| StandDto {
        slot: *slot,
        of: s.of,
        definition: s.def,
        across: s.across,
    });
    LikeDto {
        definition: l.of,
        mirrored: l.mirrored,
        parts: parts.collect(),
    }
}

fn like_from(l: LikeDto) -> crate::variant::Like {
    let stand = |s: StandDto| crate::variant::Stand {
        of: s.of,
        def: s.definition,
        across: s.across,
    };
    crate::variant::Like {
        of: l.definition,
        mirrored: l.mirrored,
        parts: l.parts.into_iter().map(|s| (s.slot, stand(s))).collect(),
    }
}

#[derive(Serialize, Deserialize)]
struct PlaceDto {
    slot: u32,
    definition: u64,
    name: String,
    at: XformDto,
    /// It is flexible, and stands so.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    flexible: Option<PosesDto>,
}

/// How a flexible component stands: where what moves in it is, by its place in the
/// definition, its mates' values, and the flexible components in it.
#[derive(Serialize, Deserialize)]
pub(crate) struct PosesDto {
    at: Vec<(u32, XformDto)>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    values: Vec<ValueDto>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    inside: Vec<(u32, PosesDto)>,
}

#[derive(Serialize, Deserialize)]
struct ValueDto {
    from: Vec<u32>,
    to: Vec<u32>,
    kind: String,
    /// A turn or a place along something; of a screw both; or a point on a face.
    value: Vec<f64>,
}

pub(crate) fn poses_to(p: &Poses) -> PosesDto {
    let value = |v: &crate::assembly::Value| ValueDto {
        from: v.from.clone(),
        to: v.to.clone(),
        kind: v.kind.code().into(),
        value: match v.state {
            State::Gap(g) => vec![g],
            State::Screw(g, a) => vec![g, a],
            State::On(p) => p.to_vec(),
        },
    };
    PosesDto {
        at: p.at.iter().map(|(k, x)| (*k, xf_to(x))).collect(),
        values: p.values.iter().map(value).collect(),
        inside: p.kids.iter().map(|(k, p)| (*k, poses_to(p))).collect(),
    }
}

pub(crate) fn poses_from(p: PosesDto) -> Poses {
    let value = |v: ValueDto| {
        Some(crate::assembly::Value {
            kind: MateKind::from_code(&v.kind),
            state: match v.value[..] {
                [g] => State::Gap(g),
                [g, a] => State::Screw(g, a),
                [x, y, z] => State::On([x, y, z]),
                _ => return None,
            },
            from: v.from,
            to: v.to,
        })
    };
    Poses {
        at: p.at.iter().map(|(k, x)| (*k, xf_from(x))).collect(),
        values: p.values.into_iter().filter_map(value).collect(),
        kids: (p.inside.into_iter())
            .map(|(k, p)| (k, poses_from(p)))
            .collect(),
    }
}

#[derive(Serialize, Deserialize)]
struct JointDto {
    from: Vec<u32>,
    to: Vec<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    lead: Option<Vec<u32>>,
    mate: MateDto,
}

#[derive(Serialize, Deserialize)]
struct CompDto {
    id: u64,
    definition: u64,
    name: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    parent: Option<u64>,
    slot: u32,
    at: XformDto,
    #[serde(default, skip_serializing_if = "is_false")]
    flexible: bool,
    /// How it stands when it is not open, of one written while it was.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    held: Option<PosesDto>,
    /// The definition it is of when it is not open, while it stands as the one that follows.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    apart: Option<u64>,
}

fn is_false(b: &bool) -> bool {
    !b
}

fn is_zero(n: &usize) -> bool {
    *n == 0
}

/// A sheet metal flange: its edge, its insets at the edge's two ends, its bends (angle and
/// straight length after it).
type FlangeDto = (usize, [f64; 2], Vec<(f64, f64)>);

fn is_zero_f(v: &f64) -> bool {
    *v == 0.0
}

/// A profile as loops of segments: lines four numbers, arcs five.
fn profile_to(p: &nurbix_brep::Profile) -> Vec<Vec<Vec<f64>>> {
    use nurbix_brep::profile::Seg2;
    std::iter::once(&p.outer)
        .chain(p.holes.iter())
        .map(|l| {
            l.segs
                .iter()
                .map(|s| match *s {
                    Seg2::Line { a, b } => vec![a[0], a[1], b[0], b[1]],
                    Seg2::Arc { center, r, a0, a1 } => vec![center[0], center[1], r, a0, a1],
                })
                .collect()
        })
        .collect()
}

fn profile_from(loops: Vec<Vec<Vec<f64>>>) -> Option<nurbix_brep::Profile> {
    use nurbix_brep::profile::{Loop2, Seg2};
    let mut loops = loops.into_iter().map(|l| {
        l.into_iter()
            .map(|v| match v.as_slice() {
                [x0, y0, x1, y1] => Some(Seg2::Line {
                    a: [*x0, *y0],
                    b: [*x1, *y1],
                }),
                [cx, cy, r, a0, a1] => Some(Seg2::Arc {
                    center: [*cx, *cy],
                    r: *r,
                    a0: *a0,
                    a1: *a1,
                }),
                _ => None,
            })
            .collect::<Option<Vec<_>>>()
            .map(|segs| Loop2 { segs })
    });
    let outer = loops.next()??;
    let holes = loops.collect::<Option<Vec<_>>>()?;
    Some(nurbix_brep::Profile { outer, holes })
}

#[derive(Serialize, Deserialize)]
struct MateDto {
    /// "face", "axis", "angle", "slider", "flush", "parallel", "perpendicular", "tangent" or
    /// "tangent-plane"
    kind: String,
    origin: [f64; 3],
    dir: [f64; 3],
    to: u64,
    to_origin: [f64; 3],
    to_dir: [f64; 3],
    #[serde(default)]
    gap: f64,
    #[serde(default)]
    twist: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    limits: Option<[f64; 2]>,
    /// Hinges: the place along the anchor axis.
    #[serde(default, skip_serializing_if = "is_zero_f")]
    along: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    follow: Option<FollowDto>,
    /// What it was made on, of the body and of its anchor.
    #[serde(default, skip_serializing_if = "TieDto::is_none")]
    on: TieDto,
    #[serde(default, skip_serializing_if = "TieDto::is_none")]
    to_on: TieDto,
}

/// See [`crate::model::Tie`].
#[derive(Serialize, Deserialize, Default)]
struct TieDto {
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    faces: Vec<FaceDto>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    edges: Vec<EdgeDto>,
    #[serde(default, skip_serializing_if = "is_zero_f")]
    radius: f64,
}

impl TieDto {
    fn is_none(&self) -> bool {
        self.faces.is_empty() && self.edges.is_empty()
    }
}

/// A coupled mate's leader and ratio (see [`crate::model::Follow`]).
#[derive(Serialize, Deserialize)]
struct FollowDto {
    /// "gear", "belt", "rack-pinion" or "screw"
    kind: String,
    body: u64,
    mate: usize,
    a: f64,
    #[serde(default)]
    b: f64,
    #[serde(default)]
    offset: f64,
}

fn unit_density() -> f64 {
    1.0
}

#[derive(Serialize, Deserialize)]
struct FileDto {
    format: String,
    version: u32,
    bodies: Vec<BodyDto>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    assembly: Option<AssemblyDto>,
    /// Written only when not the defaults (files without it read as the defaults).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    drawing: Option<DrawingDto>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    exploded: Option<ExplodedDto>,
    /// The drawing's sheets after the first.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    sheets: Vec<DrawingDto>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    references: Vec<RefDto>,
    /// Parameters: name and expression, in order.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    parameters: Vec<(String, String)>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    bindings: Vec<Binding>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    configurations: Vec<Configuration>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    active: Option<usize>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    rules: Vec<crate::rules::Rule>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    feature: Option<crate::own::Recipe>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    machining: Option<crate::job::Job>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    turning: Option<crate::lathe::Job>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    wire_cutting: Option<crate::wire_job::Job>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    nesting: Option<crate::nesting::Nesting>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    render: Option<crate::studio::Setup>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    film: Option<crate::film::Film>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    motion: Option<crate::mechanism::Study>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    strength: Vec<crate::strength::Study>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    chains: Vec<crate::chain::Chain>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    approval: Vec<crate::approval::Step>,
    #[serde(default, skip_serializing_if = "crate::cutting::Stock::usual")]
    stock: crate::cutting::Stock,
}

/// A reference plane (`a` origin, `b` normal, `c` x), axis (`a` point, `b` direction) or
/// point (`a`).
#[derive(Serialize, Deserialize)]
struct RefDto {
    /// (none in files written before references were followed)
    #[serde(default)]
    id: u64,
    name: String,
    kind: String,
    a: [f64; 3],
    #[serde(default)]
    b: [f64; 3],
    #[serde(default)]
    c: [f64; 3],
    #[serde(default = "yes")]
    visible: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    from: Option<RecipeDto>,
}

fn yes() -> bool {
    true
}

/// A sheet of the drawing (see `nurbix_mesh::drawing::Setup`).
#[derive(Serialize, Deserialize)]
struct DrawingDto {
    position: f64,
    flatness: f64,
    perpendicularity: f64,
    general: String,
    #[serde(default, skip_serializing_if = "String::is_empty")]
    name: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    format: Option<FormatDto>,
    /// The bodies drawn; those visible when absent.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    bodies: Option<Vec<u64>>,
    /// The views; when absent the front, top, left and isometric ones, with those of the four
    /// fields after this.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    views: Option<Vec<ShownDto>>,
    /// Section A, detail B, auxiliary C and broken D, as files had them before they had
    /// `views` (read only).
    #[serde(default, skip_serializing)]
    section: Option<SectionDto>,
    #[serde(default, skip_serializing)]
    detail: Option<DetailDto>,
    #[serde(default, skip_serializing)]
    auxiliary: Option<[f64; 3]>,
    #[serde(default, skip_serializing)]
    broken: Option<[f64; 2]>,
    /// The title block's fields, when any is filled in.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    title: Option<TitleDto>,
    /// Views moved by hand: name and offset on the sheet.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    offsets: Vec<(String, [f64; 2])>,
    /// Dimensions and callouts hidden or moved by hand.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    edits: Vec<EditDto>,
    /// "chain" or "ordinate"; baseline when absent.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    dim_style: String,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    symbols: Vec<SymbolDto>,
    /// Without the dimensions the program makes by itself.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    bare: bool,
    /// The dimensions placed by hand.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    placed: Vec<PlacedDto>,
    /// Without what is given to the model's faces.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    without_model: bool,
    /// The view and the place given by hand to some of that.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    given: Vec<GivenAtDto>,
    /// The view whose holes are in a table (the one with most of them when empty).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    hole_table: Option<String>,
    /// The bends of a flat pattern in a table.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    bend_table: bool,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    cut_table: bool,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    exploded: bool,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    revisions: Vec<RevisionDto>,
    /// What moves drawn a second time, with a mate at another value.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    others: Vec<OtherDto>,
}

/// How the model comes apart, step by step.
#[derive(Serialize, Deserialize)]
struct ExplodedDto {
    steps: Vec<BlastDto>,
    #[serde(default = "yes")]
    trails: bool,
}

#[derive(Serialize, Deserialize)]
struct BlastDto {
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    bodies: Vec<u64>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    components: Vec<u64>,
    by: [f64; 3],
}

fn exploded_to(e: &nurbix_mesh::drawing::Exploded) -> Option<ExplodedDto> {
    let step = |s: &nurbix_mesh::drawing::Blast| BlastDto {
        bodies: s.bodies.clone(),
        components: s.comps.clone(),
        by: s.by,
    };
    (*e != Default::default()).then(|| ExplodedDto {
        steps: e.steps.iter().map(step).collect(),
        trails: e.trails,
    })
}

fn exploded_of(e: ExplodedDto) -> nurbix_mesh::drawing::Exploded {
    let step = |s: BlastDto| nurbix_mesh::drawing::Blast {
        bodies: s.bodies,
        comps: s.components,
        by: s.by,
        ..Default::default()
    };
    nurbix_mesh::drawing::Exploded {
        steps: e.steps.into_iter().map(step).collect(),
        trails: e.trails,
    }
}

#[derive(Serialize, Deserialize)]
struct OtherDto {
    body: u64,
    mate: usize,
    value: f64,
}

/// A row of a sheet's table of revisions.
#[derive(Serialize, Deserialize, Default)]
#[serde(default)]
struct RevisionDto {
    mark: String,
    what: String,
    date: String,
    by: String,
}

#[derive(Serialize, Deserialize)]
struct GivenAtDto {
    key: String,
    view: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    place: Option<[f64; 3]>,
}

/// PMI given to faces of a body (see `crate::callout::Callout`): one of the kinds.
#[derive(Serialize, Deserialize)]
struct CalloutDto {
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    on: Vec<FaceDto>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    to: Option<FaceDto>,
    dir: [f64; 3],
    up: [f64; 3],
    place: [f64; 3],
    says: SaysDto,
}

#[derive(Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
enum SaysDto {
    Datum(String),
    Size {
        #[serde(default, skip_serializing_if = "Option::is_none")]
        radius: Option<bool>,
        #[serde(default, skip_serializing_if = "String::is_empty")]
        before: String,
        #[serde(default, skip_serializing_if = "String::is_empty")]
        after: String,
        /// "plain" when absent, "basic", "reference".
        #[serde(default, skip_serializing_if = "String::is_empty")]
        look: String,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        limits: Option<[f64; 2]>,
    },
    Frame {
        what: String,
        zone: f64,
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        round: bool,
        /// "max" or "least".
        #[serde(default, skip_serializing_if = "String::is_empty")]
        material: String,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        datums: Vec<(String, String)>,
    },
    /// Ra; "required" or "prohibited" removal of material.
    Finish(f64, String),
    Note(String),
}

fn callout_to(c: &crate::callout::Callout) -> CalloutDto {
    use crate::callout::Says;
    use nurbix_mesh::drawing::{placed::Look, Removal};
    let v = |p: nurbix_nurbs::Vec3| [p.x, p.y, p.z];
    CalloutDto {
        on: c.on.iter().map(face_to).collect(),
        to: c.to.as_ref().map(face_to),
        dir: v(c.dir),
        up: v(c.up),
        place: c.place,
        says: match &c.says {
            Says::Datum(l) => SaysDto::Datum(l.clone()),
            Says::Note(t) => SaysDto::Note(t.clone()),
            Says::Finish(ra, how) => SaysDto::Finish(
                *ra,
                match how {
                    Removal::Any => "",
                    Removal::Required => "required",
                    Removal::Prohibited => "prohibited",
                }
                .into(),
            ),
            Says::Size(s) => SaysDto::Size {
                radius: s.radius,
                before: s.before.clone(),
                after: s.after.clone(),
                look: if s.look == Look::default() {
                    String::new()
                } else {
                    s.look.name().into()
                },
                limits: s.limits,
            },
            Says::Frame(f) => SaysDto::Frame {
                what: f.what.key().into(),
                zone: f.zone,
                round: f.round,
                material: f.material.key().into(),
                datums: f
                    .datums
                    .iter()
                    .map(|(d, m)| (d.clone(), m.key().into()))
                    .collect(),
            },
        },
    }
}

fn callout_from(c: CalloutDto) -> Result<crate::callout::Callout, String> {
    use crate::callout::{Callout, Says, Size};
    use nurbix_mesh::drawing::gdt::{Characteristic, Frame, Material};
    use nurbix_mesh::drawing::{placed::Look, Removal};
    let v = |p: [f64; 3]| nurbix_nurbs::Vec3::new(p[0], p[1], p[2]);
    let material = |s: &str| Material::of_key(s).ok_or_else(|| format!("material '{s}'"));
    Ok(Callout {
        on: c.on.into_iter().map(face_from).collect(),
        to: c.to.map(face_from),
        dir: v(c.dir),
        up: v(c.up),
        place: c.place,
        says: match c.says {
            SaysDto::Datum(l) => Says::Datum(l),
            SaysDto::Note(t) => Says::Note(t),
            SaysDto::Finish(ra, how) => Says::Finish(
                ra,
                match how.as_str() {
                    "required" => Removal::Required,
                    "prohibited" => Removal::Prohibited,
                    _ => Removal::Any,
                },
            ),
            SaysDto::Size {
                radius,
                before,
                after,
                look,
                limits,
            } => Says::Size(Size {
                radius,
                before,
                after,
                look: Look::of_name(&look).unwrap_or_default(),
                limits,
            }),
            SaysDto::Frame {
                what,
                zone,
                round,
                material: at,
                datums,
            } => Says::Frame(Frame {
                what: Characteristic::of_key(&what).ok_or_else(|| format!("tolerance '{what}'"))?,
                zone,
                round,
                material: material(&at)?,
                datums: datums
                    .into_iter()
                    .map(|(d, m)| Ok((d, material(&m)?)))
                    .collect::<Result<_, String>>()?,
            }),
        },
    })
}

/// A dimension placed by hand (see `nurbix_mesh::drawing::placed::Placed`).
#[derive(Serialize, Deserialize)]
struct PlacedDto {
    view: String,
    of: Vec<TargetDto>,
    /// "horizontal" when absent, "vertical", "aligned".
    #[serde(default, skip_serializing_if = "String::is_empty")]
    way: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    radius: Option<bool>,
    place: [f64; 3],
    #[serde(default, skip_serializing_if = "String::is_empty")]
    before: String,
    #[serde(default, skip_serializing_if = "String::is_empty")]
    after: String,
    /// "plain" when absent, "basic", "reference".
    #[serde(default, skip_serializing_if = "String::is_empty")]
    look: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    limits: Option<[f64; 2]>,
}

/// What of a body a dimension holds to: an edge, one of its ends ("start", "end") or a face.
#[derive(Serialize, Deserialize)]
struct TargetDto {
    body: u64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    edge: Option<EdgeDto>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    end: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    face: Option<FaceDto>,
}

fn target_dto(t: &nurbix_mesh::drawing::placed::Target) -> TargetDto {
    use crate::holding::{edge_ref, face_ref};
    use nurbix_mesh::drawing::placed::On;
    let (edge, end, face) = match &t.on {
        On::Edge(e) => (Some(edge_to(&edge_ref(e))), None, None),
        On::End(e, end) => {
            let which = if *end { "end" } else { "start" };
            (Some(edge_to(&edge_ref(e))), Some(which.into()), None)
        }
        On::Face(f) => (None, None, Some(face_to(&face_ref(f)))),
    };
    TargetDto {
        body: t.body,
        edge,
        end,
        face,
    }
}

fn target_of(t: TargetDto) -> Option<nurbix_mesh::drawing::placed::Target> {
    use crate::holding::{edge_key, face_key};
    use nurbix_mesh::drawing::placed::{On, Target};
    let on = match (t.edge, t.face) {
        (Some(e), _) => {
            let e = edge_key(&edge_from(e));
            match t.end.as_deref() {
                Some(which) => On::End(e, which == "end"),
                None => On::Edge(e),
            }
        }
        (None, Some(f)) => On::Face(face_key(&face_from(f))),
        _ => return None,
    };
    Some(Target { body: t.body, on })
}

fn placed_dto(d: &nurbix_mesh::drawing::placed::Placed) -> PlacedDto {
    use nurbix_mesh::drawing::placed::{Look, Way};
    let unless = |usual: bool, name: &str| {
        if usual {
            String::new()
        } else {
            name.into()
        }
    };
    PlacedDto {
        view: d.view.clone(),
        of: d.of.iter().map(target_dto).collect(),
        way: unless(d.way == Way::default(), d.way.name()),
        radius: d.radius,
        place: d.place,
        before: d.before.clone(),
        after: d.after.clone(),
        look: unless(d.look == Look::default(), d.look.name()),
        limits: d.limits,
    }
}

fn placed_of(d: PlacedDto) -> Option<nurbix_mesh::drawing::placed::Placed> {
    use nurbix_mesh::drawing::placed::{Look, Placed, Way};
    let of: Vec<_> = d.of.into_iter().map(target_of).collect::<Option<_>>()?;
    let sound = finite(&d.place) && d.limits.is_none_or(|l| finite(&l));
    (sound && (1..=2).contains(&of.len())).then(|| Placed {
        view: d.view,
        of,
        way: Way::of_name(&d.way).unwrap_or_default(),
        radius: d.radius,
        place: d.place,
        before: d.before,
        after: d.after,
        look: Look::of_name(&d.look).unwrap_or_default(),
        limits: d.limits,
    })
}

/// The paper of a sheet, its scale and its projection.
#[derive(Serialize, Deserialize)]
struct FormatDto {
    /// "A4" … "A0", "ANSI A" … "ANSI E"
    paper: String,
    #[serde(default)]
    portrait: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    scale: Option<f64>,
    #[serde(default)]
    third_angle: bool,
    /// "everywhere" or "nowhere"; as is usual when empty
    #[serde(default, skip_serializing_if = "String::is_empty")]
    hidden: String,
}

/// A view on a sheet: what kind it is ("front" … "isometric", "section", "detail",
/// "auxiliary", "broken") and what that kind has.
#[derive(Serialize, Deserialize, Default)]
struct ShownDto {
    kind: String,
    #[serde(default, skip_serializing_if = "String::is_empty")]
    letter: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    scale: Option<f64>,
    /// The name of the view it is taken from.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    of: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    section: Option<SectionDto>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    detail: Option<DetailDto>,
    /// The direction an auxiliary view looks along, and the one it has upwards.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    dir: Option<[f64; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    up: Option<[f64; 3]>,
    /// A broken view's band (shares of the width).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    band: Option<[f64; 2]>,
    /// The pieces of a side opened down to a depth.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    open: Vec<OpeningDto>,
}

/// A piece of a view opened: its outline (shares of the view's width and height) and how deep
/// (along the world axis the view looks along; to the middle if none).
#[derive(Serialize, Deserialize)]
struct OpeningDto {
    outline: Vec<[f64; 2]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    depth: Option<f64>,
}

fn finite(v: &[f64]) -> bool {
    v.iter().all(|x| x.is_finite())
}

fn shown_dto(v: &nurbix_mesh::drawing::Shown) -> ShownDto {
    use nurbix_mesh::drawing::Drawn;
    let mut dto = ShownDto {
        letter: v.letter.clone(),
        scale: v.scale,
        of: v.parent().unwrap_or_default(),
        open: (v.open.iter())
            .map(|o| OpeningDto {
                outline: o.outline.clone(),
                depth: o.depth,
            })
            .collect(),
        ..ShownDto::default()
    };
    let kind = match &v.drawn {
        Drawn::Side(s) => s.name(),
        Drawn::Section(s) => {
            dto.section = Some(SectionDto {
                horizontal: s.horizontal,
                at: s.at,
                flip: s.flip,
                step: s.step,
                bend: s.bend,
                half: s.half.map(|h| HalfDto {
                    at: h.at,
                    past: h.past,
                }),
            });
            "section"
        }
        Drawn::Detail(d) => {
            dto.detail = Some(DetailDto {
                view: 0,
                centre: d.centre,
                radius: d.radius,
                factor: d.factor,
            });
            "detail"
        }
        Drawn::Auxiliary { dir, up } => {
            (dto.dir, dto.up) = (Some(*dir), *up);
            "auxiliary"
        }
        Drawn::Broken(b) => {
            dto.band = Some([b.from, b.to]);
            "broken"
        }
    };
    dto.kind = kind.to_ascii_lowercase();
    dto
}

fn section_of(s: SectionDto, of: nurbix_mesh::drawing::Side) -> nurbix_mesh::drawing::Section {
    nurbix_mesh::drawing::Section {
        of,
        horizontal: s.horizontal,
        at: s.at.filter(|x| x.is_finite()),
        flip: s.flip,
        step: s.step.filter(|v| finite(v)),
        bend: s.bend.filter(|v| finite(v)),
        half: s.half.map(|h| nurbix_mesh::drawing::Half {
            at: h.at.filter(|x| x.is_finite()),
            past: h.past,
        }),
    }
}

fn detail_of(d: DetailDto, of: String) -> Option<nurbix_mesh::drawing::Detail> {
    finite(&[d.centre[0], d.centre[1], d.radius, d.factor]).then_some(
        nurbix_mesh::drawing::Detail {
            of,
            centre: d.centre,
            radius: d.radius,
            factor: d.factor,
        },
    )
}

fn direction(d: &[f64; 3]) -> bool {
    finite(d) && d.iter().any(|x| *x != 0.0)
}

fn shown_of(v: ShownDto) -> Option<nurbix_mesh::drawing::Shown> {
    use nurbix_mesh::drawing::{Broken, Drawn, Shown, Side};
    let side = Side::of_name(&v.of).filter(|s| s.flat());
    let drawn = match v.kind.as_str() {
        "section" => Drawn::Section(section_of(v.section?, side?)),
        "detail" => Drawn::Detail(detail_of(v.detail?, v.of)?),
        "auxiliary" => Drawn::Auxiliary {
            dir: v.dir.filter(direction)?,
            up: v.up.filter(direction),
        },
        "broken" => {
            let [from, to] = v.band.filter(|b| finite(b))?;
            Drawn::Broken(Broken {
                of: side?,
                from,
                to,
            })
        }
        k => Drawn::Side(
            Side::ALL
                .into_iter()
                .find(|s| s.name().eq_ignore_ascii_case(k))?,
        ),
    };
    let main = matches!(drawn, Drawn::Side(_));
    Some(Shown {
        letter: if main { String::new() } else { v.letter },
        drawn,
        scale: v.scale.filter(|s| s.is_finite() && *s > 0.0),
        open: (v.open.into_iter())
            .filter(|o| main && o.outline.len() > 2 && o.outline.iter().all(|p| finite(p)))
            .map(|o| nurbix_mesh::drawing::Opening {
                outline: o.outline,
                depth: o.depth.filter(|d| d.is_finite()),
            })
            .collect(),
    })
}

fn sheet_dto(d: &nurbix_mesh::drawing::Setup) -> DrawingDto {
    use nurbix_mesh::drawing::{DimStyle, Setup};
    let (t, f, usual) = (&d.tolerances, &d.format, Setup::default());
    DrawingDto {
        position: t.position,
        flatness: t.flatness,
        perpendicularity: t.perpendicularity,
        general: t.general.clone(),
        name: d.name.clone(),
        format: (*f != usual.format).then(|| FormatDto {
            paper: f.paper.name().into(),
            portrait: f.portrait,
            scale: f.scale,
            third_angle: f.third_angle,
            hidden: match f.hidden {
                nurbix_mesh::drawing::HiddenLines::Usual => String::new(),
                h => h.name().into(),
            },
        }),
        bodies: d.bodies.clone(),
        views: (d.views != usual.views).then(|| d.views.iter().map(shown_dto).collect()),
        section: None,
        detail: None,
        auxiliary: None,
        broken: None,
        title: (d.title != Default::default()).then(|| TitleDto {
            title: d.title.title.clone(),
            drawn_by: d.title.drawn_by.clone(),
            date: d.title.date.clone(),
            material: d.title.material.clone(),
            number: d.title.number.clone(),
            revision: d.title.revision.clone(),
            approved: d.title.approved.clone(),
        }),
        offsets: d.offsets.clone(),
        edits: d
            .edits
            .iter()
            .map(|e| EditDto {
                view: e.view.clone(),
                key: e.key.clone(),
                hidden: e.hidden,
                shift: e.shift,
            })
            .collect(),
        dim_style: match d.dim_style {
            DimStyle::Baseline => String::new(),
            DimStyle::Chain => "chain".into(),
            DimStyle::Ordinate => "ordinate".into(),
        },
        symbols: d.symbols.iter().map(symbol_dto).collect(),
        bare: d.bare,
        placed: d.placed.iter().map(placed_dto).collect(),
        without_model: d.without_model,
        given: d
            .given
            .iter()
            .map(|g| GivenAtDto {
                key: g.key.clone(),
                view: g.view.clone(),
                place: g.place,
            })
            .collect(),
        hole_table: d.hole_table.clone(),
        bend_table: d.bend_table,
        cut_table: d.cut_table,
        exploded: d.exploded,
        others: (d.others.iter())
            .map(|o| OtherDto {
                body: o.body,
                mate: o.mate,
                value: o.value,
            })
            .collect(),
        revisions: (d.revisions.iter())
            .map(|r| RevisionDto {
                mark: r.mark.clone(),
                what: r.what.clone(),
                date: r.date.clone(),
                by: r.by.clone(),
            })
            .collect(),
    }
}

fn setup_of(d: DrawingDto) -> nurbix_mesh::drawing::Setup {
    use nurbix_mesh::drawing::{
        Broken, DimStyle, Drawn, Edit, Format, HiddenLines, Paper, Setup, Shown, Side, TitleBlock,
        Tolerances,
    };
    let mut views = match d.views {
        Some(v) => v.into_iter().filter_map(shown_of).collect(),
        None => {
            // a file from before a sheet had any number of views
            let mut views = Setup::default().views;
            let old = [
                d.section
                    .map(|s| ("A", Drawn::Section(section_of(s, Side::Front)))),
                d.detail.and_then(|v| {
                    let of = [Side::Front, Side::Top, Side::Left][v.view.min(2)];
                    Some(("B", Drawn::Detail(detail_of(v, of.name().into())?)))
                }),
                d.auxiliary
                    .filter(direction)
                    .map(|dir| ("C", Drawn::Auxiliary { dir, up: None })),
                d.broken.filter(|b| finite(b)).map(|[from, to]| {
                    let of = Side::Front;
                    ("D", Drawn::Broken(Broken { of, from, to }))
                }),
            ];
            views.extend(old.into_iter().flatten().map(|(l, v)| Shown::new(l, v)));
            views
        }
    };
    // (a view is known by its name: each once)
    let mut names: Vec<String> = Vec::new();
    views.retain(|v: &Shown| {
        let name = v.name();
        let new = !names.contains(&name);
        names.push(name);
        new
    });
    Setup {
        name: d.name,
        format: d.format.map_or_else(Format::default, |f| Format {
            paper: Paper::of_name(&f.paper).unwrap_or_default(),
            portrait: f.portrait,
            scale: f.scale.filter(|s| s.is_finite() && *s > 0.0),
            third_angle: f.third_angle,
            hidden: HiddenLines::of_name(&f.hidden).unwrap_or_default(),
        }),
        bodies: d.bodies,
        views,
        tolerances: Tolerances {
            position: d.position,
            flatness: d.flatness,
            perpendicularity: d.perpendicularity,
            general: d.general,
        },
        title: d.title.map_or_else(Default::default, |t| TitleBlock {
            title: t.title,
            drawn_by: t.drawn_by,
            date: t.date,
            material: t.material,
            number: t.number,
            revision: t.revision,
            approved: t.approved,
        }),
        offsets: d.offsets.into_iter().filter(|(_, o)| finite(o)).collect(),
        edits: d
            .edits
            .into_iter()
            .filter(|e| e.shift.is_finite())
            .map(|e| Edit {
                view: e.view,
                key: e.key,
                hidden: e.hidden,
                shift: e.shift,
            })
            .collect(),
        dim_style: match d.dim_style.as_str() {
            "chain" => DimStyle::Chain,
            "ordinate" => DimStyle::Ordinate,
            _ => DimStyle::Baseline,
        },
        symbols: d.symbols.into_iter().filter_map(symbol_of).collect(),
        bare: d.bare,
        placed: d.placed.into_iter().filter_map(placed_of).collect(),
        hole_table: d.hole_table,
        bend_table: d.bend_table,
        cut_table: d.cut_table,
        exploded: d.exploded,
        others: (d.others.into_iter())
            .filter(|o| o.value.is_finite())
            .map(|o| nurbix_mesh::drawing::Other {
                body: o.body,
                mate: o.mate,
                value: o.value,
            })
            .collect(),
        revisions: (d.revisions.into_iter())
            .map(|r| nurbix_mesh::drawing::Revision {
                mark: r.mark,
                what: r.what,
                date: r.date,
                by: r.by,
            })
            .collect(),
        without_model: d.without_model,
        given: d
            .given
            .into_iter()
            .map(|g| nurbix_mesh::drawing::GivenAt {
                key: g.key,
                view: g.view,
                place: g.place.filter(|p| finite(p)),
            })
            .collect(),
    }
}

/// A surface texture or weld symbol on a drawing view (see `nurbix_mesh::drawing::Symbol`).
#[derive(Serialize, Deserialize)]
struct SymbolDto {
    view: String,
    at: [f64; 2],
    /// "roughness" (`ra`, `removal`: "any", "required", "prohibited") or a weld: "fillet",
    /// "square-butt", "single-v", "single-bevel" or "spot" (`size`, `other_side`,
    /// `all_around`)
    kind: String,
    #[serde(default)]
    ra: f64,
    #[serde(default, skip_serializing_if = "String::is_empty")]
    removal: String,
    #[serde(default)]
    size: f64,
    #[serde(default)]
    other_side: bool,
    #[serde(default)]
    all_around: bool,
}

const WELDS: [(nurbix_mesh::drawing::WeldKind, &str); 5] = [
    (nurbix_mesh::drawing::WeldKind::Fillet, "fillet"),
    (nurbix_mesh::drawing::WeldKind::SquareButt, "square-butt"),
    (nurbix_mesh::drawing::WeldKind::SingleV, "single-v"),
    (nurbix_mesh::drawing::WeldKind::SingleBevel, "single-bevel"),
    (nurbix_mesh::drawing::WeldKind::Spot, "spot"),
];

const REMOVALS: [(nurbix_mesh::drawing::Removal, &str); 3] = [
    (nurbix_mesh::drawing::Removal::Any, "any"),
    (nurbix_mesh::drawing::Removal::Required, "required"),
    (nurbix_mesh::drawing::Removal::Prohibited, "prohibited"),
];

fn symbol_dto(sym: &nurbix_mesh::drawing::Symbol) -> SymbolDto {
    use nurbix_mesh::drawing::SymbolKind;
    let mut dto = SymbolDto {
        view: sym.view.clone(),
        at: sym.at,
        kind: String::new(),
        ra: 0.0,
        removal: String::new(),
        size: 0.0,
        other_side: false,
        all_around: false,
    };
    match &sym.kind {
        SymbolKind::Roughness { ra, removal } => {
            dto.kind = "roughness".into();
            dto.ra = *ra;
            dto.removal = REMOVALS
                .iter()
                .find(|r| r.0 == *removal)
                .map_or("any", |r| r.1)
                .into();
        }
        SymbolKind::Weld {
            kind,
            size,
            other_side,
            all_around,
        } => {
            dto.kind = WELDS
                .iter()
                .find(|w| w.0 == *kind)
                .map_or("fillet", |w| w.1)
                .into();
            dto.size = *size;
            dto.other_side = *other_side;
            dto.all_around = *all_around;
        }
    }
    dto
}

fn symbol_of(d: SymbolDto) -> Option<nurbix_mesh::drawing::Symbol> {
    use nurbix_mesh::drawing::{Removal, Symbol, SymbolKind};
    if !d.at.iter().chain([&d.ra, &d.size]).all(|x| x.is_finite()) {
        return None;
    }
    let kind = if d.kind == "roughness" {
        SymbolKind::Roughness {
            ra: d.ra,
            removal: REMOVALS
                .iter()
                .find(|r| r.1 == d.removal)
                .map_or(Removal::Any, |r| r.0),
        }
    } else {
        SymbolKind::Weld {
            kind: WELDS.iter().find(|w| w.1 == d.kind)?.0,
            size: d.size,
            other_side: d.other_side,
            all_around: d.all_around,
        }
    };
    Some(Symbol {
        view: d.view,
        at: d.at,
        kind,
    })
}

#[derive(Serialize, Deserialize, Default)]
#[serde(default)]
struct TitleDto {
    title: String,
    drawn_by: String,
    date: String,
    material: String,
    number: String,
    revision: String,
    #[serde(default, skip_serializing_if = "String::is_empty")]
    approved: String,
}

#[derive(Serialize, Deserialize)]
struct EditDto {
    view: String,
    key: String,
    #[serde(default)]
    hidden: bool,
    #[serde(default)]
    shift: f64,
}

/// A section view of the drawing (see `nurbix_mesh::drawing::Section`).
#[derive(Serialize, Deserialize)]
struct SectionDto {
    horizontal: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    at: Option<f64>,
    #[serde(default)]
    flip: bool,
    /// A stepped cut: where along the line it steps and the line's place past it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    step: Option<[f64; 2]>,
    /// An aligned cut: where along the line it bends and by how many degrees.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    bend: Option<[f64; 2]>,
    /// A half section: where along the line it ends and which side of that is cut.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    half: Option<HalfDto>,
}

#[derive(Serialize, Deserialize)]
struct HalfDto {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    at: Option<f64>,
    #[serde(default)]
    past: bool,
}

/// A detail view of the drawing (see `nurbix_mesh::drawing::Detail`).
#[derive(Serialize, Deserialize)]
struct DetailDto {
    /// (in files from before a sheet had any number of views: 0 front, 1 top, 2 left)
    #[serde(default, skip_serializing)]
    view: usize,
    centre: [f64; 2],
    radius: f64,
    factor: f64,
}

/// A body's value driven by an expression: the body, the place in its geometry of what has
/// the value (see `params`), the value's name as Properties shows it, and the expression.
/// Without a place it is where the body itself stands ("Position X", "Rotation Z (°)").
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Binding {
    pub body: u64,
    pub at: Vec<u32>,
    pub field: String,
    pub expr: String,
}

impl Binding {
    /// Whether it drives where the body stands, and not its shape.
    pub fn is_place(&self) -> bool {
        self.at.is_empty()
    }
}

/// What a project keeps besides its bodies.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Settings {
    /// The technical drawing's sheets.
    pub drawing: nurbix_mesh::drawing::Drawing,
    /// Reference planes, axes and points.
    pub references: Vec<crate::model::RefGeom>,
    /// Parameters (name, expression), each seeing those before it.
    pub parameters: Vec<(String, String)>,
    /// Body values driven by expressions.
    pub bindings: Vec<Binding>,
    /// Configurations: other values of some parameters, and features left out.
    pub configurations: Vec<Configuration>,
    /// The configuration in force (none: the parameters as the table has them, every feature).
    pub active: Option<usize>,
    /// What the project has to meet.
    pub rules: Vec<crate::rules::Rule>,
    /// What makes the project a feature to place on parts.
    pub feature: Option<crate::own::Recipe>,
    /// How its parts are machined.
    pub machining: Option<crate::job::Job>,
    /// How its part is made on a lathe.
    pub turning: Option<crate::lathe::Job>,
    /// What a wire cuts out of its bodies.
    pub wire_cutting: Option<crate::wire_job::Job>,
    /// How its parts are cut from sheets.
    pub nesting: Option<crate::nesting::Nesting>,
    /// How pictures of it are made.
    pub render: Option<crate::studio::Setup>,
    /// The film of it.
    pub film: Option<crate::film::Film>,
    /// How it moves under motors and loads.
    pub motion: Option<crate::mechanism::Study>,
    /// The strength studies.
    pub strength: Vec<crate::strength::Study>,
    /// The tolerance chains.
    pub chains: Vec<crate::chain::Chain>,
    /// The steps on its way to the workshop: sent for review, approved and so on.
    pub approval: Vec<crate::approval::Step>,
    /// The bars members are cut from.
    pub stock: crate::cutting::Stock,
}

/// A configuration of the project: parameters with other expressions, and features left out
/// (a body by its id, and the feature's place in that body's history, its base solid 0).
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Configuration {
    pub name: String,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub values: Vec<(String, String)>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub suppressed: Vec<(u64, usize)>,
}

impl Settings {
    /// The parameters with the active configuration's expressions in place of theirs.
    pub fn effective_parameters(&self) -> Vec<(String, String)> {
        let Some(c) = self.active.and_then(|k| self.configurations.get(k)) else {
            return self.parameters.clone();
        };
        self.parameters
            .iter()
            .map(|(name, expr)| {
                let over = c.values.iter().find(|(n, _)| n == name).map(|(_, e)| e);
                (name.clone(), over.unwrap_or(expr).clone())
            })
            .collect()
    }

    /// The features the active configuration leaves out of body `id`, or of a body of the
    /// same shape in another component.
    pub fn left_out(&self, bodies: &[Body], id: u64) -> Vec<usize> {
        if self.active.is_none() {
            return Vec::new();
        }
        let mut out: Vec<usize> = crate::assembly::alike(bodies, id)
            .into_iter()
            .flat_map(|id| self.suppressed_of(id))
            .collect();
        out.sort_unstable();
        out.dedup();
        out
    }

    /// Body `to`, made from `from` by more steps, does without the same ones in every member.
    pub fn carry_left_out(&mut self, from: u64, to: u64) {
        for c in &mut self.configurations {
            let mine = c.suppressed.iter().filter(|(b, _)| *b == from);
            let mine: Vec<(u64, usize)> = mine.map(|(_, k)| (to, *k)).collect();
            c.suppressed.extend(mine);
        }
    }

    /// The features the active configuration leaves out of body `id`.
    pub fn suppressed_of(&self, id: u64) -> Vec<usize> {
        self.active
            .and_then(|k| self.configurations.get(k))
            .map(|c| {
                c.suppressed
                    .iter()
                    .filter(|(b, _)| *b == id)
                    .map(|(_, k)| *k)
                    .collect()
            })
            .unwrap_or_default()
    }
}

fn plane_to(p: SketchPlane) -> PlaneDto {
    match p {
        SketchPlane::Xy => PlaneDto::Xy,
        SketchPlane::Xz => PlaneDto::Xz,
        SketchPlane::Yz => PlaneDto::Yz,
        SketchPlane::Custom { origin, normal, x } => PlaneDto::Custom { origin, normal, x },
    }
}

fn plane_from(p: &PlaneDto) -> SketchPlane {
    match p {
        PlaneDto::Xy => SketchPlane::Xy,
        PlaneDto::Xz => SketchPlane::Xz,
        PlaneDto::Yz => SketchPlane::Yz,
        PlaneDto::Custom { origin, normal, x } => SketchPlane::Custom {
            origin: *origin,
            normal: *normal,
            x: *x,
        },
    }
}

fn xf_to(x: &Xform) -> XformDto {
    XformDto {
        r: x.r,
        t: [x.t.x, x.t.y, x.t.z],
        s: x.s,
    }
}

fn xf_from(x: &XformDto) -> Xform {
    Xform {
        r: x.r,
        t: Vec3::new(x.t[0], x.t[1], x.t[2]),
        s: x.s,
    }
}

fn op_to(o: &Operand, live: &Live) -> OperandDto {
    OperandDto {
        geom: geom_dto(&o.geom, live),
        xf: xf_to(&o.xf),
    }
}

fn op_from(o: OperandDto) -> Result<Arc<Operand>, String> {
    Ok(Arc::new(Operand {
        geom: geom_from(o.geom)?,
        xf: xf_from(&o.xf),
    }))
}

#[cfg(test)]
fn geom_to(g: &Geometry) -> GeomDto {
    geom_dto(g, &Live::new())
}

fn geom_dto(g: &Geometry, live: &Live) -> GeomDto {
    match g {
        Geometry::FaceEdit { base, edit } => {
            use crate::model::FaceEdit as E;
            let f = |r: &crate::model::FaceRef| FaceDto {
                index: r.index,
                at: r.at,
                name: r.name,
            };
            let all = |rs: &[crate::model::FaceRef]| rs.iter().map(f).collect();
            GeomDto::FaceEdit {
                base: Box::new(op_to(base, live)),
                edit: match edit {
                    E::Offset { face, d } => FaceEditDto::Offset {
                        face: f(face),
                        d: *d,
                    },
                    E::Move { faces, shift } => FaceEditDto::Move {
                        faces: all(faces),
                        shift: *shift,
                    },
                    E::Draft {
                        faces,
                        neutral,
                        pull,
                        angle,
                    } => FaceEditDto::Draft {
                        faces: all(faces),
                        neutral: *neutral,
                        pull: *pull,
                        angle: *angle,
                    },
                    E::Delete { face } => FaceEditDto::Delete { face: f(face) },
                    E::FullRound { face, other } => FaceEditDto::FullRound {
                        face: f(face),
                        other: *other,
                    },
                    E::Boss { boss: b } => FaceEditDto::Boss {
                        at: [b.at.x, b.at.y, b.at.z],
                        dir: [b.dir.x, b.dir.y, b.dir.z],
                        diameter: b.diameter,
                        height: b.height,
                        draft: b.draft,
                        hole_diameter: b.hole_diameter,
                        hole_depth: b.hole_depth,
                        ribs: b.ribs,
                        rib_thickness: b.rib_thickness,
                        rib_length: b.rib_length,
                        rib_offset: b.rib_offset,
                    },
                    E::Lip { face, lip } => FaceEditDto::Lip {
                        face: f(face),
                        width: lip.width,
                        height: lip.height,
                        groove: lip.groove,
                        gap: lip.gap,
                        outside: lip.outside,
                    },
                    E::Thicken { d } => FaceEditDto::Thicken { d: *d },
                    E::EdgeWalls { edges, how } => FaceEditDto::EdgeWalls {
                        edges: edges.iter().map(edge_to).collect(),
                        angle: how.angle,
                        radius: how.radius,
                        length: how.length,
                        inset: how.inset,
                        within: how.within,
                        relief: how.relief,
                    },
                    E::Bent { edge, how } => {
                        use nurbix_brep::bending::Lies;
                        FaceEditDto::Bent {
                            edge: edge_to(edge),
                            away: how.away,
                            angle: how.angle,
                            radius: how.radius,
                            lies: match how.lies {
                                Lies::Middle => 0,
                                Lies::Start => 1,
                                Lies::End => 2,
                            },
                            other: how.other,
                            jog: how.jog,
                            rule: crate::flat::rule_to(&how.rule),
                        }
                    }
                    E::Tabs { edge, how } => FaceEditDto::Tabs {
                        edge: edge_to(edge),
                        count: how.count,
                        width: how.width,
                        length: how.length,
                        margin: how.margin,
                        chamfer: how.chamfer,
                    },
                    E::Formed { face, how } => FaceEditDto::Formed {
                        face: f(face),
                        kind: how.kind.name().into(),
                        at: [how.at.x, how.at.y, how.at.z],
                        turned: how.turned,
                        length: how.length,
                        width: how.width,
                        height: how.height,
                        radius: how.radius,
                        draft: how.draft,
                        down: how.down,
                        gap: how.gap,
                        count: how.count,
                        pitch: how.pitch,
                    },
                    E::Slots {
                        face,
                        through,
                        room,
                    } => FaceEditDto::Slots {
                        face: f(face),
                        through: source_to(through, live),
                        room: *room,
                    },
                    E::ToSheet { face, bends, how } => FaceEditDto::ToSheet {
                        face: f(face),
                        bends: bends.iter().map(edge_to).collect(),
                        thickness: how.thickness,
                        radius: how.radius,
                        outside: how.outside,
                        gap: how.gap,
                        relief: how.relief,
                    },
                    E::Scale { about, by, each } => FaceEditDto::Scale {
                        about: *about,
                        by: *by,
                        each: *each,
                    },
                    E::Flex(f) => FaceEditDto::Flex { flex: *f },
                    E::Extend { edge, d } => FaceEditDto::Extend {
                        edge: edge_to(edge),
                        d: *d,
                    },
                    E::Trim { tool, inside } => FaceEditDto::Trim {
                        tool: source_to(tool, live),
                        inside: *inside,
                    },
                    E::Match {
                        edge,
                        to,
                        onto,
                        continuity,
                        keep_far,
                    } => FaceEditDto::Match {
                        edge: edge_to(edge),
                        to: source_to(to, live),
                        onto: edge_to(onto),
                        continuity: continuity.order(),
                        keep_far: *keep_far,
                    },
                    E::Sculpt { face, shaping } => FaceEditDto::Sculpt {
                        face: face_to(face),
                        points: shaping.least,
                        shared: shaping.shared.order(),
                        free: shaping.free.map(|c| c.order()),
                        moves: shaping
                            .moves
                            .iter()
                            .map(|([i, j], d)| (*i, *j, [d.x, d.y, d.z]))
                            .collect(),
                    },
                    E::Mirror(p) => FaceEditDto::Mirror {
                        point: p.point,
                        normal: p.normal,
                        face: p.face.as_ref().map(face_to),
                    },
                    E::LeftOut { step, for_good } => FaceEditDto::LeftOut {
                        step: Box::new(geom_dto(&step.0, live)),
                        for_good: *for_good,
                    },
                    E::Placed(p) => FaceEditDto::Placed {
                        feature: p.feature.name.clone(),
                        project: p.feature.text.clone(),
                        size: p.size.clone(),
                        values: p.values.clone(),
                        on: (face_to(&p.on.face), p.on.origin, p.on.normal),
                        at: p.at,
                        x: p.x,
                    },
                },
            }
        }
        Geometry::Linked { from, make } => GeomDto::Linked {
            from: from.iter().map(|s| source_to(s, live)).collect(),
            make: make_to(make),
        },
        Geometry::Fastener(f) => GeomDto::Fastener {
            fastener: f.clone(),
        },
        Geometry::Thread(t) => GeomDto::Thread { thread: t.clone() },
        Geometry::Element(e) => GeomDto::Element { element: e.clone() },
        Geometry::SheetMetal(s) => GeomDto::SheetMetal {
            width: s.width,
            length: s.length,
            thickness: s.thickness,
            radius: s.radius,
            k_factor: s.k_factor,
            table: s.table.as_deref().map(crate::flat::table_to),
            flanges: s
                .flanges
                .iter()
                .map(|f| {
                    (
                        f.edge,
                        f.inset,
                        f.bends.iter().map(|b| (b.angle, b.length)).collect(),
                    )
                })
                .collect(),
            base: s.base.as_ref().map(profile_to),
            relief: s.relief,
        },
        Geometry::Pattern { base, how } => GeomDto::Pattern {
            base: Box::new(op_to(base, live)),
            seed: how.seed,
            more: how.more.clone(),
            kind: how.kind.clone(),
            skip: how.skip.clone(),
            at_once: how.at_once,
        },
        Geometry::Shell {
            base,
            thickness,
            open,
        } => GeomDto::Shell {
            base: Box::new(op_to(base, live)),
            thickness: *thickness,
            open: open.iter().map(|r| (r.normal, r.offset)).collect(),
            open_names: if open.iter().any(|r| r.name.is_some()) {
                open.iter().map(|r| r.name).collect()
            } else {
                Vec::new()
            },
        },
        Geometry::FilletCorner { base, vertex, size } => GeomDto::FilletCorner {
            base: Box::new(op_to(base, live)),
            vertex: *vertex,
            size: *size,
        },
        Geometry::Fillet {
            base,
            edge,
            size,
            size_end,
            chamfer,
            bevel,
            smooth,
            chain,
            more,
        } => GeomDto::Fillet {
            base: Box::new(op_to(base, live)),
            edge: edge.index,
            edge_sig: edge.sig,
            edge_faces: edge.faces,
            size: *size,
            size_end: *size_end,
            chamfer: *chamfer,
            bevel: bevel.map(|b| BevelDto {
                second: b.second,
                angle: b.angle,
                swap: b.swap,
            }),
            smooth: *smooth,
            chain: *chain,
            more: more.iter().map(edge_to).collect(),
        },
        Geometry::Boolean { a, b, op } => GeomDto::Boolean {
            a: Box::new(op_to(a, live)),
            b: Box::new(op_to(b, live)),
            op: match op {
                BoolOp::Union => "union",
                BoolOp::Subtract => "subtract",
                BoolOp::Intersect => "intersect",
                BoolOp::Imprint => "imprint",
            }
            .into(),
        },
        Geometry::Box { sx, sy, sz } => GeomDto::Box {
            sx: *sx,
            sy: *sy,
            sz: *sz,
        },
        Geometry::Cylinder { r, h } => GeomDto::Cylinder { r: *r, h: *h },
        Geometry::Sphere { r } => GeomDto::Sphere { r: *r },
        Geometry::Cone { r, h } => GeomDto::Cone { r: *r, h: *h },
        Geometry::Torus { major, minor } => GeomDto::Torus {
            major: *major,
            minor: *minor,
        },
        Geometry::Sketch { data, op } => GeomDto::Sketch {
            plane: plane_to(data.plane),
            sketch: data.sk.clone(),
            depth: match op {
                SketchOp::Extrude { depth }
                | SketchOp::Loft { depth, .. }
                | SketchOp::Draft { depth, .. }
                | SketchOp::Shell { depth, .. } => *depth,
                SketchOp::Rib { .. }
                | SketchOp::Wrap { .. }
                | SketchOp::Revolve { .. }
                | SketchOp::Pipe { .. }
                | SketchOp::Weldment { .. }
                | SketchOp::Helix { .. }
                | SketchOp::Roof { .. }
                | SketchOp::Flat
                | SketchOp::Curves
                | SketchOp::Sweep { .. } => 0.0,
            },
            revolve: match op {
                SketchOp::Revolve { axis, angle } => Some((format!("{axis:?}"), *angle)),
                _ => None,
            },
            sweep: matches!(op, SketchOp::Sweep { .. }),
            sweep_twist: match op {
                SketchOp::Sweep { twist, scale, .. } => Some((*twist, *scale)),
                _ => None,
            },
            sweep_rise: match op {
                SketchOp::Sweep { rise, .. } => Some(*rise),
                _ => None,
            },
            sweep_path3: data.path3.clone(),
            sweep_edge_path: data.edge_path.clone(),
            sweep_edge_corners: data.edge_corners.clone(),
            hole: data.hole.clone(),
            on: data
                .on
                .as_ref()
                .map(|on| (face_to(&on.face), on.origin, on.normal)),
            base: data.base.as_ref().and_then(|b| match b {
                crate::place::Base::Face(f) => {
                    let f = lain_to(f, live);
                    f.body.is_some().then_some(BaseDto::Face(f))
                }
                crate::place::Base::Plane { id, was } => Some(BaseDto::Plane(*id, *was)),
            }),
            end: match &data.end {
                crate::seat::End::Blind => EndDto::Blind,
                crate::seat::End::Symmetric => EndDto::Symmetric,
                crate::seat::End::Through => EndDto::Through,
                crate::seat::End::UpTo(f) => EndDto::UpTo(face_to(f)),
            },
            picture: data.picture.as_ref().map(picture_to),
            helix: match op {
                SketchOp::Helix { pitch, turns } => Some((*pitch, *turns)),
                _ => None,
            },
            draft: match op {
                SketchOp::Draft { angle, .. } => Some(*angle),
                _ => None,
            },
            pipe: match op {
                SketchOp::Pipe { radius, wall } => Some((*radius, *wall)),
                _ => None,
            },
            weldment: match op {
                SketchOp::Weldment { section } => Some(*section),
                _ => None,
            },
            flat: *op == SketchOp::Flat,
            curves: *op == SketchOp::Curves,
            roof: match op {
                SketchOp::Roof { angle } => Some(*angle),
                _ => None,
            },
            rib: match op {
                SketchOp::Rib { thickness } => Some(*thickness),
                _ => None,
            },
            wrap: match op {
                SketchOp::Wrap { depth } => Some(*depth),
                _ => None,
            },
            shell: match op {
                SketchOp::Shell { wall, floor, .. } => Some((*wall, *floor)),
                _ => None,
            },
            loft: match op {
                SketchOp::Loft { scale, twist, .. } => Some((*scale, *twist)),
                _ => None,
            },
        },
        Geometry::Brep(p) => GeomDto::Brep {
            step: nurbix_step::write_step(std::slice::from_ref(p.as_ref()), &p.name),
        },
        Geometry::Freeform { cage, .. } => GeomDto::Freeform {
            points: cage.points.iter().map(|v| [v.x, v.y, v.z]).collect(),
            faces: cage.faces.clone(),
            sharp: cage.sharp.iter().copied().collect(),
            corners: cage.corners.iter().copied().collect(),
        },
        Geometry::Mesh(m) => GeomDto::Mesh {
            vertices: m.vertices.iter().map(|v| [v.x, v.y, v.z]).collect(),
            triangles: m.triangles.clone(),
        },
    }
}

/// The picture under a sketch: its file as base64 text.
#[derive(Serialize, Deserialize)]
struct PictureDto {
    file: String,
    size: [u32; 2],
    at: [f64; 2],
    width: f64,
    turn: f64,
    strength: f64,
    shown: bool,
}

fn picture_to(p: &crate::picture::Picture) -> PictureDto {
    PictureDto {
        file: crate::mcp::base64(&p.bytes),
        size: p.size,
        at: p.at,
        width: p.width,
        turn: p.turn,
        strength: p.strength,
        shown: p.shown,
    }
}

fn picture_from(p: PictureDto) -> Result<crate::picture::Picture, String> {
    let bytes = crate::picture::from_base64(&p.file);
    Ok(crate::picture::Picture {
        bytes: bytes.ok_or("the picture under a sketch is damaged")?.into(),
        size: p.size,
        at: p.at,
        width: p.width,
        turn: p.turn,
        strength: p.strength,
        shown: p.shown,
    })
}

fn geom_from(g: GeomDto) -> Result<Geometry, String> {
    Ok(match g {
        GeomDto::Fillet {
            base,
            edge,
            edge_sig,
            edge_faces,
            size,
            size_end,
            chamfer,
            bevel,
            smooth,
            chain,
            more,
        } => Geometry::Fillet {
            base: op_from(*base)?,
            edge: nurbix_brep::EdgeRef {
                index: edge,
                sig: edge_sig,
                faces: edge_faces,
            },
            size,
            size_end,
            chamfer,
            bevel: bevel.map(|b| crate::model::Bevel {
                second: b.second,
                angle: b.angle,
                swap: b.swap,
            }),
            smooth,
            chain,
            more: more.into_iter().map(edge_from).collect(),
        },
        GeomDto::Shell {
            base,
            thickness,
            open,
            open_names,
        } => Geometry::Shell {
            base: op_from(*base)?,
            thickness,
            open: open
                .into_iter()
                .enumerate()
                .map(|(i, (normal, offset))| crate::model::PlaneRef {
                    normal,
                    offset,
                    name: open_names.get(i).copied().flatten(),
                })
                .collect(),
        },
        GeomDto::FaceEdit { base, edit } => {
            use crate::model::FaceEdit as E;
            let f = |d: FaceDto| crate::model::FaceRef {
                index: d.index,
                at: d.at,
                name: d.name,
            };
            let all = |rs: Vec<FaceDto>| rs.into_iter().map(f).collect();
            Geometry::FaceEdit {
                base: op_from(*base)?,
                edit: match edit {
                    FaceEditDto::Offset { face, d } => E::Offset { face: f(face), d },
                    FaceEditDto::Move { faces, shift } => E::Move {
                        faces: all(faces),
                        shift,
                    },
                    FaceEditDto::Draft {
                        faces,
                        neutral,
                        pull,
                        angle,
                    } => E::Draft {
                        faces: all(faces),
                        neutral,
                        pull,
                        angle,
                    },
                    FaceEditDto::Delete { face } => E::Delete { face: f(face) },
                    FaceEditDto::FullRound { face, other } => E::FullRound {
                        face: f(face),
                        other,
                    },
                    FaceEditDto::Boss {
                        at,
                        dir,
                        diameter,
                        height,
                        draft,
                        hole_diameter,
                        hole_depth,
                        ribs,
                        rib_thickness,
                        rib_length,
                        rib_offset,
                    } => E::Boss {
                        boss: nurbix_brep::plastic::Boss {
                            at: Vec3::new(at[0], at[1], at[2]),
                            dir: Vec3::new(dir[0], dir[1], dir[2]),
                            diameter,
                            height,
                            draft,
                            hole_diameter,
                            hole_depth,
                            ribs,
                            rib_thickness,
                            rib_length,
                            rib_offset,
                        },
                    },
                    FaceEditDto::EdgeWalls {
                        edges,
                        angle,
                        radius,
                        length,
                        inset,
                        within,
                        relief,
                    } => E::EdgeWalls {
                        edges: edges.into_iter().map(edge_from).collect(),
                        how: nurbix_brep::bending::EdgeWall {
                            angle,
                            radius,
                            length,
                            inset,
                            within,
                            relief,
                        },
                    },
                    FaceEditDto::Bent {
                        edge,
                        away,
                        angle,
                        radius,
                        lies,
                        other,
                        jog,
                        rule,
                    } => {
                        use nurbix_brep::bending::Lies;
                        E::Bent {
                            edge: edge_from(edge),
                            how: nurbix_brep::bending::Bent {
                                away,
                                angle,
                                radius,
                                lies: match lies {
                                    1 => Lies::Start,
                                    2 => Lies::End,
                                    _ => Lies::Middle,
                                },
                                other,
                                jog,
                                rule: crate::flat::rule_from(rule)
                                    .ok_or("a bend table that cannot be read")?,
                            },
                        }
                    }
                    FaceEditDto::Tabs {
                        edge,
                        count,
                        width,
                        length,
                        margin,
                        chamfer,
                    } => E::Tabs {
                        edge: edge_from(edge),
                        how: nurbix_brep::tabs::Tabs {
                            count,
                            width,
                            length,
                            margin,
                            chamfer,
                        },
                    },
                    FaceEditDto::Formed {
                        face,
                        kind,
                        at,
                        turned,
                        length,
                        width,
                        height,
                        radius,
                        draft,
                        down,
                        gap,
                        count,
                        pitch,
                    } => E::Formed {
                        face: f(face),
                        how: nurbix_brep::forming::Formed {
                            kind: nurbix_brep::forming::FormKind::named(&kind)
                                .ok_or("a punched form of an unknown kind")?,
                            at: Vec3::new(at[0], at[1], at[2]),
                            turned,
                            length,
                            width,
                            height,
                            radius,
                            draft,
                            down,
                            gap,
                            count,
                            pitch,
                        },
                    },
                    FaceEditDto::Slots {
                        face,
                        through,
                        room,
                    } => E::Slots {
                        face: f(face),
                        through: source_from(through)?,
                        room,
                    },
                    FaceEditDto::ToSheet {
                        face,
                        bends,
                        thickness,
                        radius,
                        outside,
                        gap,
                        relief,
                    } => E::ToSheet {
                        face: f(face),
                        bends: bends.into_iter().map(edge_from).collect(),
                        how: nurbix_brep::to_sheet::ToSheet {
                            thickness,
                            radius,
                            outside,
                            gap,
                            relief,
                        },
                    },
                    FaceEditDto::Lip {
                        face,
                        width,
                        height,
                        groove,
                        gap,
                        outside,
                    } => E::Lip {
                        face: f(face),
                        lip: nurbix_brep::plastic::Lip {
                            width,
                            height,
                            groove,
                            gap,
                            outside,
                        },
                    },
                    FaceEditDto::Thicken { d } => E::Thicken { d },
                    FaceEditDto::Scale { about, by, each } => E::Scale { about, by, each },
                    FaceEditDto::Flex { flex } => E::Flex(flex),
                    FaceEditDto::Extend { edge, d } => E::Extend {
                        edge: edge_from(edge),
                        d,
                    },
                    FaceEditDto::Trim { tool, inside } => E::Trim {
                        tool: source_from(tool)?,
                        inside,
                    },
                    FaceEditDto::Match {
                        edge,
                        to,
                        onto,
                        continuity,
                        keep_far,
                    } => E::Match {
                        edge: edge_from(edge),
                        to: source_from(to)?,
                        onto: edge_from(onto),
                        continuity: Continuity::of_order(continuity),
                        keep_far,
                    },
                    FaceEditDto::Sculpt {
                        face,
                        points,
                        shared,
                        free,
                        moves,
                    } => E::Sculpt {
                        face: f(face),
                        shaping: nurbix_brep::sculpt::Shaping {
                            least: points,
                            shared: Continuity::of_order(shared),
                            free: free.map(Continuity::of_order),
                            moves: moves
                                .into_iter()
                                .map(|(i, j, [x, y, z])| ([i, j], Vec3::new(x, y, z)))
                                .collect(),
                        },
                    },
                    FaceEditDto::Mirror {
                        point,
                        normal,
                        face,
                    } => E::Mirror(mirror_from(point, normal, face)),
                    FaceEditDto::LeftOut { step, for_good } => E::LeftOut {
                        step: crate::model::Aside(Arc::new(geom_from(*step)?)),
                        for_good,
                    },
                    FaceEditDto::Placed {
                        feature,
                        project,
                        size,
                        values,
                        on: (face, origin, normal),
                        at,
                        x,
                    } => E::Placed(Arc::new(crate::own::Placed {
                        feature: crate::own::Feature::of(&feature, &project),
                        size,
                        values,
                        on: crate::seat::On {
                            face: face_from(face),
                            origin,
                            normal,
                        },
                        at,
                        x,
                    })),
                },
            }
        }
        GeomDto::Linked { from, make } => Geometry::Linked {
            from: from
                .into_iter()
                .map(source_from)
                .collect::<Result<_, _>>()?,
            make: make_from(make)?,
        },
        GeomDto::Fastener { fastener } => Geometry::Fastener(fastener),
        GeomDto::Thread { thread } => Geometry::Thread(thread),
        GeomDto::Element { element } => Geometry::Element(element),
        GeomDto::SheetMetal {
            width,
            length,
            thickness,
            radius,
            k_factor,
            table,
            flanges,
            base,
            relief,
        } => Geometry::SheetMetal(nurbix_brep::sheet::SheetMetal {
            base: base.and_then(profile_from),
            relief,
            width,
            length,
            thickness,
            radius,
            k_factor,
            table: table.and_then(crate::flat::table_from),
            flanges: flanges
                .into_iter()
                .map(|(edge, inset, bends)| nurbix_brep::sheet::Flange {
                    edge,
                    inset,
                    bends: bends
                        .into_iter()
                        .map(|(angle, length)| nurbix_brep::sheet::Bend { angle, length })
                        .collect(),
                })
                .collect(),
        }),
        GeomDto::Pattern {
            base,
            seed,
            more,
            kind,
            skip,
            at_once,
        } => Geometry::Pattern {
            base: op_from(*base)?,
            how: crate::pattern::Pattern {
                seed,
                more,
                kind,
                skip,
                at_once,
            },
        },
        GeomDto::FilletCorner { base, vertex, size } => Geometry::FilletCorner {
            base: op_from(*base)?,
            vertex,
            size,
        },
        GeomDto::Boolean { a, b, op } => Geometry::Boolean {
            a: op_from(*a)?,
            b: op_from(*b)?,
            op: match op.as_str() {
                "union" => BoolOp::Union,
                "subtract" => BoolOp::Subtract,
                "intersect" => BoolOp::Intersect,
                "imprint" => BoolOp::Imprint,
                other => return Err(format!("unknown boolean operation '{other}'")),
            },
        },
        GeomDto::Box { sx, sy, sz } => Geometry::Box { sx, sy, sz },
        GeomDto::Cylinder { r, h } => Geometry::Cylinder { r, h },
        GeomDto::Sphere { r } => Geometry::Sphere { r },
        GeomDto::Cone { r, h } => Geometry::Cone { r, h },
        GeomDto::Torus { major, minor } => Geometry::Torus { major, minor },
        GeomDto::Sketch {
            plane,
            sketch,
            depth,
            revolve,
            loft,
            shell,
            pipe,
            weldment,
            draft,
            flat,
            curves,
            roof,
            rib,
            wrap,
            sweep,
            sweep_twist,
            sweep_rise,
            sweep_path3,
            sweep_edge_path,
            sweep_edge_corners,
            helix,
            hole,
            on,
            base,
            end,
            picture,
        } => Geometry::Sketch {
            data: Arc::new(SketchData {
                sk: sketch,
                plane: plane_from(&plane),
                path3: sweep_path3,
                edge_path: sweep_edge_path,
                edge_corners: sweep_edge_corners,
                hole,
                on: on.map(|(face, origin, normal)| crate::seat::On {
                    face: face_from(face),
                    origin,
                    normal,
                }),
                base: base.map(|b| match b {
                    BaseDto::Face(f) => crate::place::Base::Face(lain_from(f)),
                    BaseDto::Plane(id, was) => crate::place::Base::Plane { id, was },
                }),
                end: match end {
                    EndDto::Blind => crate::seat::End::Blind,
                    EndDto::Symmetric => crate::seat::End::Symmetric,
                    EndDto::Through => crate::seat::End::Through,
                    EndDto::UpTo(f) => crate::seat::End::UpTo(face_from(f)),
                },
                picture: picture.map(picture_from).transpose()?,
            }),
            op: match revolve {
                Some((axis, angle)) => SketchOp::Revolve {
                    axis: if axis == "X" {
                        ProfileAxis::X
                    } else {
                        ProfileAxis::Y
                    },
                    angle,
                },
                None => match (loft, shell) {
                    _ if sweep => {
                        let (twist, scale) = sweep_twist.unwrap_or((0.0, 1.0));
                        SketchOp::Sweep {
                            twist,
                            scale,
                            rise: sweep_rise.unwrap_or(0.0),
                        }
                    }
                    _ if helix.is_some() => {
                        let (pitch, turns) = helix.unwrap_or_default();
                        SketchOp::Helix { pitch, turns }
                    }
                    _ if rib.is_some() => SketchOp::Rib {
                        thickness: rib.unwrap_or(1.0),
                    },
                    _ if wrap.is_some() => SketchOp::Wrap {
                        depth: wrap.unwrap_or(1.0),
                    },
                    _ if flat => SketchOp::Flat,
                    _ if curves => SketchOp::Curves,
                    _ if roof.is_some() => SketchOp::Roof {
                        angle: roof.unwrap_or(45.0),
                    },
                    _ if draft.is_some() => SketchOp::Draft {
                        depth,
                        angle: draft.unwrap_or_default(),
                    },
                    _ if pipe.is_some() => {
                        let (radius, wall) = pipe.unwrap_or_default();
                        SketchOp::Pipe { radius, wall }
                    }
                    _ if weldment.is_some() => SketchOp::Weldment {
                        section: weldment.unwrap_or_default(),
                    },
                    (_, Some((wall, floor))) => SketchOp::Shell { depth, wall, floor },
                    (Some((scale, twist)), None) => SketchOp::Loft {
                        depth,
                        scale,
                        twist,
                    },
                    (None, None) => SketchOp::Extrude { depth },
                },
            },
        },
        GeomDto::Brep { step } => {
            let model = nurbix_step::read_step(&step).map_err(|e| e.to_string())?;
            let part = model
                .parts
                .into_iter()
                .next()
                .ok_or("empty embedded solid")?;
            Geometry::Brep(Arc::new(part))
        }
        GeomDto::Freeform {
            points,
            faces,
            sharp,
            corners,
        } => {
            let points = points.into_iter().map(|[x, y, z]| Vec3::new(x, y, z));
            let sharp = sharp
                .into_iter()
                .map(|[a, b]| nurbix_brep::subd::pair(a, b));
            let cage = nurbix_brep::subd::Cage {
                points: points.collect(),
                faces,
                sharp: sharp.collect(),
                corners: corners.into_iter().collect(),
            };
            cage.sides()?;
            Geometry::Freeform {
                cage: Arc::new(cage),
                rough: false,
            }
        }
        GeomDto::Mesh {
            vertices,
            triangles,
        } => Geometry::Mesh(Arc::new(TriMesh {
            vertices: vertices
                .into_iter()
                .map(|v| Vec3::new(v[0], v[1], v[2]))
                .collect(),
            normals: Vec::new(),
            triangles,
        })),
    })
}

#[cfg(test)]
pub fn save_string(bodies: &[Body]) -> String {
    save_project(bodies, &Settings::default())
}

/// Bodies to save: a model, or a list of them without components.
pub trait Bodies {
    fn bodies(&self) -> &[Body];
    fn assembly(&self) -> Option<&Assembly> {
        None
    }
}

impl Bodies for [Body] {
    fn bodies(&self) -> &[Body] {
        self
    }
}

impl<const N: usize> Bodies for [Body; N] {
    fn bodies(&self) -> &[Body] {
        self
    }
}

impl Bodies for Vec<Body> {
    fn bodies(&self) -> &[Body] {
        self
    }
}

impl Bodies for Model {
    fn bodies(&self) -> &[Body] {
        self
    }
    fn assembly(&self) -> Option<&Assembly> {
        Some(&self.assembly)
            .filter(|a| !a.comps.is_empty())
            .map(|a| &**a)
    }
}

fn tie_to(t: &Tie) -> TieDto {
    TieDto {
        faces: t.faces.iter().map(face_to).collect(),
        edges: t.edges.iter().map(edge_to).collect(),
        radius: t.radius,
    }
}

fn tie_from(t: TieDto) -> Tie {
    Tie {
        faces: t.faces.into_iter().map(face_from).collect(),
        edges: t.edges.into_iter().map(edge_from).collect(),
        radius: t.radius,
    }
}

fn mate_to(m: &Mate) -> MateDto {
    MateDto {
        on: tie_to(&m.on[0]),
        to_on: tie_to(&m.on[1]),
        kind: m.kind.code().into(),
        origin: m.origin,
        dir: m.dir,
        to: m.to,
        to_origin: m.to_origin,
        to_dir: m.to_dir,
        gap: m.gap,
        twist: m.twist,
        limits: m.limits,
        along: m.along,
        follow: m.follow.as_ref().map(|f| FollowDto {
            kind: f.kind.code().into(),
            body: f.body,
            mate: f.mate,
            a: f.a,
            b: f.b,
            offset: f.offset,
        }),
    }
}

fn mate_from(m: MateDto) -> Mate {
    Mate {
        // (the path itself is made of its edges once they are there)
        on: [tie_from(m.on), tie_from(m.to_on)],
        track: None,
        kind: MateKind::from_code(&m.kind),
        origin: m.origin,
        dir: m.dir,
        to: m.to,
        to_origin: m.to_origin,
        to_dir: m.to_dir,
        gap: m.gap,
        twist: m.twist,
        limits: m.limits,
        along: m.along,
        follow: m.follow.and_then(|f| {
            Some(Follow {
                kind: Coupling::from_code(&f.kind)?,
                body: f.body,
                mate: f.mate,
                a: f.a,
                b: f.b,
                offset: f.offset,
            })
        }),
    }
}

/// A body as the file has it, among the bodies `live`; `thin`: without its shape.
fn body_to(b: &Body, live: &Live, thin: bool) -> BodyDto {
    BodyDto {
        id: b.id,
        name: b.name.clone(),
        // the whole history, with how much of it is rolled back
        geom: (!thin).then(|| geom_dto(&crate::model::whole_geometry(b), live)),
        xf: xf_to(&b.xf),
        pos: b.pos,
        rot: b.rot,
        color: b.color,
        density: b.density,
        mate: None,
        mates: b.mates.iter().map(mate_to).collect(),
        callouts: b.callouts.iter().map(callout_to).collect(),
        looks: crate::lookfile::looks_to(&b.looks),
        card: b.card.clone(),
        visible: b.visible,
        used: b.used,
        rolled_back: if thin { 0 } else { b.tail.len() },
        member: b.member.map(|m| (m.comp, m.slot)),
    }
}

/// A body of a file and how many of its features are rolled back (put back on here; what it
/// follows is seen to when all are read).
fn body_from(b: BodyDto) -> Result<(Body, usize), String> {
    let body = Body {
        id: b.id,
        name: b.name,
        geom: match b.geom {
            Some(g) => geom_from(g)?,
            None => Geometry::Mesh(Arc::default()),
        },
        xf: xf_from(&b.xf),
        pos: b.pos,
        rot: b.rot,
        color: b.color,
        density: b.density,
        mates: b.mate.into_iter().chain(b.mates).map(mate_from).collect(),
        callouts: b
            .callouts
            .into_iter()
            .map(callout_from)
            .collect::<Result<_, _>>()?,
        looks: crate::lookfile::looks_from(b.looks)?,
        card: b.card,
        visible: b.visible,
        // (a passing one: see `wake`)
        rev: u64::MAX,
        tail: Default::default(),
        used: b.used,
        member: b.member.map(|(comp, slot)| Member {
            slot,
            ..Member::new(comp)
        }),
    };
    Ok((body, b.rolled_back))
}

/// `g` as files write it, among the bodies `live`.
pub(crate) fn geometry_value(g: &Geometry, live: &Live) -> serde_json::Value {
    serde_json::to_value(geom_dto(g, live)).unwrap_or_default()
}

pub(crate) fn geometry_read(v: serde_json::Value) -> Result<Geometry, String> {
    geom_from(serde_json::from_value(v).map_err(|e| e.to_string())?)
}

/// Body `b` as files write it, among the bodies `live`, without its shape.
pub(crate) fn body_value(b: &Body, live: &Live) -> serde_json::Value {
    serde_json::to_value(body_to(b, live, true)).unwrap_or_default()
}

pub(crate) fn face_read(v: serde_json::Value) -> Option<crate::model::FaceRef> {
    serde_json::from_value(v).ok().map(face_from)
}

pub(crate) fn edge_read(v: serde_json::Value) -> Option<nurbix_brep::EdgeRef> {
    serde_json::from_value(v).ok().map(edge_from)
}

/// What [`body_value`] wrote; its shape is an empty mesh.
pub(crate) fn body_read(v: serde_json::Value) -> Result<Body, String> {
    let b: BodyDto = serde_json::from_value(v).map_err(|e| e.to_string())?;
    body_from(b).map(|(b, _)| b)
}

/// Bodies just read get what they are made from, first whole, so that steps rolled back hold
/// it too, then as they stand; `skip` tells the features a body is left without.
fn wake(bodies: &mut [Body], rolled: &[usize], skip: impl Fn(&[Body], usize) -> Vec<usize>) {
    crate::derived::relink(bodies, |b| b.rev);
    for i in 0..bodies.len() {
        let skip = skip(bodies, i);
        let body = &mut bodies[i];
        if rolled[i] > 0 {
            let all = crate::model::history(&body.geom).len();
            crate::model::roll_to(body, all.saturating_sub(rolled[i]));
        }
        if !skip.is_empty() {
            crate::model::suppress(body, &skip);
        }
    }
}

fn assembly_to(a: &Assembly) -> AssemblyDto {
    let place = |p: &Place| PlaceDto {
        slot: p.slot,
        definition: p.def,
        name: p.name.clone(),
        at: xf_to(&p.at),
        flexible: p.loose.as_ref().map(poses_to),
    };
    let joint = |j: &Joint| JointDto {
        from: j.from.clone(),
        to: j.to.clone(),
        lead: j.lead.clone(),
        mate: mate_to(&j.mate),
    };
    let def = |d: &Def| {
        let live: Live = d.pieces.iter().map(|p| p.slot as u64).collect();
        let bind = |p: &Piece| {
            let body = p.slot as u64;
            let all = p.bindings.iter().cloned();
            all.map(move |b| Binding { body, ..b }).collect::<Vec<_>>()
        };
        DefDto {
            id: d.id,
            name: d.name.clone(),
            card: d.card.clone(),
            bodies: d
                .pieces
                .iter()
                .map(|p| match crate::variant::spared(a, d, p) {
                    Some(b) => body_to(&b, &live, false),
                    None => body_to(&p.body, &live, false),
                })
                .collect(),
            bindings: d.pieces.iter().flat_map(bind).collect(),
            parts: d.parts.iter().map(place).collect(),
            mates: d.joints.iter().map(joint).collect(),
            // (with the same separators everywhere)
            file: d.file.as_ref().map(|l| {
                let path = l.path.to_string_lossy();
                let path = if l.path.is_relative() {
                    path.replace('\\', "/")
                } else {
                    path.into_owned()
                };
                (path, l.mark)
            }),
            family_member: d.file.as_ref().and_then(|l| l.member.clone()),
            within: d.within,
            like: d.like.as_ref().map(like_to),
        }
    };
    AssemblyDto {
        definitions: a.defs.iter().map(def).collect(),
        components: a
            .comps
            .iter()
            .map(|c| CompDto {
                id: c.id,
                definition: c.def,
                name: c.name.clone(),
                parent: c.parent,
                slot: c.slot,
                at: xf_to(&c.at),
                flexible: c.loose,
                held: c.held.as_deref().map(poses_to),
                apart: c.apart,
            })
            .collect(),
    }
}

fn assembly_from(a: AssemblyDto) -> Result<Assembly, String> {
    let def = |d: DefDto| {
        let bodies: Result<Vec<(Body, usize)>, String> =
            d.bodies.into_iter().map(body_from).collect();
        let (mut bodies, rolled): (Vec<Body>, Vec<usize>) = bodies?.into_iter().unzip();
        // (of assemblies read from STEP they were once written without a number, in order)
        if bodies.iter().all(|b| b.id == 0) {
            for (k, b) in bodies.iter_mut().enumerate() {
                b.id = k as u64 + 1;
            }
        }
        wake(&mut bodies, &rolled, |_, _| Vec::new());
        crate::derived::relink(&mut bodies, |b| b.rev);
        let piece = |body: Body| Piece {
            slot: body.id as u32,
            bindings: d
                .bindings
                .iter()
                .filter(|b| b.body == body.id)
                .cloned()
                .collect(),
            body,
        };
        Ok(Def {
            id: d.id,
            name: d.name,
            card: d.card,
            pieces: bodies.into_iter().map(piece).collect(),
            parts: d
                .parts
                .into_iter()
                .map(|p| Place {
                    slot: p.slot,
                    def: p.definition,
                    name: p.name,
                    at: xf_from(&p.at),
                    loose: p.flexible.map(poses_from),
                })
                .collect(),
            joints: d
                .mates
                .into_iter()
                .map(|j| Joint {
                    from: j.from,
                    to: j.to,
                    lead: j.lead,
                    mate: mate_from(j.mate),
                })
                .collect(),
            file: d.file.map(|(path, mark)| crate::partfile::Link {
                path: path.into(),
                mark,
                member: d.family_member,
            }),
            within: d.within,
            like: d.like.map(like_from),
        })
    };
    let defs: Result<Vec<Def>, String> = a.definitions.into_iter().map(def).collect();
    let mut defs = defs?;
    crate::variant::refill(&mut defs, false);
    Ok(Assembly {
        defs,
        comps: a
            .components
            .into_iter()
            .map(|c| Comp {
                id: c.id,
                def: c.definition,
                name: c.name,
                parent: c.parent,
                slot: c.slot,
                at: xf_from(&c.at),
                loose: c.flexible,
                held: c.held.map(|p| Arc::new(poses_from(p))),
                apart: c.apart,
            })
            .collect(),
        open: None,
    })
}

/// The project file of `bodies` with its `settings`.
pub fn save_project(bodies: &(impl Bodies + ?Sized), settings: &Settings) -> String {
    let (bodies, assembly) = (bodies.bodies(), bodies.assembly());
    // a body as its definition has it is written there alone
    let mut beside: HashMap<u64, HashSet<u64>> = HashMap::new();
    for b in bodies {
        if let Some(m) = b.member {
            beside.entry(m.comp).or_default().insert(b.id);
        }
    }
    let thin = |b: &Body| {
        let known = b.member.and_then(|m| {
            let piece = assembly?.def(m.def)?.piece(m.slot)?;
            Some((piece.body.rev == b.rev, beside.get(&m.comp)?))
        });
        known.is_some_and(|(same, beside)| {
            same && crate::assembly::within(&crate::model::whole_geometry(b), beside)
        })
    };
    let mut sheets = settings.drawing.sheets.iter();
    let first = sheets.next().map(sheet_dto);
    let exploded = exploded_to(&settings.drawing.exploded);
    let plain = nurbix_mesh::drawing::Drawing {
        exploded: settings.drawing.exploded.clone(),
        ..Default::default()
    };
    let drawing = first.filter(|_| settings.drawing != plain);
    let sheets: Vec<DrawingDto> = sheets.map(sheet_dto).collect();
    let live: Live = bodies.iter().map(|b| b.id).collect();
    let dto = FileDto {
        format: "nurbix".into(),
        version: if assembly.is_some() { 2 } else { 1 },
        bodies: bodies.iter().map(|b| body_to(b, &live, thin(b))).collect(),
        assembly: assembly.map(assembly_to),
        drawing,
        exploded,
        sheets,
        references: settings
            .references
            .iter()
            .map(|r| {
                use crate::model::RefKind;
                let (kind, a, b, c) = match r.kind {
                    RefKind::Plane { origin, normal, x } => ("plane", origin, normal, x),
                    RefKind::Axis { point, dir } => ("axis", point, dir, [0.0; 3]),
                    RefKind::Point(p) => ("point", p, [0.0; 3], [0.0; 3]),
                };
                RefDto {
                    id: r.id,
                    name: r.name.clone(),
                    kind: kind.into(),
                    a,
                    b,
                    c,
                    visible: r.visible,
                    from: r.from.as_ref().map(|f| recipe_to(f, &live)),
                }
            })
            .collect(),
        parameters: settings.parameters.clone(),
        // bindings of bodies since deleted are not kept
        bindings: settings
            .bindings
            .iter()
            .filter(|x| bodies.iter().any(|b| b.id == x.body))
            .cloned()
            .collect(),
        configurations: settings.configurations.clone(),
        active: settings.active,
        rules: settings.rules.clone(),
        feature: settings.feature.clone(),
        machining: settings.machining.clone(),
        turning: settings.turning.clone(),
        wire_cutting: settings.wire_cutting.clone(),
        nesting: settings.nesting.clone(),
        render: settings.render.clone(),
        film: settings.film.clone(),
        motion: settings.motion.clone(),
        strength: settings.strength.clone(),
        chains: settings.chains.clone(),
        approval: settings.approval.clone(),
        stock: settings.stock.clone(),
    };
    serde_json::to_string(&dto).expect("document serialises")
}

/// Parse a project file. Body revisions are assigned `rev_start + index`.
#[cfg(test)]
pub fn load_string(text: &str, rev_start: u64) -> Result<Vec<Body>, String> {
    load_project(text, rev_start).map(|(bodies, _)| bodies.to_vec())
}

/// Parse a project file, bodies and settings. Body revisions are assigned `rev_start + index`.
pub fn load_project(text: &str, rev_start: u64) -> Result<(Model, Settings), String> {
    let dto: FileDto = serde_json::from_str(text).map_err(|e| e.to_string())?;
    if dto.format != "nurbix" {
        return Err("not a Nurbix project file".into());
    }
    if dto.version > VERSION {
        return Err(format!(
            "file version {} is newer than this program supports",
            dto.version
        ));
    }
    let mut settings = Settings {
        drawing: {
            let mut drawing = nurbix_mesh::drawing::Drawing::default();
            if let Some(d) = dto.drawing {
                drawing.sheets = std::iter::once(d).chain(dto.sheets).map(setup_of).collect();
            }
            drawing.exploded = dto.exploded.map_or_else(Default::default, exploded_of);
            drawing
        },
        references: dto
            .references
            .into_iter()
            .enumerate()
            .filter_map(|(k, r)| {
                use crate::model::{RefGeom, RefKind};
                let kind = match r.kind.as_str() {
                    "plane" => RefKind::Plane {
                        origin: r.a,
                        normal: r.b,
                        x: r.c,
                    },
                    "axis" => RefKind::Axis {
                        point: r.a,
                        dir: r.b,
                    },
                    "point" => RefKind::Point(r.a),
                    _ => return None,
                };
                Some(RefGeom {
                    id: if r.id == 0 { k as u64 + 1 } else { r.id },
                    name: r.name,
                    kind,
                    visible: r.visible,
                    from: r.from.map(recipe_from),
                })
            })
            .collect(),
        parameters: dto.parameters,
        bindings: dto.bindings,
        active: dto.active.filter(|k| *k < dto.configurations.len()),
        configurations: dto.configurations,
        rules: dto.rules,
        feature: dto.feature,
        machining: dto.machining,
        turning: dto.turning,
        wire_cutting: dto.wire_cutting,
        nesting: dto.nesting,
        render: dto.render,
        film: dto.film,
        motion: dto.motion,
        strength: dto.strength,
        chains: dto.chains,
        approval: dto.approval,
        stock: dto.stock,
    };
    let thin: Vec<bool> = dto.bodies.iter().map(|b| b.geom.is_none()).collect();
    let bodies: Result<Vec<(Body, usize)>, String> =
        dto.bodies.into_iter().map(body_from).collect();
    let (mut bodies, rolled): (Vec<Body>, Vec<usize>) = bodies?.into_iter().unzip();
    let mut assembly = dto
        .assembly
        .map(assembly_from)
        .transpose()?
        .unwrap_or_default();
    crate::assembly::fill(&mut bodies, &assembly, &thin)?;
    wake(&mut bodies, &rolled, |all, i| {
        settings.left_out(all, all[i].id)
    });
    // the bodies of one shape have one revision, and so does their definition
    let mut revs: HashMap<(u64, u32), u64> = HashMap::new();
    for (i, body) in bodies.iter_mut().enumerate() {
        body.rev = rev_start + i as u64;
        if let Some(m) = body.member.filter(|_| thin[i]) {
            body.rev = *revs.entry((m.def, m.slot)).or_insert(body.rev);
        }
    }
    for d in &mut assembly.defs {
        for p in &mut d.pieces {
            p.body.rev = revs.get(&(d.id, p.slot)).copied().unwrap_or(p.body.rev);
        }
    }
    crate::derived::relink(&mut bodies, |b| b.rev);
    crate::linkage::read_turns(&mut bodies);
    let mut model = Model::from(bodies);
    model.assembly = Arc::new(assembly);
    let mut next_id = model.last_id() + 1;
    crate::assembly::settle(&mut model, &mut settings.bindings, &mut next_id);
    crate::explode::refresh(&model, &mut settings.drawing.exploded);
    Ok((model, settings))
}

/// A geometry written to a file and read back.
#[cfg(test)]
pub fn through_a_file(g: &Geometry) -> Geometry {
    geom_from(serde_json::from_str(&serde_json::to_string(&geom_to(g)).unwrap()).unwrap()).unwrap()
}

#[cfg(test)]
mod tests {
    use super::*;
    use nurbix_brep::primitives::box_part;
    use nurbix_solver::Constraint;

    fn body(id: u64, geom: Geometry) -> Body {
        Body {
            id,
            name: format!("body {id}"),
            geom,
            xf: Xform::IDENTITY,
            pos: [1.0, 2.0, 3.0],
            rot: [10.0, 20.0, 30.0],
            color: [0.1, 0.2, 0.3],
            density: 1.0 + id as f64,
            mates: matches!(id, 2 | 4)
                .then_some(Mate {
                    kind: if id == 2 {
                        MateKind::Axis
                    } else {
                        MateKind::Slider
                    },
                    origin: [1.0, 2.0, 3.0],
                    dir: [0.0, 0.0, 1.0],
                    to: 1,
                    to_origin: [0.0, 0.5, 0.0],
                    to_dir: [1.0, 0.0, 0.0],
                    gap: 2.5,
                    twist: Some(33.0),
                    limits: (id == 4).then_some([-1.0, 4.0]),
                    along: 0.0,
                    follow: None,
                    on: Default::default(),
                    track: None,
                })
                .into_iter()
                .collect(),
            visible: id != 3,
            rev: 0,
            tail: Default::default(),
            used: false,
            callouts: Vec::new(),
            looks: Default::default(),
            card: Default::default(),
            member: None,
        }
    }

    #[test]
    fn a_scene_with_every_modelling_feature_reloads_with_identical_solids() {
        use crate::sketch::SketchOp;
        let sketch_body = |id: u64, op: SketchOp, build: &dyn Fn(&mut SketchData)| {
            let mut d = SketchData::new(SketchPlane::Xy);
            build(&mut d);
            body(
                id,
                Geometry::Sketch {
                    data: Arc::new(d),
                    op,
                },
            )
        };
        let rect = |x0: f64, y0: f64, x1: f64, y1: f64| {
            move |d: &mut SketchData| {
                let p = [
                    d.sk.add_point(x0, y0),
                    d.sk.add_point(x1, y0),
                    d.sk.add_point(x1, y1),
                    d.sk.add_point(x0, y1),
                ];
                for i in 0..4 {
                    d.sk.add_line(p[i], p[(i + 1) % 4]);
                }
            }
        };
        let cube = Arc::new(Operand {
            geom: Geometry::Box {
                sx: 10.0,
                sy: 10.0,
                sz: 10.0,
            },
            xf: Xform::IDENTITY,
        });
        let part = cube.geom.part().unwrap();
        let edge = part
            .edges()
            .iter()
            .position(|e| {
                e.start.z == 10.0 && e.end.z == 10.0 && e.start.y == 0.0 && e.end.y == 0.0
            })
            .unwrap();
        let top = part
            .faces
            .iter()
            .position(|f| matches!(&f.surface, nurbix_brep::Surface::Plane(fr) if (fr.z * if f.same_sense { 1.0 } else { -1.0 }).z > 0.99))
            .unwrap();
        let bodies = vec![
            body(
                1,
                Geometry::Fillet {
                    base: cube.clone(),
                    edge: nurbix_brep::EdgeRef::of(&part, edge),
                    size: 1.0,
                    size_end: Some(2.5),
                    chamfer: false,
                    bevel: None,
                    smooth: false,
                    chain: false,
                    more: Vec::new(),
                },
            ),
            body(
                2,
                Geometry::FilletCorner {
                    base: cube.clone(),
                    vertex: [10.0, 10.0, 10.0],
                    size: 2.0,
                },
            ),
            body(
                4,
                Geometry::Shell {
                    base: cube.clone(),
                    thickness: 1.0,
                    open: vec![crate::model::PlaneRef::of(&part, top).unwrap()],
                },
            ),
            sketch_body(
                5,
                SketchOp::Loft {
                    depth: 6.0,
                    scale: 0.5,
                    twist: 40.0,
                },
                &rect(0.0, 0.0, 4.0, 4.0),
            ),
            sketch_body(
                6,
                SketchOp::Draft {
                    depth: 6.0,
                    angle: 4.0,
                },
                &rect(0.0, 0.0, 6.0, 6.0),
            ),
            sketch_body(
                8,
                SketchOp::Shell {
                    depth: 5.0,
                    wall: 0.5,
                    floor: 0.5,
                },
                &rect(0.0, 0.0, 6.0, 6.0),
            ),
            sketch_body(
                9,
                SketchOp::Helix {
                    pitch: 3.0,
                    turns: 1.5,
                },
                &rect(5.0, 0.0, 7.0, 1.0),
            ),
            sketch_body(
                10,
                SketchOp::Sweep {
                    twist: 90.0,
                    scale: 0.6,
                    rise: 0.0,
                },
                &|d: &mut SketchData| {
                    let (a, b) = (d.sk.add_point(0.0, 0.0), d.sk.add_point(12.0, 0.0));
                    d.sk.add_line(a, b);
                    rect(-1.0, -1.5, 1.0, 1.5)(d);
                },
            ),
            sketch_body(
                11,
                SketchOp::Pipe {
                    radius: 1.0,
                    wall: 0.0,
                },
                &|d: &mut SketchData| {
                    let (a, b) = (d.sk.add_point(0.0, 0.0), d.sk.add_point(9.0, 0.0));
                    d.sk.add_line(a, b);
                },
            ),
        ];
        // every solid also survives a STEP export + import
        for b in &bodies {
            let Some(part) = b.geom.part() else { continue };
            let text = nurbix_step::write_step(std::slice::from_ref(part.as_ref()), "qa");
            let model = nurbix_step::read_step(&text).unwrap();
            assert_eq!(model.parts.len(), 1, "body {}", b.id);
            let vol = |p: &nurbix_brep::Part| {
                let params = nurbix_brep::TessParams::for_part(p);
                nurbix_brep::tessellate_part(p, &params).0.signed_volume()
            };
            let (va, vb) = (vol(&part), vol(&model.parts[0]));
            assert!(
                (va - vb).abs() <= 0.03 * va.abs(),
                "body {} ({}): STEP round trip {va} vs {vb}",
                b.id,
                b.geom.label()
            );
        }
        let back = load_string(&save_string(&bodies), 0).unwrap();
        assert_eq!(back.len(), bodies.len());
        for (a, b) in bodies.iter().zip(&back) {
            let (va, vb) = (
                crate::model::build(&a.geom).volume,
                crate::model::build(&b.geom).volume,
            );
            assert!(va > 1.0, "body {} built nothing", a.id);
            assert!((va - vb).abs() <= 1e-9 * va, "body {}: {va} vs {vb}", a.id);
            assert_eq!(a.geom.label(), b.geom.label());
        }
    }

    #[test]
    fn roundtrip_every_geometry_kind() {
        let mut d = SketchData::new(SketchPlane::Yz);
        let (a, b) = (d.sk.add_point(0.0, 0.0), d.sk.add_point(4.0, 0.0));
        d.sk.add_line(a, b);
        d.sk.add_constraint(Constraint::Distance(a, b, 4.0));
        let mesh = nurbix_mesh::shapes::cuboid(1.0, 2.0, 3.0);
        let mut moved = body(7, Geometry::Brep(Arc::new(box_part(1.0, 2.0, 3.0))));
        moved.xf = Xform {
            s: 2.0,
            t: Vec3::new(5.0, 0.0, 1.0),
            ..Xform::IDENTITY
        };
        let bodies = vec![
            body(
                1,
                Geometry::Box {
                    sx: 1.0,
                    sy: 2.0,
                    sz: 3.0,
                },
            ),
            body(2, Geometry::Cylinder { r: 1.0, h: 2.0 }),
            body(3, Geometry::Sphere { r: 1.5 }),
            body(4, Geometry::Cone { r: 1.0, h: 2.0 }),
            body(
                5,
                Geometry::Torus {
                    major: 3.0,
                    minor: 1.0,
                },
            ),
            body(
                6,
                Geometry::Sketch {
                    data: Arc::new(d),
                    op: SketchOp::Extrude { depth: 2.5 },
                },
            ),
            moved,
            body(8, Geometry::Mesh(Arc::new(mesh))),
            body(
                10,
                Geometry::Fillet {
                    base: Arc::new(Operand {
                        geom: Geometry::Box {
                            sx: 5.0,
                            sy: 5.0,
                            sz: 5.0,
                        },
                        xf: Xform::IDENTITY,
                    }),
                    edge: nurbix_brep::EdgeRef::index(1),
                    size: 0.5,
                    size_end: Some(1.5),
                    chamfer: true,
                    bevel: None,
                    smooth: false,
                    chain: true,
                    more: Vec::new(),
                },
            ),
            body(
                9,
                Geometry::Boolean {
                    a: Arc::new(Operand {
                        geom: Geometry::Box {
                            sx: 4.0,
                            sy: 4.0,
                            sz: 4.0,
                        },
                        xf: Xform::IDENTITY,
                    }),
                    b: Arc::new(Operand {
                        geom: Geometry::Sphere { r: 2.5 },
                        xf: Xform::translation(Vec3::new(2.0, 2.0, 2.0)),
                    }),
                    op: BoolOp::Intersect,
                },
            ),
        ];
        let text = save_string(&bodies);
        let back = load_string(&text, 100).unwrap();
        assert_eq!(back.len(), bodies.len());
        for (a, b) in bodies.iter().zip(&back) {
            assert_eq!(
                (a.id, &a.name, a.pos, a.color, a.density, &a.mates, a.visible),
                (b.id, &b.name, b.pos, b.color, b.density, &b.mates, b.visible)
            );
            assert_eq!(a.geom.label(), b.geom.label());
            assert_eq!(a.xf, b.xf);
        }
        // B-Rep geometry survives with identical volume
        let vol = |g: &Geometry| crate::model::build(g).volume;
        for i in [0usize, 4, 6, 7, 8, 9] {
            let (va, vb) = (vol(&bodies[i].geom), vol(&back[i].geom));
            assert!(
                (va - vb).abs() <= 1e-9 * va.max(1.0),
                "body {i}: {va} vs {vb}"
            );
        }
        // the sketch keeps its constraints
        let Geometry::Sketch { data, op } = &back[5].geom else {
            panic!()
        };
        assert_eq!(
            (*op, data.plane, data.sk.constraints().len()),
            (SketchOp::Extrude { depth: 2.5 }, SketchPlane::Yz, 1)
        );
    }

    #[test]
    fn configurations_round_trip_with_their_features_left_out() {
        let shelled = Geometry::Shell {
            base: Arc::new(Operand {
                geom: Geometry::Box {
                    sx: 4.0,
                    sy: 4.0,
                    sz: 4.0,
                },
                xf: Xform::IDENTITY,
            }),
            thickness: 0.5,
            open: Vec::new(),
        };
        let mut b = body(1, shelled);
        let settings = Settings {
            parameters: vec![("w".into(), "40".into()), ("h".into(), "w / 2".into())],
            configurations: vec![
                Configuration {
                    name: "small".into(),
                    values: vec![("w".into(), "10".into())],
                    suppressed: vec![(1, 1)],
                },
                Configuration {
                    name: "plain".into(),
                    ..Default::default()
                },
            ],
            active: Some(0),
            ..Default::default()
        };
        crate::model::suppress(&mut b, &settings.suppressed_of(1));
        assert_eq!(crate::steps::out_of(&b.geom), [1]);
        let text = save_project(&[b], &settings);
        let (bodies, back) = load_project(&text, 1).unwrap();
        assert_eq!(back, settings);
        // the file keeps the whole history; the configuration in force leaves the shell out
        assert_eq!(crate::steps::out_of(&bodies[0].geom), [1]);
        let whole = crate::model::whole_geometry(&bodies[0]);
        assert!(crate::steps::out_of(&whole).is_empty());
        assert_eq!(back.effective_parameters()[0], ("w".into(), "10".into()));
        assert_eq!(back.effective_parameters()[1], ("h".into(), "w / 2".into()));
        // a file of an older version reads without configurations
        let old = text.replace(",\"configurations\"", ",\"x_configurations\"");
        let (_, plain) = load_project(&old, 1).unwrap();
        assert!(plain.configurations.is_empty());
    }

    #[test]
    fn shells_round_trip() {
        let g = Geometry::Shell {
            base: Arc::new(Operand {
                geom: Geometry::Box {
                    sx: 4.0,
                    sy: 4.0,
                    sz: 4.0,
                },
                xf: Xform::IDENTITY,
            }),
            thickness: 0.5,
            open: vec![crate::model::PlaneRef {
                name: Some(77),
                normal: [0.0, 0.0, 1.0],
                offset: 4.0,
            }],
        };
        let json = serde_json::to_string(&geom_to(&g)).unwrap();
        let Geometry::Shell {
            thickness, open, ..
        } = geom_from(serde_json::from_str(&json).unwrap()).unwrap()
        else {
            panic!()
        };
        assert_eq!(thickness, 0.5);
        assert_eq!(open[0].offset, 4.0);
    }

    #[test]
    fn variable_fillets_round_trip() {
        let g = Geometry::Fillet {
            base: Arc::new(Operand {
                geom: Geometry::Box {
                    sx: 4.0,
                    sy: 4.0,
                    sz: 4.0,
                },
                xf: Xform::IDENTITY,
            }),
            edge: nurbix_brep::EdgeRef::index(2),
            size: 0.5,
            size_end: Some(1.25),
            chamfer: false,
            bevel: None,
            smooth: false,
            chain: true,
            more: Vec::new(),
        };
        let json = serde_json::to_string(&geom_to(&g)).unwrap();
        let Geometry::Fillet {
            size,
            size_end,
            chain,
            ..
        } = geom_from(serde_json::from_str(&json).unwrap()).unwrap()
        else {
            panic!()
        };
        assert_eq!((size, size_end, chain), (0.5, Some(1.25), true));
        // files written before variable fillets and tangent chains existed still load, as
        // fillets of the one edge
        let old = json
            .replace(",\"size_end\":1.25", "")
            .replace(",\"chain\":true", "");
        assert!(!old.contains("chain"));
        let Geometry::Fillet { chain, .. } =
            geom_from(serde_json::from_str(&old).unwrap()).unwrap()
        else {
            panic!()
        };
        assert!(!chain);
    }

    #[test]
    fn curvature_continuous_fillets_round_trip() {
        let of = |smooth: bool| {
            let g = Geometry::Fillet {
                base: Arc::new(Operand {
                    geom: Geometry::Box {
                        sx: 4.0,
                        sy: 4.0,
                        sz: 4.0,
                    },
                    xf: Xform::IDENTITY,
                }),
                edge: nurbix_brep::EdgeRef::index(2),
                size: 0.5,
                size_end: None,
                chamfer: false,
                bevel: None,
                smooth,
                chain: true,
                more: Vec::new(),
            };
            serde_json::to_string(&geom_to(&g)).unwrap()
        };
        let read = |s: &str| match geom_from(serde_json::from_str(s).unwrap()).unwrap() {
            Geometry::Fillet { smooth, .. } => smooth,
            _ => panic!(),
        };
        assert!(read(&of(true)));
        // the others are written as ever, and files from before have none
        assert!(!of(false).contains("smooth") && !read(&of(false)));
    }

    #[test]
    fn chamfers_not_alike_on_both_faces_round_trip() {
        let of = |bevel| {
            let g = Geometry::Fillet {
                base: Arc::new(Operand {
                    geom: Geometry::Box {
                        sx: 4.0,
                        sy: 4.0,
                        sz: 4.0,
                    },
                    xf: Xform::IDENTITY,
                }),
                edge: nurbix_brep::EdgeRef::index(2),
                size: 0.5,
                size_end: None,
                chamfer: true,
                bevel,
                smooth: false,
                chain: true,
                more: Vec::new(),
            };
            serde_json::to_string(&geom_to(&g)).unwrap()
        };
        let read = |s: &str| match geom_from(serde_json::from_str(s).unwrap()).unwrap() {
            Geometry::Fillet { bevel, .. } => bevel,
            _ => panic!(),
        };
        for (angle, swap) in [(false, false), (false, true), (true, true)] {
            let bevel = Some(crate::model::Bevel {
                second: 1.25,
                angle,
                swap,
            });
            assert_eq!(read(&of(bevel)), bevel);
        }
        // the others are written as ever, and files from before have none
        assert!(!of(None).contains("bevel") && read(&of(None)).is_none());
    }

    #[test]
    fn corner_blends_round_trip() {
        let g = Geometry::FilletCorner {
            base: Arc::new(Operand {
                geom: Geometry::Box {
                    sx: 4.0,
                    sy: 4.0,
                    sz: 4.0,
                },
                xf: Xform::IDENTITY,
            }),
            vertex: [4.0, 4.0, 4.0],
            size: 1.0,
        };
        let json = serde_json::to_string(&geom_to(&g)).unwrap();
        let back = geom_from(serde_json::from_str(&json).unwrap()).unwrap();
        let Geometry::FilletCorner { vertex, size, .. } = back else {
            panic!()
        };
        assert_eq!((vertex, size), ([4.0, 4.0, 4.0], 1.0));
    }

    #[test]
    fn loft_sketches_round_trip() {
        let mut d = SketchData::new(SketchPlane::Xz);
        d.sk.add_point(0.0, 0.0);
        let d = Arc::new(d);
        for op in [
            SketchOp::Loft {
                depth: 4.0,
                scale: 0.5,
                twist: 30.0,
            },
            SketchOp::Shell {
                depth: 3.0,
                wall: 0.4,
                floor: 0.2,
            },
            SketchOp::Sweep {
                twist: 0.0,
                scale: 1.0,
                rise: 0.0,
            },
            SketchOp::Sweep {
                twist: 45.0,
                scale: 0.5,
                rise: 6.0,
            },
            SketchOp::Helix {
                pitch: 3.0,
                turns: 2.5,
            },
            SketchOp::Draft {
                depth: 2.0,
                angle: 5.0,
            },
            SketchOp::Pipe {
                radius: 1.5,
                wall: 0.25,
            },
        ] {
            let g = geom_to(&Geometry::Sketch {
                data: d.clone(),
                op,
            });
            let json = serde_json::to_string(&g).unwrap();
            let Geometry::Sketch { op: back, .. } =
                geom_from(serde_json::from_str(&json).unwrap()).unwrap()
            else {
                panic!()
            };
            assert_eq!(back, op);
        }
    }

    #[test]
    fn the_picture_under_a_sketch_round_trips() {
        let mut d = SketchData::new(SketchPlane::Xy);
        d.sk.add_point(0.0, 0.0);
        let op = SketchOp::Extrude { depth: 5.0 };
        let text = |d: &SketchData| {
            let data = Arc::new(d.clone());
            serde_json::to_string(&geom_to(&Geometry::Sketch { data, op })).unwrap()
        };
        assert!(!text(&d).contains("picture"));
        let mut file = std::io::Cursor::new(Vec::new());
        image::RgbImage::from_pixel(30, 20, image::Rgb([9, 90, 200]))
            .write_to(&mut file, image::ImageFormat::Png)
            .unwrap();
        let mut p = crate::picture::Picture::new(file.into_inner(), 60.0).unwrap();
        (p.at, p.turn, p.strength, p.shown) = ([3.0, -4.0], 12.5, 0.25, false);
        d.picture = Some(p);
        let json = text(&d);
        let read = |json: &str| geom_from(serde_json::from_str(json).unwrap());
        let Ok(Geometry::Sketch { data, .. }) = read(&json) else {
            panic!()
        };
        assert_eq!(data.picture, d.picture);
        // a spoilt picture is said, not left out
        let at = json.find("\"file\":\"").unwrap() + 8;
        assert!(read(&format!("{}*{}", &json[..at], &json[at + 1..])).is_err());
    }

    #[test]
    fn equation_curves_round_trip() {
        use crate::derived::{Make, Wires};
        for k in 0..crate::equation::READY.len() {
            let made = Make::Wires(Wires::Equation(Box::new(crate::equation::Equation::ready(
                k,
            ))));
            let g = Geometry::Linked {
                from: Vec::new(),
                make: made.clone(),
            };
            let json = serde_json::to_string(&geom_to(&g)).unwrap();
            let Geometry::Linked { make, .. } =
                geom_from(serde_json::from_str(&json).unwrap()).unwrap()
            else {
                panic!()
            };
            assert_eq!(make, made);
        }
    }

    #[test]
    fn pipe_runs_round_trip() {
        use crate::derived::Make;
        use crate::frames::Along;
        use crate::piping::{Corner, Course, End, Line, PipeSize, Pipes, Stop};
        use nurbix_brep::piping::sizes;
        let edge = nurbix_brep::EdgeRef {
            index: 4,
            sig: Some(([1.0, 2.0, 3.0], [0.0, 0.0, 1.0])),
            faces: Some(([7, 8], 1)),
        };
        let mut run = Pipes::new(PipeSize::of(&sizes::size("DN 50").unwrap()));
        run.sizes.push(PipeSize {
            name: String::new(),
            od: 20.0,
            wall: 1.25,
            corner: Corner::Bent,
            radius: 45.0,
            class: String::new(),
        });
        let line = |course, ends| Line {
            course,
            size: 1,
            ends,
        };
        let stops = vec![
            Stop::Opening(1, edge),
            Stop::At([1.0, 2.0, 3.0]),
            Stop::On([4.0, 5.0, 6.0]),
        ];
        let square = false;
        run.lines = vec![
            line(Course::Through { stops, square }, [End::Flange, End::Cap]),
            line(
                Course::Lines(Along::Edge(0, edge)),
                [End::Blind, End::Plain],
            ),
            line(Course::Lines(Along::All(2)), [End::Plain; 2]),
        ];
        (run.lead, run.gap, run.gasket, run.welded) = (80.0, 1.5, 3.0, true);
        let made = Make::Pipes(Box::new(run));
        let g = Geometry::Linked {
            from: Vec::new(),
            make: made.clone(),
        };
        let json = serde_json::to_string(&geom_to(&g)).unwrap();
        let Geometry::Linked { make, .. } =
            geom_from(serde_json::from_str(&json).unwrap()).unwrap()
        else {
            panic!()
        };
        assert_eq!(make, made);
    }

    #[test]
    fn hoses_round_trip() {
        use crate::derived::Make;
        use crate::hosing::{Grip, Hose, HoseEnd};
        use crate::piping::Stop;
        let edge = nurbix_brep::EdgeRef {
            index: 4,
            sig: Some(([1.0, 2.0, 3.0], [0.0, 0.0, 1.0])),
            faces: Some(([7, 8], 1)),
        };
        let plain = Hose::of(nurbix_brep::hose::hose_size("1SN DN 10").unwrap());
        let own = Hose {
            name: String::new(),
            id: 12.5,
            od: 18.0,
            radius: 75.0,
            stops: vec![Stop::Opening(1, edge), Stop::At([1.0, 2.0, 3.0])],
            ends: [
                HoseEnd {
                    grip: Grip::Pushed,
                    take: 21.0,
                },
                HoseEnd {
                    grip: Grip::Nut,
                    take: 31.5,
                },
            ],
            straight: 12.0,
            length: Some(640.0),
            droop: Some(210.0),
        };
        for h in [plain, own] {
            let make = Make::Hose(Box::new(h));
            let g = Geometry::Linked {
                from: Vec::new(),
                make: make.clone(),
            };
            let json = serde_json::to_string(&geom_to(&g)).unwrap();
            let back = geom_from(serde_json::from_str(&json).unwrap()).unwrap();
            assert!(matches!(back, Geometry::Linked { make: m, .. } if m == make));
        }
    }

    #[test]
    fn harnesses_round_trip() {
        use crate::derived::Make;
        use crate::harness::{Cover, Harness, Line, Look, Plug, Seat, Spot, Wire};
        let edge = nurbix_brep::EdgeRef {
            index: 4,
            sig: Some(([1.0, 2.0, 3.0], [0.0, 0.0, 1.0])),
            faces: Some(([7, 8], 1)),
        };
        let (at, way) = ([1.0, 2.0, 3.0], [0.0, 1.0, 0.0]);
        let seats = [
            Seat::Free { at, way },
            Seat::On { from: 0, at, way },
            Seat::Opening(1, edge),
        ];
        let plug = |(k, seat): (usize, Seat)| Plug {
            part: format!("part {k}"),
            look: Look::ALL[k],
            turn: 15.0 * k as f64,
            ..Plug::new(format!("X{k}"), 2 + k, seat)
        };
        let all = Harness {
            plugs: seats.into_iter().enumerate().map(plug).collect(),
            lines: vec![
                Line::new(vec![Spot::Plug(0), Spot::At(at), Spot::Plug(1)]),
                Line {
                    length: Some(300.0),
                    cover: Cover::Conduit,
                    thick: 1.5,
                    ..Line::new(vec![Spot::On(at), Spot::Clip(1, edge), Spot::Plug(2)])
                },
            ],
            wires: vec![Wire {
                name: "W1".into(),
                ends: [(0, "1".into()), (2, "A".into())],
                size: 0.75,
                od: 1.9,
                colour: "RD/BK".into(),
            }],
            bend: 5.0,
            straight: 12.0,
            allowance: 20.0,
            slack: 0.0,
        };
        for h in [Harness::default(), all] {
            let make = Make::Harness(Box::new(h));
            let g = Geometry::Linked {
                from: Vec::new(),
                make: make.clone(),
            };
            let json = serde_json::to_string(&geom_to(&g)).unwrap();
            let back = geom_from(serde_json::from_str(&json).unwrap()).unwrap();
            assert!(matches!(back, Geometry::Linked { make: m, .. } if m == make));
        }
    }

    #[test]
    fn lattices_round_trip() {
        use crate::derived::Make;
        use crate::infill::Infill;
        for cell in nurbix_mesh::lattice::Cell::ALL {
            let plain = Infill {
                cell,
                ..Infill::default()
            };
            let all = Infill {
                stretch: [1.0, 1.5, 0.5],
                grows: Some((1, true, 2.5)),
                round: 0.25,
                skin: 0.0,
                open: vec![crate::model::FaceRef {
                    index: 3,
                    at: [1.0, 2.0, 3.0],
                    name: Some(77),
                }],
                ..plain.clone()
            };
            for how in [plain, all] {
                let made = Make::Lattice(Box::new(how));
                let g = Geometry::Linked {
                    from: Vec::new(),
                    make: made.clone(),
                };
                let json = serde_json::to_string(&geom_to(&g)).unwrap();
                let Geometry::Linked { make, .. } =
                    geom_from(serde_json::from_str(&json).unwrap()).unwrap()
                else {
                    panic!()
                };
                assert_eq!(make, made);
            }
        }
    }

    #[test]
    fn a_3d_sweep_path_round_trips() {
        let mut d = SketchData::new(SketchPlane::Xy);
        d.sk.add_point(0.0, 0.0);
        d.path3 = vec![[0.0, 0.0, 0.0], [5.0, 1.0, 2.0], [9.0, -1.0, 4.0]];
        d.edge_path = vec![[0.0, 0.0, 0.0], [5.0, 0.0, 0.0], [5.0, 5.0, 1.0]];
        d.edge_corners = vec![1];
        let g = geom_to(&Geometry::Sketch {
            data: Arc::new(d.clone()),
            op: SketchOp::Sweep {
                twist: 0.0,
                scale: 1.0,
                rise: 0.0,
            },
        });
        let json = serde_json::to_string(&g).unwrap();
        let Geometry::Sketch { data, .. } =
            geom_from(serde_json::from_str(&json).unwrap()).unwrap()
        else {
            panic!()
        };
        assert_eq!(data.path3, d.path3);
        assert_eq!(data.edge_path, d.edge_path);
        assert_eq!(data.edge_corners, d.edge_corners);
        // older files carry no edge path
        let old = json.replace(",\"sweep_edge_path\":[[0.0,0.0,0.0],[5.0,0.0,0.0],[5.0,5.0,1.0]],\"sweep_edge_corners\":[1]", "");
        assert_ne!(old, json);
        let Geometry::Sketch { data, .. } = geom_from(serde_json::from_str(&old).unwrap()).unwrap()
        else {
            panic!()
        };
        assert!(data.edge_path.is_empty() && data.edge_corners.is_empty());
    }

    #[test]
    fn a_standard_part_round_trips() {
        use crate::fastener::{Fastener, FastenerKind, Form};
        for form in Form::ALL {
            let mut f = Fastener::new(FastenerKind::SocketScrew, "M10", 35.0);
            f.form = form;
            let g = Geometry::Fastener(f);
            let json = serde_json::to_string(&geom_to(&g)).unwrap();
            let back = geom_from(serde_json::from_str(&json).unwrap()).unwrap();
            assert_eq!(format!("{back:?}"), format!("{g:?}"));
            // a project from before the full shapes keeps its plain parts
            assert_eq!(json.contains("form"), form != Form::Simple, "{json}");
        }
    }

    #[test]
    fn a_feature_pattern_round_trips() {
        use crate::pattern::PatternKind;
        let base = Geometry::Boolean {
            a: Arc::new(Operand {
                geom: Geometry::Box {
                    sx: 10.0,
                    sy: 10.0,
                    sz: 2.0,
                },
                xf: Xform::IDENTITY,
            }),
            b: Arc::new(Operand {
                geom: Geometry::Cylinder { r: 1.0, h: 5.0 },
                xf: Xform::translation(nurbix_nurbs::Vec3::new(2.0, 2.0, -1.0)),
            }),
            op: BoolOp::Subtract,
        };
        for kind in [
            PatternKind::Linear {
                dir: [1.0, 0.0, 0.0],
                step: 3.0,
                count: 3.0,
                dir2: [0.0, 1.0, 0.0],
                step2: 2.5,
                count2: 2.0,
            },
            PatternKind::Circular {
                point: [5.0, 5.0, 0.0],
                dir: [0.0, 0.0, 1.0],
                angle: 360.0,
                count: 4.0,
            },
            PatternKind::Mirror {
                point: [5.0, 0.0, 0.0],
                normal: [1.0, 0.0, 0.0],
            },
            PatternKind::Points {
                x: [1.0, 0.0, 0.0],
                y: [0.0, 1.0, 0.0],
                from: Some([0.0, 0.0, 2.0]),
                at: vec![[4.0, 3.0, 45.0], [7.5, 2.0, 0.0]],
            },
            PatternKind::Fill {
                face: 1,
                face_at: [5.0, 5.0, 2.0],
                face_name: Some(77),
                layout: crate::pattern::Layout::Staggered,
                spacing: 2.5,
                margin: 0.5,
                angle: 15.0,
            },
        ] {
            let mut how = crate::pattern::Pattern::new(1, kind);
            for (more, skip) in [(vec![], vec![]), (vec![3, 2], vec![[1, 0], [-2, 3]])] {
                (how.more, how.skip) = (more, skip);
                let g = Geometry::Pattern {
                    base: Arc::new(Operand {
                        geom: base.clone(),
                        xf: Xform::IDENTITY,
                    }),
                    how: how.clone(),
                };
                let json = serde_json::to_string(&geom_to(&g)).unwrap();
                let back = geom_from(serde_json::from_str(&json).unwrap()).unwrap();
                assert_eq!(format!("{back:?}"), format!("{g:?}"));
                // written before all of this was there: cut one by one, none left out
                let mut old: serde_json::Value = serde_json::from_str(&json).unwrap();
                let of = old.as_object_mut().unwrap().values_mut().next().unwrap();
                let of = match of.is_object() {
                    true => of.as_object_mut().unwrap(),
                    false => old.as_object_mut().unwrap(),
                };
                for key in ["more", "skip", "at_once"] {
                    of.remove(key);
                }
                let Geometry::Pattern { how: old, .. } =
                    geom_from(serde_json::from_value(old).unwrap()).unwrap()
                else {
                    panic!();
                };
                assert!(!old.at_once && old.more.is_empty() && old.skip.is_empty());
                assert_eq!((old.seed, &old.kind), (how.seed, &how.kind));
            }
        }
    }

    #[test]
    fn a_hole_round_trips_with_its_sketch() {
        use crate::hole::{Fit, HoleKind, HoleSpec};
        let spec = HoleSpec::standard(HoleKind::Tapped, 7, Fit::Normal, Some(12.0), 300.0);
        let d = spec.sketch(
            nurbix_nurbs::Vec3::new(1.0, 2.0, 3.0),
            nurbix_nurbs::Vec3::new(0.0, 0.0, 1.0),
            nurbix_nurbs::Vec3::new(1.0, 0.0, 0.0),
        );
        let g = geom_to(&Geometry::Sketch {
            data: Arc::new(d),
            op: crate::hole::OP,
        });
        let json = serde_json::to_string(&g).unwrap();
        let Geometry::Sketch { data, op } =
            geom_from(serde_json::from_str(&json).unwrap()).unwrap()
        else {
            panic!()
        };
        assert_eq!((data.hole.clone(), op), (Some(spec), crate::hole::OP));
        // a sketch that is no hole writes none
        let plain = geom_to(&Geometry::Sketch {
            data: Arc::new(SketchData::new(SketchPlane::Xy)),
            op: crate::hole::OP,
        });
        assert!(!serde_json::to_string(&plain).unwrap().contains("hole"));
    }

    #[test]
    fn a_body_keeps_several_mates_and_files_with_one_mate_still_read() {
        let mut b = body(2, Geometry::Sphere { r: 1.0 });
        let first = b.mates[0].clone();
        b.mates.push(Mate {
            kind: MateKind::Flush,
            gap: -1.5,
            twist: None,
            ..first.clone()
        });
        b.mates.push(Mate {
            kind: MateKind::TangentPlane,
            ..first.clone()
        });
        b.mates.push(Mate {
            kind: MateKind::Revolute,
            along: 4.5,
            follow: Some(Follow {
                kind: Coupling::Gear,
                body: 1,
                mate: 0,
                a: 12.0,
                b: 36.0,
                offset: -7.0,
            }),
            ..first.clone()
        });
        b.mates.push(Mate {
            kind: MateKind::Ball,
            ..first.clone()
        });
        let text = save_string(&[body(1, Geometry::Sphere { r: 2.0 }), b.clone()]);
        let back = load_string(&text, 0).unwrap();
        assert_eq!(back[1].mates, b.mates);
        // as files were written before: one mate under "mate"
        let mut v: serde_json::Value = serde_json::from_str(&text).unwrap();
        let body = &mut v["bodies"][1];
        let one = body["mates"][0].clone();
        body.as_object_mut().unwrap().remove("mates");
        body["mate"] = one;
        let old = load_string(&v.to_string(), 0).unwrap();
        assert_eq!(old[1].mates, vec![first]);
    }

    #[test]
    fn a_freeform_body_keeps_its_cage() {
        let mut cage = nurbix_brep::subd::Cage::block([20.0, 30.0, 40.0], [1, 2, 1]);
        cage.sharp.insert([0, 1]);
        cage.corners.insert(3);
        let g = Geometry::Freeform {
            cage: Arc::new(cage.clone()),
            rough: true,
        };
        let json = serde_json::to_string(&geom_to(&g)).unwrap();
        let back = geom_from(serde_json::from_str(&json).unwrap()).unwrap();
        let Geometry::Freeform { cage: now, rough } = back else {
            panic!()
        };
        assert!(*now == cage && !rough);
        // (one no surface follows is no project's)
        let bad = json.replace("\"faces\":[[", "\"faces\":[[999,");
        assert!(geom_from(serde_json::from_str(&bad).unwrap()).is_err());
    }

    #[test]
    fn a_sheet_metal_part_keeps_its_sizes_and_flanges() {
        use nurbix_brep::sheet::{Bend, Flange, SheetMetal};
        let sheet = SheetMetal {
            width: 70.0,
            radius: 1.25,
            k_factor: 0.38,
            flanges: vec![Flange {
                edge: 3,
                bends: vec![
                    Bend {
                        angle: -45.0,
                        length: 6.0,
                    },
                    Bend {
                        angle: 135.0,
                        length: 0.0,
                    },
                ],
                inset: [2.0, 3.5],
            }],
            ..SheetMetal::default()
        };
        let g = Geometry::SheetMetal(sheet.clone());
        let json = serde_json::to_string(&geom_to(&g)).unwrap();
        let Geometry::SheetMetal(back) = geom_from(serde_json::from_str(&json).unwrap()).unwrap()
        else {
            panic!()
        };
        assert_eq!(back, sheet);
        // and one on a sketched base, rounded, with a hole and a corner relief
        let sheet = SheetMetal {
            base: Some(
                nurbix_brep::Profile::rounded_rectangle(50.0, 30.0, 4.0)
                    .with_circular_hole([10.0, 5.0], 2.5),
            ),
            relief: 1.5,
            ..sheet
        };
        let g = Geometry::SheetMetal(sheet.clone());
        let json = serde_json::to_string(&geom_to(&g)).unwrap();
        let Geometry::SheetMetal(back) = geom_from(serde_json::from_str(&json).unwrap()).unwrap()
        else {
            panic!()
        };
        assert_eq!(back, sheet);
    }

    #[test]
    fn face_edits_are_saved_with_their_faces() {
        use crate::model::{FaceEdit, FaceRef};
        let face = |index: usize| FaceRef {
            name: index.is_multiple_of(2).then_some(index as u64 * 1_000_003),
            index,
            at: [index as f64, 0.5, -2.0],
        };
        for edit in [
            FaceEdit::Offset {
                face: face(3),
                d: -1.25,
            },
            FaceEdit::Move {
                faces: vec![face(1), face(4)],
                shift: [1.0, 2.0, 0.0],
            },
            FaceEdit::Draft {
                faces: vec![face(0), face(2)],
                neutral: [0.0, 0.0, 5.0],
                pull: [0.0, 0.0, -1.0],
                angle: 2.5,
            },
            FaceEdit::Delete { face: face(7) },
            FaceEdit::FullRound {
                face: face(3),
                other: true,
            },
            FaceEdit::Scale {
                about: [1.0, 0.0, -2.5],
                by: [1.5, 0.75, 2.0],
                each: true,
            },
            FaceEdit::Flex(crate::flexed::Flexed {
                kind: crate::flexed::Kind::Twist,
                about: [1.0, 2.0, 0.0],
                along: [0.0, 0.0, -1.0],
                towards: [0.0, 1.0, 0.0],
                start: 2.5,
                length: 7.0,
                amount: 30.0,
            }),
            FaceEdit::Sculpt {
                face: face(3),
                shaping: nurbix_brep::sculpt::Shaping {
                    least: [8, 9],
                    shared: Continuity::G2,
                    free: Some(Continuity::G0),
                    moves: vec![([3, 4], Vec3::new(0.0, 0.5, 2.0))],
                },
            },
            FaceEdit::Boss {
                boss: nurbix_brep::plastic::Boss {
                    at: Vec3::new(1.0, 2.0, 3.0),
                    dir: Vec3::new(0.0, 0.0, 1.0),
                    diameter: 6.0,
                    height: 9.0,
                    draft: 1.5,
                    hole_diameter: 2.5,
                    hole_depth: 7.0,
                    ribs: 3,
                    rib_thickness: 1.2,
                    rib_length: 2.5,
                    rib_offset: 1.0,
                },
            },
            FaceEdit::Lip {
                face: face(5),
                lip: nurbix_brep::plastic::Lip {
                    width: 1.0,
                    height: 1.5,
                    groove: true,
                    gap: 0.15,
                    outside: false,
                },
            },
            FaceEdit::EdgeWalls {
                edges: vec![
                    nurbix_brep::EdgeRef::index(3),
                    nurbix_brep::EdgeRef::index(4),
                ],
                how: nurbix_brep::bending::EdgeWall {
                    angle: -80.0,
                    radius: 1.5,
                    length: 12.0,
                    inset: [1.0, 2.0],
                    within: true,
                    relief: 0.8,
                },
            },
            FaceEdit::Bent {
                edge: nurbix_brep::EdgeRef::index(2),
                how: nurbix_brep::bending::Bent {
                    away: 7.0,
                    angle: 45.0,
                    radius: 1.0,
                    lies: nurbix_brep::bending::Lies::End,
                    other: true,
                    jog: Some(6.0),
                    rule: nurbix_brep::bend_rule::BendRule::K(0.4),
                },
            },
            FaceEdit::Formed {
                face: face(2),
                how: nurbix_brep::forming::Formed {
                    kind: nurbix_brep::forming::FormKind::Louver,
                    at: Vec3::new(1.0, 2.0, 3.0),
                    turned: 15.0,
                    down: true,
                    count: [2, 5],
                    ..Default::default()
                },
            },
            FaceEdit::Tabs {
                edge: nurbix_brep::EdgeRef::index(1),
                how: nurbix_brep::tabs::Tabs {
                    count: 3,
                    width: 8.0,
                    length: 2.0,
                    margin: 5.0,
                    chamfer: 0.5,
                },
            },
            FaceEdit::ToSheet {
                face: face(5),
                bends: vec![nurbix_brep::EdgeRef::index(3)],
                how: nurbix_brep::to_sheet::ToSheet {
                    thickness: 1.2,
                    radius: 2.5,
                    outside: true,
                    gap: 0.3,
                    relief: 1.0,
                },
            },
        ] {
            let g = Geometry::FaceEdit {
                base: Arc::new(Operand {
                    geom: Geometry::Sphere { r: 2.0 },
                    xf: Xform::IDENTITY,
                }),
                edit: edit.clone(),
            };
            let json = serde_json::to_string(&geom_to(&g)).unwrap();
            let Geometry::FaceEdit { edit: back, .. } =
                geom_from(serde_json::from_str(&json).unwrap()).unwrap()
            else {
                panic!()
            };
            assert_eq!(back, edit);
        }
    }

    #[test]
    fn a_rolled_back_body_is_saved_whole_with_where_it_stands() {
        let shelled = Geometry::Shell {
            base: Arc::new(Operand {
                geom: Geometry::Box {
                    sx: 10.0,
                    sy: 8.0,
                    sz: 6.0,
                },
                xf: Xform::IDENTITY,
            }),
            thickness: 1.0,
            open: Vec::new(),
        };
        let mut b = body(1, shelled);
        b.mates.clear();
        assert!(crate::model::roll_to(&mut b, 1));
        let text = save_string(&[b.clone()]);
        assert!(text.contains("\"rolled_back\":1"), "{text}");
        let back = load_string(&text, 0).unwrap();
        assert_eq!(back[0].tail.len(), 1);
        assert_eq!(crate::model::history(&back[0].geom), ["Box"]);
        assert_eq!(crate::model::feature_tree(&back[0]).0.len(), 2);
        // rolled forward nothing is written about it
        crate::model::roll_to(&mut b, usize::MAX);
        assert!(!save_string(&[b]).contains("rolled_back"));
    }

    #[test]
    fn rejects_foreign_and_future_files() {
        assert!(load_string("{\"format\":\"other\",\"version\":1,\"bodies\":[]}", 0).is_err());
        assert!(load_string("{\"format\":\"nurbix\",\"version\":99,\"bodies\":[]}", 0).is_err());
        assert!(load_string("not json", 0).is_err());
    }

    #[test]
    fn drawing_tolerances_are_saved_with_the_project_only_when_set() {
        let bodies = vec![body(3, Geometry::Sphere { r: 2.0 })];
        let plain = save_project(&bodies, &Settings::default());
        assert!(!plain.contains("drawing"), "{plain}");
        assert_eq!(load_project(&plain, 0).unwrap().1, Settings::default());
        use nurbix_mesh::drawing::{
            Broken, Detail, Drawing, Drawn, Format, Half, HiddenLines, Opening, Paper, Section,
            Setup, Shown, Side,
        };
        // a second sheet with views of every kind
        let views = vec![
            Shown {
                open: vec![Opening {
                    outline: vec![[0.1, 0.2], [0.8, -0.1], [0.5, 0.75]],
                    depth: Some(2.5),
                }],
                ..Shown::side(Side::Back)
            },
            Shown {
                scale: Some(2.0),
                ..Shown::side(Side::Isometric)
            },
            Shown::new(
                "A",
                Drawn::Section(Section {
                    of: Side::Top,
                    horizontal: true,
                    at: Some(7.5),
                    flip: true,
                    step: Some([12.0, 4.0]),
                    bend: Some([6.0, 30.0]),
                    half: Some(Half {
                        at: Some(-3.0),
                        past: true,
                    }),
                }),
            ),
            Shown::new(
                "B",
                Drawn::Detail(Detail {
                    of: "Section A-A".into(),
                    centre: [0.25, 0.75],
                    radius: 0.1,
                    factor: 5.0,
                }),
            ),
            Shown::new(
                "C",
                Drawn::Auxiliary {
                    dir: [0.0, 0.6, 0.8],
                    up: Some([1.0, 0.0, 0.0]),
                },
            ),
            Shown::new(
                "D",
                Drawn::Broken(Broken {
                    of: Side::Left,
                    from: 0.2,
                    to: 0.6,
                }),
            ),
        ];
        let set = Settings {
            drawing: Drawing {
                exploded: nurbix_mesh::drawing::Exploded {
                    steps: vec![nurbix_mesh::drawing::Blast {
                        bodies: vec![3],
                        by: [1.0, 0.0, 2.5],
                        ..Default::default()
                    }],
                    trails: false,
                },
                sheets: vec![
                    Setup::default(),
                    nurbix_mesh::drawing::Setup {
                        tolerances: nurbix_mesh::drawing::Tolerances {
                            position: 0.25,
                            flatness: 0.01,
                            perpendicularity: 0.02,
                            general: "ISO 2768-fH".into(),
                        },
                        views,
                        format: Format {
                            paper: Paper::A2,
                            portrait: true,
                            scale: Some(0.5),
                            third_angle: true,
                            hidden: HiddenLines::Everywhere,
                        },
                        name: "Plate".into(),
                        bodies: Some(vec![3]),
                        title: nurbix_mesh::drawing::TitleBlock {
                            title: "Bracket".into(),
                            number: "NX-7".into(),
                            ..Default::default()
                        },
                        offsets: vec![("Top".into(), [4.0, -2.5])],
                        edits: vec![
                            nurbix_mesh::drawing::Edit {
                                view: "Front".into(),
                                key: "H40#0".into(),
                                hidden: true,
                                shift: 0.0,
                            },
                            nurbix_mesh::drawing::Edit {
                                view: "Top".into(),
                                key: "V30#0".into(),
                                hidden: false,
                                shift: 6.5,
                            },
                        ],
                        dim_style: nurbix_mesh::drawing::DimStyle::Ordinate,
                        hole_table: Some("Top".into()),
                        bend_table: true,
                        exploded: true,
                        cut_table: true,
                        others: vec![nurbix_mesh::drawing::Other {
                            body: 3,
                            mate: 1,
                            value: -30.0,
                        }],
                        revisions: vec![nurbix_mesh::drawing::Revision {
                            mark: "B".into(),
                            what: "Holes moved".into(),
                            date: "2027-01-04".into(),
                            by: "ab".into(),
                        }],
                        symbols: vec![
                            nurbix_mesh::drawing::Symbol {
                                view: "Front".into(),
                                at: [0.5, 1.0],
                                kind: nurbix_mesh::drawing::SymbolKind::Roughness {
                                    ra: 1.6,
                                    removal: nurbix_mesh::drawing::Removal::Required,
                                },
                            },
                            nurbix_mesh::drawing::Symbol {
                                view: "Top".into(),
                                at: [0.2, 0.3],
                                kind: nurbix_mesh::drawing::SymbolKind::Weld {
                                    kind: nurbix_mesh::drawing::WeldKind::SingleV,
                                    size: 4.0,
                                    other_side: true,
                                    all_around: true,
                                },
                            },
                        ],
                        bare: true,
                        without_model: true,
                        given: vec![nurbix_mesh::drawing::GivenAt {
                            key: "t1f".into(),
                            view: "Top".into(),
                            place: Some([45.0, 12.0, 0.0]),
                        }],
                        placed: {
                            use nurbix_mesh::drawing::placed::*;
                            let edge = EdgeKey {
                                index: 3,
                                sig: Some(([1.0, 2.0, 3.0], [0.0, 1.0, 0.0])),
                                faces: Some(([5, 9], 1)),
                            };
                            let face = FaceKey {
                                index: 2,
                                at: [4.0, 5.0, 6.0],
                                name: Some(77),
                            };
                            let on = |on| Target { body: 1, on };
                            vec![
                                Placed {
                                    view: "Front".into(),
                                    of: vec![on(On::End(edge, true)), on(On::Face(face))],
                                    way: Way::Along,
                                    place: [1.0, 12.5, 3.0],
                                    before: "2× ".into(),
                                    after: " H7".into(),
                                    look: Look::Reference,
                                    limits: Some([0.1, -0.05]),
                                    radius: None,
                                },
                                Placed {
                                    view: "Top".into(),
                                    of: vec![on(On::Edge(edge))],
                                    radius: Some(true),
                                    ..Placed::default()
                                },
                            ]
                        },
                    },
                ],
            },
            references: vec![
                crate::model::RefGeom {
                    id: 1,
                    from: Some(crate::place::Recipe::Turned(
                        crate::place::PlaneOf::Main(1),
                        crate::place::LineOf::Ref(2),
                        crate::place::Size {
                            value: 30.0,
                            expr: "h + 10".into(),
                        },
                    )),
                    name: "Plane 1".into(),
                    kind: crate::model::RefKind::Plane {
                        origin: [0.0, 0.0, 5.0],
                        normal: [0.0, 0.0, 1.0],
                        x: [1.0, 0.0, 0.0],
                    },
                    visible: true,
                },
                crate::model::RefGeom {
                    id: 2,
                    from: None,
                    name: "Axis 1".into(),
                    kind: crate::model::RefKind::Axis {
                        point: [1.0, 2.0, 3.0],
                        dir: [0.0, 1.0, 0.0],
                    },
                    visible: false,
                },
            ],
            parameters: vec![("w".into(), "40".into()), ("h".into(), "w / 2".into())],
            bindings: vec![Binding {
                body: 3,
                at: vec![0],
                field: "Radius".into(),
                expr: "w".into(),
            }],
            ..Default::default()
        };
        let text = save_project(&bodies, &set);
        assert_eq!(load_project(&text, 0).unwrap().1, set);
        // a binding of a body since deleted is not saved
        let mut gone = set.clone();
        gone.bindings.push(Binding {
            body: 8,
            at: vec![1, 0],
            field: "Depth".into(),
            expr: "h".into(),
        });
        assert_eq!(
            load_project(&save_project(&bodies, &gone), 0).unwrap().1,
            set
        );
        // older files carry none: the defaults
        let old = "{\"format\":\"nurbix\",\"version\":1,\"bodies\":[]}";
        assert_eq!(load_project(old, 0).unwrap().1, Settings::default());
        // a sheet from before it had any number of views: section A, detail B, auxiliary C and
        // broken D after the usual four
        let old = r#"{"format":"nurbix","version":1,"bodies":[],"drawing":{"position":0.1,
            "flatness":0.05,"perpendicularity":0.05,"general":"ISO 2768-mK",
            "section":{"horizontal":true,"at":7.5},
            "detail":{"view":2,"centre":[0.25,0.75],"radius":0.1,"factor":5.0},
            "auxiliary":[0.0,0.6,0.8],"broken":[0.2,0.6]}}"#;
        let read = load_project(old, 0).unwrap().1.drawing;
        assert_eq!(read.sheets.len(), 1);
        let names: Vec<String> = read.sheets[0].views.iter().map(Shown::name).collect();
        assert_eq!(
            names[4..],
            ["Section A-A", "Detail B", "Auxiliary C", "Broken D"]
        );
        assert!(matches!(&read.sheets[0].views[4].drawn,
            Drawn::Section(s) if s.of == Side::Front && s.horizontal && s.at == Some(7.5)));
        assert!(matches!(&read.sheets[0].views[5].drawn,
            Drawn::Detail(d) if d.of == "Left" && d.factor == 5.0));
    }
}
