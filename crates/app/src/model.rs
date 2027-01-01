//! Document model: bodies, their parametric definition, and scene assembly.

use crate::card::Card;
use crate::gpu::{Instance, Instanced, LineVertex, SceneCpu, Vertex};
use nurbix_brep::{primitives as prim, Part, TessParams, Xform};
use nurbix_mesh::TriMesh;
use nurbix_nurbs::Vec3;
use std::collections::HashMap;
use std::sync::Arc;

/// The colour a selected body's edges are drawn in, and its faces are tinted with.
pub const SELECT_COLOR: [f32; 3] = [0.30, 0.62, 1.0];

/// Curves in space, as they are drawn at first: seen on the light view and on the dark, and on
/// the bodies' own pale colours.
pub const CURVE_COLOR: [f32; 3] = [0.93, 0.36, 0.05];

/// `c` tinted towards the selection's colour, enough to tell and still be the body's own.
fn tinted(c: [f32; 3]) -> [f32; 3] {
    std::array::from_fn(|k| c[k] * 0.62 + SELECT_COLOR[k] * 0.38)
}

/// Definition of a body. Parametric primitives are rebuilt as B-Reps when edited.
#[derive(Clone, Debug)]
pub enum Geometry {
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
    /// Boolean combination of two solids (operands stored with their world placement).
    Boolean {
        a: Arc<Operand>,
        b: Arc<Operand>,
        op: nurbix_mesh::csg::BoolOp,
    },
    /// Rounded (or bevelled) straight edge of another solid; `edge` follows the edge through
    /// upstream edits.
    Fillet {
        base: Arc<Operand>,
        edge: nurbix_brep::EdgeRef,
        size: f64,
        /// End size of a variable-radius fillet (`size` is the start size).
        size_end: Option<f64>,
        chamfer: bool,
        /// A chamfer that is not alike on both faces (`size` is its width on the first).
        bevel: Option<Bevel>,
        /// The faces' curvature runs on into the round (G2), instead of a ball's arc.
        smooth: bool,
        /// Round the edges that run on smoothly from `edge` too (its tangent chain).
        chain: bool,
        /// More edges rounded in the same step, all of one size: three that meet at a corner
        /// of planes then blend in a ball.
        more: Vec<nurbix_brep::EdgeRef>,
    },
    /// Spherical blend of a convex corner of three planar faces (also rounds its three edges).
    FilletCorner {
        base: Arc<Operand>,
        vertex: [f64; 3],
        size: f64,
    },
    /// Hollowed convex solid; `open` lists the faces (by plane) that are removed.
    Shell {
        base: Arc<Operand>,
        thickness: f64,
        open: Vec<PlaneRef>,
    },
    /// Copies of features of `base` in a row, a grid, around an axis, over a face, mirrored…
    /// (see `pattern`).
    Pattern {
        base: Arc<Operand>,
        how: crate::pattern::Pattern,
    },
    /// Constrained sketch extruded along its plane normal.
    Sketch {
        data: Arc<crate::sketch::SketchData>,
        op: crate::sketch::SketchOp,
    },
    /// A direct edit of faces of `base`: moved, drafted or taken away.
    FaceEdit {
        base: Arc<Operand>,
        edit: FaceEdit,
    },
    /// A standard part (ISO bolt, screw, nut or washer) made from its size.
    Fastener(crate::fastener::Fastener),
    /// A modelled thread's groove, a tool cut from a shaft or a hole (see `thread`).
    Thread(crate::thread::Thread),
    /// A gear, a bearing, a key… made from its sizes (see `element`).
    Element(Box<crate::element::Element>),
    /// A sheet metal part: a base with flanges bent from its edges.
    SheetMetal(nurbix_brep::sheet::SheetMetal),
    /// Made from other bodies, which it follows (see `derived`).
    Linked {
        from: Vec<crate::derived::Source>,
        make: crate::derived::Make,
    },
    /// A freeform body by its cage (see `nurbix_brep::subd`).
    Freeform {
        cage: Arc<nurbix_brep::subd::Cage>,
        /// As triangles only, for as long as it is pulled.
        rough: bool,
    },
    /// B-Rep imported from STEP.
    Brep(Arc<Part>),
    /// Faceted mesh imported from STL / OBJ.
    Mesh(Arc<TriMesh>),
}

/// A planar face identified by its outward normal and plane offset, so it can be found again
/// after upstream edits.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlaneRef {
    pub normal: [f64; 3],
    pub offset: f64,
    /// The face's name (hashed, see `nurbix_brep::naming`): it is found by it first.
    pub name: Option<u64>,
}

impl PlaneRef {
    /// Reference to face `fi` of `part` (planar faces only).
    pub fn of(part: &Part, fi: usize) -> Option<PlaneRef> {
        let f = part.faces.get(fi)?;
        let nurbix_brep::Surface::Plane(fr) = &f.surface else {
            return None;
        };
        let n = fr.z * if f.same_sense { 1.0 } else { -1.0 };
        Some(PlaneRef {
            normal: [n.x, n.y, n.z],
            offset: n.dot(fr.o),
            name: part
                .names
                .get(fi)
                .map(|n| nurbix_brep::naming::name_hash(n)),
        })
    }

    /// The face of `part` this names: the planar face of its name, else the one whose plane
    /// is closest to where it was.
    pub fn resolve(&self, part: &Part) -> Option<usize> {
        let named = self
            .name
            .and_then(|n| nurbix_brep::naming::face_named(part, n))
            .filter(|&i| matches!(part.faces[i].surface, nurbix_brep::Surface::Plane(_)));
        if named.is_some() {
            return named;
        }
        let want = Vec3::new(self.normal[0], self.normal[1], self.normal[2]);
        part.faces
            .iter()
            .enumerate()
            .filter_map(|(i, f)| {
                let nurbix_brep::Surface::Plane(fr) = &f.surface else {
                    return None;
                };
                let n = fr.z * if f.same_sense { 1.0 } else { -1.0 };
                (n.dot(want) > 0.999).then(|| (i, (n.dot(fr.o) - self.offset).abs()))
            })
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .map(|(i, _)| i)
    }
}

/// A face found again after edits before it: its number in the part, and its middle (the
/// mean of the points of its outlines) to find it by when the numbers have changed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FaceRef {
    pub index: usize,
    pub at: [f64; 3],
    /// The face's name (hashed, see `nurbix_brep::naming`): it is found by it first.
    pub name: Option<u64>,
}

impl FaceRef {
    fn middle(f: &nurbix_brep::Face) -> Vec3 {
        nurbix_brep::naming::face_middle(f)
    }

    pub fn of(part: &Part, index: usize) -> Option<FaceRef> {
        let m = Self::middle(part.faces.get(index)?);
        let hash = nurbix_brep::naming::name_hash;
        // (a solid as it was read has no names yet: the first feature on it names its faces by
        // their order, and this is that name)
        let first = || part.names.is_empty().then(|| hash(&format!("0.f{index}")));
        Some(FaceRef {
            index,
            at: [m.x, m.y, m.z],
            name: part.names.get(index).map(|n| hash(n)).or_else(first),
        })
    }

    /// The face of `part` this names when it is there for certain: by its name, or in the very
    /// same place; never the nearest one, as [`FaceRef::resolve`] may give.
    pub fn found(&self, part: &Part) -> Option<usize> {
        let named = self
            .name
            .and_then(|n| nurbix_brep::naming::face_named(part, n));
        let at = Vec3::new(self.at[0], self.at[1], self.at[2]);
        named.or_else(|| {
            let size = part.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
            std::iter::once(self.index)
                .chain(0..part.faces.len())
                .filter(|i| *i < part.faces.len())
                .find(|i| (Self::middle(&part.faces[*i]) - at).length() <= 1e-6 * size)
        })
    }

    /// The face of `part` this names: the one with that number if its middle is where it
    /// was, else the one whose middle is nearest.
    pub fn resolve(&self, part: &Part) -> Option<usize> {
        if let Some(i) = self
            .name
            .and_then(|n| nurbix_brep::naming::face_named(part, n))
        {
            return Some(i);
        }
        let at = Vec3::new(self.at[0], self.at[1], self.at[2]);
        let size = part
            .bounds()
            .map_or(1.0, |(lo, hi)| (hi - lo).length())
            .max(1e-9);
        let off = |i: usize| (Self::middle(&part.faces[i]) - at).length();
        if self.index < part.faces.len() && off(self.index) <= 1e-6 * size {
            return Some(self.index);
        }
        (0..part.faces.len()).min_by(|a, b| off(*a).total_cmp(&off(*b)))
    }
}

/// A step set aside (see [`FaceEdit::LeftOut`]): one is another only as the very same.
#[derive(Clone, Debug)]
pub struct Aside(pub Arc<Geometry>);

impl PartialEq for Aside {
    fn eq(&self, o: &Aside) -> bool {
        Arc::ptr_eq(&self.0, &o.0)
    }
}

/// A direct edit of faces, kept as a step of the body's history (`nurbix_brep::direct`).
#[derive(Clone, Debug, PartialEq)]
pub enum FaceEdit {
    /// A face moved along its outward direction (a hole or boss's wall: its radius).
    Offset { face: FaceRef, d: f64 },
    /// Faces moved by a vector (holes and bosses across their axes).
    Move {
        faces: Vec<FaceRef>,
        shift: [f64; 3],
    },
    /// Planar faces tilted about a neutral plane: `angle` degrees, narrowing along `pull`.
    Draft {
        faces: Vec<FaceRef>,
        neutral: [f64; 3],
        pull: [f64; 3],
        angle: f64,
    },
    /// The feature a face belongs to taken away (a hole, pocket, boss, chamfer or round).
    Delete { face: FaceRef },
    /// A narrow face made the round that touches it and both faces beside it: between the sides
    /// it is narrowest between, or with `other` the next two.
    FullRound { face: FaceRef, other: bool },
    /// A screw boss standing on a face (body coordinates).
    Boss { boss: nurbix_brep::plastic::Boss },
    /// A lip raised from, or a groove cut into, a shelled body's rim face.
    Lip {
        face: FaceRef,
        lip: nurbix_brep::plastic::Lip,
    },
    /// The body made sheet metal: `face` its first wall, bent along `bends`.
    ToSheet {
        face: FaceRef,
        bends: Vec<nurbix_brep::EdgeRef>,
        how: nurbix_brep::to_sheet::ToSheet,
    },
    /// Walls bent up on edges of the sheet.
    EdgeWalls {
        edges: Vec<nurbix_brep::EdgeRef>,
        how: nurbix_brep::bending::EdgeWall,
    },
    /// A wall of the sheet bent along a line beside `edge`.
    Bent {
        edge: nurbix_brep::EdgeRef,
        how: nurbix_brep::bending::Bent,
    },
    /// Tabs on an edge of the sheet.
    Tabs {
        edge: nurbix_brep::EdgeRef,
        how: nurbix_brep::tabs::Tabs,
    },
    /// Dimples, beads, louvers, bridges, collars punched in the wall `face`.
    Formed {
        face: FaceRef,
        how: nurbix_brep::forming::Formed,
    },
    /// Slots in the wall `face` wherever another body goes into it, larger by `room` all round.
    Slots {
        face: FaceRef,
        through: crate::derived::Source,
        room: f64,
    },
    /// A surface made a solid: between it and its parallel at `d`.
    Thicken { d: f64 },
    /// A surface run on past its free edge `edge`.
    Extend { edge: nurbix_brep::EdgeRef, d: f64 },
    /// A surface with what lies inside another solid cut away (or only that kept); by a
    /// surface or by curves laid on it, with what lies behind them (or ahead) cut away.
    Trim {
        tool: crate::derived::Source,
        inside: bool,
    },
    /// A B-spline surface's side moved onto another body's edge.
    Match {
        edge: nurbix_brep::EdgeRef,
        to: crate::derived::Source,
        onto: nurbix_brep::EdgeRef,
        continuity: nurbix_brep::continuity::Continuity,
        keep_far: bool,
    },
    /// A face shaped by its control points.
    Sculpt {
        face: FaceRef,
        shaping: nurbix_brep::sculpt::Shaping,
    },
    /// The body joined with its own mirror image.
    Mirror(crate::derived::MirrorPlane),
    /// The whole body made larger or smaller about a point: along each of its axes by a factor
    /// of its own with `each`, by the first one all round otherwise.
    Scale {
        about: [f64; 3],
        by: [f64; 3],
        each: bool,
    },
    /// The body bent, twisted, tapered or drawn out over a stretch of its length.
    Flex(crate::flexed::Flexed),
    /// A feature of one's own placed on a face.
    Placed(Arc<crate::own::Placed>),
    /// A step a member of the family does without: `step`, made on nothing, in its place in
    /// the history. `for_good` when no table puts it back.
    LeftOut { step: Aside, for_good: bool },
}

impl FaceEdit {
    /// The other body the step uses.
    pub fn source(&self) -> Option<&crate::derived::Source> {
        match self {
            FaceEdit::Trim { tool, .. } => Some(tool),
            FaceEdit::Match { to, .. } => Some(to),
            FaceEdit::Slots { through, .. } => Some(through),
            _ => None,
        }
    }

    pub fn source_mut(&mut self) -> Option<&mut crate::derived::Source> {
        match self {
            FaceEdit::Trim { tool, .. } => Some(tool),
            FaceEdit::Match { to, .. } => Some(to),
            FaceEdit::Slots { through, .. } => Some(through),
            _ => None,
        }
    }

    /// The step's values and their names.
    pub fn values_mut(&mut self) -> Vec<(&'static str, &mut f64)> {
        match self {
            FaceEdit::Offset { d, .. } | FaceEdit::Extend { d, .. } => vec![("Distance", d)],
            FaceEdit::Draft { angle, .. } => vec![("Draft (°)", angle)],
            FaceEdit::Thicken { d } => vec![("Thickness", d)],
            FaceEdit::EdgeWalls { how, .. } => {
                let [start, end] = &mut how.inset;
                vec![
                    ("Wall angle (°)", &mut how.angle),
                    ("Bend radius", &mut how.radius),
                    ("Wall length", &mut how.length),
                    ("Away from the start", start),
                    ("Away from the end", end),
                    ("Bend relief", &mut how.relief),
                ]
            }
            FaceEdit::Bent { how, .. } => {
                let mut values = vec![
                    ("Away from the edge", &mut how.away),
                    ("Bend angle (°)", &mut how.angle),
                    ("Bend radius", &mut how.radius),
                ];
                values.extend(how.jog.as_mut().map(|j| ("Step height", j)));
                values
            }
            FaceEdit::Tabs { how, .. } => vec![
                ("Tab width", &mut how.width),
                ("Tab length", &mut how.length),
                ("Away from the ends", &mut how.margin),
                ("Corners cut off", &mut how.chamfer),
            ],
            FaceEdit::Slots { room, .. } => vec![("Room round a tab", room)],
            FaceEdit::Formed { how, .. } => {
                use nurbix_brep::forming::FormKind as K;
                let mut values = vec![
                    ("Form width", &mut how.width),
                    ("Form height", &mut how.height),
                    ("Bend radius", &mut how.radius),
                ];
                if matches!(how.kind, K::Bead | K::Louver | K::Bridge) {
                    values.push(("Form length", &mut how.length));
                }
                let [along, across] = &mut how.pitch;
                if how.count[0] > 1 {
                    values.push(("Pitch along the forms", along));
                }
                if how.count[1] > 1 {
                    values.push(("Pitch across the forms", across));
                }
                values
            }
            FaceEdit::ToSheet { how, .. } => vec![
                ("Thickness", &mut how.thickness),
                ("Bend radius", &mut how.radius),
                ("Gap", &mut how.gap),
                ("Bend relief", &mut how.relief),
            ],
            FaceEdit::Scale { by, each: true, .. } => ["Factor X", "Factor Y", "Factor Z"]
                .into_iter()
                .zip(by)
                .collect(),
            FaceEdit::Scale { by, .. } => vec![("Factor", &mut by[0])],
            FaceEdit::Flex(f) => f.values_mut(),
            _ => Vec::new(),
        }
    }

    pub fn label(&self) -> &'static str {
        match self {
            FaceEdit::Offset { .. } | FaceEdit::Move { .. } => "Move face",
            FaceEdit::Draft { .. } => "Draft",
            FaceEdit::Delete { .. } => "Delete face",
            FaceEdit::FullRound { .. } => "Full round",
            FaceEdit::Boss { .. } => "Boss",
            FaceEdit::Lip { lip, .. } => {
                if lip.groove {
                    "Groove"
                } else {
                    "Lip"
                }
            }
            FaceEdit::Thicken { .. } => "Thicken",
            FaceEdit::ToSheet { .. } => "Solid to sheet metal",
            FaceEdit::EdgeWalls { .. } => "Sheet wall",
            FaceEdit::Bent { how, .. } => match how.jog {
                Some(_) => "Sheet step",
                None => "Sheet bend",
            },
            FaceEdit::Tabs { .. } => "Sheet tabs",
            FaceEdit::Slots { .. } => "Sheet slots",
            FaceEdit::Formed { .. } => "Sheet form",
            FaceEdit::Scale { .. } => "Scale",
            FaceEdit::Flex(f) => f.kind.label(),
            FaceEdit::Extend { .. } => "Extend surface",
            FaceEdit::Trim { .. } => "Trim surface",
            FaceEdit::Match { .. } => "Match surface",
            FaceEdit::Sculpt { .. } => "Shape by control points",
            FaceEdit::Mirror(_) => "Mirror and join",
            FaceEdit::Placed(_) => "Own feature",
            FaceEdit::LeftOut { .. } => "Left out",
        }
    }

    /// The edit made on `part`.
    pub fn apply(&self, part: &Part) -> Result<Part, String> {
        use nurbix_brep::direct;
        let v = |a: &[f64; 3]| Vec3::new(a[0], a[1], a[2]);
        let find = |r: &FaceRef| {
            r.resolve(part)
                .ok_or("a face is no longer found".to_string())
        };
        let all = |rs: &[FaceRef]| rs.iter().map(find).collect::<Result<Vec<usize>, String>>();
        match self {
            FaceEdit::Offset { face, d } => direct::offset_face(part, find(face)?, *d),
            FaceEdit::Move { faces, shift } => direct::move_faces(part, &all(faces)?, v(shift)),
            FaceEdit::Draft {
                faces,
                neutral,
                pull,
                angle,
            } => direct::draft_faces(part, &all(faces)?, v(neutral), v(pull), *angle),
            FaceEdit::Delete { face } => direct::delete_face(part, find(face)?),
            FaceEdit::FullRound { face, other } => {
                return nurbix_brep::full_round(part, find(face)?, *other)
                    .map_err(|e| e.to_string())
            }
            FaceEdit::Boss { boss } => {
                return nurbix_brep::plastic::boss(part, boss).map_err(|e| e.to_string())
            }
            FaceEdit::Lip { face, lip } => {
                return nurbix_brep::plastic::lip(part, find(face)?, lip).map_err(|e| e.to_string())
            }
            FaceEdit::EdgeWalls { edges, how } => {
                let found: Option<Vec<usize>> = edges.iter().map(|e| e.resolve(part)).collect();
                let edges = found.ok_or("the edge is no longer found")?;
                return nurbix_brep::bending::edge_walls(part, &edges, how)
                    .map_err(|e| e.to_string());
            }
            FaceEdit::Bent { edge, how } => {
                let i = edge.resolve(part).ok_or("the edge is no longer found")?;
                return nurbix_brep::bending::bend(part, i, how).map_err(|e| e.to_string());
            }
            FaceEdit::Tabs { edge, how } => {
                let i = edge.resolve(part).ok_or("the edge is no longer found")?;
                return nurbix_brep::tabs::tabs(part, i, how).map_err(|e| e.to_string());
            }
            FaceEdit::Formed { face, how } => {
                return nurbix_brep::forming::form(part, find(face)?, how)
                    .map_err(|e| e.to_string())
            }
            FaceEdit::Slots {
                face,
                through,
                room,
            } => {
                return nurbix_brep::tabs::slots(part, find(face)?, &through.part()?, *room)
                    .map_err(|e| e.to_string())
            }
            FaceEdit::ToSheet { face, bends, how } => {
                let found: Option<Vec<usize>> = bends.iter().map(|e| e.resolve(part)).collect();
                let bends = found.ok_or("an edge of a bend is no longer found")?;
                return nurbix_brep::to_sheet::to_sheet(part, find(face)?, &bends, how)
                    .map_err(|e| e.to_string());
            }
            FaceEdit::Thicken { d } => {
                return nurbix_brep::surfacing::thicken(part, *d).map_err(|e| e.to_string())
            }
            FaceEdit::Extend { edge, d } => {
                let i = edge.resolve(part).ok_or("the edge is no longer found")?;
                return nurbix_brep::surfacing::extend(part, i, *d).map_err(|e| e.to_string());
            }
            FaceEdit::Trim { tool, inside } => {
                return crate::derived::trimmed(part, &tool.part()?, !*inside)
            }
            FaceEdit::Match {
                edge,
                to,
                onto,
                continuity,
                keep_far,
            } => {
                return crate::derived::matched(
                    part,
                    edge,
                    &to.part()?,
                    onto,
                    *continuity,
                    *keep_far,
                )
                .map(|(p, _)| p)
            }
            FaceEdit::Sculpt { face, shaping } => {
                return nurbix_brep::sculpt::sculpt(part, find(face)?, shaping)
            }
            FaceEdit::Mirror(plane) => {
                let image = plane.image(part)?;
                let both = nurbix_brep::boolean(part, &image, nurbix_mesh::csg::BoolOp::Union)
                    .map_err(|e| e.to_string())?;
                return Ok(nurbix_brep::unify(&both));
            }
            FaceEdit::Scale { about, by, each } => {
                let how = nurbix_brep::stretch::Stretch {
                    about: v(about),
                    by: if *each { *by } else { [by[0]; 3] },
                };
                return nurbix_brep::stretch::stretched(part, how).map_err(|e| e.to_string());
            }
            FaceEdit::Flex(f) => return f.apply(part),
            FaceEdit::Placed(p) => return p.apply(part, 0),
            FaceEdit::LeftOut { .. } => return Ok(part.clone()),
        }
        .map_err(|e| e.to_string())
    }

    fn describe(&self) -> String {
        match self {
            FaceEdit::Offset { d, .. } => format!("Move face {d:.3}"),
            FaceEdit::Move { faces, shift } => format!(
                "Move {} face(s) by {:.3}, {:.3}, {:.3}",
                faces.len(),
                shift[0],
                shift[1],
                shift[2]
            ),
            FaceEdit::Draft { faces, angle, .. } => {
                format!("Draft {angle:.2}° ({} faces)", faces.len())
            }
            FaceEdit::Delete { .. } => "Delete face".to_string(),
            FaceEdit::FullRound { .. } => "Full round".to_string(),
            FaceEdit::Boss { boss } => format!("Boss Ø{:.3} × {:.3}", boss.diameter, boss.height),
            FaceEdit::Lip { lip, .. } => format!(
                "{} {:.3} × {:.3}",
                if lip.groove { "Groove" } else { "Lip" },
                lip.width,
                lip.height
            ),
            FaceEdit::Placed(p) => match &p.size {
                Some(size) => format!("{} {size}", p.feature.name),
                None => p.feature.name.clone(),
            },
            FaceEdit::LeftOut { step, .. } => {
                format!("{} (left out)", history(&step.0).pop().unwrap_or_default())
            }
            FaceEdit::Thicken { d } => format!("Thicken {d:.3}"),
            FaceEdit::EdgeWalls { how, .. } => {
                format!("Sheet wall {:.3} × {:.1}°", how.length, how.angle)
            }
            FaceEdit::Bent { how, .. } => match how.jog {
                Some(j) => format!("Sheet step {j:.3}"),
                None => format!("Sheet bend {:.1}°", how.angle),
            },
            FaceEdit::Tabs { how, .. } => format!("Sheet tabs {} × {:.3}", how.count, how.width),
            FaceEdit::Slots { .. } => "Sheet slots".to_string(),
            FaceEdit::Formed { how, .. } => {
                let n = how.count[0] * how.count[1];
                let kind = how.kind.name();
                format!("Sheet form {n} × {kind} {:.3}", how.height)
            }
            FaceEdit::ToSheet { bends, how, .. } => format!(
                "Solid to sheet metal {:.3} ({} bends)",
                how.thickness,
                bends.len()
            ),
            FaceEdit::Scale { by, each: true, .. } => {
                let k = by.map(|v| (v * 1e4).round() / 1e4);
                format!("Scale {} × {} × {}", k[0], k[1], k[2])
            }
            FaceEdit::Scale { by, .. } => format!("Scale {}", (by[0] * 1e4).round() / 1e4),
            FaceEdit::Flex(f) => f.describe(),
            FaceEdit::Extend { d, .. } => format!("Extend surface {d:.3}"),
            FaceEdit::Match { continuity, .. } => format!("Match surface {continuity:?}"),
            FaceEdit::Sculpt { shaping, .. } => {
                format!("Shape by control points ({} moved)", shaping.moves.len())
            }
            FaceEdit::Trim { .. } | FaceEdit::Mirror(_) => self.label().to_string(),
        }
    }
}

/// Whether some edge of the part bounds only one face (an open surface, not a solid).
/// Knit (Modify ▸ Knit surfaces…): the faces of `parts` (all placed alike, in world
/// coordinates) sewn where their boundaries meet within `tol`, turned to agree with each other
/// (outwards when they close a volume), as one part per connected piece, with the number of
/// its boundary edges that stay free (none: a closed solid).
#[cfg(test)]
pub fn knit(parts: &[Part], tol: f64) -> Vec<(Part, usize)> {
    knit_of(parts, tol, None)
        .0
        .into_iter()
        .map(|(part, free, _)| (part, free))
        .collect()
}

/// A knitted piece: its part, its free edges and the parts (by number) it is made from.
pub type Piece = (Part, usize, Vec<usize>);

/// [`knit`], with the parts each piece is made from. With `heal` the faces are also made to
/// meet exactly ([`nurbix_brep::heal`]) and holes with a border up to that length closed.
pub fn knit_of(
    parts: &[Part],
    tol: f64,
    heal: Option<f64>,
) -> (Vec<Piece>, Option<nurbix_brep::heal::Healed>) {
    let of: Vec<usize> = parts
        .iter()
        .enumerate()
        .flat_map(|(k, p)| std::iter::repeat_n(k, p.faces.len()))
        .collect();
    let mut faces: Vec<nurbix_brep::Face> =
        parts.iter().flat_map(|p| p.faces.iter().cloned()).collect();
    let mut said = None;
    let mut was: Vec<Option<usize>> = (0..faces.len()).map(Some).collect();
    match heal {
        Some(holes) => {
            let (done, from) = nurbix_brep::heal::heal(&mut faces, tol, holes);
            (said, was) = (Some(done), from);
        }
        None => {
            nurbix_iges::sew::sew(&mut faces, tol);
        }
    }
    let pieces = nurbix_iges::sew::components(&faces)
        .into_iter()
        .map(|group| {
            let mut part = Part {
                name: "knit".into(),
                faces: group.iter().map(|&i| faces[i].clone()).collect(),
                ..Default::default()
            };
            nurbix_iges::sew::orient(&mut part);
            let free = free_edges(&part);
            let mut from: Vec<usize> = group
                .iter()
                .filter_map(|&i| was[i].map(|i| of[i]))
                .collect();
            from.sort_unstable();
            from.dedup();
            (part, free, from)
        })
        .collect();
    (pieces, said)
}

/// How many edges of `p` only one face uses.
pub fn free_edges(p: &Part) -> usize {
    let mut uses: std::collections::HashMap<*const nurbix_brep::Edge, u32> = Default::default();
    for ce in p
        .faces
        .iter()
        .flat_map(|f| &f.loops)
        .flat_map(|l| &l.coedges)
    {
        *uses.entry(Arc::as_ptr(&ce.edge)).or_default() += 1;
    }
    uses.values().filter(|&&n| n == 1).count()
}

pub fn is_open(p: &Part) -> bool {
    p.is_sheet()
}

impl Geometry {
    /// Whether it makes curves in space, no surfaces.
    pub fn is_curves(&self) -> bool {
        use crate::derived::Make;
        use crate::sketch::SketchOp;
        match self {
            Geometry::Linked { make, .. } => matches!(make, Make::Wires(_)),
            Geometry::Sketch { op, .. } => *op == SketchOp::Curves,
            Geometry::Brep(p) => p.is_wire(),
            _ => false,
        }
    }

    pub fn label(&self) -> &'static str {
        match self {
            Geometry::Box { .. } => "Box",
            Geometry::Cylinder { .. } => "Cylinder",
            Geometry::Sphere { .. } => "Sphere",
            Geometry::Cone { .. } => "Cone",
            Geometry::Torus { .. } => "Torus",
            Geometry::Boolean { .. } => "Boolean",
            Geometry::Fillet { chamfer: true, .. } => "Chamfer",
            Geometry::Fillet { .. } => "Fillet",
            Geometry::FilletCorner { .. } => "Corner blend",
            Geometry::Shell { .. } => "Shell",
            Geometry::FaceEdit { ref edit, .. } => edit.label(),
            Geometry::Pattern { .. } => "Pattern",
            Geometry::Fastener(_) => "Standard part",
            Geometry::Thread(_) => "Thread",
            Geometry::Element(ref e) => e.kind(),
            Geometry::SheetMetal(_) => "Sheet metal",
            Geometry::Freeform { .. } => "Freeform",
            Geometry::Sketch { .. } => "Sketch",
            Geometry::Linked { ref make, .. } => make.label(),
            Geometry::Brep(p) if p.is_wire() => "Curves",
            Geometry::Brep(p) if is_open(p) => "Surface",
            Geometry::Brep(_) => "Solid",
            Geometry::Mesh(_) => "Mesh",
        }
    }

    /// How many features lie under this one on the body's main line: its place in the history.
    fn place(&self) -> usize {
        match self {
            Geometry::Boolean { a, .. } => 1 + a.geom.place(),
            Geometry::Fillet { base, .. }
            | Geometry::FilletCorner { base, .. }
            | Geometry::Shell { base, .. }
            | Geometry::FaceEdit { base, .. }
            | Geometry::Pattern { base, .. } => 1 + base.geom.place(),
            _ => 0,
        }
    }

    /// The exact boundary representation, if this body has one. Its faces are named by where
    /// they come from (`nurbix_brep::naming`): a base solid's by their order, a feature's
    /// result keeping the names of the faces it was made from.
    pub fn part(&self) -> Option<Arc<Part>> {
        use nurbix_brep::naming;
        const MIN: f64 = 1e-3;
        let place = self.place();
        let base = |mut p: Part| {
            naming::name_base(&mut p);
            Some(Arc::new(p))
        };
        let onto = |mut out: Part, from: &Part, tool: Option<&Part>| {
            naming::inherit(&mut out, from, tool, place);
            Some(Arc::new(out))
        };
        match *self {
            Geometry::Box { sx, sy, sz } => {
                base(prim::box_part(sx.max(MIN), sy.max(MIN), sz.max(MIN)))
            }
            Geometry::Cylinder { r, h } => base(prim::cylinder_part(r.max(MIN), h.max(MIN))),
            Geometry::Sphere { r } => base(prim::sphere_part(r.max(MIN))),
            Geometry::Cone { r, h } => base(prim::cone_part(r.max(MIN), h.max(MIN))),
            Geometry::Torus { major, minor } => {
                let minor = minor.max(MIN);
                base(prim::torus_part(major.max(minor + MIN), minor))
            }
            Geometry::Sketch { ref data, op } => {
                let mut p = crate::sketch::build_sketch(data, op)?;
                if matches!(op, crate::sketch::SketchOp::Extrude { .. }) {
                    // an extrusion's faces named by the sketch entities they come from
                    crate::sketch::name_extrusion(&mut p, data);
                    Some(Arc::new(p))
                } else {
                    base(p)
                }
            }
            // (a solid read from a file stays the very part it is: its faces go by their
            // order where a feature on top needs names)
            Geometry::Brep(ref p) => Some(p.clone()),
            Geometry::Fastener(ref f) => base(f.part()?),
            Geometry::Thread(ref t) => base(t.part()?),
            Geometry::Element(ref e) => base(e.part().ok()?),
            Geometry::Linked { ref from, ref make } => {
                let p = make.part(from).ok()?;
                // an image or a parallel keeps the names of the faces it is of
                if p.names.len() == p.faces.len() {
                    Some(Arc::new(p))
                } else {
                    base(p)
                }
            }
            Geometry::SheetMetal(ref s) => base(s.part().ok()?),
            Geometry::Freeform { rough: true, .. } => None,
            Geometry::Freeform { ref cage, .. } => base(nurbix_brep::subd::body(cage, "").ok()?.0),
            Geometry::Boolean { ref a, ref b, op } => {
                // exact B-Rep result when both operands are B-Reps
                let pa = evaluated(a)?.transformed(&a.xf);
                if let Some(made) = wrapped(&b.geom, op, &b.xf, &pa) {
                    return made.and_then(|w| w.made(&pa, place)).ok().map(Arc::new);
                }
                let pb = tool_part(b, op, &b.xf, &pa).ok()?;
                // the faces a boolean leaves split on one surface made one again
                let out = nurbix_brep::unify(&nurbix_brep::boolean(&pa, &pb, op).ok()?);
                onto(out, &pa, Some(&pb))
            }
            Geometry::Pattern { ref base, ref how } => {
                crate::pattern::build(base, how, place).map(Arc::new)
            }
            Geometry::Fillet {
                ref base,
                edge,
                size,
                size_end,
                chamfer,
                bevel,
                smooth,
                chain,
                ref more,
            } => {
                let part = evaluated(base)?.transformed(&base.xf);
                let edges: Vec<_> = std::iter::once(edge).chain(more.iter().copied()).collect();
                let how = Rounding {
                    size,
                    size_end,
                    chamfer,
                    bevel,
                    smooth,
                    chain,
                };
                onto(round_edges(&part, &edges, how).ok()?, &part, None)
            }
            Geometry::Shell {
                ref base,
                thickness,
                ref open,
            } => {
                let part = evaluated(base)?.transformed(&base.xf);
                let faces: Vec<usize> = open.iter().filter_map(|r| r.resolve(&part)).collect();
                onto(
                    nurbix_brep::shell_body(&part, thickness, &faces).ok()?,
                    &part,
                    None,
                )
            }
            Geometry::FaceEdit { ref base, ref edit } => {
                let part = evaluated(base)?.transformed(&base.xf);
                if let FaceEdit::Placed(p) = edit {
                    return p.apply(&part, place).ok().map(Arc::new);
                }
                let mut out = edit.apply(&part).ok()?;
                // faces moved or tilted are the faces they were: same number, same order
                let anew = matches!(
                    edit,
                    FaceEdit::ToSheet { .. } | FaceEdit::EdgeWalls { .. } | FaceEdit::Bent { .. }
                );
                if !anew
                    && out.faces.len() == part.faces.len()
                    && part.names.len() == part.faces.len()
                {
                    out.names = part.names.clone();
                    return Some(Arc::new(out));
                }
                onto(out, &part, None)
            }
            Geometry::FilletCorner {
                ref base,
                vertex,
                size,
            } => {
                let part = evaluated(base)?.transformed(&base.xf);
                // follow the corner if upstream edits moved it: closest edge end point
                let want = Vec3::new(vertex[0], vertex[1], vertex[2]);
                let v = part
                    .edges()
                    .iter()
                    .flat_map(|e| [e.start, e.end])
                    .min_by(|a, b| (*a - want).length().total_cmp(&(*b - want).length()))?;
                onto(
                    nurbix_brep::fillet_corner(&part, v, size).ok()?,
                    &part,
                    None,
                )
            }
            Geometry::Mesh(_) => None,
        }
    }
}

/// How the tool of the boolean step `op` at `place` lies round a face of the body `onto` it is
/// used on; none for one that is no sketch wrapped round it.
fn wrapped(
    tool: &Geometry,
    op: nurbix_mesh::csg::BoolOp,
    place: &Xform,
    onto: &Part,
) -> Option<Result<crate::seat::Wrapped, String>> {
    match tool {
        Geometry::Sketch {
            data,
            op: crate::sketch::SketchOp::Wrap { depth },
        } => Some(crate::seat::wrapped(data, *depth, op, place, onto)),
        _ => None,
    }
}

/// The solid of the tool of the boolean step `op` at `place`, for the body `onto` it is used on
/// (both in one set of coordinates). Most tools are what they are; a sketch lies on the face it
/// was drawn on and may end at another (see `seat`), a rib fills up to the walls it finds, and
/// what parts faces are the walls over a sketch's lines.
pub fn tool_part(
    tool: &Arc<Operand>,
    op: nurbix_mesh::csg::BoolOp,
    place: &Xform,
    onto: &Part,
) -> Result<Part, String> {
    use crate::sketch::SketchOp;
    if let Some(wrapped) = wrapped(&tool.geom, op, place, onto) {
        return wrapped?.solid(onto);
    }
    match &tool.geom {
        Geometry::Sketch {
            data,
            op: SketchOp::Extrude { depth },
        } if op == nurbix_mesh::csg::BoolOp::Imprint => {
            crate::seat::walls(data, *depth, place, onto)
        }
        Geometry::Sketch {
            data,
            op: SketchOp::Rib { thickness },
        } => {
            let now = crate::seat::moved(data, place, onto);
            let data = now.as_ref().unwrap_or(data);
            let frame = place.frame(&data.plane.frame());
            let (mesh, _) = nurbix_brep::tessellate_part(onto, &TessParams::for_part(onto));
            let section: Vec<Vec<[f64; 2]>> = mesh
                .section_loops(frame.z, frame.z.dot(frame.o), |p| p)
                .into_iter()
                .map(|l| {
                    l.into_iter()
                        .map(|q| {
                            let d = (q - frame.o) * (1.0 / place.s);
                            [d.dot(frame.x), d.dot(frame.y)]
                        })
                        .collect()
                })
                .collect();
            let mut rib = crate::sketch::rib_part(data, *thickness, &section)?;
            nurbix_brep::naming::name_base(&mut rib);
            Ok(rib.transformed(place))
        }
        Geometry::Sketch { data, op: made } if crate::seat::needs_body(data, *made, op) => {
            crate::seat::solid(data, *made, place, onto)
        }
        _ => evaluated(tool)
            .map(|p| p.transformed(place))
            .ok_or_else(|| explain_failure(&tool.geom)),
    }
}

/// What is wrong with the tool `b` of the boolean `op` on the body of `a`, whose solid is `part`.
fn made_with(
    b: &Arc<Operand>,
    op: nurbix_mesh::csg::BoolOp,
    a: &Operand,
    part: &Part,
) -> Result<(), String> {
    let onto = part.transformed(&a.xf);
    match wrapped(&b.geom, op, &b.xf, &onto) {
        Some(w) => w?.made(&onto, 1).map(|_| ()),
        None => tool_part(b, op, &b.xf, &onto).map(|_| ()),
    }
}

/// Whether the tool of the boolean `op` takes its shape or place from the body it is used on.
fn made_on_body(tool: &Geometry, op: nurbix_mesh::csg::BoolOp) -> bool {
    matches!(tool, Geometry::Sketch { data, op: made }
        if crate::seat::needs_body(data, *made, op))
}

/// Number of sketch-based tool solids inside a chain of booleans / fillets.
pub fn sketch_tool_count(g: &Geometry) -> usize {
    match g {
        Geometry::Boolean { a, b, .. } => {
            sketch_tool_count(&a.geom)
                + usize::from(matches!(b.geom, Geometry::Sketch { .. }))
                + sketch_tool_count(&b.geom)
        }
        Geometry::Fillet { base, .. }
        | Geometry::FilletCorner { base, .. }
        | Geometry::Shell { base, .. }
        | Geometry::FaceEdit { base, .. }
        | Geometry::Pattern { base, .. } => sketch_tool_count(&base.geom),
        _ => 0,
    }
}

/// The `n`-th sketch tool (oldest first) of a boolean / fillet chain, for editing in place.
pub fn sketch_tool_mut(g: &mut Geometry, n: usize) -> Option<&mut Geometry> {
    fn walk<'a>(g: &'a mut Geometry, n: &mut usize) -> Option<&'a mut Geometry> {
        match g {
            Geometry::Boolean { a, b, .. } => {
                if let Some(found) = walk(&mut Arc::make_mut(a).geom, n) {
                    return Some(found);
                }
                let bg = &mut Arc::make_mut(b).geom;
                if matches!(bg, Geometry::Sketch { .. }) {
                    if *n == 0 {
                        return Some(bg);
                    }
                    *n -= 1;
                }
                walk(bg, n)
            }
            Geometry::Fillet { base, .. }
            | Geometry::FilletCorner { base, .. }
            | Geometry::Shell { base, .. }
            | Geometry::FaceEdit { base, .. }
            | Geometry::Pattern { base, .. } => walk(&mut Arc::make_mut(base).geom, n),
            _ => None,
        }
    }
    let mut n = n;
    walk(g, &mut n)
}

/// Fillet / chamfer / corner sizes and the values of feature patterns inside a chain, oldest
/// first, for in-place editing.
pub fn round_sizes_mut(g: &mut Geometry) -> Vec<(&'static str, &mut f64)> {
    fn walk<'a>(g: &'a mut Geometry, out: &mut Vec<(&'static str, &'a mut f64)>) {
        match g {
            Geometry::Boolean { a, .. } => walk(&mut Arc::make_mut(a).geom, out),
            Geometry::Pattern { base, how } => {
                walk(&mut Arc::make_mut(base).geom, out);
                use crate::pattern::PatternKind as K;
                match &mut how.kind {
                    K::Linear {
                        step,
                        count,
                        step2,
                        count2,
                        ..
                    } => {
                        let grid = crate::pattern::whole(*count2) > 1;
                        out.push(("Pattern count", count));
                        out.push(("Pattern spacing", step));
                        if grid {
                            out.push(("Pattern count 2", count2));
                            out.push(("Pattern spacing 2", step2));
                        }
                    }
                    K::Circular { count, angle, .. } => {
                        out.push(("Pattern count", count));
                        out.push(("Pattern angle", angle));
                    }
                    K::Path { count, spacing, .. } => {
                        out.push(("Pattern count", count));
                        out.push(("Pattern spacing", spacing));
                    }
                    K::Fill {
                        spacing,
                        margin,
                        angle,
                        ..
                    } => {
                        out.push(("Pattern spacing", spacing));
                        out.push(("Pattern margin", margin));
                        out.push(("Pattern angle", angle));
                    }
                    K::Mirror { .. } | K::Points { .. } => {}
                }
            }
            Geometry::Fillet {
                base,
                size,
                size_end,
                chamfer,
                bevel,
                ..
            } => {
                walk(&mut Arc::make_mut(base).geom, out);
                out.push((if *chamfer { "Chamfer" } else { "Fillet" }, size));
                if let Some(end) = size_end.as_mut() {
                    out.push((
                        if *chamfer {
                            "Chamfer end"
                        } else {
                            "Fillet end"
                        },
                        end,
                    ));
                }
                if let Some(b) = bevel.as_mut() {
                    let name = match b.angle {
                        true => "Chamfer angle (°)",
                        false => "Chamfer, second distance",
                    };
                    out.push((name, &mut b.second));
                }
            }
            Geometry::FilletCorner { base, size, .. } => {
                walk(&mut Arc::make_mut(base).geom, out);
                out.push(("Corner blend", size));
            }
            Geometry::Shell {
                base, thickness, ..
            } => {
                walk(&mut Arc::make_mut(base).geom, out);
                out.push(("Shell wall", thickness));
            }
            Geometry::FaceEdit { base, edit } => {
                walk(&mut Arc::make_mut(base).geom, out);
                let name = edit.label();
                for (what, v) in edit.values_mut() {
                    let name = match what {
                        "Thickness" if name.starts_with("Solid") => "Sheet thickness",
                        _ if name.starts_with("Solid") || name.starts_with("Sheet") => what,
                        "Factor X" => "Scale X",
                        "Factor Y" => "Scale Y",
                        "Factor Z" => "Scale Z",
                        "Start" => "Flex start",
                        "Length" => "Flex length",
                        "New length" => "Stretched length",
                        "Angle (°)" => match name {
                            "Bend" => "Bend angle (°)",
                            _ => "Twist angle (°)",
                        },
                        "Factor" if name == "Taper" => "Taper factor",
                        _ => name,
                    };
                    out.push((name, v));
                }
            }
            _ => {}
        }
    }
    let mut out = Vec::new();
    walk(g, &mut out);
    out
}

/// The geometry before its most recent fillet / chamfer / corner blend, if it ends in one.
pub fn without_last_round(g: &Geometry) -> Option<Geometry> {
    match g {
        Geometry::Fillet { base, .. }
        | Geometry::FilletCorner { base, .. }
        | Geometry::Shell { base, .. }
        | Geometry::FaceEdit { base, .. } => Some(base.geom.clone()),
        _ => None,
    }
}

/// One feature of a history chain, detached from the geometry it was applied to.
#[derive(Clone)]
enum Step {
    Fillet {
        edge: nurbix_brep::EdgeRef,
        size: f64,
        size_end: Option<f64>,
        chamfer: bool,
        bevel: Option<Bevel>,
        smooth: bool,
        chain: bool,
        more: Vec<nurbix_brep::EdgeRef>,
    },
    Corner {
        vertex: [f64; 3],
        size: f64,
    },
    Shell {
        thickness: f64,
        open: Vec<PlaneRef>,
    },
    Edit(Box<FaceEdit>),
    /// A step left out, and whether for good; `Edit` holds none of these.
    Out(Box<Step>, bool),
    Boolean {
        tool: Arc<Operand>,
        op: nurbix_mesh::csg::BoolOp,
        xf: Xform,
    },
    Pattern(crate::pattern::Pattern),
}

/// Split a chain into its base solid and the features applied to it, oldest first.
fn unchain(g: &Geometry) -> (Geometry, Vec<Step>) {
    match g {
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
        } => {
            let (b, mut steps) = unchain(&base.geom);
            steps.push(Step::Fillet {
                edge: *edge,
                size: *size,
                size_end: *size_end,
                chamfer: *chamfer,
                bevel: *bevel,
                smooth: *smooth,
                chain: *chain,
                more: more.clone(),
            });
            (b, steps)
        }
        Geometry::FilletCorner { base, vertex, size } => {
            let (b, mut steps) = unchain(&base.geom);
            steps.push(Step::Corner {
                vertex: *vertex,
                size: *size,
            });
            (b, steps)
        }
        Geometry::Shell {
            base,
            thickness,
            open,
        } => {
            let (b, mut steps) = unchain(&base.geom);
            steps.push(Step::Shell {
                thickness: *thickness,
                open: open.clone(),
            });
            (b, steps)
        }
        Geometry::FaceEdit {
            base,
            edit: FaceEdit::LeftOut { step, for_good },
        } => {
            let (b, mut steps) = unchain(&base.geom);
            let own = unchain(&step.0).1.pop();
            steps.extend(own.map(|s| Step::Out(Box::new(s), *for_good)));
            (b, steps)
        }
        Geometry::FaceEdit { base, edit } => {
            let (b, mut steps) = unchain(&base.geom);
            steps.push(Step::Edit(Box::new(edit.clone())));
            (b, steps)
        }
        Geometry::Boolean { a, b, op } => {
            let (base, mut steps) = unchain(&a.geom);
            steps.push(Step::Boolean {
                tool: b.clone(),
                op: *op,
                xf: a.xf,
            });
            (base, steps)
        }
        Geometry::Pattern { base, how } => {
            let (b, mut steps) = unchain(&base.geom);
            steps.push(Step::Pattern(how.clone()));
            (b, steps)
        }
        other => (other.clone(), Vec::new()),
    }
}

fn rechain(base: Geometry, steps: &[Step]) -> Geometry {
    steps.iter().fold(base, |acc, st| {
        let inner = Arc::new(Operand {
            geom: acc,
            xf: Xform::IDENTITY,
        });
        match st {
            Step::Fillet {
                edge,
                size,
                size_end,
                chamfer,
                bevel,
                smooth,
                chain,
                more,
            } => Geometry::Fillet {
                base: inner,
                edge: *edge,
                size: *size,
                size_end: *size_end,
                chamfer: *chamfer,
                bevel: *bevel,
                smooth: *smooth,
                chain: *chain,
                more: more.clone(),
            },
            Step::Corner { vertex, size } => Geometry::FilletCorner {
                base: inner,
                vertex: *vertex,
                size: *size,
            },
            Step::Shell { thickness, open } => Geometry::Shell {
                base: inner,
                thickness: *thickness,
                open: open.clone(),
            },
            Step::Out(step, for_good) => {
                let one = rechain(inner.geom.clone(), std::slice::from_ref(step));
                crate::steps::left_out(&one, *for_good).unwrap_or(one)
            }
            Step::Edit(edit) => Geometry::FaceEdit {
                base: inner,
                edit: (**edit).clone(),
            },
            Step::Boolean { tool, op, xf } => Geometry::Boolean {
                a: Arc::new(Operand {
                    geom: inner.geom.clone(),
                    xf: *xf,
                }),
                b: tool.clone(),
                op: *op,
            },
            Step::Pattern(how) => Geometry::Pattern {
                base: inner,
                how: how.clone(),
            },
        }
    })
}

/// Swap history entry `k` with the one before it (`k >= 2`: the base solid stays first).
/// Edge and corner references re-resolve against the new intermediate shapes, so a feature
/// that no longer finds its edge makes the body report an error instead of a solid.
pub fn move_feature_up(g: &Geometry, k: usize) -> Option<Geometry> {
    let (base, mut steps) = unchain(g);
    // history entry i (1-based after the base) is steps[i - 1]
    if k < 2 || k > steps.len() {
        return None;
    }
    steps.swap(k - 1, k - 2);
    // a pattern's seed moves with its step, and stays below the pattern
    let k = k as u32;
    for (i, st) in steps.iter_mut().enumerate() {
        if let Step::Pattern(how) = st {
            *how = how.reseeded(|s| match s {
                s if s == k => Some(k - 1),
                s if s == k - 1 => Some(k),
                s => Some(s),
            })?;
            // step i is history entry i + 1: its seeds must lie below it
            if how.seeds().iter().any(|s| *s as usize > i) {
                return None;
            }
        }
    }
    Some(rechain(base, &steps))
}

/// The geometry with history entry `k` (1-based after the base solid, see [`history`]) removed,
/// as [`crate::steps::change`] does it for a body.
#[cfg(test)]
pub fn remove_feature(g: &Geometry, k: usize) -> Option<Geometry> {
    crate::steps::without(g, k).map(|w| w.geom)
}

/// How a fillet or chamfer step rounds its edges.
#[derive(Clone, Copy, Debug)]
pub struct Rounding {
    pub size: f64,
    /// Of one edge, the size at its end.
    pub size_end: Option<f64>,
    pub chamfer: bool,
    /// A chamfer not alike on both faces; it always takes what runs on smoothly along.
    pub bevel: Option<Bevel>,
    /// With the faces' curvature running on into the round.
    pub smooth: bool,
    /// One edge with those that run on smoothly from it (several always are).
    pub chain: bool,
}

impl Rounding {
    /// Edges by themselves rounded, or bevelled, by `size`.
    pub fn of(size: f64, chamfer: bool) -> Rounding {
        Rounding {
            size,
            size_end: None,
            chamfer,
            bevel: None,
            smooth: false,
            chain: false,
        }
    }
}

/// How a chamfer that is not alike on both faces lies on the second of them.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bevel {
    /// Its width there, or its angle to the first face in degrees.
    pub second: f64,
    pub angle: bool,
    /// The two faces change places.
    pub swap: bool,
}

impl Bevel {
    /// As the kernel takes it, `width` wide on the first face.
    pub fn with(self, width: f64) -> nurbix_brep::Uneven {
        nurbix_brep::Uneven {
            width,
            second: match self.angle {
                true => nurbix_brep::Second::Angle(self.second.to_radians()),
                false => nurbix_brep::Second::Width(self.second),
            },
            swap: self.swap,
        }
    }
}

/// `edges` of `part` rounded or bevelled.
pub fn round_edges(
    part: &Part,
    edges: &[nurbix_brep::EdgeRef],
    how: Rounding,
) -> Result<Part, nurbix_brep::FilletError> {
    let at: Option<Vec<usize>> = edges.iter().map(|e| e.resolve(part)).collect();
    let at = at.ok_or(nurbix_brep::FilletError::NoSuchEdge)?;
    let Rounding { size, chamfer, .. } = how;
    if let Some(bevel) = how.bevel.filter(|_| chamfer) {
        return nurbix_brep::chamfer_edges_uneven(part, &at, bevel.with(size));
    }
    let made = match (at.as_slice(), how.size_end) {
        (&[one], Some(end)) => return nurbix_brep::fillet_edge_var(part, one, size, end, chamfer),
        (&[one], None) if how.chain => nurbix_brep::fillet_chain(part, one, size, chamfer),
        (&[one], None) => nurbix_brep::fillet_edge(part, one, size, chamfer),
        _ if chamfer => nurbix_brep::chamfer_edges(part, &at, size),
        _ => nurbix_brep::fillet_edges(part, &at, size),
    }?;
    match how.smooth && !chamfer {
        true => nurbix_brep::smooth_rounds(part, &made, size),
        false => Ok(made),
    }
}

/// Human-readable construction history of a body, oldest feature first.
pub fn history(g: &Geometry) -> Vec<String> {
    use nurbix_mesh::csg::BoolOp;
    match g {
        Geometry::Boolean { a, b, op } => {
            let mut h = history(&a.geom);
            let verb = match op {
                BoolOp::Union => "Add",
                BoolOp::Subtract => "Cut",
                BoolOp::Intersect => "Intersect",
                BoolOp::Imprint => "Split faces",
            };
            if *op == BoolOp::Imprint {
                h.push(match &b.geom {
                    Geometry::Sketch { .. } => "Split faces by a sketch".to_string(),
                    // (what `part_faces_by_plane` cuts with: no size anyone types)
                    Geometry::Box { sx, sy, sz }
                        if sx == sy && sy == sz && (sx * 1e3 - (sx * 1e3).round()).abs() > 1e-6 =>
                    {
                        "Split faces by a plane".to_string()
                    }
                    g => format!(
                        "Split faces by {}",
                        history(g).last().cloned().unwrap_or_default()
                    ),
                });
                return h;
            }
            let tool = history(&b.geom).last().cloned().unwrap_or_default();
            // a hole says what it is; other tools what they did
            h.push(if tool.starts_with("Hole ") {
                tool
            } else {
                format!("{verb} {tool}")
            });
            h
        }
        Geometry::Fillet {
            base,
            size,
            size_end,
            chamfer,
            bevel,
            smooth,
            chain,
            more,
            ..
        } => {
            let mut h = history(&base.geom);
            let sizes = match (size_end, bevel) {
                (Some(end), _) => format!("{size:.3} to {end:.3}"),
                (None, Some(b)) if b.angle => format!("{size:.3} x {:.1}°", b.second),
                (None, Some(b)) => format!("{size:.3} x {:.3}", b.second),
                (None, None) => format!("{size:.3}"),
            };
            h.push(format!(
                "{} {sizes}{}{}",
                if *chamfer { "Chamfer" } else { "Fillet" },
                if *smooth { " G2" } else { "" },
                match more.len() {
                    0 if *chain && size_end.is_none() => " (chain)".to_string(),
                    0 => String::new(),
                    n => format!(" ({} edges)", n + 1),
                }
            ));
            h
        }
        Geometry::FilletCorner { base, size, .. } => {
            let mut h = history(&base.geom);
            h.push(format!("Corner blend {size:.3}"));
            h
        }
        Geometry::Shell {
            base,
            thickness,
            open,
        } => {
            let mut h = history(&base.geom);
            h.push(format!("Shell {thickness:.3} ({} open)", open.len()));
            h
        }
        Geometry::FaceEdit { base, edit } => {
            let mut h = history(&base.geom);
            h.push(edit.describe());
            h
        }
        Geometry::Pattern { base, how } => {
            let mut h = history(&base.geom);
            h.push(how.described(&h));
            h
        }
        Geometry::Sketch { data, .. } if data.hole.is_some() => {
            vec![format!(
                "Hole {}",
                data.hole.as_ref().map_or(String::new(), |h| h.name())
            )]
        }
        Geometry::Sketch { data, op } => {
            use crate::sketch::SketchOp;
            vec![match op {
                SketchOp::Extrude { depth } => match data.end {
                    crate::seat::End::Blind => format!("Sketch extrude {depth:.2}"),
                    crate::seat::End::Symmetric => {
                        format!("Sketch extrude {:.2} symmetric", depth.abs())
                    }
                    crate::seat::End::Through => "Sketch extrude through all".into(),
                    crate::seat::End::UpTo(_) => "Sketch extrude up to a face".into(),
                },
                SketchOp::Revolve { angle, .. } => format!("Sketch revolve {angle:.0}°"),
                SketchOp::Loft { depth, scale, .. } => {
                    format!("Sketch loft {depth:.2} ×{scale:.2}")
                }
                SketchOp::Shell { depth, wall, .. } => {
                    format!("Sketch shell {depth:.2} / wall {wall:.2}")
                }
                SketchOp::Sweep { twist, scale, rise } => {
                    format!("Sketch sweep twist {twist:.1}° scale {scale:.2} rise {rise:.2}")
                }
                SketchOp::Helix { pitch, turns } => {
                    format!("Sketch helix pitch {pitch:.2} × {turns:.2} turns")
                }
                SketchOp::Draft { depth, angle } => {
                    format!("Sketch extrude {depth:.2} draft {angle:.1}°")
                }
                SketchOp::Pipe { radius, .. } => format!("Sketch pipe r{radius:.2}"),
                SketchOp::Weldment { section } => format!(
                    "Weldment {}",
                    crate::sketch::SECTIONS.get(*section).map_or("?", |s| s.0)
                ),
                SketchOp::Rib { thickness } => format!("Sketch rib {thickness:.2}"),
                SketchOp::Wrap { depth } => format!("Sketch wrap {depth:.2}"),
                SketchOp::Roof { angle } => format!("Sketch roof {angle:.1}°"),
                SketchOp::Flat => "Sketch as a flat face".to_string(),
                SketchOp::Curves => "Sketch as curves".to_string(),
            }]
        }
        other => vec![other.label().to_string()],
    }
}

/// One side of a boolean: geometry plus its placement in world space.
#[derive(Clone, Debug)]
pub struct Operand {
    pub geom: Geometry,
    pub xf: Xform,
}

/// The solids of the history's steps, kept so a change recomputes only what follows it.
///
/// Keyed by the step's place in memory, which an outstanding [`std::sync::Weak`] keeps true:
/// `Arc::make_mut` on a step remembered here moves it to a new place instead of changing it
/// where it is, so an edited step is never taken for the old one.
#[derive(Default)]
struct Steps {
    parts: HashMap<usize, KeptStep>,
    faces: usize,
    clock: u64,
}

struct KeptStep {
    of: std::sync::Weak<Operand>,
    part: Option<Arc<Part>>,
    used: u64,
}

impl KeptStep {
    fn faces(&self) -> usize {
        1 + self.part.as_ref().map_or(0, |p| p.faces.len())
    }
}

impl Steps {
    /// Faces kept in all, over which the least recently used steps are let go.
    const MOST: usize = 200_000;

    fn get(&mut self, o: &Arc<Operand>) -> Option<Option<Arc<Part>>> {
        self.clock += 1;
        let s = self.parts.get_mut(&(Arc::as_ptr(o) as usize))?;
        // (the address of a step let go may be another's by now)
        if !std::ptr::eq(s.of.as_ptr(), Arc::as_ptr(o)) || s.of.strong_count() == 0 {
            return None;
        }
        s.used = self.clock;
        Some(s.part.clone())
    }

    fn put(&mut self, o: &Arc<Operand>, part: Option<Arc<Part>>) {
        let step = KeptStep {
            of: Arc::downgrade(o),
            part,
            used: self.clock,
        };
        self.faces += step.faces();
        if let Some(old) = self.parts.insert(Arc::as_ptr(o) as usize, step) {
            self.faces -= old.faces();
        }
        if self.faces > Self::MOST {
            self.parts.retain(|_, s| s.of.strong_count() > 0);
            let mut by_use: Vec<(u64, usize, usize)> = self
                .parts
                .iter()
                .map(|(k, s)| (s.used, *k, s.faces()))
                .collect();
            by_use.sort_unstable();
            self.faces = by_use.iter().map(|x| x.2).sum();
            for (_, k, n) in by_use {
                if self.faces <= Self::MOST / 2 {
                    break;
                }
                self.parts.remove(&k);
                self.faces -= n;
            }
        }
    }
}

/// The solid of a step of a body's history (in its own coordinates), computed once.
pub fn evaluated(o: &Arc<Operand>) -> Option<Arc<Part>> {
    static STEPS: std::sync::OnceLock<std::sync::Mutex<Steps>> = std::sync::OnceLock::new();
    // solids that cost nothing to have are not kept
    if matches!(o.geom, Geometry::Brep(_) | Geometry::Mesh(_)) {
        return o.geom.part();
    }
    let steps = STEPS.get_or_init(Default::default);
    let lock = || steps.lock().unwrap_or_else(|e| e.into_inner());
    if let Some(known) = lock().get(o) {
        return known;
    }
    // (computed with the store open: two threads may both do it, neither waits)
    let part = o.geom.part();
    lock().put(o, part.clone());
    part
}

impl Operand {
    /// Tessellated operand in world coordinates.
    pub(crate) fn world_mesh(&self) -> TriMesh {
        let built = build(&self.geom);
        let mut m = (*built.mesh).clone();
        for v in &mut m.vertices {
            *v = self.xf.point(*v);
        }
        for n in &mut m.normals {
            *n = self.xf.dir(*n);
        }
        m
    }
}

/// What a mate holds fixed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum MateKind {
    /// A planar face touching another planar face (facing the opposite way).
    Face,
    /// A cylindrical / conical axis on another axis.
    Axis,
    /// Two planar faces whose normals make a fixed angle (`gap`, degrees); position is free.
    Angle,
    /// An axis on another axis with the turn about it held (`twist`): the body only slides
    /// along the axis, its axis point `gap` from the anchor's.
    Slider,
    /// A planar face in the plane of another, both facing the same way, `gap` above it.
    Flush,
    /// Two planar faces (or axes) parallel, whichever way they face; position is free.
    Parallel,
    /// Two planar faces at a right angle; position is free.
    Perpendicular,
    /// The body's cylinder (its axis, `gap` its radius) lying on the anchor's planar face.
    Tangent,
    /// The body's planar face lying on the anchor's cylinder (`gap` its radius).
    TangentPlane,
    /// A hinge: an axis on another axis, the body's axis point `along` from the anchor's,
    /// turned `gap` degrees about it (from fixed reference directions of the two bodies), all
    /// the way round; drivable like a slider.
    Revolute,
    /// A ball joint: a point (a sphere's centre) on another point; the body turns freely.
    Ball,
    /// The body's ball (its centre, `gap` its radius) lying on the anchor's planar face.
    PointPlane,
    /// The body's planar face lying on the anchor's ball (`gap` its radius).
    PlanePoint,
    /// The centre of the body's ball on the anchor's axis.
    PointLine,
    /// The body's axis through the centre of the anchor's ball.
    LinePoint,
    /// Two cylinders that touch along a line: their axes parallel, `gap` apart (the sum of
    /// the radii, or for one in the other their difference), in any direction.
    TangentAxis,
    /// A point of the body on a path of the anchor (its [`Mate::track`]), `gap` along it from
    /// its start; where `twist` is given the body turns with the path, its direction along it
    /// and that much about it.
    Path,
    /// The body's roller or ball (its axis or centre, `gap` its radius, less than nothing
    /// inside) touching the outline of the anchor's cam (its [`Mate::track`]); where `twist`
    /// is given the axis stays along that of the cam.
    Cam,
    /// The body's planar face touching the outline of the anchor's cam.
    CamFlat,
}

impl MateKind {
    /// Whether a body held by this mate alone is put in place in one step (the kinds there
    /// were before a body could have several mates): on the anchor's own point, as before.
    /// The others, and any body with several mates, are settled by [`settled`]: moved as
    /// little as it takes to make them hold.
    pub fn snaps(self) -> bool {
        matches!(
            self,
            MateKind::Face
                | MateKind::Axis
                | MateKind::Angle
                | MateKind::Slider
                | MateKind::Revolute
                | MateKind::Ball
                | MateKind::Path
        )
    }

    /// The name files hold it under.
    pub fn code(self) -> &'static str {
        match self {
            MateKind::Face => "face",
            MateKind::Axis => "axis",
            MateKind::Angle => "angle",
            MateKind::Slider => "slider",
            MateKind::Flush => "flush",
            MateKind::Parallel => "parallel",
            MateKind::Perpendicular => "perpendicular",
            MateKind::Tangent => "tangent",
            MateKind::TangentPlane => "tangent-plane",
            MateKind::Revolute => "revolute",
            MateKind::Ball => "ball",
            MateKind::PointPlane => "point-plane",
            MateKind::PlanePoint => "plane-point",
            MateKind::PointLine => "point-line",
            MateKind::LinePoint => "line-point",
            MateKind::TangentAxis => "tangent-axis",
            MateKind::Path => "path",
            MateKind::Cam => "cam",
            MateKind::CamFlat => "cam-flat",
        }
    }

    pub fn from_code(code: &str) -> MateKind {
        match code {
            "axis" => MateKind::Axis,
            "angle" => MateKind::Angle,
            "slider" => MateKind::Slider,
            "flush" => MateKind::Flush,
            "parallel" => MateKind::Parallel,
            "perpendicular" => MateKind::Perpendicular,
            "tangent" => MateKind::Tangent,
            "tangent-plane" => MateKind::TangentPlane,
            "revolute" => MateKind::Revolute,
            "ball" => MateKind::Ball,
            "point-plane" => MateKind::PointPlane,
            "plane-point" => MateKind::PlanePoint,
            "point-line" => MateKind::PointLine,
            "line-point" => MateKind::LinePoint,
            "tangent-axis" => MateKind::TangentAxis,
            "path" => MateKind::Path,
            "cam" => MateKind::Cam,
            "cam-flat" => MateKind::CamFlat,
            _ => MateKind::Face,
        }
    }

    /// What Properties calls it.
    pub fn label(self) -> &'static str {
        match self {
            MateKind::Face => "Face on face",
            MateKind::Axis => "Axis on axis",
            MateKind::Angle => "Angle",
            MateKind::Slider => "Slider",
            MateKind::Flush => "Flush",
            MateKind::Parallel => "Parallel",
            MateKind::Perpendicular => "Perpendicular",
            MateKind::Tangent
            | MateKind::TangentPlane
            | MateKind::PointPlane
            | MateKind::PlanePoint
            | MateKind::TangentAxis => "Tangent",
            MateKind::Revolute => "Hinge",
            MateKind::Ball => "Ball joint",
            MateKind::PointLine | MateKind::LinePoint => "Centre on axis",
            MateKind::Path => "Path",
            MateKind::Cam | MateKind::CamFlat => "Cam",
        }
    }

    /// Whether the mate's value can be driven (by hand, between limits, or by a coupling).
    pub fn drivable(self) -> bool {
        matches!(
            self,
            MateKind::Slider | MateKind::Angle | MateKind::Revolute | MateKind::Path
        )
    }
}

/// How a coupled mate's value follows another's (FreeCAD Assembly's gear, belt, rack and
/// pinion and screw joints): the ratio from the two numbers it keeps.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Coupling {
    /// Two hinges turning opposite ways, `a` and `b` the leader's and follower's teeth; those
    /// of a ring gear, with its teeth inside, are negative: the two turn the same way.
    Gear,
    /// Two hinges turning the same way, `a` and `b` the leader's and follower's pulley
    /// diameters.
    Belt,
    /// A hinge and a slider, `a` the pinion's pitch radius: the slide is the arc it rolls.
    RackPinion,
    /// A hinge and a slide, `a` the lead (advance per turn): a slider follows the turn, or a
    /// hinge's own place along its axis does (a screw going in as it turns).
    Screw,
}

impl Coupling {
    pub const ALL: [Coupling; 4] = [
        Coupling::Gear,
        Coupling::Belt,
        Coupling::RackPinion,
        Coupling::Screw,
    ];

    pub fn code(self) -> &'static str {
        match self {
            Coupling::Gear => "gear",
            Coupling::Belt => "belt",
            Coupling::RackPinion => "rack-pinion",
            Coupling::Screw => "screw",
        }
    }

    pub fn from_code(code: &str) -> Option<Coupling> {
        Coupling::ALL.into_iter().find(|c| c.code() == code)
    }

    pub fn label(self) -> &'static str {
        match self {
            Coupling::Gear => "Gear",
            Coupling::Belt => "Belt",
            Coupling::RackPinion => "Rack and pinion",
            Coupling::Screw => "Screw",
        }
    }
}

/// A mate whose value follows another mate's: `value = offset + ratio × leader's value`.
#[derive(Clone, Debug, PartialEq)]
pub struct Follow {
    pub kind: Coupling,
    /// The leading mate: its body and its index among that body's mates.
    pub body: u64,
    pub mate: usize,
    /// The coupling's numbers (see [`Coupling`]); `b` only for gears and belts.
    pub a: f64,
    pub b: f64,
    pub offset: f64,
}

impl Follow {
    /// The ratio of the follower's value to the leader's, the leader a mate of kind `leader`
    /// and the follower of kind `follower` (hinge values in degrees, slides in mm); `None`
    /// when the coupling does not join those kinds.
    pub fn ratio(&self, leader: MateKind, follower: MateKind) -> Option<f64> {
        use MateKind::{Path, Revolute, Slider};
        // (a way along a path is one like any other)
        let slide = |k: MateKind| if k == Path { Slider } else { k };
        let (leader, follower) = (slide(leader), slide(follower));
        let deg = std::f64::consts::PI / 180.0;
        let pos = |x: f64| (x.is_finite() && x > 0.0).then_some(x);
        match (self.kind, leader, follower) {
            (Coupling::Gear, Revolute, Revolute) => {
                pos(self.a.abs())?;
                pos(self.b.abs())?;
                (self.a > 0.0 || self.b > 0.0).then_some(-self.a / self.b)
            }
            (Coupling::Belt, Revolute, Revolute) => Some(pos(self.a)? / pos(self.b)?),
            (Coupling::RackPinion, Revolute, Slider) => Some(pos(self.a)? * deg),
            (Coupling::RackPinion, Slider, Revolute) => Some(1.0 / (pos(self.a)? * deg)),
            (Coupling::Screw, Revolute, Slider | Revolute) => {
                (self.a.is_finite() && self.a != 0.0).then(|| self.a / 360.0)
            }
            (Coupling::Screw, Slider, Revolute) => {
                (self.a.is_finite() && self.a != 0.0).then(|| 360.0 / self.a)
            }
            _ => None,
        }
    }

    /// Whether the coupling sets the follower's place along its axis rather than its value
    /// (a screw whose follower is a hinge).
    pub fn sets_along(&self, follower: MateKind) -> bool {
        self.kind == Coupling::Screw && follower == MateKind::Revolute
    }
}

/// What of a body a side of a mate was made on: faces (two for what lies midway between them)
/// or the edges of a path. The mate goes along with them (see [`crate::ties`]).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Tie {
    pub faces: Vec<FaceRef>,
    pub edges: Vec<nurbix_brep::fillet::EdgeRef>,
    /// How much of the mate's value is the radius of the face (0: none).
    pub radius: f64,
}

/// A standing mate of a body to a feature of another body; positions and directions are in
/// the local frames of the two bodies, so the mate follows either body when it moves.
#[derive(Clone, Debug, PartialEq)]
pub struct Mate {
    pub kind: MateKind,
    /// Face origin / normal, or axis point / direction, in this body's frame.
    pub origin: [f64; 3],
    pub dir: [f64; 3],
    /// The body mated to, and the same feature data in its frame.
    pub to: u64,
    pub to_origin: [f64; 3],
    pub to_dir: [f64; 3],
    /// Face mates: distance left between the two faces (along the anchor face's normal).
    pub gap: f64,
    /// Face mates: turn (degrees) of the body about the face normal, measured between fixed
    /// in-plane reference directions of the two bodies; `None` leaves the turn free.
    pub twist: Option<f64>,
    /// Slider, angle and hinge mates: the range the slide (or the angle) is held in; `None`
    /// is free.
    pub limits: Option<[f64; 2]>,
    /// Hinges: where the body's axis point sits along the anchor axis, from its axis point.
    pub along: f64,
    /// A drivable mate whose value follows another mate's (a gear, belt, rack or screw).
    pub follow: Option<Follow>,
    /// What it was made on, of this body and of the anchor.
    pub on: [Tie; 2],
    /// The path or the outline of a cam, in the anchor's frame (made of `on` once that is
    /// built).
    pub track: Option<Arc<crate::track::Track>>,
}

/// A unit direction perpendicular to `d` (the same one for the same `d`).
pub(crate) fn perp(d: Vec3) -> Vec3 {
    let u = d * (1.0 / d.length().max(1e-300));
    let (ax, ay, az) = (u.x.abs(), u.y.abs(), u.z.abs());
    let h = if ax <= ay && ax <= az {
        Vec3::new(1.0, 0.0, 0.0)
    } else if ay <= az {
        Vec3::new(0.0, 1.0, 0.0)
    } else {
        Vec3::new(0.0, 0.0, 1.0)
    };
    let w = u.cross(h);
    w * (1.0 / w.length().max(1e-300))
}

impl Mate {
    /// Whether it says anew what `old` says: the same way for a plane, the same axis or point
    /// of one of the two bodies. (A body has one hinge or slider on another.)
    pub(crate) fn instead_of(&self, old: &Mate) -> bool {
        use crate::ties::{sides, By};
        if self.kind != old.kind || self.to != old.to {
            return false;
        }
        let v = |a: [f64; 3]| Vec3::new(a[0], a[1], a[2]);
        let alike = |by: By, a: (Vec3, Vec3), b: (Vec3, Vec3)| {
            let (d, e) = (unit_or(a.1), unit_or(b.1));
            let rel = b.0 - a.0;
            let near = 1e-6 * (1.0 + a.0.length());
            let along = d.cross(e).length() < 1e-6;
            match by {
                By::Plane => along,
                By::Axis => along && (rel - d * rel.dot(d)).length() < near,
                By::Centre | By::Point => rel.length() < near,
                By::Track => false,
            }
        };
        let [own, to] = sides(self.kind);
        let here = |m: &Mate| (v(m.origin), v(m.dir));
        let there = |m: &Mate| (v(m.to_origin), v(m.to_dir));
        matches!(self.kind, MateKind::Slider | MateKind::Revolute)
            || alike(own, here(self), here(old))
            || (own != By::Plane && alike(to, there(self), there(old)))
    }

    /// The slide or angle the mate holds: `gap`, within its limits.
    pub fn held_gap(&self) -> f64 {
        match self.limits {
            Some([a, b]) => self.gap.clamp(a.min(b), a.max(b)),
            None => self.gap,
        }
    }

    /// Coupled as `follow` says to a mate of kind `leader` standing at `value`, with the offset
    /// that keeps it where it stands. Not where the coupling does not join the two.
    pub fn couple(&mut self, follow: Follow, leader: MateKind, value: f64) {
        if let Some(r) = follow.ratio(leader, self.kind) {
            let now = match follow.sets_along(self.kind) {
                true => self.along,
                false => self.held_gap(),
            };
            let offset = now - r * value;
            self.follow = Some(Follow { offset, ..follow });
        }
    }

    /// For axis mates: the world vector from the anchor axis to this one (`gap` long, in the
    /// direction `twist` degrees around the anchor axis from a fixed reference).
    pub fn axis_offset(&self, anchor: &Body) -> Vec3 {
        let v = |a: [f64; 3]| Vec3::new(a[0], a[1], a[2]);
        if self.gap == 0.0 {
            return Vec3::ZERO;
        }
        let axis = v(self.to_dir);
        let axis = axis * (1.0 / axis.length().max(1e-300));
        let r = Xform::rotation_about(axis, self.twist.unwrap_or(0.0).to_radians());
        anchor.world_xform().dir(r.dir(perp(axis))) * self.gap
    }

    /// The twist of `own` against `anchor` (degrees, about the anchor face's normal); meaningful
    /// once the two faces are parallel.
    pub fn twist_of(&self, own: &Body, anchor: &Body) -> f64 {
        let v = |a: [f64; 3]| Vec3::new(a[0], a[1], a[2]);
        let u = own.world_xform().dir(perp(v(self.dir)));
        let w = anchor.world_xform().dir(perp(v(self.to_dir)));
        let n = anchor.world_xform().dir(v(self.to_dir));
        let n = n * (1.0 / n.length().max(1e-300));
        n.dot(w.cross(u)).atan2(w.dot(u)).to_degrees()
    }
}

impl Body {
    /// A copy turned by `angle` (radians) about the world line through `point` along `axis`.
    fn turned_about(&self, point: Vec3, axis: Vec3, angle: f64) -> Body {
        let a = axis * (1.0 / axis.length().max(1e-300));
        let q = Xform::rotation_about(a, angle);
        let r = self.rot_matrix();
        let mut m = [[0.0; 3]; 3];
        for (i, row) in m.iter_mut().enumerate() {
            for (j, e) in row.iter_mut().enumerate() {
                *e = (0..3).map(|k| q.r[i][k] * r[k][j]).sum();
            }
        }
        let p = q.point(self.offset() - point) + point;
        Body {
            rot: euler_from_matrix(&m),
            pos: [p.x, p.y, p.z],
            ..self.clone()
        }
    }
}

impl Body {
    /// World → body-local point and direction (inverse of the placement).
    fn local(&self, p: Vec3, dir: bool) -> Vec3 {
        let w = self.world_xform();
        let v = if dir { p } else { p - w.t };
        let r = &w.r;
        // r is a rotation: its inverse is the transpose
        let out = Vec3::new(
            r[0][0] * v.x + r[1][0] * v.y + r[2][0] * v.z,
            r[0][1] * v.x + r[1][1] * v.y + r[2][1] * v.z,
            r[0][2] * v.x + r[1][2] * v.y + r[2][2] * v.z,
        );
        out * (1.0 / w.s)
    }

    /// A mate of this body's feature (world `origin`, `dir`) to a feature of `other` (world).
    pub fn mate_to(
        &self,
        kind: MateKind,
        (origin, dir): (Vec3, Vec3),
        other: &Body,
        (to_origin, to_dir): (Vec3, Vec3),
    ) -> Mate {
        let a = |v: Vec3| [v.x, v.y, v.z];
        Mate {
            kind,
            origin: a(self.local(origin, false)),
            dir: a(self.local(dir, true)),
            to: other.id,
            to_origin: a(other.local(to_origin, false)),
            to_dir: a(other.local(to_dir, true)),
            gap: 0.0,
            twist: None,
            limits: None,
            along: 0.0,
            follow: None,
            on: Default::default(),
            track: None,
        }
    }
}

/// `body` with its axis (world `point`, `dir`) put on the axis of `anchor` and held there as a
/// slider: it keeps its place along the axis and its turn about it.
pub fn slider_mated(
    body: &Body,
    (point, dir): (Vec3, Vec3),
    anchor: &Body,
    axis: (Vec3, Vec3),
) -> Body {
    let mut mate = body.mate_to(MateKind::Slider, (point, dir), anchor, axis);
    let on = body.aligned_axis(point, dir, axis.0, axis.1, Vec3::ZERO);
    let at = on
        .world_xform()
        .point(Vec3::new(mate.origin[0], mate.origin[1], mate.origin[2]));
    mate.gap = (at - axis.0).dot(axis.1 * (1.0 / axis.1.length().max(1e-300)));
    mate.twist = Some(mate.twist_of(&on, anchor));
    Body {
        mates: vec![mate],
        ..on
    }
}

/// `body` with its axis (world `point`, `dir`) put on the axis of `anchor` as a hinge: it
/// keeps its place along the axis and its turn about it (the hinge's angle as it stands).
pub fn hinge_mated(
    body: &Body,
    (point, dir): (Vec3, Vec3),
    anchor: &Body,
    axis: (Vec3, Vec3),
) -> Body {
    let mut mate = body.mate_to(MateKind::Revolute, (point, dir), anchor, axis);
    let on = body.aligned_axis(point, dir, axis.0, axis.1, Vec3::ZERO);
    let at = on
        .world_xform()
        .point(Vec3::new(mate.origin[0], mate.origin[1], mate.origin[2]));
    mate.along = (at - axis.0).dot(axis.1 * (1.0 / axis.1.length().max(1e-300)));
    mate.gap = mate.twist_of(&on, anchor);
    Body {
        mates: vec![mate],
        ..on
    }
}

/// `body` with the centre `point` of its sphere put on `anchor`'s point `to` as a ball joint.
pub fn ball_mated(body: &Body, point: Vec3, anchor: &Body, to: Vec3) -> Body {
    let z = Vec3::new(0.0, 0.0, 1.0);
    let mate = body.mate_to(MateKind::Ball, (point, z), anchor, (to, z));
    let shift = to - point;
    Body {
        pos: [
            body.pos[0] + shift.x,
            body.pos[1] + shift.y,
            body.pos[2] + shift.z,
        ],
        mates: vec![mate],
        ..body.clone()
    }
}

/// The values of coupled mates set from the mates they follow (chains followed in a few
/// passes); returns whether any changed.
fn couple(bodies: &mut [Body]) -> bool {
    let mut changed = false;
    for _ in 0..=bodies.len() {
        let mut again = false;
        for i in 0..bodies.len() {
            for k in 0..bodies[i].mates.len() {
                let Some(f) = bodies[i].mates[k].follow.clone() else {
                    continue;
                };
                let Some(leader) = bodies
                    .iter()
                    .find(|b| b.id == f.body)
                    .and_then(|b| b.mates.get(f.mate))
                else {
                    continue;
                };
                let me = &bodies[i].mates[k];
                // a mate following itself only sets its place along its axis from its turn
                if f.body == bodies[i].id && f.mate == k && !f.sets_along(me.kind) {
                    continue;
                }
                let Some(ratio) = f.ratio(leader.kind, me.kind) else {
                    continue;
                };
                let value = f.offset + ratio * leader.held_gap();
                let m = &mut bodies[i].mates[k];
                let slot = if f.sets_along(m.kind) {
                    &mut m.along
                } else {
                    &mut m.gap
                };
                if (*slot - value).abs() > 1e-12 * (1.0 + value.abs()) {
                    *slot = value;
                    again = true;
                    changed = true;
                }
            }
        }
        if !again {
            break;
        }
    }
    changed
}

/// The bodies with mates, each with those that move as one with it (the bodies of its
/// component), itself among them.
pub(crate) fn mated_units(bodies: &[Body]) -> Vec<Vec<usize>> {
    let mut of: HashMap<u64, Vec<usize>> = HashMap::new();
    for (i, b) in bodies.iter().enumerate() {
        if let Some(u) = b.unit() {
            of.entry(u).or_default().push(i);
        }
    }
    let mut out = Vec::new();
    for (i, b) in bodies.iter().enumerate() {
        if b.mates.is_empty() {
            continue;
        }
        match b.unit() {
            None => out.push(vec![i]),
            Some(u) => out.extend(of.remove(&u)),
        }
    }
    out
}

/// Moves mated bodies onto the features they follow, each with its component; returns whether
/// anything moved. Mates that depend on one another settle in a few passes; those that close
/// a loop are solved together (`crate::linkage`), and what follows from them after that.
pub fn solve_mates(bodies: &mut [Body]) -> bool {
    let units = in_order(bodies, mated_units(bodies));
    if units.is_empty() {
        return false;
    }
    let stood: Vec<([f64; 3], [f64; 3])> = bodies.iter().map(|b| (b.pos, b.rot)).collect();
    let gaps = |bodies: &[Body]| -> Vec<(f64, f64)> {
        let mates = bodies.iter().flat_map(|b| &b.mates);
        mates.map(|m| (m.gap, m.along)).collect()
    };
    let had = gaps(bodies);
    // (what is taken from where it stood may be back there)
    let went = |bodies: &[Body]| {
        gaps(bodies) != had
            || bodies.iter().zip(&stood).any(|(b, (pos, rot))| {
                let far = 1e-9 * (1.0 + b.offset().length());
                (0..3).any(|k| (b.pos[k] - pos[k]).abs() > far || (b.rot[k] - rot[k]).abs() > 1e-9)
            })
    };
    // (in their order all but loops are in place after one go, and at rest in the next)
    let few = 3;
    let moved = place_in_turn(bodies, &units, few);
    if crate::linkage::close(bodies, &stood) {
        place_in_turn(bodies, &units, units.len() + 1);
        return went(bodies);
    }
    if !moved {
        return false;
    }
    // mates that pull against each other are left where a good many goes take them
    let more = units.len().saturating_sub(few - 1);
    if more > 0 && !place_in_turn(bodies, &units, more) {
        return went(bodies);
    }
    // (those that run after each other without end stay where they are)
    let off = |bodies: &[Body]| units.iter().map(|u| mates_error(bodies, u[0])).sum::<f64>();
    let now = off(bodies);
    let there: Vec<_> = bodies.iter().map(|b| (b.pos, b.rot)).collect();
    put_at(bodies, &stood);
    if now <= 1e-7 || now < 0.95 * off(bodies) {
        put_at(bodies, &there);
    }
    went(bodies)
}

fn put_at(bodies: &mut [Body], places: &[([f64; 3], [f64; 3])]) {
    for (b, at) in bodies.iter_mut().zip(places) {
        (b.pos, b.rot) = *at;
    }
}

/// Units in the order they are placed in: each after those its mates lead to. Those on a loop
/// come last, as they are.
fn in_order(bodies: &[Body], units: Vec<Vec<usize>>) -> Vec<Vec<usize>> {
    let mut of: HashMap<u64, usize> = HashMap::new();
    for (u, unit) in units.iter().enumerate() {
        of.extend(unit.iter().map(|&i| (bodies[i].id, u)));
    }
    // how many others each waits for, and who waits for it
    let mut waits = vec![0usize; units.len()];
    let mut next: Vec<Vec<usize>> = vec![Vec::new(); units.len()];
    for (u, unit) in units.iter().enumerate() {
        for (i, k) in outward(bodies, unit) {
            if let Some(&v) = of.get(&bodies[i].mates[k].to).filter(|v| **v != u) {
                waits[u] += 1;
                next[v].push(u);
            }
        }
    }
    let mut order: Vec<usize> = (0..units.len()).filter(|&u| waits[u] == 0).collect();
    let mut k = 0;
    while k < order.len() {
        for &u in &next[order[k]] {
            waits[u] -= 1;
            if waits[u] == 0 {
                order.push(u);
            }
        }
        k += 1;
    }
    order.extend((0..units.len()).filter(|&u| waits[u] > 0));
    let mut units: Vec<Option<Vec<usize>>> = units.into_iter().map(Some).collect();
    order.iter().filter_map(|&u| units[u].take()).collect()
}

/// Every unit put where its own mates hold it, one after another, in up to `passes` goes;
/// whether anything moved.
fn place_in_turn(bodies: &mut [Body], units: &[Vec<usize>], passes: usize) -> bool {
    let mut moved = couple(bodies);
    for _ in 0..passes {
        let mut changed = false;
        for unit in units {
            let own = outward(bodies, unit);
            let next = match own[..] {
                [] => None,
                [(i, k)] if bodies[i].mates[k].kind.snaps() => {
                    let m = bodies[i].mates[k].clone();
                    snapped(bodies, i, m).map(|b| (i, b))
                }
                _ => settled(bodies, unit).map(|b| (unit[0], b)),
            };
            if let Some((i, b)) = next {
                let was = std::mem::replace(&mut bodies[i], b);
                take_along(bodies, &was, i, unit);
                changed = true;
                moved = true;
            }
        }
        if !changed {
            break;
        }
    }
    moved
}

/// A mate's two features in the world: the body's own (point, unit direction) and its
/// anchor's, with the value it holds.
pub(crate) struct Held {
    pub(crate) kind: MateKind,
    /// The body's feature in its own frame.
    pub(crate) own: (Vec3, Vec3),
    pub(crate) ao: Vec3,
    pub(crate) ad: Vec3,
    pub(crate) value: f64,
    /// The path or cam, and where it stands.
    pub(crate) rail: Option<Rail>,
    /// A body on a path turns with it; a cam's roller stays along the cam's axis.
    pub(crate) turns: bool,
}

/// A path or the outline of a cam, and what takes it into the world.
pub(crate) type Rail = (Arc<crate::track::Track>, Xform);

/// Where the body of a path mate is to be: the point `along` the path, the direction the path
/// runs there and the one its turn is measured from.
pub(crate) fn on_rail((track, at): &Rail, along: f64) -> (Vec3, Vec3, Vec3) {
    let (p, way, up) = track.place(along / at.s);
    (at.point(p), at.dir(way), at.dir(up))
}

pub(crate) fn unit_or(v: Vec3) -> Vec3 {
    v * (1.0 / v.length().max(1e-300))
}

/// Is mate `m` of body `b` to one it moves as one with? Such a one holds nothing here: it is
/// of the component both are in.
pub(crate) fn within_one(bodies: &[Body], b: &Body, m: &Mate) -> bool {
    let to = || bodies.iter().find(|o| o.id == m.to);
    b.unit().is_some() && to().is_some_and(|o| o.unit() == b.unit())
}

/// The mates of the bodies `unit` (which move as one) to others, each by its body and its
/// number there.
pub(crate) fn outward(bodies: &[Body], unit: &[usize]) -> Vec<(usize, usize)> {
    let own = |id: u64| unit.iter().any(|&i| bodies[i].id == id);
    let mates = |&i: &usize| (0..bodies[i].mates.len()).map(move |k| (i, k));
    unit.iter()
        .flat_map(mates)
        .filter(|&(i, k)| unit.len() == 1 || !own(bodies[i].mates[k].to))
        .collect()
}

/// What the mates of the bodies `unit` hold, for those whose anchors are there; their own
/// features in the frame of the first body.
fn held(bodies: &[Body], unit: &[usize]) -> Vec<Held> {
    let v = |a: [f64; 3]| Vec3::new(a[0], a[1], a[2]);
    let first = &bodies[unit[0]];
    outward(bodies, unit)
        .into_iter()
        .filter_map(|(i, k)| {
            let m = &bodies[i].mates[k];
            let anchor = bodies
                .iter()
                .find(|b| b.id == m.to && b.id != bodies[i].id)?;
            let aw = anchor.world_xform();
            let rail = m.track.clone().map(|t| (t, aw));
            if rail.is_none()
                && matches!(m.kind, MateKind::Path | MateKind::Cam | MateKind::CamFlat)
            {
                return None;
            }
            let own = if i == unit[0] {
                (v(m.origin), v(m.dir))
            } else {
                let w = bodies[i].world_xform();
                (
                    first.local(w.point(v(m.origin)), false),
                    first.local(w.dir(v(m.dir)), true),
                )
            };
            Some(Held {
                kind: m.kind,
                own,
                ao: aw.point(v(m.to_origin)),
                ad: unit_or(aw.dir(v(m.to_dir))),
                value: if m.kind == MateKind::Revolute {
                    m.along
                } else {
                    m.held_gap()
                },
                rail,
                turns: m.twist.is_some(),
            })
        })
        .collect()
}

/// How far the mates `rows` are from holding, their features at `feats` (world point and
/// unit direction of each): directions as they are, distances over the length `scale`.
pub(crate) fn mate_errors(rows: &[Held], feats: &[(Vec3, Vec3)], scale: f64) -> Vec<f64> {
    let mut out = Vec::new();
    let vec3 = |out: &mut Vec<f64>, v: Vec3| out.extend([v.x, v.y, v.z]);
    for (h, &(o, d)) in rows.iter().zip(feats) {
        let rel = o - h.ao;
        let along = rel.dot(h.ad);
        match h.kind {
            MateKind::Face => {
                vec3(&mut out, d + h.ad);
                out.push((along - h.value) / scale);
            }
            MateKind::Flush => {
                vec3(&mut out, d - h.ad);
                out.push((along - h.value) / scale);
            }
            MateKind::Parallel => vec3(&mut out, d.cross(h.ad)),
            MateKind::Perpendicular => out.push(d.dot(h.ad)),
            MateKind::Angle => out.push(d.dot(h.ad) - h.value.to_radians().cos()),
            MateKind::Ball => vec3(&mut out, rel * (1.0 / scale)),
            MateKind::Axis | MateKind::Slider | MateKind::Revolute => {
                vec3(&mut out, d.cross(h.ad));
                let across = rel - h.ad * along;
                // (a hinge's turn, as a slider's, is held only when it is the body's one mate)
                if matches!(h.kind, MateKind::Slider | MateKind::Revolute) {
                    vec3(&mut out, across * (1.0 / scale));
                    out.push((along - h.value) / scale);
                } else if h.value == 0.0 {
                    vec3(&mut out, across * (1.0 / scale));
                } else {
                    out.push((across.length() - h.value.abs()) / scale);
                }
            }
            MateKind::Tangent => {
                out.push(d.dot(h.ad));
                out.push((along - h.value) / scale);
            }
            MateKind::TangentPlane => {
                out.push(d.dot(h.ad));
                out.push(((h.ao - o).dot(d) - h.value) / scale);
            }
            MateKind::PointPlane => out.push((along - h.value) / scale),
            MateKind::PlanePoint => out.push(((h.ao - o).dot(d) - h.value) / scale),
            MateKind::PointLine => vec3(&mut out, (rel - h.ad * along) * (1.0 / scale)),
            MateKind::LinePoint => vec3(&mut out, (rel - d * rel.dot(d)) * (1.0 / scale)),
            MateKind::TangentAxis => {
                vec3(&mut out, d.cross(h.ad));
                out.push(((rel - h.ad * along).length() - h.value.abs()) / scale);
            }
            MateKind::Path => {
                let Some(rail) = &h.rail else { continue };
                let (p, way, _) = on_rail(rail, h.value);
                vec3(&mut out, (o - p) * (1.0 / scale));
                if h.turns {
                    vec3(&mut out, d - way);
                }
            }
            MateKind::Cam => {
                let Some((track, at)) = &h.rail else { continue };
                let far = track.outside(at.inverse().point(o));
                out.push(far.map_or(0.0, |f| (f * at.s - h.value) / scale));
                if let (true, Some(n)) = (h.turns, track.round) {
                    vec3(&mut out, d.cross(at.dir(n)));
                }
            }
            MateKind::CamFlat => {
                let Some((track, at)) = &h.rail else { continue };
                let back = at.inverse();
                let n = back.dir(d);
                out.push((track.least(n) - back.point(o).dot(n)) * at.s / scale);
                // (the face stands square to the cam)
                out.push(track.round.map_or(0.0, |r| n.dot(r)));
            }
        }
    }
    out
}

/// The solution `x` of the square system `a x = b` (Gauss elimination with pivoting).
pub(crate) fn solve_dense(mut a: Vec<Vec<f64>>, mut b: Vec<f64>) -> Option<Vec<f64>> {
    let n = b.len();
    for col in 0..n {
        let pivot = (col..n).max_by(|&i, &j| a[i][col].abs().total_cmp(&a[j][col].abs()))?;
        if a[pivot][col].abs() < 1e-300 {
            return None;
        }
        a.swap(col, pivot);
        b.swap(col, pivot);
        for row in col + 1..n {
            let f = a[row][col] / a[col][col];
            if f == 0.0 {
                continue;
            }
            let (upper, lower) = a.split_at_mut(row);
            for (x, p) in lower[0][col..].iter_mut().zip(&upper[col][col..]) {
                *x -= f * p;
            }
            b[row] -= f * b[col];
        }
    }
    let mut x = vec![0.0; n];
    for row in (0..n).rev() {
        let s: f64 = (row + 1..n).map(|k| a[row][k] * x[k]).sum();
        x[row] = (b[row] - s) / a[row][row];
    }
    Some(x)
}

/// How far the mates of body `i` (and of those that move with it) are from holding (0 when
/// they all hold; directions as sines, distances over the body's size).
pub fn mates_error(bodies: &[Body], i: usize) -> f64 {
    let unit = unit_of(bodies, i);
    let i = unit[0];
    let rows = held(bodies, &unit);
    let w = bodies[i].world_xform();
    let feats: Vec<(Vec3, Vec3)> = rows
        .iter()
        .map(|h| (w.point(h.own.0), unit_or(w.dir(h.own.1))))
        .collect();
    let scale = feats
        .iter()
        .map(|(o, _)| (*o - bodies[i].offset()).length())
        .fold(1.0, f64::max);
    mate_errors(&rows, &feats, scale)
        .iter()
        .fold(0.0, |m, e| m.max(e.abs()))
}

/// The first of the bodies `unit`, which move as one, moved as little as it takes for all
/// their mates to hold (the anchors staying where they are): Newton steps on what the mates are off by, each the smallest motion
/// (a shift and a turn about the body's own origin) that takes it away. `None` when the
/// mates hold already. Mates that cannot all hold leave the body where they are off least.
fn settled(bodies: &[Body], unit: &[usize]) -> Option<Body> {
    let i = unit[0];
    let rows = held(bodies, unit);
    if rows.is_empty() {
        return None;
    }
    let mut body = bodies[i].clone();
    let feats_of = |b: &Body| -> Vec<(Vec3, Vec3)> {
        let w = b.world_xform();
        rows.iter()
            .map(|h| (w.point(h.own.0), unit_or(w.dir(h.own.1))))
            .collect()
    };
    let scale = feats_of(&body)
        .iter()
        .map(|(o, _)| (*o - body.offset()).length())
        .fold(1.0, f64::max);
    let worst = |e: &[f64]| e.iter().fold(0.0f64, |m, x| m.max(x.abs()));
    if worst(&mate_errors(&rows, &feats_of(&body), scale)) <= 1e-10 {
        return None;
    }
    // a face looking the wrong way round is turned over first: from there no small turn
    // brings it nearer
    for (k, h) in rows.iter().enumerate() {
        let want = match h.kind {
            MateKind::Face => h.ad * -1.0,
            MateKind::Flush => h.ad,
            _ => continue,
        };
        let (o, d) = feats_of(&body)[k];
        if d.dot(want) < 0.0 {
            let q = rotation_between(d, want);
            // the turn of `q`, as an axis and an angle
            let angle = ((q.r[0][0] + q.r[1][1] + q.r[2][2] - 1.0) * 0.5)
                .clamp(-1.0, 1.0)
                .acos();
            let axis = Vec3::new(
                q.r[2][1] - q.r[1][2],
                q.r[0][2] - q.r[2][0],
                q.r[1][0] - q.r[0][1],
            );
            let axis = if axis.length() > 1e-9 { axis } else { perp(d) };
            body = body.turned_about(o, axis, angle);
        }
        break;
    }
    for _ in 0..60 {
        let feats = feats_of(&body);
        let e0 = mate_errors(&rows, &feats, scale);
        if worst(&e0) <= 1e-12 {
            break;
        }
        let c = body.offset();
        // what each of the six motions (three shifts of `scale`, three turns about the
        // body's origin) does to what the mates are off by
        let h = 1e-6;
        let axes = [
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
        ];
        let mut jac = vec![[0.0f64; 6]; e0.len()];
        for k in 0..6 {
            let moved: Vec<(Vec3, Vec3)> = feats
                .iter()
                .map(|&(o, d)| {
                    if k < 3 {
                        (o + axes[k] * (h * scale), d)
                    } else {
                        let q = Xform::rotation_about(axes[k - 3], h);
                        (c + q.dir(o - c), q.dir(d))
                    }
                })
                .collect();
            let e = mate_errors(&rows, &moved, scale);
            for (row, (a, b)) in jac.iter_mut().zip(e.iter().zip(&e0)) {
                row[k] = (a - b) / h;
            }
        }
        // the smallest motion: x = Jᵀ (J Jᵀ + λ)⁻¹ (−e)
        let m = e0.len();
        let mut jjt = vec![vec![0.0; m]; m];
        for a in 0..m {
            for b in 0..m {
                jjt[a][b] = (0..6).map(|k| jac[a][k] * jac[b][k]).sum();
            }
        }
        let trace: f64 = (0..m).map(|a| jjt[a][a]).sum();
        let damp = 1e-9 * trace / m as f64 + 1e-15;
        for (a, row) in jjt.iter_mut().enumerate() {
            row[a] += damp;
        }
        let Some(y) = solve_dense(jjt, e0.iter().map(|x| -x).collect()) else {
            break;
        };
        let mut x = [0.0f64; 6];
        for (k, xk) in x.iter_mut().enumerate() {
            *xk = (0..m).map(|a| jac[a][k] * y[a]).sum();
        }
        // no step turns more than half a radian or shifts farther than twice the size
        let turn = Vec3::new(x[3], x[4], x[5]);
        let shift = Vec3::new(x[0], x[1], x[2]) * scale;
        let cut = (0.5 / turn.length().max(1e-300))
            .min(2.0 * scale / shift.length().max(1e-300))
            .min(1.0);
        let (turn, shift) = (turn * cut, shift * cut);
        if turn.length() > 0.0 {
            body = body.turned_about(c, turn, turn.length());
        }
        body.pos = [
            body.pos[0] + shift.x,
            body.pos[1] + shift.y,
            body.pos[2] + shift.z,
        ];
        if turn.length() + shift.length() / scale < 1e-14 {
            break;
        }
    }
    // (a body left where it was, within rounding, has not moved)
    let was = &bodies[i];
    let same = (0..3).all(|k| {
        (body.pos[k] - was.pos[k]).abs() <= 1e-9 * scale && (body.rot[k] - was.rot[k]).abs() <= 1e-9
    });
    (!same).then_some(body)
}

/// Body `i` put where its one mate `mate` (of a kind that [`MateKind::snaps`]) holds it;
/// `None` when it is there already or its anchor is gone.
fn snapped(bodies: &[Body], i: usize, mate: Mate) -> Option<Body> {
    let v = |a: [f64; 3]| Vec3::new(a[0], a[1], a[2]);
    {
        {
            let anchor = bodies.iter().find(|b| b.id == mate.to)?;
            let aw = anchor.world_xform();
            let (ao, ad) = (aw.point(v(mate.to_origin)), aw.dir(v(mate.to_dir)));
            let bw = bodies[i].world_xform();
            let (o, d) = (bw.point(v(mate.origin)), bw.dir(v(mate.dir)));
            let size = 1e-9 * (1.0 + ao.length() + o.length());
            let ad_unit = ad * (1.0 / ad.length().max(1e-300));
            let d_unit = d * (1.0 / d.length().max(1e-300));
            let target = match mate.kind {
                MateKind::Face | MateKind::Slider => ao + ad_unit * mate.held_gap(),
                MateKind::Revolute => ao + ad_unit * mate.along,
                _ => ao,
            };
            let off = if mate.kind == MateKind::Axis {
                mate.axis_offset(anchor)
            } else {
                Vec3::ZERO
            };
            // the turn a hinge holds is its value; a face mate's or slider's its twist
            let held_turn = match mate.kind {
                MateKind::Revolute => Some(mate.held_gap()),
                _ => mate.twist,
            };
            let twist_off = |own: &Body| match (mate.kind, held_turn) {
                (MateKind::Face | MateKind::Slider | MateKind::Revolute, Some(t)) => {
                    let diff = (t - mate.twist_of(own, anchor)).rem_euclid(360.0);
                    if diff > 180.0 {
                        diff - 360.0
                    } else {
                        diff
                    }
                }
                _ => 0.0,
            };
            let angle = d_unit.dot(ad_unit).clamp(-1.0, 1.0).acos().to_degrees();
            let fixed = match mate.kind {
                MateKind::Angle => (angle - mate.held_gap()).abs() <= 1e-7,
                MateKind::Face => {
                    (o - target).length() <= size
                        && (d_unit + ad_unit).length() <= 1e-9
                        && twist_off(&bodies[i]).abs() <= 1e-7
                }
                MateKind::Axis => {
                    let rel = o - ao;
                    let across = rel - ad_unit * rel.dot(ad_unit);
                    d_unit.cross(ad_unit).length() <= 1e-9 && (across - off).length() <= size
                }
                MateKind::Slider | MateKind::Revolute => {
                    d_unit.cross(ad_unit).length() <= 1e-9
                        && (o - target).length() <= size
                        && twist_off(&bodies[i]).abs() <= 1e-7
                }
                MateKind::Ball => (o - target).length() <= size,
                MateKind::Path => {
                    let rail = (mate.track.clone()?, aw);
                    let (p, way, up) = on_rail(&rail, mate.held_gap());
                    let p0 = unit_or(bw.dir(perp(v(mate.dir))));
                    (o - p).length() <= size
                        && mate.twist.is_none_or(|t| {
                            let off = way.dot(up.cross(p0)).atan2(up.dot(p0)).to_degrees() - t;
                            (d_unit - way).length() <= 1e-9
                                && (off - 360.0 * (off / 360.0).round()).abs() <= 1e-7
                        })
                }
                // (only the kinds that snap come here)
                _ => true,
            };
            if fixed {
                return None;
            }
            let moved_body = match mate.kind {
                MateKind::Face => {
                    let placed = bodies[i].mated_to(o, d, target, ad);
                    let turn = twist_off(&placed).to_radians();
                    if turn == 0.0 {
                        placed
                    } else {
                        placed.turned_about(target, ad, turn)
                    }
                }
                MateKind::Axis => bodies[i].aligned_axis(o, d, ao, ad, off),
                MateKind::Ball => {
                    let shift = target - o;
                    Body {
                        pos: [
                            bodies[i].pos[0] + shift.x,
                            bodies[i].pos[1] + shift.y,
                            bodies[i].pos[2] + shift.z,
                        ],
                        ..bodies[i].clone()
                    }
                }
                MateKind::Path => {
                    let rail = (mate.track.clone()?, aw);
                    let (p, way, up) = on_rail(&rail, mate.held_gap());
                    let mut b = bodies[i].clone();
                    if let Some(t) = mate.twist {
                        let c = d_unit.cross(way);
                        let axis = if c.length() > 1e-9 { c } else { perp(d_unit) };
                        let turn = c.length().atan2(d_unit.dot(way));
                        b = b.turned_about(o, axis, turn);
                        let p0 = unit_or(b.world_xform().dir(perp(v(mate.dir))));
                        let now = way.dot(up.cross(p0)).atan2(up.dot(p0));
                        b = b.turned_about(o, way, t.to_radians() - now);
                    }
                    let shift = p - b.world_xform().point(v(mate.origin));
                    b.pos = [b.pos[0] + shift.x, b.pos[1] + shift.y, b.pos[2] + shift.z];
                    b
                }
                MateKind::Slider | MateKind::Revolute => {
                    // onto the axis, along it to its place, then turned as held
                    let on = bodies[i].aligned_axis(o, d, ao, ad, Vec3::ZERO);
                    let shift = target - on.world_xform().point(v(mate.origin));
                    let slid = Body {
                        pos: [
                            on.pos[0] + shift.x,
                            on.pos[1] + shift.y,
                            on.pos[2] + shift.z,
                        ],
                        ..on
                    };
                    let turn = twist_off(&slid).to_radians();
                    if turn == 0.0 {
                        slid
                    } else {
                        slid.turned_about(target, ad, turn)
                    }
                }
                MateKind::Angle => {
                    let cross = d_unit.cross(ad_unit);
                    let axis = if cross.length() > 1e-9 {
                        cross
                    } else {
                        perp(d_unit)
                    };
                    bodies[i].turned_about(o, axis, (angle - mate.held_gap()).to_radians())
                }
                // (only the kinds that snap come here)
                _ => return None,
            };
            Some(Body {
                mates: vec![mate],
                ..moved_body
            })
        }
    }
}

/// Bodies grouped by the assembly path in their names ("assembly/sub-assembly/part", as STEP
/// assemblies are imported): one group per path prefix, in the order the bodies come.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct AssemblyGroup {
    pub name: String,
    /// The group's full path ("" at the top).
    pub path: String,
    pub groups: Vec<AssemblyGroup>,
    /// Indices of the bodies directly in this group.
    pub bodies: Vec<usize>,
}

impl AssemblyGroup {
    pub fn of<'a>(names: impl IntoIterator<Item = &'a str>) -> AssemblyGroup {
        let mut top = AssemblyGroup::default();
        for (i, name) in names.into_iter().enumerate() {
            let segs: Vec<&str> = name.split('/').filter(|s| !s.trim().is_empty()).collect();
            let mut node = &mut top;
            for seg in segs.iter().take(segs.len().saturating_sub(1)) {
                let k = match node.groups.iter().position(|g| g.name == *seg) {
                    Some(k) => k,
                    None => {
                        let path = if node.path.is_empty() {
                            seg.to_string()
                        } else {
                            format!("{}/{seg}", node.path)
                        };
                        node.groups.push(AssemblyGroup {
                            name: seg.to_string(),
                            path,
                            ..Default::default()
                        });
                        node.groups.len() - 1
                    }
                };
                node = &mut node.groups[k];
            }
            node.bodies.push(i);
        }
        top
    }

    /// The bodies of the group and of all groups inside it.
    pub fn members(&self) -> Vec<usize> {
        let mut out = self.bodies.clone();
        for g in &self.groups {
            out.extend(g.members());
        }
        out
    }
}

/// A body's name without the assembly path before it.
pub fn leaf_name(name: &str) -> &str {
    name.trim_end_matches('/')
        .rsplit('/')
        .next()
        .filter(|s| !s.is_empty())
        .unwrap_or(name)
}

/// One line of the bill of materials: identical bodies (same name apart from copy suffixes,
/// same density, mass and fields) counted together.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct BomLine {
    pub name: String,
    pub card: Card,
    /// The bodies counted, or the definition of the components that are.
    pub bodies: Vec<u64>,
    pub def: Option<u64>,
    pub qty: usize,
    pub density: f64,
    /// Mass of one piece, if its volume is known.
    pub unit_mass: Option<f64>,
}

impl BomLine {
    pub fn total_mass(&self) -> Option<f64> {
        self.unit_mass.map(|m| m * self.qty as f64)
    }
}

/// The bill of materials of the visible bodies; `mass_of` gives a body's mass.
pub fn bom_lines(bodies: &[Body], mass_of: impl Fn(&Body) -> Option<f64>) -> Vec<BomLine> {
    bom_groups(bodies, mass_of).0
}

/// The bill of materials of the visible bodies and the line each body is counted on (none for
/// a hidden body).
pub fn bom_groups(
    bodies: &[Body],
    mass_of: impl Fn(&Body) -> Option<f64>,
) -> (Vec<BomLine>, Vec<Option<usize>>) {
    let mut lines: Vec<BomLine> = Vec::new();
    let mut of = vec![None; bodies.len()];
    // (the bodies of parts met, by their places there, whether as the part has them, and their
    // lines)
    let mut parts: Vec<(u64, u32, bool, usize)> = Vec::new();
    for (bi, b) in bodies.iter().enumerate() {
        if !b.visible {
            continue;
        }
        let mut name = b.name.trim();
        while let Some(n) = name.strip_suffix(" copy") {
            name = n.trim_end();
        }
        // (a standard part numbered so that its name is its own: "ISO 4032 M8-3")
        let standard = match &b.geom {
            Geometry::Fastener(f) => f.name(),
            Geometry::Element(e) => e.name(),
            _ => String::new(),
        };
        let number = |s: &str| {
            let n = s.strip_prefix(['-', ' ']);
            s.is_empty() || n.is_some_and(|n| n.chars().all(|c| c.is_ascii_digit()))
        };
        if !standard.is_empty() && name.strip_prefix(standard.as_str()).is_some_and(number) {
            name = &standard;
        }
        let mass = mass_of(b);
        let same = |l: &BomLine| {
            l.name == name
                && l.density == b.density
                && match (l.unit_mass, mass) {
                    (Some(a), Some(c)) => (a - c).abs() <= 1e-6 * a.abs().max(c.abs()),
                    (None, None) => true,
                    _ => false,
                }
                && l.card.agrees(&b.card)
        };
        // (a body of a component changed here only is counted with its part, as that is made)
        let of_part = b.member.map(|p| (p.part, p.slot, p.def == p.part));
        let with = |x: &(u64, u32, bool, usize)| of_part.is_some_and(|p| (p.0, p.1) == (x.0, x.1));
        let known = parts.iter().position(with);
        let line = (known.map(|k| parts[k].3)).or_else(|| lines.iter().position(same));
        if let (Some((_, _, true)), Some(k)) = (of_part, known) {
            if !parts[k].2 {
                lines[parts[k].3].unit_mass = mass;
                parts[k].2 = true;
            }
        }
        if let (Some(p), None) = (of_part, known) {
            parts.push((p.0, p.1, p.2, line.unwrap_or(lines.len())));
        }
        match line {
            Some(i) => {
                lines[i].qty += 1;
                lines[i].bodies.push(b.id);
                of[bi] = Some(i);
            }
            None => {
                of[bi] = Some(lines.len());
                lines.push(BomLine {
                    name: name.to_string(),
                    card: b.card.clone(),
                    bodies: vec![b.id],
                    def: None,
                    qty: 1,
                    density: b.density,
                    unit_mass: mass,
                });
            }
        }
    }
    (lines, of)
}

/// The bill of materials by components, each line with how deep it lies: the components of
/// one definition on one line, what one of them holds under it, then the bodies of none.
pub fn bom_tree(
    m: &crate::assembly::Model,
    mass_of: impl Fn(&Body) -> Option<f64>,
) -> Vec<(usize, BomLine)> {
    let a = &m.assembly;
    let mut kids: HashMap<Option<u64>, Vec<&crate::assembly::Comp>> = HashMap::new();
    for c in &a.comps {
        kids.entry(c.parent).or_default().push(c);
    }
    let mut own: HashMap<Option<u64>, Vec<Body>> = HashMap::new();
    for b in m.iter().filter(|b| b.visible) {
        own.entry(b.member.map(|p| p.comp))
            .or_default()
            .push(b.clone());
    }
    type Kids<'a> = HashMap<Option<u64>, Vec<&'a crate::assembly::Comp>>;
    fn level(
        at: Option<u64>,
        depth: usize,
        (a, kids, own): (
            &crate::assembly::Assembly,
            &Kids,
            &HashMap<Option<u64>, Vec<Body>>,
        ),
        mass_of: &dyn Fn(&Body) -> Option<f64>,
    ) -> Vec<(usize, BomLine)> {
        let all = (a, kids, own);
        let mut out: Vec<(usize, BomLine)> = Vec::new();
        let mut seen: Vec<(u64, usize)> = Vec::new();
        for c in kids.get(&at).into_iter().flatten() {
            // (one with a hole of its own is of the same part, which is told as it is made)
            let part = a.part_of(c.def);
            if let Some((_, line)) = seen.iter().find(|(d, _)| *d == part) {
                out[*line].1.qty += 1;
                continue;
            }
            let mut inside = level(Some(c.id), depth + 1, all, mass_of);
            if c.def != part {
                let beside = kids.get(&at).into_iter().flatten();
                let plain = beside.filter(|k| k.def == part);
                let mut plain = plain.map(|k| level(Some(k.id), depth + 1, all, mass_of));
                inside = plain.find(|l| !l.is_empty()).unwrap_or(inside);
            }
            if inside.is_empty() {
                // (hidden)
                continue;
            }
            let direct = inside.iter().filter(|(d, _)| *d == depth + 1);
            let mass: Option<f64> = direct.map(|(_, l)| l.total_mass()).sum();
            seen.push((part, out.len()));
            let name = a.def(part).map_or(String::new(), |d| d.name.clone());
            let of_one = inside.first().map_or(1.0, |(_, l)| l.density);
            let one = inside.iter().all(|(_, l)| l.density == of_one);
            out.push((
                depth,
                BomLine {
                    name,
                    // (what holds one thing alone stands for that)
                    card: match inside.as_slice() {
                        [(_, only)] => a.card(c.def).over(&only.card),
                        _ => a.card(c.def),
                    },
                    bodies: Vec::new(),
                    def: Some(c.def),
                    qty: 1,
                    density: if one { of_one } else { f64::NAN },
                    unit_mass: mass,
                },
            ));
            // (a part of one body is that body)
            if inside.len() > 1 || inside[0].1.qty > 1 {
                out.extend(inside);
            }
        }
        let bodies = own.get(&at).map_or(&[][..], |v| v);
        let lines = bom_lines(bodies, mass_of);
        out.extend(lines.into_iter().map(|l| (depth, l)));
        out
    }
    level(None, 0, (a, &kids, &own), &mass_of)
}

/// [`bom_tree`] as CSV text: the first column is the level, from 1.
pub fn bom_tree_csv(lines: &[(usize, BomLine)], material: impl Fn(f64) -> String) -> String {
    let flat: Vec<BomLine> = lines.iter().map(|(_, l)| l.clone()).collect();
    let text = bom_csv(&flat, |d| {
        if d.is_nan() {
            String::new()
        } else {
            material(d)
        }
    });
    let levels = std::iter::once("Level".to_string());
    let levels = levels.chain(lines.iter().map(|(d, _)| (d + 1).to_string()));
    let rows = text.lines().zip(levels);
    rows.map(|(row, level)| format!("{level},{row}\n"))
        .collect()
}

/// The bill of materials as CSV text (`material` names a density).
pub fn bom_csv(lines: &[BomLine], material: impl Fn(f64) -> String) -> String {
    let quote = |t: &str| {
        if t.contains([',', '"', '\n']) {
            format!("\"{}\"", t.replace('"', "\"\""))
        } else {
            t.to_string()
        }
    };
    // the fields something is written in: the number before the name, the description after it,
    // the user's own at the end
    use crate::card::{DESCRIPTION, NUMBER};
    let fields = crate::card::fields(lines.iter().map(|l| &l.card));
    let has = |name: &str| fields.iter().any(|f| f == name);
    let own = |f: &&String| *f != NUMBER && *f != DESCRIPTION;
    let row = |item: &str, number: &str, name: &str, description: &str, rest: [String; 4]| {
        let mut cells = vec![item.to_string()];
        cells.extend(has(NUMBER).then(|| number.to_string()));
        cells.push(name.to_string());
        cells.extend(has(DESCRIPTION).then(|| description.to_string()));
        cells.extend(rest);
        cells
    };
    let words = ["Qty", "Material", "Unit mass", "Total mass"].map(String::from);
    let mut head = row("Item", NUMBER, "Name", DESCRIPTION, words);
    head.extend(fields.iter().filter(own).cloned());
    let mut rows = vec![head];
    for (i, l) in lines.iter().enumerate() {
        let num = |m: Option<f64>| m.map_or(String::new(), |m| format!("{m:.6}"));
        let rest = [
            l.qty.to_string(),
            material(l.density),
            num(l.unit_mass),
            num(l.total_mass()),
        ];
        let item = (i + 1).to_string();
        let mut cells = row(&item, &l.card.number, &l.name, &l.card.description, rest);
        cells.extend(fields.iter().filter(own).map(|f| l.card.get(f).to_string()));
        rows.push(cells);
    }
    let line = |cells: Vec<String>| {
        let cells: Vec<String> = cells.iter().map(|c| quote(c)).collect();
        cells.join(",") + "\n"
    };
    rows.into_iter().map(line).collect()
}

/// Why the mate of body `id` cannot hold, if it cannot: the anchor is gone, or the mates
/// still move bodies after a full solve (they pull against each other).
pub fn mate_problem(bodies: &[Body], id: u64) -> Option<&'static str> {
    let i = bodies.iter().position(|b| b.id == id)?;
    if bodies[i].mates.is_empty() {
        return None;
    }
    if bodies[i]
        .mates
        .iter()
        .any(|m| !bodies.iter().any(|b| b.id == m.to))
    {
        return Some("anchor body is gone");
    }
    let mut trial = bodies.to_vec();
    solve_mates(&mut trial);
    if solve_mates(&mut trial) {
        return Some("mates conflict: they keep moving the bodies");
    }
    (mates_error(&trial, i) > 1e-7).then_some("mates conflict: they cannot all hold")
}

/// The smallest rotation (about the origin) that turns the direction `a` onto `b`.
pub fn rotation_between(a: Vec3, b: Vec3) -> Xform {
    let u = a * (1.0 / a.length().max(1e-300));
    let v = b * (1.0 / b.length().max(1e-300));
    let c = u.dot(v);
    if c > 1.0 - 1e-12 {
        Xform::IDENTITY
    } else if c < -1.0 + 1e-12 {
        // turned half way round about any axis across the direction
        let across = if u.x.abs() < 0.9 {
            Vec3::new(1.0, 0.0, 0.0)
        } else {
            Vec3::new(0.0, 1.0, 0.0)
        };
        let axis = u.cross(across);
        Xform::rotation_about(axis * (1.0 / axis.length()), std::f64::consts::PI)
    } else {
        let k = u.cross(v);
        Xform::rotation_about(k * (1.0 / k.length()), k.length().atan2(c))
    }
}

/// Inverse of [`Body::rot_matrix`] (angles in degrees, `|y| < 90°`).
pub fn euler_from_matrix(m: &[[f64; 3]; 3]) -> [f64; 3] {
    let flat = m[0][0].hypot(m[1][0]);
    let y = (-m[2][0]).atan2(flat);
    // at y = ±90° the x and z turns act about the same axis: only their sum / difference is
    // defined, so all of it goes into x
    let z = if flat < 1e-12 {
        0.0
    } else {
        m[1][0].atan2(m[0][0])
    };
    // what is left once z is taken back is the turn about x: near ±90° this makes up for what
    // rounding does to z
    let (s, c) = z.sin_cos();
    let x = (s * m[0][2] - c * m[1][2]).atan2(c * m[1][1] - s * m[0][1]);
    [x.to_degrees(), y.to_degrees(), z.to_degrees()]
}

/// The rotation matrix of Euler angles in degrees (Rz · Ry · Rx).
pub fn rotation(rot: [f64; 3]) -> [[f64; 3]; 3] {
    let [(sx, cx), (sy, cy), (sz, cz)] = rot.map(|d| d.to_radians().sin_cos());
    [
        [cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx],
        [sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx],
        [-sy, cy * sx, cy * cx],
    ]
}

/// The density of a body no material was chosen for (none weighs a kilogram per cubic
/// centimetre).
pub const NO_MATERIAL: f64 = 1.0;

#[derive(Clone, Debug)]
pub struct Body {
    pub id: u64,
    pub name: String,
    pub geom: Geometry,
    /// Placement from the source file (assembly instance transform).
    pub xf: Xform,
    /// User rotation (Euler angles in degrees, about X then Y then Z), applied after `xf`.
    pub rot: [f64; 3],
    /// User translation, applied after the rotation.
    pub pos: [f64; 3],
    pub color: [f32; 3],
    /// Material density (mass per model unit cubed) for mass and inertia.
    pub density: f64,
    /// Standing mates: the body follows the faces and axes it was mated to.
    pub mates: Vec<Mate>,
    /// PMI given to its faces.
    pub callouts: Vec<crate::callout::Callout>,
    /// What it and its faces look like beyond its colour.
    pub looks: Arc<crate::look::Looks>,
    /// Its number, description and other fields.
    pub card: Card,
    pub visible: bool,
    /// Bumped whenever `geom` changes so cached meshes are rebuilt.
    pub rev: u64,
    /// The features rolled back: taken off the top of `geom` in order, to be put on again.
    /// What is done to the body meanwhile goes under them.
    pub tail: Tail,
    /// Hidden because a boolean took it in: the tree folds it away.
    pub used: bool,
    /// The component it belongs to (see `crate::assembly`).
    pub member: Option<crate::assembly::Member>,
}

/// The features of a body that are rolled back (see [`roll_to`]), oldest first.
#[derive(Clone, Default)]
pub struct Tail {
    rolled: Vec<Step>,
}

impl std::fmt::Debug for Tail {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "Tail({} features)", self.rolled.len())
    }
}

impl Tail {
    /// The features rolled back.
    pub fn len(&self) -> usize {
        self.rolled.len()
    }

    pub fn is_empty(&self) -> bool {
        self.rolled.is_empty()
    }
}

/// The body's whole geometry: what is built now with the features rolled back put on again,
/// and those a configuration leaves out put back.
pub fn whole_geometry(b: &Body) -> Geometry {
    let all = unrolled(b);
    let all = all.as_ref().unwrap_or(&b.geom);
    crate::steps::leave_out(all, &[]).unwrap_or_else(|| all.clone())
}

/// The body's geometry with the features rolled back put on again, when there are any.
fn unrolled(b: &Body) -> Option<Geometry> {
    if b.tail.is_empty() {
        return None;
    }
    let (base, mut steps) = unchain(&b.geom);
    steps.extend(b.tail.rolled.iter().cloned());
    Some(rechain(base, &steps))
}

/// The features a configuration leaves out of the body are gone for good: for a body that goes
/// where the configuration does not. (They keep their places, by which faces are named.)
pub fn forget_suppressed(b: &mut Body) {
    if let Some(g) = crate::steps::sealed(&b.geom) {
        b.geom = g;
    }
}

/// Leaves the features at the places `skip` of the body's whole history (the base solid, 0,
/// always stays) out of the body, after putting back those left out before; features rolled
/// back come forward. Returns whether anything changed.
pub fn suppress(b: &mut Body, skip: &[usize]) -> bool {
    let all = unrolled(b);
    let now = crate::steps::leave_out(all.as_ref().unwrap_or(&b.geom), skip).or(all);
    let Some(now) = now else {
        return false;
    };
    b.geom = now;
    b.tail = Tail::default();
    true
}

/// What each feature of the body's whole history says, oldest first, and how many of them
/// are in force (the rest are rolled back).
pub fn feature_tree(b: &Body) -> (Vec<String>, usize) {
    let active = history(&b.geom).len();
    let all = unrolled(b);
    (history(all.as_ref().unwrap_or(&b.geom)), active)
}

/// Roll the body back or forward so that its first `keep` history entries are in force (the
/// base solid is the first; at least it stays): the features after them are set aside, in
/// order, and those set aside before come back. Returns whether anything changed.
pub fn roll_to(b: &mut Body, keep: usize) -> bool {
    let (base, mut steps) = unchain(&b.geom);
    let active = steps.len();
    steps.extend(b.tail.rolled.iter().cloned());
    let keep = keep.clamp(1, steps.len() + 1) - 1;
    if keep == active {
        return false;
    }
    let tail = steps.split_off(keep);
    b.geom = rechain(base, &steps);
    b.tail.rolled = tail;
    true
}

/// How the bodies hang on one another: (the body, the body it needs, why).
pub fn dependencies(bodies: &[Body]) -> Vec<(u64, u64, &'static str)> {
    let mut out = Vec::new();
    // (the ids in a set: a search of the bodies for each mate is slow among thousands)
    let ids: std::collections::HashSet<u64> = bodies.iter().map(|b| b.id).collect();
    for b in bodies {
        for m in &b.mates {
            if ids.contains(&m.to) && !out.contains(&(b.id, m.to, "mate")) {
                out.push((b.id, m.to, "mate"));
            }
        }
        for to in crate::derived::followed(&b.geom) {
            if ids.contains(&to) && to != b.id {
                out.push((b.id, to, "link"));
            }
        }
    }
    out
}

impl Body {
    /// The component it moves with.
    pub fn unit(&self) -> Option<u64> {
        self.member?.unit
    }

    pub fn has_mates(&self) -> bool {
        !self.mates.is_empty()
    }

    /// Add a mate: it takes the place of one that holds the same to the same body.
    pub fn add_mate(&mut self, mate: Mate) {
        self.mates.retain(|m| !mate.instead_of(m));
        self.mates.push(mate);
    }

    pub fn offset(&self) -> Vec3 {
        Vec3::new(self.pos[0], self.pos[1], self.pos[2])
    }

    /// Rotation matrix of the user rotation (Rz · Ry · Rx).
    pub fn rot_matrix(&self) -> [[f64; 3]; 3] {
        rotation(self.rot)
    }

    /// A copy rotated by `angle_deg` about the world axis through the origin (`axis` need not be unit).
    pub fn rotated_about(&self, axis: [f64; 3], angle_deg: f64) -> Body {
        let l = (axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2])
            .sqrt()
            .max(1e-12);
        let q = Xform::rotation_about(
            Vec3::new(axis[0] / l, axis[1] / l, axis[2] / l),
            angle_deg.to_radians(),
        );
        let r = self.rot_matrix();
        let mut m = [[0.0; 3]; 3];
        for (i, row) in m.iter_mut().enumerate() {
            for (j, v) in row.iter_mut().enumerate() {
                *v = (0..3).map(|k| q.r[i][k] * r[k][j]).sum();
            }
        }
        let p = q.point(self.offset());
        Body {
            rot: euler_from_matrix(&m),
            pos: [p.x, p.y, p.z],
            mates: Vec::new(),
            ..self.clone()
        }
    }

    /// A copy moved so that its planar face (world `origin`, outward `normal`) lies on the
    /// plane through `to_origin` and faces the opposite way to `to_normal`: the two faces touch
    /// and the bodies sit on either side. Only the placement changes (the smallest turn that
    /// aligns the normals, then a move of the face origin onto `to_origin`).
    pub fn mated_to(&self, origin: Vec3, normal: Vec3, to_origin: Vec3, to_normal: Vec3) -> Body {
        let q = rotation_between(normal, -to_normal);
        let r = self.rot_matrix();
        let mut m = [[0.0; 3]; 3];
        for (i, row) in m.iter_mut().enumerate() {
            for (j, e) in row.iter_mut().enumerate() {
                *e = (0..3).map(|k| q.r[i][k] * r[k][j]).sum();
            }
        }
        // the face origin lands on `to_origin`: p -> q(p - origin) + to_origin
        let p = q.point(self.offset() - origin) - q.point(Vec3::ZERO) + to_origin;
        Body {
            rot: euler_from_matrix(&m),
            pos: [p.x, p.y, p.z],
            ..self.clone()
        }
    }

    /// A copy moved so that its axis (a world point and direction) lies on the target axis:
    /// turned the shorter way to be parallel, then shifted across the axis only (its position
    /// along the axis stays) to sit `offset` (perpendicular to the axis) away from it.
    pub fn aligned_axis(
        &self,
        point: Vec3,
        dir: Vec3,
        to_point: Vec3,
        to_dir: Vec3,
        offset: Vec3,
    ) -> Body {
        let to_dir = to_dir * (1.0 / to_dir.length().max(1e-300));
        let target = if dir.dot(to_dir) < 0.0 {
            -to_dir
        } else {
            to_dir
        };
        let q = rotation_between(dir, target);
        // the axis point stays at its height along the axis, moved onto the target line
        let on_line = to_point + to_dir * (point - to_point).dot(to_dir) + offset;
        let r = self.rot_matrix();
        let mut m = [[0.0; 3]; 3];
        for (i, row) in m.iter_mut().enumerate() {
            for (j, e) in row.iter_mut().enumerate() {
                *e = (0..3).map(|k| q.r[i][k] * r[k][j]).sum();
            }
        }
        let p = q.point(self.offset() - point) + on_line;
        Body {
            rot: euler_from_matrix(&m),
            pos: [p.x, p.y, p.z],
            ..self.clone()
        }
    }

    /// Full local → world transform.
    pub fn world_xform(&self) -> Xform {
        self.xf.then(&Xform {
            r: self.rot_matrix(),
            t: self.offset(),
            s: 1.0,
        })
    }
}

/// What a body measures (density 1, local coordinates).
#[derive(Clone, Copy, Debug)]
pub struct Measures {
    pub volume: f64,
    pub area: f64,
    /// Centre of mass.
    pub centroid: Option<Vec3>,
    /// Principal moments of inertia about the centre of mass, ascending.
    pub moments: Option<[f64; 3]>,
    /// Inertia tensor about the centre of mass in the body's axes.
    pub inertia: Option<[[f64; 3]; 3]>,
}

/// Tessellation and derived data for one geometry (in local coordinates). The volume, area,
/// centre and inertia here are those of the triangles: [`Built::measures`] has the solid's.
pub struct Built {
    pub mesh: Arc<TriMesh>,
    pub edges: Vec<[Vec3; 2]>,
    pub flat: bool,
    pub volume: f64,
    pub area: f64,
    pub bounds: (Vec3, Vec3),
    pub failed_faces: usize,
    /// B-Rep edges as polylines, in `Part::edges()` order (empty for meshes).
    pub edge_polys: Vec<Vec<Vec3>>,
    /// Centre of mass in local coordinates.
    pub centroid: Option<Vec3>,
    /// Principal moments of inertia about the centre of mass (density 1), ascending.
    pub moments: Option<[f64; 3]>,
    /// Inertia tensor about the centre of mass in the body's local axes (density 1).
    pub inertia: Option<[[f64; 3]; 3]>,
    /// The B-Rep this was tessellated from, with the source face of every triangle and the
    /// vertex range of every face (empty for meshes).
    pub part: Option<Arc<Part>>,
    pub tri_face: Vec<u32>,
    pub face_ranges: Vec<std::ops::Range<u32>>,
    /// Per-vertex display colours (STEP face styling), parallel to `mesh.vertices`.
    pub vertex_colors: Option<Vec<[f32; 3]>>,
    /// Why the body has no solid, when its construction chain failed.
    pub error: Option<String>,
    /// Why a body whose features have exact faces is there in triangles only.
    pub note: Option<String>,
    measured: std::sync::OnceLock<Measures>,
    measuring: std::sync::atomic::AtomicBool,
}

impl Built {
    /// Whether it is curves alone.
    pub fn is_wire(&self) -> bool {
        self.part.as_ref().is_some_and(|p| p.is_wire())
    }

    /// Whether nothing is there: neither surfaces nor curves.
    pub fn is_empty(&self) -> bool {
        self.mesh.triangles.is_empty() && !self.is_wire()
    }

    /// Volume, area, centre and inertia from the part's surfaces instead of the triangles
    /// (an open part has only its area); worked out at the first call.
    pub fn measures(&self) -> Measures {
        if let Some(m) = self.measured.get() {
            return *m;
        }
        // (worked out before it is put there, not while others wait for it: it is worked out on
        // all threads, and one that waits for the others' shares may take up a job that asks for
        // these very measures, and would wait for itself)
        let m = self.exact_measures();
        *self.measured.get_or_init(|| m)
    }

    fn exact_measures(&self) -> Measures {
        let mut out = self.rough_measures();
        let Some(part) = self.part.as_ref().filter(|_| self.failed_faces == 0) else {
            return out;
        };
        let m = nurbix_brep::mass_props(part, &self.mesh, &self.tri_face);
        // the triangles are within the display's fineness of the surfaces: anything
        // further off is a surface that could not be followed, and the triangles' word
        // stands
        let near = |got: f64, seen: f64| (got - seen).abs() <= 0.05 * seen.abs();
        if near(m.area, self.area) {
            out.area = m.area;
        }
        if !is_open(part) && near(m.volume.abs(), self.volume) {
            out.volume = m.volume.abs();
            out.centroid = m.centroid;
            out.moments = m.inertia.map(nurbix_mesh::mesh::principal);
            out.inertia = m.inertia;
        }
        out
    }

    /// The measures of the triangles, at hand at once.
    fn rough_measures(&self) -> Measures {
        Measures {
            volume: self.volume,
            area: self.area,
            centroid: self.centroid,
            moments: self.moments,
            inertia: self.inertia,
        }
    }

    /// [`Built::measures`] without waiting: what is known now and whether it is final. The
    /// first call sets a thread to work, which calls `done` when it has them.
    pub fn measures_soon(
        self: &Arc<Self>,
        done: impl FnOnce() + Send + 'static,
    ) -> (Measures, bool) {
        if let Some(m) = self.measured.get() {
            return (*m, true);
        }
        if !self
            .measuring
            .swap(true, std::sync::atomic::Ordering::Relaxed)
        {
            let built = self.clone();
            std::thread::spawn(move || {
                built.measures();
                done();
            });
        }
        (self.rough_measures(), false)
    }

    /// A body with nothing to show.
    pub fn empty() -> Built {
        Built {
            mesh: Arc::new(TriMesh::default()),
            edges: Vec::new(),
            flat: false,
            volume: 0.0,
            area: 0.0,
            bounds: (Vec3::ZERO, Vec3::ZERO),
            failed_faces: 0,
            edge_polys: Vec::new(),
            centroid: None,
            moments: None,
            inertia: None,
            part: None,
            tri_face: Vec::new(),
            face_ranges: Vec::new(),
            vertex_colors: None,
            error: None,
            note: None,
            measured: Default::default(),
            measuring: Default::default(),
        }
    }
}

/// Why the boolean of `a` and `b` has no exact faces: `None` where one of the two has none
/// itself (a mesh), or it is made.
fn boolean_failure(
    a: &Arc<Operand>,
    b: &Arc<Operand>,
    op: nurbix_mesh::csg::BoolOp,
) -> Option<String> {
    let a = evaluated(a)?.transformed(&a.xf);
    let b = tool_part(b, op, &b.xf, &a).ok()?;
    let e = nurbix_brep::boolean(&a, &b, op).err()?;
    Some(format!("boolean failed: {e}"))
}

/// Why `geom` yields no solid, for the failing link of a fillet / boolean / sketch chain.
pub fn explain_failure(geom: &Geometry) -> String {
    match geom {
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
        } => match evaluated(base) {
            None => format!("previous feature failed: {}", explain_failure(&base.geom)),
            Some(part) => {
                let part = part.transformed(&base.xf);
                let edges: Vec<_> = std::iter::once(edge).chain(more).copied().collect();
                let how = Rounding {
                    size: *size,
                    size_end: *size_end,
                    chamfer: *chamfer,
                    bevel: *bevel,
                    smooth: *smooth,
                    chain: *chain,
                };
                let outcome = round_edges(&part, &edges, how);
                match outcome {
                    Err(e) => format!("fillet failed: {e}"),
                    Ok(_) => "fillet failed".to_string(),
                }
            }
        },
        Geometry::FaceEdit { base, edit } => match evaluated(base) {
            None => format!("previous feature failed: {}", explain_failure(&base.geom)),
            Some(part) => match edit.apply(&part.transformed(&base.xf)) {
                Err(e) => format!("{} failed: {e}", edit.label().to_lowercase()),
                Ok(_) => "face edit failed".to_string(),
            },
        },
        Geometry::Shell {
            base, thickness, ..
        } => match evaluated(base) {
            None => format!("previous feature failed: {}", explain_failure(&base.geom)),
            Some(part) => match nurbix_brep::shell_body(&part.transformed(&base.xf), *thickness, &[]) {
                Err(e) => format!("shell failed: {e}"),
                Ok(_) => "shell failed: an open face is no longer found".to_string(),
            },
        },
        Geometry::FilletCorner { base, .. } => match evaluated(base) {
            None => format!("previous feature failed: {}", explain_failure(&base.geom)),
            Some(_) => {
                "corner blend failed: the corner is gone or not a convex corner of three planar faces"
                    .to_string()
            }
        },
        Geometry::Linked {
            from,
            make: crate::derived::Make::Lattice(how),
        } => match how.made(from) {
            Err(e) => format!("lattice failed: {e}"),
            Ok(_) => crate::infill::NO_FACES.to_string(),
        },
        Geometry::Linked { from, make } => match make.part(from) {
            Err(e) => format!("{} failed: {e}", make.label().to_lowercase()),
            Ok(_) => "no solid".to_string(),
        },
        Geometry::Boolean { a, b, op } if made_on_body(&b.geom, *op) => match evaluated(a) {
            None => format!("previous feature failed: {}", explain_failure(&a.geom)),
            Some(part) => match made_with(b, *op, a, &part) {
                Err(e) => {
                    let rib = crate::sketch::SketchOp::Rib { thickness: 0.0 };
                    let rib = matches!(&b.geom, Geometry::Sketch { op, .. }
                        if std::mem::discriminant(op) == std::mem::discriminant(&rib));
                    format!("{} failed: {e}", if rib { "rib" } else { "sketch" })
                }
                Ok(_) => boolean_failure(a, b, *op).unwrap_or_else(|| {
                    "boolean failed (the operands may only touch or coincide)".to_string()
                }),
            },
        },
        Geometry::Boolean { a, b, op } => {
            if evaluated(a).is_none() {
                format!("first operand failed: {}", explain_failure(&a.geom))
            } else if evaluated(b).is_none() {
                format!("second operand failed: {}", explain_failure(&b.geom))
            } else {
                boolean_failure(a, b, *op).unwrap_or_else(|| {
                    "boolean failed (the operands may only touch or coincide)".to_string()
                })
            }
        }
        Geometry::Sketch { data, .. } if crate::sketch::profiles(&data.sk).0.len() > 1 => {
            "the sketch does not produce a solid of every region: change its values or the outlines"
                .to_string()
        }
        Geometry::Sketch { .. } => "the sketch does not produce a solid".to_string(),
        Geometry::Element(e) => e.part().err().unwrap_or_else(|| "no solid".to_string()),
        Geometry::Freeform { cage, .. } => nurbix_brep::subd::body(cage, "")
            .err()
            .unwrap_or_else(|| "no solid".to_string()),
        _ => "no solid".to_string(),
    }
}

pub fn build(geom: &Geometry) -> Built {
    let part = geom.part();
    if let (Geometry::Boolean { a, b, op }, None) = (geom, &part) {
        // (a tool made on the body: as it is made there)
        let mut b = b.clone();
        if made_on_body(&b.geom, *op) {
            let onto = evaluated(a).map(|p| p.transformed(&a.xf));
            let tool = match &onto {
                Some(onto) => tool_part(&b, *op, &b.xf, onto).ok(),
                None => evaluated(&b).map(|p| p.transformed(&b.xf)),
            };
            let Some(tool) = tool else {
                let mut b = Built::empty();
                b.error = Some(explain_failure(geom));
                return b;
            };
            b = Arc::new(Operand {
                geom: Geometry::Brep(Arc::new(tool)),
                xf: Xform::IDENTITY,
            });
        }
        // (triangles have no faces to part)
        if *op == nurbix_mesh::csg::BoolOp::Imprint {
            let why = boolean_failure(a, &b, *op);
            let mut b = Built::empty();
            b.error = Some(why.unwrap_or_else(|| {
                "a mesh has no faces to split: make it a solid first (Mesh to solid)".into()
            }));
            return b;
        }
        let mesh = nurbix_mesh::csg::boolean(&a.world_mesh(), &b.world_mesh(), *op);
        let diag = mesh
            .bounds()
            .map_or(1.0, |(lo, hi)| (hi - lo).length())
            .max(1e-9);
        let edges = mesh.crease_edges(30.0, diag * 1e-7);
        let mut built = finish(mesh, edges, false, 0);
        // (two solids with exact faces: the triangles stand in, and that is told)
        let why = boolean_failure(a, &b, *op);
        match built.mesh.triangles.is_empty() {
            true => built.error = why,
            false => built.note = why.map(|e| format!("made of triangles only: {e}")),
        }
        return built;
    }
    let (mesh, edges, flat, failed) = match part {
        Some(part) => {
            let params = TessParams::for_part(&part);
            let (mesh, tags, rep) = nurbix_brep::tessellate_part_healed(&part, &params);
            let mut edges = Vec::new();
            let mut edge_polys = Vec::new();
            // seams (an edge used twice by one face, e.g. a cylinder's cut line) are not model
            // edges: keep them pickable but do not draw them
            let mut faces_using: std::collections::HashMap<*const nurbix_brep::Edge, Vec<usize>> =
                Default::default();
            // (nor are those between two splines that go on into each other as one surface)
            let mut smooth = 0;
            for (fi, f) in part.faces.iter().enumerate() {
                for l in &f.loops {
                    for ce in &l.coedges {
                        faces_using
                            .entry(Arc::as_ptr(&ce.edge))
                            .or_default()
                            .push(fi);
                    }
                }
            }
            for e in part.edges() {
                let poly = e.polyline(params.deflection);
                let uses = faces_using
                    .get(&Arc::as_ptr(&e))
                    .map_or(&[][..], |v| &v[..]);
                let seam = uses.len() == 2 && uses[0] == uses[1];
                if !seam && !(smooth < 3000 && flows(&part, uses, &e, &mut smooth)) {
                    edges.extend(poly.windows(2).map(|w| [w[0], w[1]]));
                }
                edge_polys.push(poly);
            }
            // STEP face styling: per-vertex colours when any face carries its own
            let colors = (part.face_colors.iter().any(Option::is_some)).then(|| {
                let base = part.color.unwrap_or([f32::NAN; 3]);
                let mut c = vec![base; mesh.vertices.len()];
                for (range, col) in rep.face_vertices.iter().zip(&part.face_colors) {
                    if let Some(col) = col {
                        c[range.start as usize..range.end as usize].fill(*col);
                    }
                }
                c
            });
            let mut built = finish_colored(mesh, edges, false, rep.failed_faces, colors);
            // (the part's own box: a round's triangles end short of it; curves have none)
            if let Some((lo, hi)) = part.bounds() {
                built.bounds = match part.is_wire() {
                    true => (lo, hi),
                    false => boxes_joined(built.bounds, (lo, hi)),
                };
            }
            built.edge_polys = edge_polys;
            built.tri_face = tags;
            built.face_ranges = rep.face_vertices;
            built.part = Some(part);
            return built;
        }
        None => {
            if let Geometry::Freeform { cage, rough: true } = geom {
                if let Ok(m) = cage.quick(8000) {
                    return finish(m, Vec::new(), false, 0);
                }
            }
            if let Geometry::Linked {
                from,
                make: crate::derived::Make::Lattice(how),
            } = geom
            {
                if let Ok(f) = how.made(from) {
                    return finish(f.mesh.clone(), f.edges.clone(), false, 0);
                }
            }
            let Geometry::Mesh(m) = geom else {
                // an empty or invalid sketch has no solid yet
                let mut b = Built::empty();
                b.error = Some(explain_failure(geom));
                return b;
            };
            let diag = m
                .bounds()
                .map_or(1.0, |(lo, hi)| (hi - lo).length())
                .max(1e-9);
            ((**m).clone(), m.feature_edges(30.0, diag * 1e-7), true, 0)
        }
    };
    finish(mesh, edges, flat, failed)
}

/// Whether an edge only parts one smooth surface in two spline faces; `looked` counts those
/// looked at.
fn flows(part: &Part, uses: &[usize], e: &nurbix_brep::Edge, looked: &mut usize) -> bool {
    let [f, g] = uses else {
        return false;
    };
    let two = [&part.faces[*f], &part.faces[*g]];
    let splines = |f: &nurbix_brep::Face| matches!(f.surface, nurbix_brep::Surface::Nurbs(_));
    if !two.iter().all(|f| splines(f)) {
        return false;
    }
    *looked += 1;
    nurbix_brep::continuity::runs_on(two[0], two[1], e)
}

fn finish(mesh: TriMesh, edges: Vec<[Vec3; 2]>, flat: bool, failed: usize) -> Built {
    finish_colored(mesh, edges, flat, failed, None)
}

fn finish_colored(
    mesh: TriMesh,
    edges: Vec<[Vec3; 2]>,
    flat: bool,
    failed: usize,
    vertex_colors: Option<Vec<[f32; 3]>>,
) -> Built {
    let bounds = mesh.bounds().unwrap_or((Vec3::ZERO, Vec3::ZERO));
    Built {
        volume: mesh.signed_volume().abs(),
        area: mesh.surface_area(),
        bounds,
        edges,
        flat,
        failed_faces: failed,
        edge_polys: Vec::new(),
        centroid: mesh.centroid(),
        moments: mesh.principal_moments(),
        inertia: mesh.inertia_tensor(),
        part: None,
        tri_face: Vec::new(),
        face_ranges: Vec::new(),
        vertex_colors,
        error: None,
        note: None,
        measured: Default::default(),
        measuring: Default::default(),
        mesh: Arc::new(mesh),
    }
}

/// Per-body tessellations, shared between bodies that reference the same `Part`.
#[derive(Clone, Default)]
pub struct BuiltCache {
    bodies: HashMap<u64, (u64, Arc<Built>)>,
    parts: HashMap<usize, (Arc<Part>, Arc<Built>)>,
}

impl BuiltCache {
    pub fn get(&self, id: u64) -> Option<&Arc<Built>> {
        self.bodies.get(&id).map(|(_, b)| b)
    }

    /// What is built of `b` as it is now.
    pub fn current(&self, b: &Body) -> Option<&Arc<Built>> {
        self.bodies
            .get(&b.id)
            .filter(|(rev, _)| *rev == b.rev)
            .map(|(_, built)| built)
    }

    /// Body `id` at `rev` has the shape of `of` (a copy of it): what is built of `of` serves
    /// both.
    pub fn same_shape(&mut self, of: &Body, id: u64, rev: u64) {
        if let Some(built) = self.current(of).cloned() {
            self.bodies.insert(id, (rev, built));
        }
    }

    /// Whether all of `bodies` are built as they are.
    pub fn holds(&self, bodies: &[Body]) -> bool {
        bodies.iter().all(|b| self.current(b).is_some())
    }
}

/// A body whose tessellation is missing or out of date.
pub struct BuildJob {
    pub id: u64,
    pub rev: u64,
    pub geom: Geometry,
    /// The place in a component's definition it has its shape from.
    place: Option<(u64, u32)>,
}

/// What several bodies are built from but once: an imported part, or the place in a
/// component's definition, at a revision.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
enum Shared {
    Part(usize),
    Place((u64, u32), u64),
}

impl BuildJob {
    fn shared(&self) -> Option<Shared> {
        match &self.geom {
            Geometry::Brep(p) => Some(Shared::Part(Arc::as_ptr(p) as usize)),
            _ => self.place.map(|p| Shared::Place(p, self.rev)),
        }
    }
}

/// Finished tessellation, ready to be stored with [`BuiltCache::accept`].
pub struct BuildResult {
    pub id: u64,
    pub rev: u64,
    pub built: Arc<Built>,
    /// Shared-part entry (pointer key, part) for imported B-Reps.
    pub part: Option<(usize, Arc<Part>)>,
}

impl BuiltCache {
    /// Bodies that need (re)building; entries of deleted bodies are dropped.
    pub fn missing(&mut self, bodies: &[Body]) -> Vec<BuildJob> {
        self.keep_only(bodies);
        let place = |b: &Body| Some((b.member?.def, b.member?.slot));
        let stale = |c: &Self, b: &Body| c.bodies.get(&b.id).map(|(rev, _)| *rev) != Some(b.rev);
        if bodies.iter().any(|b| b.member.is_some() && stale(self, b)) {
            // one more component of a part that is built already
            let mut have: HashMap<((u64, u32), u64), Arc<Built>> = HashMap::new();
            for b in bodies {
                if let (Some(p), Some(built)) = (place(b), self.current(b)) {
                    have.entry((p, b.rev)).or_insert_with(|| built.clone());
                }
            }
            for b in bodies.iter().filter(|b| stale(self, b)).collect::<Vec<_>>() {
                if let Some(built) = place(b).and_then(|p| have.get(&(p, b.rev))) {
                    self.bodies.insert(b.id, (b.rev, built.clone()));
                }
            }
        }
        bodies
            .iter()
            .filter(|b| stale(self, b))
            .map(|b| BuildJob {
                id: b.id,
                rev: b.rev,
                geom: b.geom.clone(),
                place: place(b),
            })
            .collect()
    }

    /// Already tessellated shared parts (so workers can skip them).
    pub fn part_snapshot(&self) -> HashMap<usize, Arc<Built>> {
        self.parts
            .iter()
            .map(|(k, (_, b))| (*k, b.clone()))
            .collect()
    }

    pub fn accept(&mut self, r: BuildResult) {
        if let Some((key, part)) = r.part {
            self.parts.entry(key).or_insert((part, r.built.clone()));
        }
        self.bodies.insert(r.id, (r.rev, r.built));
    }

    /// Forget shared tessellations nobody references any more.
    /// Drop the entries of bodies no longer among `bodies` (by a set of their ids: a search
    /// of the bodies for each entry costs 70 ms a frame at 10 000 bodies).
    fn keep_only(&mut self, bodies: &[Body]) {
        let ids: std::collections::HashSet<u64> = bodies.iter().map(|b| b.id).collect();
        self.bodies.retain(|id, _| ids.contains(id));
    }

    pub fn prune(&mut self, bodies: &[Body]) {
        let live: std::collections::HashSet<usize> = bodies
            .iter()
            .filter_map(|b| {
                if let Geometry::Brep(p) = &b.geom {
                    Some(Arc::as_ptr(p) as usize)
                } else {
                    None
                }
            })
            .collect();
        self.parts.retain(|k, _| live.contains(k));
    }
}

/// [`build`], a failure inside the kernel told as the body's error: without this the job would
/// end without an answer and be started again for ever.
fn build_safely(geom: &Geometry) -> Built {
    nurbix_nurbs::work::catch(|| build(geom)).unwrap_or_else(|| {
        let mut b = Built::empty();
        b.error =
            Some("internal error while building this body (see Help ▸ Report a problem)".into());
        b
    })
}

/// Tessellate `jobs` in parallel; imported parts that several bodies instance are built once.
pub fn run_jobs(jobs: Vec<BuildJob>, known: HashMap<usize, Arc<Built>>) -> Vec<BuildResult> {
    run_jobs_told(jobs, known, |_| (), || ())
}

/// [`run_jobs`], telling how many bodies there are to build and when each is.
pub fn run_jobs_told(
    jobs: Vec<BuildJob>,
    known: HashMap<usize, Arc<Built>>,
    total: impl Fn(usize),
    one_done: impl Fn() + Sync,
) -> Vec<BuildResult> {
    use rayon::prelude::*;
    let known: HashMap<Shared, Arc<Built>> = known
        .into_iter()
        .map(|(k, b)| (Shared::Part(k), b))
        .collect();
    // one representative geometry per unseen shared shape
    let mut unique: HashMap<Shared, Geometry> = HashMap::new();
    for j in &jobs {
        if let Some(k) = j.shared() {
            if !known.contains_key(&k) {
                unique.entry(k).or_insert_with(|| j.geom.clone());
            }
        }
    }
    total(unique.len() + jobs.iter().filter(|j| j.shared().is_none()).count());
    let build_one = |g: &Geometry| {
        let b = Arc::new(build_safely(g));
        one_done();
        b
    };
    let mut shared = known;
    let built: Vec<(Shared, Arc<Built>)> = unique
        .into_par_iter()
        .map(|(k, g)| (k, build_one(&g)))
        .collect();
    shared.extend(built);
    jobs.into_par_iter()
        .map(|j| {
            let key = j.shared();
            BuildResult {
                id: j.id,
                rev: j.rev,
                built: match key {
                    Some(k) => shared[&k].clone(),
                    None => build_one(&j.geom),
                },
                part: match (&j.geom, key) {
                    (Geometry::Brep(p), Some(Shared::Part(k))) => Some((k, p.clone())),
                    _ => None,
                },
            }
        })
        .collect()
}

/// Make sure `cache` has an up-to-date entry for every body; drop stale ones.
pub fn refresh_cache(bodies: &[Body], cache: &mut BuiltCache) {
    // what is missing built as the background builds are, on all cores (a part placed many
    // times once)
    let jobs = cache.missing(bodies);
    if !jobs.is_empty() {
        let known = cache.part_snapshot();
        for r in run_jobs(jobs, known) {
            cache.accept(r);
        }
    }
    cache.prune(bodies);
}

/// The box round two boxes.
pub fn boxes_joined(a: (Vec3, Vec3), b: (Vec3, Vec3)) -> (Vec3, Vec3) {
    let ((al, ah), (bl, bh)) = (a, b);
    (
        Vec3::new(al.x.min(bl.x), al.y.min(bl.y), al.z.min(bl.z)),
        Vec3::new(ah.x.max(bh.x), ah.y.max(bh.y), ah.z.max(bh.z)),
    )
}

pub fn world_bounds(
    bodies: &[Body],
    cache: &BuiltCache,
    only_visible: bool,
) -> Option<(Vec3, Vec3)> {
    let mut acc: Option<(Vec3, Vec3)> = None;
    for b in bodies.iter().filter(|b| b.visible || !only_visible) {
        let Some(built) = cache.get(b.id) else {
            continue;
        };
        let wx = b.world_xform();
        let (l, h) = built.bounds;
        for k in 0..8 {
            let c = Vec3::new(
                if k & 1 == 0 { l.x } else { h.x },
                if k & 2 == 0 { l.y } else { h.y },
                if k & 4 == 0 { l.z } else { h.z },
            );
            let p = wx.point(c);
            acc = Some(match acc {
                None => (p, p),
                Some((a, c)) => (
                    Vec3::new(a.x.min(p.x), a.y.min(p.y), a.z.min(p.z)),
                    Vec3::new(c.x.max(p.x), c.y.max(p.y), c.z.max(p.z)),
                ),
            });
        }
    }
    acc
}

fn nice_step(x: f64) -> f64 {
    let p = 10f64.powf(x.max(1e-9).log10().floor());
    [1.0, 2.0, 5.0, 10.0]
        .iter()
        .map(|m| m * p)
        .find(|&s| s >= x)
        .unwrap_or(10.0 * p)
}

fn f3(v: Vec3) -> [f32; 3] {
    [v.x as f32, v.y as f32, v.z as f32]
}

/// Surface analysis shown as vertex colours.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum Analysis {
    #[default]
    Off,
    Gaussian,
    Mean,
    /// Draft against a pull direction: which way each face releases, and where it needs draft.
    Draft,
}

/// Draft analysis colours: positive draft (releases toward the pull), negative draft (releases
/// the other way) and faces that need draft (closer to the pull than the minimum angle).
pub const DRAFT_COLORS: [[f32; 3]; 3] =
    [[0.32, 0.74, 0.36], [0.86, 0.32, 0.28], [0.96, 0.80, 0.22]];

/// The draft class of a surface normal against the unit `pull`: 0 positive draft, 1 negative,
/// 2 needs draft (the sine of its draft angle under `min_sin` either way).
pub fn draft_class(n: Vec3, pull: Vec3, min_sin: f64) -> usize {
    let l = n.length();
    if !(l > 1e-300 && l.is_finite()) {
        return 2;
    }
    let s = n.dot(pull) / l;
    if s >= min_sin {
        0
    } else if s <= -min_sin {
        1
    } else {
        2
    }
}

/// Draft colours per vertex of `mesh` (a body's, placed by `wx`) against the unit world `pull`,
/// faces needing draft below `min_deg` degrees.
pub fn draft_colors(mesh: &TriMesh, wx: &Xform, pull: Vec3, min_deg: f64) -> Vec<[f32; 3]> {
    let computed;
    let normals = if mesh.normals.len() == mesh.vertices.len() {
        &mesh.normals
    } else {
        let mut m = mesh.clone();
        m.compute_normals();
        computed = m.normals;
        &computed
    };
    let min_sin = min_deg.to_radians().sin();
    normals
        .iter()
        .map(|n| DRAFT_COLORS[draft_class(wx.dir(*n), pull, min_sin)])
        .collect()
}

/// The area of the visible bodies in each draft class (positive, negative, needs draft), by
/// their triangles. `cache` must be up to date.
pub fn draft_areas(bodies: &[Body], cache: &BuiltCache, pull: Vec3, min_deg: f64) -> [f64; 3] {
    let min_sin = min_deg.to_radians().sin();
    let mut areas = [0.0; 3];
    for b in bodies.iter().filter(|b| b.visible) {
        let Some(built) = cache.get(b.id) else {
            continue;
        };
        let wx = b.world_xform();
        let v = &built.mesh.vertices;
        for t in &built.mesh.triangles {
            let [a, c, d] = t.map(|i| v[i as usize]);
            let n = (c - a).cross(d - a);
            let area = 0.5 * n.length() * wx.s * wx.s;
            areas[draft_class(wx.dir(n), pull, min_sin)] += area;
        }
    }
    areas
}

/// Diverging colour for a curvature value: blue (negative) – green (flat) – red (positive).
pub fn curvature_color(t: f64) -> [f32; 3] {
    let t = t.clamp(-1.0, 1.0) as f32;
    if t < 0.0 {
        let u = -t;
        [0.15 * (1.0 - u), 0.75 - 0.35 * u, 0.25 + 0.75 * u]
    } else {
        [0.15 + 0.85 * t, 0.75 - 0.5 * t, 0.25 * (1.0 - t)]
    }
}

/// Per-vertex colours of the chosen curvature; the scale is the 90th percentile of the
/// magnitudes, so one sharp spot does not wash out the rest. Border vertices stay grey.
pub fn curvature_colors(mesh: &TriMesh, analysis: Analysis) -> Vec<[f32; 3]> {
    let values: Vec<f64> = mesh
        .vertex_curvature()
        .into_iter()
        .map(|(k, h)| if analysis == Analysis::Gaussian { k } else { h })
        .collect();
    let mut mags: Vec<f64> = values
        .iter()
        .filter(|v| v.is_finite())
        .map(|v| v.abs())
        .collect();
    mags.sort_by(f64::total_cmp);
    let scale = mags
        .get(mags.len().saturating_sub(1) * 9 / 10)
        .copied()
        .unwrap_or(0.0)
        .max(1e-12);
    values
        .iter()
        .map(|&v| {
            if v.is_finite() {
                curvature_color(v / scale)
            } else {
                [0.6, 0.6, 0.6]
            }
        })
        .collect()
}

/// Curvature colours per (body, revision, analysis), so selecting things does not recompute them.
pub type CurvCache = HashMap<(u64, u64, Analysis), Vec<[f32; 3]>>;

/// What a reference is: a plane (origin, unit normal, in-plane x), an axis (a point on it and
/// its unit direction) or a point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum RefKind {
    Plane {
        origin: [f64; 3],
        normal: [f64; 3],
        x: [f64; 3],
    },
    Axis {
        point: [f64; 3],
        dir: [f64; 3],
    },
    Point([f64; 3]),
}

/// Reference geometry: planes, axes and points to build and sketch on.
#[derive(Clone, Debug, PartialEq)]
pub struct RefGeom {
    /// Its number, by which sketches and other references lie on it.
    pub id: u64,
    pub name: String,
    pub kind: RefKind,
    pub visible: bool,
    /// What it is made from, and follows (none: it stays where it was made).
    pub from: Option<crate::place::Recipe>,
}

fn v3(a: [f64; 3]) -> Vec3 {
    Vec3::new(a[0], a[1], a[2])
}

fn a3(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

impl RefKind {
    /// A plane through `origin` with normal `n` (any length) and an x direction across it.
    pub fn plane(origin: Vec3, n: Vec3, x_hint: Vec3) -> Option<RefKind> {
        let l = n.length();
        if !(l > 1e-300 && l.is_finite()) {
            return None;
        }
        let f = nurbix_brep::Frame::new(origin, n, x_hint);
        Some(RefKind::Plane {
            origin: a3(f.o),
            normal: a3(f.z),
            x: a3(f.x),
        })
    }

    /// The plane `d` along the normal of the plane (`origin`, `normal`, `x`).
    pub fn offset_plane(origin: Vec3, normal: Vec3, x: Vec3, d: f64) -> Option<RefKind> {
        let n = normal * (1.0 / normal.length().max(1e-300));
        RefKind::plane(origin + n * d, n, x)
    }

    /// The plane turned `deg` degrees about the axis (`p`, `dir`) from the plane with normal
    /// `normal` (the axis lying in that plane, or across it: the turn is about the axis
    /// either way).
    pub fn turned_plane(normal: Vec3, x: Vec3, p: Vec3, dir: Vec3, deg: f64) -> Option<RefKind> {
        let d = dir * (1.0 / dir.length().max(1e-300));
        let turn = Xform::rotation_about(d, deg.to_radians());
        RefKind::plane(p, turn.dir(normal), turn.dir(x))
    }

    /// The plane through three points (`None` when they are on one line).
    pub fn plane_through(a: Vec3, b: Vec3, c: Vec3) -> Option<RefKind> {
        let n = (b - a).cross(c - a);
        let size = (b - a).length().max((c - a).length()).max(1e-300);
        if n.length() <= 1e-9 * size * size {
            return None;
        }
        RefKind::plane(a, n, b - a)
    }

    /// The axis through two points (`None` when they are one).
    pub fn axis_through(a: Vec3, b: Vec3) -> Option<RefKind> {
        let d = b - a;
        let l = d.length();
        (l > 1e-12 * (1.0 + a.length())).then(|| RefKind::Axis {
            point: a3(a),
            dir: a3(d * (1.0 / l)),
        })
    }

    /// The sketch plane of a reference plane.
    pub fn sketch_plane(&self) -> Option<crate::sketch::SketchPlane> {
        match *self {
            RefKind::Plane { origin, normal, x } => {
                Some(crate::sketch::SketchPlane::Custom { origin, normal, x })
            }
            _ => None,
        }
    }

    /// Lines that show it, `size` across and centred where `near` falls on it, in its colour.
    pub fn lines(&self, size: f64, near: Vec3) -> Vec<LineVertex> {
        let mut out = Vec::new();
        let mut seg = |a: Vec3, b: Vec3, c: [f32; 3]| {
            for p in [a, b] {
                out.push(LineVertex {
                    pos: [p.x as f32, p.y as f32, p.z as f32],
                    color: c,
                });
            }
        };
        match *self {
            RefKind::Plane { origin, normal, x } => {
                let (o, n, x) = (v3(origin), v3(normal), v3(x));
                let y = n.cross(x);
                let h = size * 0.5;
                let mid = near - n * (near - o).dot(n);
                let corner = |i: f64, j: f64| mid + x * (i * h) + y * (j * h);
                let c = [0.95, 0.72, 0.30];
                let ring = [
                    corner(-1.0, -1.0),
                    corner(1.0, -1.0),
                    corner(1.0, 1.0),
                    corner(-1.0, 1.0),
                ];
                for k in 0..4 {
                    seg(ring[k], ring[(k + 1) % 4], c);
                }
                seg(mid, mid + n * (h * 0.25), c);
            }
            RefKind::Axis { point, dir } => {
                let (p, d) = (v3(point), v3(dir));
                let mid = p + d * (near - p).dot(d);
                seg(mid - d * size, mid + d * size, [0.45, 0.85, 0.95]);
            }
            RefKind::Point(p) => {
                let (p, h) = (v3(p), size * 0.02);
                let c = [0.95, 0.95, 0.95];
                for d in [
                    Vec3::new(h, 0.0, 0.0),
                    Vec3::new(0.0, h, 0.0),
                    Vec3::new(0.0, 0.0, h),
                ] {
                    seg(p - d, p + d, c);
                }
            }
        }
        out
    }
}

/// Two visible bodies whose solids overlap: their ids, the overlap's volume and its mesh in
/// world coordinates.
pub struct Clash {
    pub a: u64,
    pub b: u64,
    pub volume: f64,
    pub mesh: TriMesh,
}

/// What [`interferences`] found among the visible bodies.
#[derive(Default)]
pub struct ClashReport {
    pub clashes: Vec<Clash>,
    /// Bodies with a solid looked at.
    pub bodies: usize,
    /// Pairs whose boxes overlap but that could not be judged: an open body, or an overlap too
    /// costly to work out.
    pub unjudged: usize,
}

/// One step of a motion study.
#[derive(Clone, Debug)]
pub struct MotionStep {
    /// The driven mate's slide (or angle) at this step.
    pub value: f64,
    /// Whether that is what it was driven to (a linkage stops where its loop would open).
    pub reached: bool,
    /// The overlapping pairs of visible bodies and their shared volume.
    pub clashes: Vec<(u64, u64, f64)>,
    /// Where the middle of every visible body is.
    pub centres: Vec<(u64, Vec3)>,
}

/// A motion study: mate `mate` of body `body` (a slider, angle or hinge mate with limits; the
/// mates coupled to it following) driven from one limit to the other in `steps` equal steps; at each, the mates solved and the visible
/// bodies checked for overlaps. `cache` must hold the bodies' solids (moving them needs no
/// new ones). The model is left as it was.
pub fn motion_study(
    bodies: &[Body],
    cache: &BuiltCache,
    body: u64,
    mate: usize,
    steps: usize,
) -> Result<Vec<MotionStep>, String> {
    let at = bodies
        .iter()
        .position(|b| b.id == body)
        .ok_or("no such body")?;
    let m = bodies[at]
        .mates
        .get(mate)
        .ok_or("the body has no such mate")?;
    if !m.kind.drivable() {
        return Err("only a slider, angle or hinge mate can be driven".into());
    }
    let [lo, hi] = m
        .limits
        .ok_or("the mate needs limits to be driven between")?;
    let steps = steps.clamp(1, 1000);
    // (each step goes on from the one before: a linkage keeps the way it is put together)
    let mut posed = bodies.to_vec();
    (0..=steps)
        .map(|k| {
            let value = lo + (hi - lo) * k as f64 / steps as f64;
            posed[at].mates[mate].gap = value;
            solve_mates(&mut posed);
            let got = posed[at].mates[mate].gap;
            let report = interferences(&posed, cache);
            let centres = posed
                .iter()
                .filter(|b| b.visible)
                .filter_map(|b| {
                    let (l, h) = cache.get(b.id)?.bounds;
                    Some((b.id, b.world_xform().point((l + h) * 0.5)))
                })
                .collect();
            Ok(MotionStep {
                value: got,
                reached: (got - value).abs() < 1e-6,
                clashes: report
                    .clashes
                    .iter()
                    .map(|c| (c.a, c.b, c.volume))
                    .collect(),
                centres,
            })
        })
        .collect()
}

/// The work budget of one overlap (as the B-Rep boolean's).
const CLASH_BUDGET: u64 = 100_000_000;

/// The body with its faces parted by the plane through `p` with the normal `n`: one body still.
pub fn part_faces_by_plane(body: &Body, built: &Built, p: Vec3, n: Vec3) -> Geometry {
    let (_, mut geom) = split_by_plane(body, built, p, n);
    if let Geometry::Boolean { op, .. } = &mut geom {
        *op = nurbix_mesh::csg::BoolOp::Imprint;
    }
    geom
}

/// The two halves of `body` cut by the plane through `p` with normal `n`: the part on the
/// side `n` points to, then the rest. Each is the boolean of the body with a box covering that
/// side of the plane, so the halves stay editable like any boolean.
pub fn split_by_plane(body: &Body, built: &Built, p: Vec3, n: Vec3) -> (Geometry, Geometry) {
    let wx = body.world_xform();
    let (lo, hi) = built.bounds;
    let centre = wx.point((lo + hi) * 0.5);
    let size = 2.5 * (hi - lo).length() * wx.s + (centre - p).length() + 1.0;
    let n = n * (1.0 / n.length().max(1e-300));
    let turn = rotation_between(Vec3::new(0.0, 0.0, 1.0), n);
    // the box's foot on the plane, under the body's centre
    let foot = centre - n * (centre - p).dot(n);
    let corner = foot - turn.dir(Vec3::new(size / 2.0, size / 2.0, 0.0));
    let side = Arc::new(Operand {
        geom: Geometry::Box {
            sx: size,
            sy: size,
            sz: size,
        },
        xf: turn.then(&Xform::translation(corner)),
    });
    let whole = Arc::new(Operand {
        geom: body.geom.clone(),
        xf: wx,
    });
    (
        Geometry::Boolean {
            a: whole.clone(),
            b: side.clone(),
            op: nurbix_mesh::csg::BoolOp::Intersect,
        },
        Geometry::Boolean {
            a: whole,
            b: side,
            op: nurbix_mesh::csg::BoolOp::Subtract,
        },
    )
}

/// The bodies moved apart for an exploded view: each visible body away from the middle of
/// them all by `amount` times its centre's distance from that middle, along the axes marked
/// in `axes`. For showing only: the model itself is not changed.
pub fn exploded(bodies: &[Body], cache: &BuiltCache, amount: f64, axes: [bool; 3]) -> Vec<Body> {
    let centres: Vec<(usize, Vec3)> = bodies
        .iter()
        .enumerate()
        .filter(|(_, b)| b.visible)
        .filter_map(|(i, b)| {
            let built = cache.get(b.id)?;
            if built.is_empty() {
                return None;
            }
            let (lo, hi) = built.bounds;
            Some((i, b.world_xform().point((lo + hi) * 0.5)))
        })
        .collect();
    let mut out = bodies.to_vec();
    if centres.len() < 2 || amount == 0.0 {
        return out;
    }
    let mut lo = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut hi = Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    for (_, c) in &centres {
        lo = Vec3::new(lo.x.min(c.x), lo.y.min(c.y), lo.z.min(c.z));
        hi = Vec3::new(hi.x.max(c.x), hi.y.max(c.y), hi.z.max(c.z));
    }
    let mid = (lo + hi) * 0.5;
    // a component stays together: it goes by the middle of its bodies' middles
    let mut of: HashMap<u64, (Vec3, f64)> = HashMap::new();
    for (i, c) in &centres {
        if let Some(u) = bodies[*i].unit() {
            let sum = of.entry(u).or_insert((Vec3::ZERO, 0.0));
            *sum = (sum.0 + *c, sum.1 + 1.0);
        }
    }
    for (i, c) in centres {
        let all = bodies[i].unit().and_then(|u| of.get(&u));
        let c = all.map_or(c, |(sum, n)| *sum * (1.0 / n));
        let d = c - mid;
        let d = [d.x, d.y, d.z];
        for k in 0..3 {
            if axes[k] {
                out[i].pos[k] += d[k] * amount;
            }
        }
    }
    out
}

/// Appends `mesh` flat-shaded (a normal per triangle) in `color` to a triangle list.
pub fn push_flat(tris: &mut Vec<Vertex>, indices: &mut Vec<u32>, mesh: &TriMesh, color: [f32; 3]) {
    for t in &mesh.triangles {
        let [a, b, c] = t.map(|i| mesh.vertices[i as usize]);
        let n = (b - a).cross(c - a);
        let n = n / n.length().max(1e-300);
        for p in [a, b, c] {
            indices.push(tris.len() as u32);
            tris.push(Vertex {
                pos: [p.x as f32, p.y as f32, p.z as f32],
                normal: [n.x as f32, n.y as f32, n.z as f32],
                color,
                skin: 0,
            });
        }
    }
}

/// Whether the faces of two solids go into one another by more than `least` where their
/// triangles overlap.
fn goes_in(a: &Part, b: &Part, overlap: &TriMesh, least: f64) -> bool {
    use nurbix_brep::deviation::feet_within;
    let n = overlap.triangles.len();
    let every = n.div_ceil(300).max(1);
    let middles = (0..n).step_by(every).map(|t| {
        let [p, q, r] = overlap.triangle_vertices(t);
        (p + q + r) * (1.0 / 3.0)
    });
    let points: Vec<Vec3> = middles.collect();
    let fine = 0.2 * least;
    let into = |own: &Part, other: &Part| {
        // (each point taken onto the face it is of)
        let on = feet_within(own, &points, fine).into_iter().map(|f| f.2);
        let on: Vec<Vec3> = on.collect();
        let deep = feet_within(other, &on, fine);
        deep.into_iter().any(|f| f.0 < -least)
    };
    into(a, b) || into(b, a)
}

/// Whether what a bolt or a screw and another body share is its thread in a tapped hole or a
/// nut made for it: the hole is drawn as it is drilled, the thread as wide as it is outside,
/// and threads cut as solids are not turned to meet.
fn in_its_thread(bolt: &Body, other: &Body, shared: &TriMesh) -> bool {
    use crate::fastener::Group;
    let Geometry::Fastener(f) = &bolt.geom else {
        return false;
    };
    let screws = f.kind.has_thread() && f.kind.group() != Group::Nuts;
    let Some(d) = f.dims().filter(|_| screws) else {
        return false;
    };
    let wx = bolt.world_xform();
    let (at, up) = (wx.point(Vec3::ZERO), wx.dir(Vec3::new(0.0, 0.0, 1.0)));
    let near = 1e-3 * d.d;
    if let Geometry::Fastener(nut) = &other.geom {
        let beside = |p: Vec3| {
            let q = p - at;
            (q - up * q.dot(up)).length()
        };
        let wx = other.world_xform();
        let along = wx.dir(Vec3::new(0.0, 0.0, 1.0));
        return nut.kind.group() == Group::Nuts
            && nut.size == f.size
            && along.cross(up).length() < 1e-6
            && beside(wx.point(Vec3::ZERO)) < near
            && shared
                .vertices
                .iter()
                .all(|v| beside(*v) < 0.5 * d.d + near);
    }
    crate::hole::holes(&other.geom, &other.world_xform())
        .iter()
        .filter(|(_, h)| h.kind == crate::hole::HoleKind::Tapped && h.size == f.size)
        .any(|(n, _)| {
            let beside = |p: Vec3| {
                let q = p - n.mouth;
                (q - n.dir * q.dot(n.dir)).length()
            };
            n.dir.cross(up).length() < 1e-6
                && beside(at) < near
                && shared
                    .vertices
                    .iter()
                    .all(|v| beside(*v) < 0.5 * d.d + near)
        })
}

/// `m` moved by `d` along a direction no part's faces are likely to keep to.
pub(crate) fn nudged(m: &TriMesh, d: f64) -> TriMesh {
    let way = Vec3::new(0.31, 0.53, 0.79) * d;
    let mut m = m.clone();
    m.vertices.iter_mut().for_each(|v| *v += way);
    m
}

/// The pairs of visible bodies whose solids overlap by more than a sliver (a millionth of the
/// smaller one: faces that only touch are no interference), largest overlap first. `cache`
/// must be up to date.
pub fn interferences(bodies: &[Body], cache: &BuiltCache) -> ClashReport {
    clashes(bodies, cache, None)
}

/// The visible solids body `tool` goes through (see [`interferences`]).
pub fn crossed_by(bodies: &[Body], cache: &BuiltCache, tool: u64) -> ClashReport {
    clashes(bodies, cache, Some(tool))
}

/// Of body `only` alone, where that is given.
fn clashes(bodies: &[Body], cache: &BuiltCache, only: Option<u64>) -> ClashReport {
    use rayon::prelude::*;
    let solids: Vec<Solid> = (bodies.iter().filter(|b| b.visible))
        .filter_map(|b| Solid::of(b, cache.get(b.id)?))
        .collect();
    let apart = |a: &(Vec3, Vec3), b: &(Vec3, Vec3)| {
        let pad = 1e-9 * (a.1 - a.0).length().max((b.1 - b.0).length());
        (a.1.x < b.0.x - pad || b.1.x < a.0.x - pad)
            || (a.1.y < b.0.y - pad || b.1.y < a.0.y - pad)
            || (a.1.z < b.0.z - pad || b.1.z < a.0.z - pad)
    };
    let mut unjudged = 0;
    // (the solids of one body against those of the other)
    let mut pairs = Vec::new();
    for i in 0..solids.len() {
        for j in i + 1..solids.len() {
            let (a, b) = (&solids[i], &solids[j]);
            if only.is_some_and(|id| a.id != id && b.id != id) || apart(&a.within, &b.within) {
                continue;
            }
            if a.lumps.is_empty() || b.lumps.is_empty() {
                unjudged += 1;
                continue;
            }
            for (k, x) in a.lumps.iter().enumerate() {
                let met = (0..b.lumps.len()).filter(|l| !apart(&x.within, &b.lumps[*l].within));
                pairs.extend(met.map(|l| ([i, j], [k, l])));
            }
        }
    }
    let judged: Vec<Option<Option<Clash>>> = pairs
        .par_iter()
        .map(|&([i, j], [k, l])| {
            let (ia, ib) = (solids[i].id, solids[j].id);
            let (a, b) = (&solids[i].lumps[k], &solids[j].lumps[l]);
            // exactly along the crossings first; bodies that touch or share faces are left to
            // the slower way
            let both = nurbix_mesh::csg::BoolOp::Intersect;
            // (faces in one plane cannot be told that way: one body is moved a hair, which is
            // far quicker than the slow way and changes the volume by next to nothing)
            let least = (a.within.1 - a.within.0)
                .length()
                .min((b.within.1 - b.within.0).length());
            let hair = 1e-7 * least;
            let mut slack = 0.0;
            let quick = nurbix_mesh::corefine::boolean(&a.mesh, &b.mesh, both).or_else(|_| {
                slack = hair * a.mesh.surface_area().min(b.mesh.surface_area());
                nurbix_mesh::corefine::boolean(&a.mesh, &nudged(&b.mesh, hair), both)
            });
            let mesh = match quick {
                Ok(mesh) => mesh,
                Err(_) => {
                    slack = 0.0;
                    nurbix_mesh::csg::boolean_tagged_within(
                        &a.mesh,
                        &[],
                        &b.mesh,
                        &[],
                        both,
                        CLASH_BUDGET,
                    )?
                    .0
                }
            };
            let volume = mesh.signed_volume();
            let sliver = 1e-6 * a.volume.abs().min(b.volume.abs()) + slack;
            // round faces that lie on one another (a shaft in its bearing) overlap by the flats of
            // their triangles alone: what is that thin is judged by the faces themselves
            let thin = 2.0 * volume < 0.02 * least * mesh.surface_area();
            if let (true, true, Some(x), Some(y)) = (volume > sliver, thin, &a.exact, &b.exact) {
                let at = |(p, wx): &(Arc<Part>, Xform)| p.transformed(wx);
                if !goes_in(&at(x), &at(y), &mesh, 1e-3f64.min(1e-4 * least)) {
                    return Some(None);
                }
            }
            if volume > sliver {
                let of = |id: u64| bodies.iter().find(|b| b.id == id);
                if let (Some(x), Some(y)) = (of(ia), of(ib)) {
                    if in_its_thread(x, y, &mesh) || in_its_thread(y, x, &mesh) {
                        return Some(None);
                    }
                }
            }
            Some((volume > sliver).then_some(Clash {
                a: ia,
                b: ib,
                volume,
                mesh,
            }))
        })
        .collect();
    let mut clashes: Vec<Clash> = Vec::new();
    let mut open: Option<[usize; 2]> = None;
    for ((of, _), j) in pairs.iter().zip(judged) {
        match j {
            // (a pair of bodies counts once)
            None if open != Some(*of) => {
                open = Some(*of);
                unjudged += 1;
            }
            None | Some(None) => {}
            Some(Some(c)) => match clashes.iter_mut().find(|o| o.a == c.a && o.b == c.b) {
                Some(o) => {
                    o.volume += c.volume;
                    o.mesh.append(&c.mesh);
                }
                None => clashes.push(c),
            },
        }
    }
    clashes.sort_by(|x, y| y.volume.total_cmp(&x.volume));
    ClashReport {
        clashes,
        bodies: solids.len(),
        unjudged,
    }
}

/// A body as the clash check has it, where it stands.
struct Solid {
    id: u64,
    within: (Vec3, Vec3),
    /// The solids it is made of (the members of a frame, the pieces of a pipe run); none where
    /// it is open.
    lumps: Vec<Lump>,
}

struct Lump {
    mesh: TriMesh,
    /// Its exact faces and where they stand.
    exact: Option<(Arc<Part>, Xform)>,
    within: (Vec3, Vec3),
    volume: f64,
}

impl Solid {
    fn of(b: &Body, built: &Built) -> Option<Solid> {
        if built.mesh.triangles.is_empty() {
            return None;
        }
        let wx = b.world_xform();
        let r = wx.r;
        let det = r[0][0] * (r[1][1] * r[2][2] - r[1][2] * r[2][1])
            - r[0][1] * (r[1][0] * r[2][2] - r[1][2] * r[2][0])
            + r[0][2] * (r[1][0] * r[2][1] - r[1][1] * r[2][0]);
        let mut mesh = TriMesh {
            vertices: built.mesh.vertices.iter().map(|v| wx.point(*v)).collect(),
            normals: Vec::new(),
            triangles: built.mesh.triangles.clone(),
        };
        if det < 0.0 {
            for t in &mut mesh.triangles {
                t.swap(1, 2);
            }
        }
        let within = mesh.bounds()?;
        let weld = (within.1 - within.0).length().max(1e-9) * 1e-9;
        let mut whole = mesh.clone();
        whole.weld(weld);
        if whole.is_watertight() {
            let whole = Lump {
                volume: whole.signed_volume(),
                mesh: whole,
                exact: built.part.clone().map(|p| (p, wx)),
                within,
            };
            return Some(Solid {
                id: b.id,
                within,
                lumps: vec![whole],
            });
        }
        // solids that touch: each is taken by itself (the mesh shown leaves out where their
        // faces lie on one another)
        let lumps = built.part.as_ref().and_then(|part| {
            let all = nurbix_brep::beads::lumps(part);
            if all.len() < 2 {
                return None;
            }
            let fine = TessParams::for_part(part);
            let lump = |part: Part| {
                let (mut own, _) = nurbix_brep::tessellate_part(&part, &fine);
                own.normals.clear();
                own.vertices.iter_mut().for_each(|v| *v = wx.point(*v));
                if det < 0.0 {
                    own.triangles.iter_mut().for_each(|t| t.swap(1, 2));
                }
                own.weld(weld);
                let volume = own.signed_volume();
                // (the walls of a cavity are no solid)
                if !own.is_watertight() || volume <= 0.0 {
                    return None;
                }
                Some(Lump {
                    within: own.bounds()?,
                    mesh: own,
                    exact: Some((Arc::new(part), wx)),
                    volume,
                })
            };
            all.into_iter().map(lump).collect::<Option<Vec<Lump>>>()
        });
        Some(Solid {
            id: b.id,
            within,
            lumps: lumps.unwrap_or_default(),
        })
    }
}

/// Computes the missing curvature colours of the visible bodies and drops stale ones.
///
/// For [`Analysis::Draft`], `draft` is the unit pull direction and the minimum angle (degrees);
/// draft colours depend on them and on the bodies' placement, so the caller drops them when
/// either changes.
pub fn fill_curvature(
    bodies: &[Body],
    cache: &BuiltCache,
    analysis: Analysis,
    draft: (Vec3, f64),
    curv: &mut CurvCache,
) {
    curv.retain(|(id, rev, a), _| {
        *a == analysis && bodies.iter().any(|b| b.id == *id && b.rev == *rev)
    });
    if analysis == Analysis::Off {
        return;
    }
    for b in bodies.iter().filter(|b| b.visible) {
        if let Some(built) = cache.get(b.id) {
            curv.entry((b.id, b.rev, analysis)).or_insert_with(|| {
                if analysis == Analysis::Draft {
                    draft_colors(&built.mesh, &b.world_xform(), draft.0, draft.1)
                } else {
                    curvature_colors(&built.mesh, analysis)
                }
            });
        }
    }
}

/// Flatten all visible bodies, edges and the ground grid into GPU-ready arrays.
/// Graphical PMI of imported bodies (the callouts of each, in its own coordinates), by body id.
/// The PMI of an imported part, shared by the bodies placing it: its callouts, and the semantic
/// items (whose callout indices point into `callouts`).
#[derive(Default, Clone)]
pub struct PartPmi {
    pub callouts: Vec<nurbix_step::reader::Annotation>,
    pub items: Vec<nurbix_step::reader::Semantic>,
    /// The part the items' face indices refer to (a body changed since has other faces).
    pub part: Option<Arc<Part>>,
    /// The unit the file gives lengths in, when not millimetres.
    pub unit: Option<&'static str>,
    /// Saved views of the part (whose callout indices point into `callouts`).
    pub views: Vec<nurbix_step::reader::SavedView>,
    /// The semantic PMI of the file the part was read from, as its entities, and which part
    /// of that file this is (for writing it again).
    pub source: Option<(Arc<nurbix_step::reader::PmiSource>, usize)>,
    /// Where each of `callouts` was among the file's annotations.
    pub callout_origin: Vec<usize>,
    /// The body has changed since it was read: the items read name no faces.
    pub stale: bool,
    /// The items given in the program, for a STEP file.
    pub given: Vec<nurbix_step::given::Given>,
}

/// PMI by body.
pub type Pmi = HashMap<u64, Arc<PartPmi>>;

/// What a picked PMI item lights up: its callouts, faces and marks.
const PMI_PICK: [f32; 3] = [1.0, 0.72, 0.18];

/// A callout's colour on the dark view: the file's own, unless too dark to see.
fn pmi_color(c: Option<[f32; 3]>) -> [f32; 3] {
    match c {
        Some(c) if c.iter().sum::<f32>() > 0.6 => c,
        _ => [0.45, 0.85, 1.0],
    }
}

#[allow(clippy::too_many_arguments)]
pub fn assemble_scene(
    bodies: &[Body],
    cache: &BuiltCache,
    selected: &[u64],
    selected_edges: Option<(u64, &[usize])>,
    selected_faces: Option<(u64, &[usize])>,
    analysis: Analysis,
    curv: &CurvCache,
    pmi: &Pmi,
    pmi_pick: Option<(u64, usize)>,
    pmi_view: Option<(u64, usize)>,
) -> SceneCpu {
    let mut s = SceneCpu::default();
    // the instanced draw of each mesh, by the mesh
    let mut draws: HashMap<usize, usize> = HashMap::new();
    for b in bodies.iter().filter(|b| b.visible) {
        let Some(built) = cache.get(b.id) else {
            continue;
        };
        let wx = b.world_xform();
        let sel = selected.contains(&b.id);
        let body_pmi = pmi.get(&b.id);
        let picked = pmi_pick
            .filter(|(id, _)| *id == b.id)
            .and_then(|(_, i)| body_pmi?.items.get(i));
        // the picked item's faces, while the body still has the faces it was read with
        let mut lit = Vec::new();
        if let (Some(it), Some(pp)) = (picked, body_pmi) {
            let same = matches!((&built.part, &pp.part), (Some(a), Some(b)) if Arc::ptr_eq(a, b));
            if same {
                lit = vec![false; built.mesh.vertices.len()];
                for r in it.faces.iter().filter_map(|&f| built.face_ranges.get(f)) {
                    for k in r.clone() {
                        if let Some(l) = lit.get_mut(k as usize) {
                            *l = true;
                        }
                    }
                }
            }
        }
        let color = if sel { tinted(b.color) } else { b.color };
        let m = &built.mesh;
        // a body drawn as it is (not picked, coloured by an analysis or lit anywhere) is an
        // instance of its mesh: the mesh goes to the GPU once, the body only as its placement
        let shaded = curv
            .get(&(b.id, b.rev, analysis))
            .is_some_and(|c| c.len() == m.vertices.len());
        let plain = !sel
            && !built.flat
            && m.normals.len() == m.vertices.len()
            && !m.vertices.is_empty()
            && selected_faces.is_none_or(|(id, _)| id != b.id)
            && selected_edges.is_none_or(|(id, _)| id != b.id)
            && picked.is_none()
            && !shaded;
        // what it looks like beyond its colour, where no analysis colours it
        let dressed = (b.looks.stickers.len() + b.looks.paints.len() > 0 && !shaded)
            .then(|| crate::look::dressed(b, built, &Default::default()))
            .flatten()
            .map(|d| d.placed(&wx));
        let mut skin = [0u32; 2];
        if let Some(d) = &dressed {
            skin = [
                (s.looks.len() / crate::look::TEXELS) as u32 + 1,
                !d.single() as u32,
            ];
            s.clear |= d.clear();
            crate::look::texels(d, &mut s.shelf, &mut s.looks);
        }
        // (a picked body shows that by the colour it is tinted with)
        if let (true, Some(d)) = (sel, &dressed) {
            let first = (skin[0] as usize - 1) * crate::look::TEXELS;
            for k in 0..d.skins.len() {
                let t = &mut s.looks[first + k * crate::look::TEXELS];
                let c = tinted([t[0], t[1], t[2]]);
                t[..3].copy_from_slice(&c);
            }
        }
        if plain {
            let rows = |i: usize| {
                [
                    (wx.r[i][0] * wx.s) as f32,
                    (wx.r[i][1] * wx.s) as f32,
                    (wx.r[i][2] * wx.s) as f32,
                    [wx.t.x, wx.t.y, wx.t.z][i] as f32,
                ]
            };
            let inst = Instance {
                rows: [rows(0), rows(1), rows(2)],
                color: [color[0], color[1], color[2], 1.0],
                edge: [0.06, 0.06, 0.07, 1.0],
                skin,
            };
            let key = Arc::as_ptr(built) as usize;
            match draws.get(&key) {
                Some(&i) => s.instanced[i].instances.push(inst),
                None => {
                    draws.insert(key, s.instanced.len());
                    s.instanced.push(Instanced {
                        built: built.clone(),
                        instances: vec![inst],
                    });
                }
            }
        } else if built.flat || m.normals.len() != m.vertices.len() {
            for t in 0..m.triangles.len() {
                let n = wx.dir(m.face_normal(t).unwrap_or(Vec3::new(0.0, 0.0, 1.0)));
                for v in m.triangle_vertices(t) {
                    s.indices.push(s.tris.len() as u32);
                    s.tris.push(Vertex {
                        pos: f3(wx.point(v)),
                        normal: f3(n),
                        color,
                        skin: skin[0],
                    });
                }
            }
        } else {
            let base = s.tris.len() as u32;
            let curv = curv
                .get(&(b.id, b.rev, analysis))
                .filter(|c| c.len() == m.vertices.len());
            // the look of each vertex: its face's
            let mut of = vec![skin[0]; m.vertices.len()];
            if skin[1] > 0 {
                for (f, r) in built.face_ranges.iter().enumerate() {
                    if let Some(of) = of.get_mut(r.start as usize..r.end as usize) {
                        of.fill(skin[0] + f as u32);
                    }
                }
            }
            for (k, (v, n)) in m.vertices.iter().zip(&m.normals).enumerate() {
                let mut vc = match (&curv, &built.vertex_colors, sel) {
                    (Some(c), _, _) => c[k],
                    (None, Some(cols), sel) if cols[k][0].is_finite() => {
                        if sel {
                            tinted(cols[k])
                        } else {
                            cols[k]
                        }
                    }
                    _ => color,
                };
                if let Some((fid, faces)) = selected_faces {
                    if fid == b.id
                        && faces.iter().any(|f| {
                            let r = built.face_ranges.get(*f);
                            r.is_some_and(|r| r.contains(&(k as u32)))
                        })
                    {
                        vc = [0.16, 0.52, 1.0];
                        of[k] = 0;
                    }
                }
                if lit.get(k).copied().unwrap_or(false) {
                    vc = PMI_PICK;
                    of[k] = 0;
                }
                s.tris.push(Vertex {
                    pos: f3(wx.point(*v)),
                    normal: f3(wx.dir(*n)),
                    color: vc,
                    skin: of[k],
                });
            }
            s.indices
                .extend(m.triangles.iter().flatten().map(|i| base + i));
        }
        let ec = if sel {
            SELECT_COLOR
        } else if built.is_wire() {
            b.color
        } else {
            [0.06, 0.06, 0.07]
        };
        for [a, c] in built.edges.iter().filter(|_| !plain) {
            s.edges.push(LineVertex {
                pos: f3(wx.point(*a)),
                color: ec,
            });
            s.edges.push(LineVertex {
                pos: f3(wx.point(*c)),
                color: ec,
            });
        }
        let callouts = body_pmi.map(|p| p.callouts.as_slice()).unwrap_or_default();
        // with a saved view on, the callouts it shows (none of another body's); a view of no
        // callouts (a camera alone, as '* front') leaves them all
        let view = pmi_view.and_then(|(id, vi)| {
            let v = pmi.get(&id)?.views.get(vi)?;
            (!v.callouts.is_empty()).then_some((id, v))
        });
        let shown: Option<&[usize]> = match view {
            Some((id, v)) if id == b.id => Some(v.callouts.as_slice()),
            Some(_) => Some(&[]),
            None => None,
        };
        for (ci, a) in callouts.iter().enumerate() {
            let in_pick = picked.is_some_and(|it| it.callouts.contains(&ci));
            if shown.is_some_and(|v| !v.contains(&ci)) && !in_pick {
                continue;
            }
            // with an item picked, its callouts stand out and the others step back
            let c = match picked {
                Some(it) if it.callouts.contains(&ci) => PMI_PICK,
                Some(_) => pmi_color(a.color).map(|v| v * 0.4),
                None => pmi_color(a.color),
            };
            for w in a.lines.iter().flat_map(|l| l.windows(2)) {
                for p in w {
                    s.pmi_lines.push(LineVertex {
                        pos: f3(wx.point(*p)),
                        color: c,
                    });
                }
            }
            for t in &a.fills {
                let base = s.pmi_tris.len() as u32;
                for p in t {
                    s.pmi_tris.push(Vertex {
                        pos: f3(wx.point(*p)),
                        // (unlit, like the lines)
                        normal: [0.0; 3],
                        color: c,
                        skin: 0,
                    });
                }
                s.pmi_indices.extend([base, base + 1, base + 2]);
            }
        }
        if let Some(it) = picked {
            // edges, axes and target outlines it applies to; points as small crosses
            let size = (built.bounds.1 - built.bounds.0).length() * 0.012;
            let mut seg = |p: Vec3, q: Vec3| {
                for v in [p, q] {
                    s.pmi_lines.push(LineVertex {
                        pos: f3(wx.point(v)),
                        color: PMI_PICK,
                    });
                }
            };
            for m in &it.marks {
                if let [p] = m.as_slice() {
                    for d in [
                        Vec3::new(size, 0.0, 0.0),
                        Vec3::new(0.0, size, 0.0),
                        Vec3::new(0.0, 0.0, size),
                    ] {
                        seg(*p - d, *p + d);
                    }
                }
                for w in m.windows(2) {
                    seg(w[0], w[1]);
                }
            }
        }
        if let Some((id, picked)) = selected_edges {
            if id == b.id {
                for poly in picked.iter().filter_map(|&ei| built.edge_polys.get(ei)) {
                    for w in poly.windows(2) {
                        for p in w {
                            s.edges.push(LineVertex {
                                pos: f3(wx.point(*p)),
                                color: [1.0, 0.9, 0.1],
                            });
                        }
                    }
                }
            }
        }
    }

    // (bodies something else stands in for are hidden: the ground stays theirs)
    let extent = world_bounds(bodies, cache, true)
        .or_else(|| world_bounds(bodies, cache, false))
        .map(|(lo, hi)| lo.x.abs().max(hi.x.abs()).max(lo.y.abs()).max(hi.y.abs()))
        .unwrap_or(5.0)
        .max(1.0);
    let step = nice_step(extent / 4.0);
    let n = (extent / step).ceil() as i32 + 2;
    let half = n as f64 * step;
    for i in -n..=n {
        let t = i as f64 * step;
        let major = i % 5 == 0;
        let c = if major {
            [0.36, 0.37, 0.40]
        } else {
            [0.25, 0.26, 0.28]
        };
        if i != 0 {
            s.grid.extend([
                LineVertex {
                    pos: [t as f32, -half as f32, 0.0],
                    color: c,
                },
                LineVertex {
                    pos: [t as f32, half as f32, 0.0],
                    color: c,
                },
                LineVertex {
                    pos: [-half as f32, t as f32, 0.0],
                    color: c,
                },
                LineVertex {
                    pos: [half as f32, t as f32, 0.0],
                    color: c,
                },
            ]);
        }
    }
    let h = half as f32;
    s.grid.extend([
        LineVertex {
            pos: [-h, 0.0, 0.0],
            color: [0.75, 0.25, 0.25],
        },
        LineVertex {
            pos: [h, 0.0, 0.0],
            color: [0.75, 0.25, 0.25],
        },
        LineVertex {
            pos: [0.0, -h, 0.0],
            color: [0.35, 0.65, 0.3],
        },
        LineVertex {
            pos: [0.0, h, 0.0],
            color: [0.35, 0.65, 0.3],
        },
    ]);
    s
}

/// The point of the segment `a`–`c` nearest to the ray from `eye` along `dir`. (Where a cursor
/// stands between the ends as drawn is not where it stands on the segment: what is further
/// away is drawn shorter.)
fn nearest_to_ray(a: Vec3, c: Vec3, eye: Vec3, dir: Vec3) -> Vec3 {
    let (u, w) = (c - a, a - eye);
    let (uu, ud, dd) = (u.dot(u), u.dot(dir), dir.dot(dir));
    let det = uu * dd - ud * ud;
    if det <= 1e-12 * uu * dd {
        return a;
    }
    let t = (ud * w.dot(dir) - dd * w.dot(u)) / det;
    a + u * t.clamp(0.0, 1.0)
}

/// The point of the segment `a`–`c` drawn at the share `t` of the way between its ends as drawn.
fn drawn_at(a: Vec3, c: Vec3, t: f64, project: &dyn Fn(Vec3) -> Option<[f64; 2]>) -> Vec3 {
    let on = |k: f64| a + (c - a) * k;
    let (Some(p), Some(q)) = (project(a), project(c)) else {
        return on(t);
    };
    let (dx, dy) = (q[0] - p[0], q[1] - p[1]);
    let l2 = dx * dx + dy * dy;
    if l2 <= 0.0 || t <= 0.0 || t >= 1.0 {
        return on(t);
    }
    // (the share drawn rises with the share on the segment)
    let (mut lo, mut hi) = (0.0f64, 1.0f64);
    for _ in 0..50 {
        let mid = 0.5 * (lo + hi);
        let Some(m) = project(on(mid)) else {
            return on(t);
        };
        if ((m[0] - p[0]) * dx + (m[1] - p[1]) * dy) / l2 < t {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    on(0.5 * (lo + hi))
}

/// The B-Rep edge drawn nearest to the cursor within `tolerance_px`, of those `allow` lets
/// through: `(body id, edge index)`. With `ray` — the eye, the way it looks and the surface
/// point it meets — an edge behind that point is not taken.
pub fn pick_edge(
    bodies: &[Body],
    cache: &BuiltCache,
    project: &dyn Fn(Vec3) -> Option<[f64; 2]>,
    cursor: [f64; 2],
    tolerance_px: f64,
    ray: Option<(Vec3, Vec3, Option<Vec3>)>,
    allow: &dyn Fn(u64, usize) -> bool,
) -> Option<(u64, usize)> {
    let mut best: Option<(f64, (u64, usize))> = None;
    for b in bodies.iter().filter(|b| b.visible) {
        let Some(built) = cache.get(b.id) else {
            continue;
        };
        let wx = b.world_xform();
        let size = (built.bounds.1 - built.bounds.0).length() * wx.s;
        let hidden = |a: Vec3, c: Vec3| {
            ray.is_some_and(|(eye, dir, hit)| {
                let far = |x: Vec3| (x - eye).dot(dir) / dir.length();
                let x = nearest_to_ray(a, c, eye, dir);
                hit.is_some_and(|h| far(x) > far(h) + 1e-2 * size)
            })
        };
        for (ei, poly) in built.edge_polys.iter().enumerate() {
            for w in poly.windows(2) {
                let (a, c) = (wx.point(w[0]), wx.point(w[1]));
                let (Some(p), Some(q)) = (project(a), project(c)) else {
                    continue;
                };
                let (dx, dy) = (q[0] - p[0], q[1] - p[1]);
                let l2 = dx * dx + dy * dy;
                let t = if l2 > 0.0 {
                    (((cursor[0] - p[0]) * dx + (cursor[1] - p[1]) * dy) / l2).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                let d = (cursor[0] - p[0] - t * dx).hypot(cursor[1] - p[1] - t * dy);
                if d <= tolerance_px
                    && best.is_none_or(|(bd, _)| d < bd)
                    && !hidden(a, c)
                    && allow(b.id, ei)
                {
                    best = Some((d, (b.id, ei)));
                }
            }
        }
    }
    best.map(|(_, e)| e)
}

/// The curve body drawn nearest to the cursor within `tolerance_px`, unless it lies behind
/// the surface point `hit` of the view ray from `eye` along `dir`.
pub fn pick_wire(
    bodies: &[Body],
    cache: &BuiltCache,
    project: &dyn Fn(Vec3) -> Option<[f64; 2]>,
    cursor: [f64; 2],
    tolerance_px: f64,
    (eye, dir, hit): (Vec3, Vec3, Option<Vec3>),
) -> Option<u64> {
    let mut best: Option<(f64, u64)> = None;
    for b in bodies.iter().filter(|b| b.visible) {
        let Some(built) = cache.get(b.id).filter(|c| c.is_wire()) else {
            continue;
        };
        let wx = b.world_xform();
        let size = (built.bounds.1 - built.bounds.0).length() * wx.s;
        for w in built.edges.iter() {
            let [a, c] = w.map(|p| wx.point(p));
            let (Some(p), Some(q)) = (project(a), project(c)) else {
                continue;
            };
            let (dx, dy) = (q[0] - p[0], q[1] - p[1]);
            let l2 = dx * dx + dy * dy;
            let t = if l2 > 0.0 {
                (((cursor[0] - p[0]) * dx + (cursor[1] - p[1]) * dy) / l2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let d = (cursor[0] - p[0] - t * dx).hypot(cursor[1] - p[1] - t * dy);
            // (one that lies on a surface is in front of it)
            let far = |x: Vec3| (x - eye).dot(dir) / dir.length();
            let on = nearest_to_ray(a, c, eye, dir);
            let hidden = hit.is_some_and(|h| far(on) > far(h) + 1e-2 * size);
            if d <= tolerance_px && !hidden && best.is_none_or(|(bd, _)| d < bd) {
                best = Some((d, b.id));
            }
        }
    }
    best.map(|(_, id)| id)
}

/// Snap target for measuring: the nearest edge end point within `corner_px` of the cursor,
/// else the nearest point on an edge within `edge_px`, as a world position.
pub fn pick_snap(
    bodies: &[Body],
    cache: &BuiltCache,
    project: &dyn Fn(Vec3) -> Option<[f64; 2]>,
    cursor: [f64; 2],
    corner_px: f64,
    edge_px: f64,
) -> Option<Vec3> {
    let dist = |s: [f64; 2]| (s[0] - cursor[0]).hypot(s[1] - cursor[1]);
    let mut corner: Option<(f64, Vec3)> = None;
    let mut on_edge: Option<(f64, Vec3)> = None;
    for b in bodies.iter().filter(|b| b.visible) {
        let Some(built) = cache.get(b.id) else {
            continue;
        };
        let wx = b.world_xform();
        for poly in &built.edge_polys {
            for end in [poly.first(), poly.last()].into_iter().flatten() {
                let w = wx.point(*end);
                if let Some(d) = project(w).map(dist) {
                    if d <= corner_px && corner.is_none_or(|(bd, _)| d < bd) {
                        corner = Some((d, w));
                    }
                }
            }
            for seg in poly.windows(2) {
                let (a, c) = (wx.point(seg[0]), wx.point(seg[1]));
                let (Some(p), Some(q)) = (project(a), project(c)) else {
                    continue;
                };
                let (dx, dy) = (q[0] - p[0], q[1] - p[1]);
                let l2 = dx * dx + dy * dy;
                let t = if l2 > 0.0 {
                    (((cursor[0] - p[0]) * dx + (cursor[1] - p[1]) * dy) / l2).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                let d = dist([p[0] + t * dx, p[1] + t * dy]);
                if d <= edge_px && on_edge.is_none_or(|(bd, _)| d < bd) {
                    on_edge = Some((d, drawn_at(a, c, t, project)));
                }
            }
        }
    }
    corner.or(on_edge).map(|(_, w)| w)
}

/// Nearest body hit by a world-space ray (Möller–Trumbore against every triangle).
#[cfg(test)]
pub fn pick(bodies: &[Body], cache: &BuiltCache, origin: Vec3, dir: Vec3) -> Option<u64> {
    pick_hit(bodies, cache, origin, dir).map(|(id, _)| id)
}

/// Nearest hit as `(body id, point on the surface)`.
pub fn pick_hit(
    bodies: &[Body],
    cache: &BuiltCache,
    origin: Vec3,
    dir: Vec3,
) -> Option<(u64, Vec3)> {
    pick_tri(bodies, cache, origin, dir).map(|(id, _, t)| (id, origin + dir * t))
}

/// Nearest hit as `(body id, triangle index, ray parameter)`.
fn pick_tri(
    bodies: &[Body],
    cache: &BuiltCache,
    origin: Vec3,
    dir: Vec3,
) -> Option<(u64, usize, f64)> {
    let mut best: Option<(f64, u64, usize)> = None;
    for b in bodies.iter().filter(|b| b.visible) {
        let Some(built) = cache.get(b.id) else {
            continue;
        };
        let wx = b.world_xform();
        // a body whose box the ray misses, or meets only past the nearest hit, is passed by
        // without its triangles (thousands of bodies, a ray meets few)
        match ray_box(origin, dir, world_box(&wx, built.bounds)) {
            None => continue,
            Some(near) if best.is_some_and(|(bd, _, _)| near > bd) => continue,
            _ => {}
        }
        let m = &built.mesh;
        for t in 0..m.triangles.len() {
            let [a, bb, c] = m.triangle_vertices(t).map(|v| wx.point(v));
            if let Some(d) = ray_triangle(origin, dir, a, bb, c) {
                if best.is_none_or(|(bd, _, _)| d < bd) {
                    best = Some((d, b.id, t));
                }
            }
        }
    }
    best.map(|(t, id, tri)| (id, tri, t))
}

/// The box in world space holding the local box `(lo, hi)` placed by `wx` (its corners').
fn world_box(wx: &Xform, (lo, hi): (Vec3, Vec3)) -> (Vec3, Vec3) {
    let mut out = (
        Vec3::new(f64::MAX, f64::MAX, f64::MAX),
        Vec3::new(f64::MIN, f64::MIN, f64::MIN),
    );
    for k in 0..8 {
        let p = wx.point(Vec3::new(
            if k & 1 == 0 { lo.x } else { hi.x },
            if k & 2 == 0 { lo.y } else { hi.y },
            if k & 4 == 0 { lo.z } else { hi.z },
        ));
        out.0 = Vec3::new(out.0.x.min(p.x), out.0.y.min(p.y), out.0.z.min(p.z));
        out.1 = Vec3::new(out.1.x.max(p.x), out.1.y.max(p.y), out.1.z.max(p.z));
    }
    out
}

/// Where along the ray (`origin + t dir`, t >= 0) it enters the box, if it meets it; a hair
/// is added round the box so that hits on its faces are not lost.
fn ray_box(origin: Vec3, dir: Vec3, (lo, hi): (Vec3, Vec3)) -> Option<f64> {
    if lo.x > hi.x {
        // an empty mesh's box
        return None;
    }
    let pad = 1e-9 * (hi - lo).length().max(1e-9);
    let (mut near, mut far) = (0.0f64, f64::INFINITY);
    for (o, d, l, h) in [
        (origin.x, dir.x, lo.x - pad, hi.x + pad),
        (origin.y, dir.y, lo.y - pad, hi.y + pad),
        (origin.z, dir.z, lo.z - pad, hi.z + pad),
    ] {
        if d.abs() < 1e-300 {
            if o < l || o > h {
                return None;
            }
            continue;
        }
        let (a, b) = ((l - o) / d, (h - o) / d);
        near = near.max(a.min(b));
        far = far.min(a.max(b));
        if near > far {
            return None;
        }
    }
    Some(near)
}

/// The B-Rep face under the ray: `(body id, face index, world point)`.
pub fn pick_face(
    bodies: &[Body],
    cache: &BuiltCache,
    origin: Vec3,
    dir: Vec3,
) -> Option<(u64, usize, Vec3)> {
    let (id, tri, t) = pick_tri(bodies, cache, origin, dir)?;
    let face = *cache.get(id)?.tri_face.get(tri)? as usize;
    Some((id, face, origin + dir * t))
}

/// The bodies joined to body `id` through mates, itself among them (indices).
pub fn mate_group(bodies: &[Body], id: u64) -> Vec<usize> {
    let Some(start) = bodies.iter().position(|b| b.id == id) else {
        return Vec::new();
    };
    let mut group = vec![start];
    let mut k = 0;
    while k < group.len() {
        let b = &bodies[group[k]];
        for (j, other) in bodies.iter().enumerate() {
            let joined = b.mates.iter().any(|m| m.to == other.id)
                || other.mates.iter().any(|m| m.to == b.id)
                || (b.unit().is_some() && b.unit() == other.unit());
            if joined && !group.contains(&j) {
                group.push(j);
            }
        }
        k += 1;
    }
    group.sort_unstable();
    group
}

/// Body `i` with those that move as one with it, by their indices: it is first.
fn unit_of(bodies: &[Body], i: usize) -> Vec<usize> {
    let unit = bodies[i].unit();
    let others = bodies.iter().enumerate();
    let others = others.filter(|(k, b)| *k != i && unit.is_some() && b.unit() == unit);
    std::iter::once(i).chain(others.map(|(k, _)| k)).collect()
}

/// Body `id` was moved by hand from where it stood (`pos`, `rot` before): the bodies joined
/// to it through mates go with it as one rigid group, so its mates keep holding instead of
/// pulling it back.
pub fn move_group(bodies: &mut [Body], id: u64, pos: [f64; 3], rot: [f64; 3]) {
    let Some(i) = bodies.iter().position(|b| b.id == id) else {
        return;
    };
    let was = Body {
        pos,
        rot,
        ..bodies[i].clone()
    };
    take_along(bodies, &was, i, &mate_group(bodies, id));
}

/// Body `i` stood where `was` stands: the others of `group` make the move it made.
fn take_along(bodies: &mut [Body], was: &Body, i: usize, group: &[usize]) {
    if group == [i] {
        return;
    }
    // the motion: q about the origin, then t
    let (r0, r1) = (was.rot_matrix(), bodies[i].rot_matrix());
    let mut q = [[0.0; 3]; 3];
    for (a, row) in q.iter_mut().enumerate() {
        for (b, e) in row.iter_mut().enumerate() {
            *e = (0..3).map(|k| r1[a][k] * r0[b][k]).sum();
        }
    }
    let turn = |v: Vec3| {
        Vec3::new(
            q[0][0] * v.x + q[0][1] * v.y + q[0][2] * v.z,
            q[1][0] * v.x + q[1][1] * v.y + q[1][2] * v.z,
            q[2][0] * v.x + q[2][1] * v.y + q[2][2] * v.z,
        )
    };
    let t = bodies[i].offset() - turn(was.offset());
    for &j in group {
        if j == i {
            continue;
        }
        let b = &mut bodies[j];
        let r = b.rot_matrix();
        let mut m = [[0.0; 3]; 3];
        for (a, row) in m.iter_mut().enumerate() {
            for (c, e) in row.iter_mut().enumerate() {
                *e = (0..3).map(|k| q[a][k] * r[k][c]).sum();
            }
        }
        let p = turn(b.offset()) + t;
        b.rot = euler_from_matrix(&m);
        b.pos = [p.x, p.y, p.z];
    }
}

/// World-space plane of a planar face (outward normal), as a sketch plane.
pub fn face_plane(body: &Body, built: &Built, face: usize) -> Option<crate::sketch::SketchPlane> {
    let part = built.part.as_ref()?;
    let f = part.faces.get(face)?;
    let (surface, turned) = f.surface.plain()?;
    let nurbix_brep::Surface::Plane(fr) = &*surface else {
        return None;
    };
    let wx = body.world_xform();
    let n = wx.dir(fr.z * if f.same_sense != turned { 1.0 } else { -1.0 });
    let (o, x) = (wx.point(fr.o), wx.dir(fr.x));
    let u = |v: Vec3| {
        let l = v.length();
        [v.x / l, v.y / l, v.z / l]
    };
    Some(crate::sketch::SketchPlane::Custom {
        origin: [o.x, o.y, o.z],
        normal: u(n),
        x: u(x),
    })
}

fn ray_triangle(o: Vec3, d: Vec3, a: Vec3, b: Vec3, c: Vec3) -> Option<f64> {
    let (e1, e2) = (b - a, c - a);
    let p = d.cross(e2);
    let det = e1.dot(p);
    if det.abs() < 1e-14 {
        return None;
    }
    let inv = 1.0 / det;
    let t0 = o - a;
    let u = t0.dot(p) * inv;
    if !(0.0..=1.0).contains(&u) {
        return None;
    }
    let q = t0.cross(e1);
    let v = d.dot(q) * inv;
    if v < 0.0 || u + v > 1.0 {
        return None;
    }
    let t = e2.dot(q) * inv;
    (t > 1e-9).then_some(t)
}

/// Merge all visible bodies (with their offsets) into one mesh for export.
pub fn export_mesh(bodies: &[Body], cache: &BuiltCache) -> TriMesh {
    let mut out = TriMesh::default();
    for b in bodies.iter().filter(|b| b.visible) {
        let Some(built) = cache.get(b.id) else {
            continue;
        };
        let wx = b.world_xform();
        let mut m = TriMesh {
            vertices: built.mesh.vertices.iter().map(|v| wx.point(*v)).collect(),
            normals: Vec::new(),
            triangles: built.mesh.triangles.clone(),
        };
        m.normals.clear();
        out.append(&m);
    }
    out
}

#[cfg(test)]
mod tests {
    /// A plate with `n` holes, each a step of its history.
    fn drilled_plate(n: usize) -> Geometry {
        let mut g = Geometry::Box {
            sx: 200.0,
            sy: 100.0,
            sz: 20.0,
        };
        for i in 0..n {
            let (x, y) = (10.0 + 20.0 * (i % 10) as f64, 12.0 + 25.0 * (i / 10) as f64);
            g = Geometry::Boolean {
                a: Arc::new(Operand {
                    geom: g,
                    xf: Xform::IDENTITY,
                }),
                b: Arc::new(Operand {
                    geom: Geometry::Cylinder { r: 4.0, h: 40.0 },
                    xf: Xform::translation(Vec3::new(x, y, -5.0)),
                }),
                op: nurbix_mesh::csg::BoolOp::Subtract,
            };
        }
        g
    }

    #[test]
    fn a_copy_shares_what_is_built_until_either_changes() {
        let ball = Geometry::Sphere { r: 2.0 };
        let (a, mut b) = (body(1, ball.clone(), [0.0; 3]), body(2, ball, [5.0; 3]));
        let mut cache = BuiltCache::default();
        refresh_cache(std::slice::from_ref(&a), &mut cache);
        cache.same_shape(&a, b.id, b.rev);
        assert!(cache.holds(&[a.clone(), b.clone()]));
        assert!(Arc::ptr_eq(cache.get(1).unwrap(), cache.get(2).unwrap()));
        b.rev = 3;
        assert!(!cache.holds(&[a, b.clone()]));
        // a copy of something not built yet is built like anything else
        let mut empty = BuiltCache::default();
        empty.same_shape(&b, 9, 9);
        assert!(empty.get(9).is_none());
    }

    #[test]
    fn many_threads_ask_for_the_measures_of_one_part_and_none_waits_for_itself() {
        use rayon::prelude::*;
        // (an assembly's bodies that are the same part have one [`Built`]; reading its measures
        // for all of them at once came to a stand now and then)
        let (done, wait) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let plate = build(&drilled_plate(6)).part.unwrap();
            for _ in 0..300 {
                let built = Arc::new(build(&Geometry::Brep(plate.clone())));
                let same: Vec<_> = (0..64).map(|_| built.clone()).collect();
                let all: Vec<f64> = same.par_iter().map(|b| b.measures().volume).collect();
                assert!(all.iter().all(|v| *v == all[0]));
            }
            let _ = done.send(());
        });
        wait.recv_timeout(std::time::Duration::from_secs(60))
            .expect("the measures of one part are waited for for ever");
    }

    #[test]
    fn an_edited_step_is_computed_anew_and_the_others_are_kept() {
        let mut g = drilled_plate(6);
        let hole = std::f64::consts::PI * 16.0 * 20.0;
        let volume = |g: &Geometry| build(g).measures().volume;
        let near = |got: f64, want: f64| assert!((got - want).abs() < 1e-5 * want, "{got} {want}");
        near(volume(&g), 400_000.0 - 6.0 * hole);
        // the first hole, deep in the history, edited where it is (its steps not shared)
        let mut at = &mut g;
        for _ in 0..5 {
            let Geometry::Boolean { a, .. } = at else {
                unreachable!()
            };
            at = &mut Arc::make_mut(a).geom;
        }
        let Geometry::Boolean { b, .. } = at else {
            unreachable!()
        };
        Arc::make_mut(b).geom = Geometry::Cylinder { r: 8.0, h: 40.0 };
        near(volume(&g), 400_000.0 - 9.0 * hole);
        // unchanged steps are the very same solids
        let Geometry::Boolean { a, .. } = &g else {
            unreachable!()
        };
        assert!(Arc::ptr_eq(&evaluated(a).unwrap(), &evaluated(a).unwrap()));
    }

    #[test]
    fn a_body_that_cannot_be_built_says_so_once() {
        // (a mesh whose triangle names a corner that is not there: the mesher panics)
        let broken = Geometry::Mesh(Arc::new(TriMesh {
            vertices: vec![Vec3::ZERO],
            normals: Vec::new(),
            triangles: vec![[0, 7, 9]],
        }));
        let built = build_safely(&broken);
        assert!(built.error.is_some());
        assert!(built.mesh.triangles.is_empty());
    }

    use super::*;

    fn body(id: u64, geom: Geometry, pos: [f64; 3]) -> Body {
        Body {
            id,
            name: format!("b{id}"),
            geom,
            xf: Xform::IDENTITY,
            rot: [0.0; 3],
            pos,
            color: [0.5; 3],
            density: 1.0,
            mates: Vec::new(),
            visible: true,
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
    fn picking_passes_by_the_bodies_whose_boxes_the_ray_misses() {
        let b = (Vec3::new(0.0, 0.0, 0.0), Vec3::new(2.0, 1.0, 1.0));
        let down = Vec3::new(0.0, 0.0, -1.0);
        let near = ray_box(Vec3::new(1.0, 0.5, 5.0), down, b).unwrap();
        assert!((near - 4.0).abs() < 1e-6, "{near}");
        assert_eq!(ray_box(Vec3::new(3.0, 0.5, 5.0), down, b), None);
        // pointing away, and starting inside
        assert_eq!(ray_box(Vec3::new(1.0, 0.5, 5.0), -down, b), None);
        assert_eq!(ray_box(Vec3::new(1.0, 0.5, 0.5), down, b), Some(0.0));
        // a ray along a face of the box is not lost
        assert!(ray_box(Vec3::new(2.0, 0.5, 5.0), down, b).is_some());
        // the box of a placed body is the placed corners'
        let wx = Xform::translation(Vec3::new(10.0, 0.0, 0.0));
        let (lo, hi) = world_box(&wx, b);
        assert!((lo - Vec3::new(10.0, 0.0, 0.0)).length() < 1e-12);
        assert!((hi - Vec3::new(12.0, 1.0, 1.0)).length() < 1e-12);
        // many bodies in a row: the one under the ray is found, the nearest of two stacked
        let mut bodies: Vec<Body> = (0..50)
            .map(|i| {
                body(
                    i + 1,
                    Geometry::Box {
                        sx: 1.0,
                        sy: 1.0,
                        sz: 1.0,
                    },
                    [i as f64 * 3.0, 0.0, 0.0],
                )
            })
            .collect();
        bodies.push(body(
            99,
            Geometry::Box {
                sx: 1.0,
                sy: 1.0,
                sz: 1.0,
            },
            [30.0, 0.0, 2.0],
        ));
        let mut cache = BuiltCache::default();
        refresh_cache(&bodies, &mut cache);
        assert_eq!(
            pick(&bodies, &cache, Vec3::new(21.5, 0.5, 9.0), down),
            Some(8)
        );
        assert_eq!(
            pick(&bodies, &cache, Vec3::new(30.5, 0.5, 9.0), down),
            Some(99)
        );
        assert_eq!(pick(&bodies, &cache, Vec3::new(31.5, 0.5, 9.0), down), None);
    }

    #[test]
    fn reference_planes_axes_and_points_are_made_as_asked() {
        let z = Vec3::new(0.0, 0.0, 1.0);
        let x = Vec3::new(1.0, 0.0, 0.0);
        // 5 above the XY plane
        let Some(RefKind::Plane { origin, normal, .. }) =
            RefKind::offset_plane(Vec3::ZERO, z, x, 5.0)
        else {
            panic!()
        };
        assert_eq!((origin, normal), ([0.0, 0.0, 5.0], [0.0, 0.0, 1.0]));
        // the XY plane turned 90° about the X axis is the XZ plane
        let Some(RefKind::Plane { normal, .. }) = RefKind::turned_plane(z, x, Vec3::ZERO, x, 90.0)
        else {
            panic!()
        };
        assert!(
            (normal[1] + 1.0).abs() < 1e-12 && normal[2].abs() < 1e-12,
            "{normal:?}"
        );
        // through three points; not through three on a line
        let Some(RefKind::Plane { normal, .. }) = RefKind::plane_through(
            Vec3::new(0.0, 0.0, 2.0),
            Vec3::new(1.0, 0.0, 2.0),
            Vec3::new(0.0, 1.0, 2.0),
        ) else {
            panic!()
        };
        assert_eq!(normal, [0.0, 0.0, 1.0]);
        assert!(RefKind::plane_through(Vec3::ZERO, x, x * 2.0).is_none());
        // an axis through two points; a sketch plane only from a plane
        let axis = RefKind::axis_through(Vec3::ZERO, Vec3::new(0.0, 3.0, 0.0)).unwrap();
        assert_eq!(
            axis,
            RefKind::Axis {
                point: [0.0; 3],
                dir: [0.0, 1.0, 0.0]
            }
        );
        assert!(axis.sketch_plane().is_none());
        assert!(RefKind::axis_through(x, x).is_none());
        assert_eq!(axis.lines(10.0, Vec3::ZERO).len(), 2);
    }

    #[test]
    fn a_body_split_by_a_plane_falls_into_its_two_halves() {
        let mut b = body(
            1,
            Geometry::Box {
                sx: 10.0,
                sy: 10.0,
                sz: 10.0,
            },
            [0.0; 3],
        );
        b.rot = [0.0, 0.0, 90.0];
        b.pos = [10.0, 0.0, 0.0];
        let mut cache = BuiltCache::default();
        refresh_cache(std::slice::from_ref(&b), &mut cache);
        let built = cache.get(1).unwrap().clone();
        // turned a quarter about Z and moved, the box spans x 0..10: cut at x = 4
        let (plus, minus) = split_by_plane(
            &b,
            &built,
            Vec3::new(4.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
        );
        let halves = vec![body(2, plus, [0.0; 3]), body(3, minus, [0.0; 3])];
        refresh_cache(&halves, &mut cache);
        let vol = |id| cache.get(id).unwrap().volume;
        assert!((vol(2) - 600.0).abs() < 1e-6, "{}", vol(2));
        assert!((vol(3) - 400.0).abs() < 1e-6, "{}", vol(3));
        // both are exact B-Reps
        assert!(cache.get(2).unwrap().part.is_some() && cache.get(3).unwrap().part.is_some());
    }

    #[test]
    fn an_exploded_view_moves_bodies_away_from_the_middle_and_leaves_the_model() {
        let cube = || Geometry::Box {
            sx: 2.0,
            sy: 2.0,
            sz: 2.0,
        };
        let bodies = vec![
            body(1, cube(), [0.0; 3]),
            body(2, cube(), [10.0, 0.0, 0.0]),
            body(3, cube(), [20.0, 0.0, 4.0]),
        ];
        let mut cache = BuiltCache::default();
        refresh_cache(&bodies, &mut cache);
        let out = exploded(&bodies, &cache, 1.0, [true; 3]);
        // centres at x 1, 11, 21 (middle 11) and z 1, 1, 5 (middle 3): twice as far out
        assert_eq!(out[0].pos, [-10.0, 0.0, -2.0]);
        assert_eq!(out[1].pos, [10.0, 0.0, -2.0]);
        assert_eq!(out[2].pos, [30.0, 0.0, 6.0]);
        // along Z only
        let out = exploded(&bodies, &cache, 0.5, [false, false, true]);
        assert_eq!(out[0].pos, [0.0, 0.0, -1.0]);
        assert_eq!(out[2].pos, [20.0, 0.0, 5.0]);
        // hidden bodies neither move nor count; nothing to explode with one body
        let mut some = bodies.clone();
        some[1].visible = false;
        some[2].visible = false;
        assert_eq!(exploded(&some, &cache, 1.0, [true; 3])[0].pos, [0.0; 3]);
        // the model stays where it was
        assert_eq!(bodies[0].pos, [0.0; 3]);
    }

    #[test]
    fn overlapping_bodies_clash_by_their_shared_volume_and_touching_ones_do_not() {
        let cube = || Geometry::Box {
            sx: 10.0,
            sy: 10.0,
            sz: 10.0,
        };
        let bodies = vec![
            body(1, cube(), [0.0; 3]),
            // half inside the first
            body(2, cube(), [5.0, 0.0, 0.0]),
            // against the second's far face: touching only
            body(3, cube(), [15.0, 0.0, 0.0]),
            // well away
            body(4, cube(), [0.0, 40.0, 0.0]),
        ];
        let mut cache = BuiltCache::default();
        refresh_cache(&bodies, &mut cache);
        let report = interferences(&bodies, &cache);
        assert_eq!(report.bodies, 4);
        assert_eq!(report.unjudged, 0);
        assert_eq!(
            report.clashes.len(),
            1,
            "{:?}",
            report
                .clashes
                .iter()
                .map(|c| (c.a, c.b, c.volume))
                .collect::<Vec<_>>()
        );
        let c = &report.clashes[0];
        assert_eq!((c.a, c.b), (1, 2));
        assert!((c.volume - 500.0).abs() < 1e-6 * 500.0, "{}", c.volume);
        // hidden bodies are left out
        let mut hidden = bodies.clone();
        hidden[1].visible = false;
        assert!(interferences(&hidden, &cache).clashes.is_empty());
    }

    #[test]
    fn a_body_of_touching_solids_is_judged_by_each_of_them() {
        let cube = |x: f64| {
            let p = nurbix_brep::primitives::box_part(10.0, 10.0, 10.0);
            p.transformed(&Xform::translation(Vec3::new(x, 0.0, 0.0)))
        };
        let two = nurbix_brep::joined(&[&cube(0.0), &cube(10.0)]);
        let post = Geometry::Box {
            sx: 4.0,
            sy: 4.0,
            sz: 30.0,
        };
        let bodies = vec![
            body(1, Geometry::Brep(Arc::new(two)), [0.0; 3]),
            // through both cubes, from the one into the other
            body(2, post.clone(), [8.0, 3.0, -10.0]),
            body(3, post, [20.0, 3.0, -10.0]),
        ];
        let mut cache = BuiltCache::default();
        refresh_cache(&bodies, &mut cache);
        let report = interferences(&bodies, &cache);
        assert_eq!((report.unjudged, report.clashes.len()), (0, 1));
        let v = report.clashes[0].volume;
        assert!((v - 160.0).abs() < 1e-3, "{v}");
    }

    #[test]
    fn a_shaft_in_its_bore_is_no_clash_and_a_thicker_one_is() {
        let ring = |id, r: f64| {
            let of = |r: f64, h: f64, z: f64| {
                Arc::new(Operand {
                    geom: Geometry::Cylinder { r, h },
                    xf: Xform::translation(Vec3::new(0.0, 0.0, z)),
                })
            };
            let geom = Geometry::Boolean {
                a: of(20.0, 15.0, 0.0),
                b: of(r, 17.0, -1.0),
                op: nurbix_mesh::csg::BoolOp::Subtract,
            };
            body(id, geom, [0.0, 0.0, 10.0])
        };
        let shaft = |r: f64| {
            let mut b = body(1, Geometry::Cylinder { r, h: 60.0 }, [0.0; 3]);
            // (its triangles lie otherwise than the bore's)
            b.rot = [0.0, 0.0, 7.0];
            b
        };
        let found = |r: f64| {
            let bodies = vec![shaft(r), ring(2, 12.5)];
            let mut cache = BuiltCache::default();
            refresh_cache(&bodies, &mut cache);
            let report = interferences(&bodies, &cache);
            assert_eq!(report.unjudged, 0);
            report.clashes.len()
        };
        assert_eq!(found(12.5), 0);
        // two hundredths too thick, as for a press fit
        assert_eq!(found(12.51), 1);
        assert_eq!(found(12.7), 1);
        assert_eq!(found(12.49), 0);
    }

    #[test]
    fn draft_is_judged_by_the_angle_from_the_parting_plane() {
        let up = Vec3::new(0.0, 0.0, 1.0);
        let min = 1f64.to_radians().sin();
        assert_eq!(draft_class(up, up, min), 0);
        assert_eq!(draft_class(up * -1.0, up, min), 1);
        assert_eq!(draft_class(Vec3::new(1.0, 0.0, 0.0), up, min), 2);
        // a wall leaning 2 degrees releases, half a degree needs draft
        let wall = |deg: f64| Vec3::new(deg.to_radians().cos(), 0.0, deg.to_radians().sin());
        assert_eq!(draft_class(wall(2.0), up, min), 0);
        assert_eq!(draft_class(wall(0.5), up, min), 2);
        assert_eq!(draft_class(wall(-2.0), up, min), 1);
        assert_eq!(draft_class(Vec3::ZERO, up, min), 2);
    }

    #[test]
    fn draft_areas_and_colours_split_a_box_by_its_faces_as_placed() {
        let block = Geometry::Box {
            sx: 10.0,
            sy: 20.0,
            sz: 30.0,
        };
        let up = Vec3::new(0.0, 0.0, 1.0);
        let bodies = vec![body(1, block.clone(), [0.0; 3])];
        let mut cache = BuiltCache::default();
        refresh_cache(&bodies, &mut cache);
        let a = draft_areas(&bodies, &cache, up, 1.0);
        let near = |a: [f64; 3], b: [f64; 3]| (0..3).all(|k| (a[k] - b[k]).abs() < 1e-6);
        assert!(near(a, [200.0, 200.0, 1800.0]), "{a:?}");
        // turned a quarter about X, the faces that looked along Y look along Z
        let mut turned = bodies.clone();
        turned[0].rot = [90.0, 0.0, 0.0];
        let a = draft_areas(&turned, &cache, up, 1.0);
        assert!(near(a, [300.0, 300.0, 1600.0]), "{a:?}");
        // per vertex: the top's colour on the top, the bottom's below, the sides' between
        let built = cache.get(1).unwrap();
        let cols = draft_colors(&built.mesh, &bodies[0].world_xform(), up, 1.0);
        let (lo, hi) = built.bounds;
        for (v, (c, n)) in built
            .mesh
            .vertices
            .iter()
            .zip(cols.iter().zip(&built.mesh.normals))
        {
            let want = if n.z > 0.5 {
                0
            } else if n.z < -0.5 {
                1
            } else {
                2
            };
            assert_eq!(*c, DRAFT_COLORS[want], "{v:?} {n:?}");
            assert!(v.z >= lo.z - 1e-9 && v.z <= hi.z + 1e-9);
        }
    }

    #[test]
    fn bodies_shown_as_they_are_are_placements_of_one_mesh() {
        // forty placements of one imported part, turned and scaled as STEP instances come; the
        // picked one is drawn flat (its own colour), the rest as one instanced draw
        let part = Arc::new(prim::torus_part(10.0, 3.0));
        let bodies: Vec<Body> = (0..40u64)
            .map(|i| Body {
                xf: Xform {
                    s: 25.4,
                    ..Xform::rotation_about(Vec3::new(0.0, 0.6, 0.8), i as f64 * 0.1)
                },
                rot: [10.0 * i as f64, 0.0, 5.0],
                ..body(
                    i + 1,
                    Geometry::Brep(part.clone()),
                    [i as f64 * 30.0, 2.0, -1.0],
                )
            })
            .collect();
        let mut cache = BuiltCache::default();
        refresh_cache(&bodies, &mut cache);
        let mesh = cache.get(1).unwrap().mesh.clone();
        let s = assemble_scene(
            &bodies,
            &cache,
            &[7],
            None,
            None,
            Analysis::Off,
            &CurvCache::new(),
            &Pmi::new(),
            None,
            None,
        );
        assert_eq!(s.instanced.len(), 1);
        let draw = &s.instanced[0];
        assert_eq!(draw.instances.len(), 39);
        assert_eq!(
            s.tris.len(),
            mesh.vertices.len(),
            "only the picked body is flat"
        );
        // every placement puts the mesh where the body's transform does
        let others = bodies.iter().filter(|b| b.id != 7);
        for (inst, b) in draw.instances.iter().zip(others) {
            let wx = b.world_xform();
            for v in mesh.vertices.iter().step_by(97) {
                let q = [v.x as f32, v.y as f32, v.z as f32, 1.0];
                let row = |r: [f32; 4]| (0..4).map(|k| r[k] * q[k]).sum::<f32>() as f64;
                let got = Vec3::new(row(inst.rows[0]), row(inst.rows[1]), row(inst.rows[2]));
                let want = wx.point(*v);
                assert!(
                    (got - want).length() < 1e-4 * want.length().max(1.0),
                    "{got:?} vs {want:?}"
                );
            }
            assert_eq!(inst.color[..3], b.color);
        }
    }

    #[test]
    fn aligning_axes_puts_the_axis_on_the_target_line_and_keeps_the_height() {
        let (lp, ld) = (Vec3::new(1.0, 2.0, 3.0), Vec3::new(0.0, 0.0, 1.0));
        let target = (Vec3::new(10.0, 10.0, 0.0), Vec3::new(1.0, 0.0, 0.0));
        let mut b = body(1, Geometry::Sphere { r: 1.0 }, [3.0, -1.0, 2.0]);
        for rot in [[0.0; 3], [30.0, 40.0, 50.0]] {
            b.rot = rot;
            let w = b.world_xform();
            let (p, d) = (w.point(lp), w.dir(ld));
            let moved = b.aligned_axis(p, d, target.0, target.1, Vec3::ZERO);
            let w = moved.world_xform();
            let (p2, d2) = (w.point(lp), w.dir(ld));
            // parallel to the target and on its line (y = z = 10)
            assert!(d2.cross(target.1).length() < 1e-9, "{rot:?}: {d2:?}");
            assert!(
                (p2.y - 10.0).abs() < 1e-9 && (p2.z - 0.0).abs() < 1e-9,
                "{p2:?}"
            );
            // the height along the axis is the one the point had (before the turn it was p.x
            // when already along x; in general the projection onto the target)
            let along = (p - target.0).dot(target.1);
            assert!(((p2 - target.0).dot(target.1) - along).abs() < 1e-9);
        }
    }

    #[test]
    fn a_standing_mate_follows_the_body_it_is_mated_to() {
        let mut anchor = body(1, Geometry::Sphere { r: 1.0 }, [0.0, 0.0, 0.0]);
        anchor.rot = [10.0, 20.0, 30.0];
        let loose = body(2, Geometry::Sphere { r: 1.0 }, [40.0, 5.0, -7.0]);
        // faces: the anchor's top (local z = 2, normal +z), the other body's bottom (z = 0, -z)
        let aw = anchor.world_xform();
        let anchor_face = (
            aw.point(Vec3::new(0.0, 0.0, 2.0)),
            aw.dir(Vec3::new(0.0, 0.0, 1.0)),
        );
        let lw = loose.world_xform();
        let own = (lw.point(Vec3::ZERO), lw.dir(Vec3::new(0.0, 0.0, -1.0)));
        let mate = loose.mate_to(MateKind::Face, own, &anchor, anchor_face);
        let mut bodies = vec![
            anchor,
            Body {
                mates: vec![mate],
                ..loose
            },
        ];
        assert!(
            solve_mates(&mut bodies),
            "the mate pulls the body into place"
        );
        let check = |bodies: &[Body]| {
            let a = bodies[0].world_xform();
            let b = bodies[1].world_xform();
            let top = a.point(Vec3::new(0.0, 0.0, 2.0));
            let bottom = b.point(Vec3::ZERO);
            assert!((top - bottom).length() < 1e-9, "{top:?} {bottom:?}");
            let up = a.dir(Vec3::new(0.0, 0.0, 1.0));
            let down = b.dir(Vec3::new(0.0, 0.0, -1.0));
            assert!((up + down).length() < 1e-9);
        };
        check(&bodies);
        assert!(!solve_mates(&mut bodies), "already satisfied");
        // moving the anchor drags the mated body along
        bodies[0].pos = [5.0, -3.0, 8.0];
        bodies[0].rot = [70.0, 0.0, 15.0];
        assert!(solve_mates(&mut bodies));
        check(&bodies);
    }

    /// A mate of `kind` between features given in the bodies' own frames.
    fn mate_of(
        kind: MateKind,
        own: ([f64; 3], [f64; 3]),
        to: u64,
        anchor: ([f64; 3], [f64; 3]),
        gap: f64,
    ) -> Mate {
        Mate {
            kind,
            origin: own.0,
            dir: own.1,
            to,
            to_origin: anchor.0,
            to_dir: anchor.1,
            gap,
            twist: None,
            limits: None,
            along: 0.0,
            follow: None,
            on: Default::default(),
            track: None,
        }
    }

    #[test]
    fn several_mates_place_a_body_together() {
        // a block put into the corner of a plate: its bottom on the plate's top, two of its
        // sides flush with two of the plate's (points and normals in each body's own frame)
        let mut plate = body(1, Geometry::Sphere { r: 1.0 }, [3.0, -2.0, 1.0]);
        plate.rot = [0.0, 0.0, 25.0];
        let mut block = body(2, Geometry::Sphere { r: 1.0 }, [30.0, 12.0, -8.0]);
        block.rot = [40.0, -20.0, 75.0];
        block.mates = vec![
            mate_of(
                MateKind::Face,
                ([5.0, 5.0, 0.0], [0.0, 0.0, -1.0]),
                1,
                ([20.0, 15.0, 10.0], [0.0, 0.0, 1.0]),
                0.0,
            ),
            mate_of(
                MateKind::Flush,
                ([0.0, 5.0, 5.0], [-1.0, 0.0, 0.0]),
                1,
                ([0.0, 15.0, 5.0], [-1.0, 0.0, 0.0]),
                0.0,
            ),
            mate_of(
                MateKind::Flush,
                ([5.0, 0.0, 5.0], [0.0, -1.0, 0.0]),
                1,
                ([20.0, 0.0, 5.0], [0.0, -1.0, 0.0]),
                2.5,
            ),
        ];
        let mut bodies = vec![plate, block];
        assert!(solve_mates(&mut bodies));
        assert!(!solve_mates(&mut bodies), "settled");
        assert_eq!(mate_problem(&bodies, 2), None);
        // in the plate's frame the block's corner stands at (0, -2.5, 10), its axes along
        // the plate's (the third mate keeps it 2.5 out of the plate's side)
        let (a, b) = (bodies[0].world_xform(), bodies[1].world_xform());
        let want = |p: [f64; 3]| a.point(Vec3::new(p[0], p[1] - 2.5, p[2] + 10.0));
        for p in [
            [0.0, 0.0, 0.0],
            [10.0, 0.0, 0.0],
            [0.0, 10.0, 0.0],
            [0.0, 0.0, 10.0],
        ] {
            let got = b.point(Vec3::new(p[0], p[1], p[2]));
            assert!(
                (got - want(p)).length() < 1e-7,
                "{p:?}: {got:?} {:?}",
                want(p)
            );
        }
        // the plate moved: the block follows, held by all three
        bodies[0].pos = [-10.0, 4.0, 6.0];
        bodies[0].rot = [15.0, 30.0, -50.0];
        assert!(solve_mates(&mut bodies));
        let (a, b) = (bodies[0].world_xform(), bodies[1].world_xform());
        let corner = b.point(Vec3::ZERO);
        assert!((corner - a.point(Vec3::new(0.0, -2.5, 10.0))).length() < 1e-7);
        assert!(mates_error(&bodies, 1) < 1e-9);
    }

    #[test]
    fn parallel_perpendicular_and_tangent_mates_hold_and_move_the_body_little() {
        let anchor = body(1, Geometry::Sphere { r: 1.0 }, [0.0, 0.0, 0.0]);
        let z = [0.0, 0.0, 1.0];
        for kind in [MateKind::Parallel, MateKind::Perpendicular] {
            let mut b = body(2, Geometry::Sphere { r: 1.0 }, [7.0, 8.0, 9.0]);
            b.rot = [25.0, 35.0, 0.0];
            b.mates = vec![mate_of(kind, ([1.0, 2.0, 3.0], z), 1, ([0.0; 3], z), 0.0)];
            let mut bodies = vec![anchor.clone(), b];
            assert!(solve_mates(&mut bodies));
            let d = bodies[1].world_xform().dir(Vec3::new(0.0, 0.0, 1.0));
            let cos = d.dot(Vec3::new(0.0, 0.0, 1.0));
            if kind == MateKind::Parallel {
                assert!((cos.abs() - 1.0).abs() < 1e-10, "{cos}");
            } else {
                assert!(cos.abs() < 1e-10, "{cos}");
            }
            // only turned, about its own origin: it stays where it was
            assert!((bodies[1].offset() - Vec3::new(7.0, 8.0, 9.0)).length() < 1e-9);
            assert_eq!(mate_problem(&bodies, 2), None);
        }
        // a cylinder (its axis the body's z, radius 4) lying on the anchor's plane z = 10
        let mut roller = body(2, Geometry::Sphere { r: 1.0 }, [5.0, 5.0, 30.0]);
        roller.rot = [10.0, 20.0, 30.0];
        roller.mates = vec![mate_of(
            MateKind::Tangent,
            ([0.0; 3], z),
            1,
            ([0.0, 0.0, 10.0], z),
            4.0,
        )];
        let mut bodies = vec![anchor.clone(), roller];
        assert!(solve_mates(&mut bodies));
        let w = bodies[1].world_xform();
        assert!(w.dir(Vec3::new(0.0, 0.0, 1.0)).z.abs() < 1e-10);
        assert!((w.point(Vec3::ZERO).z - 14.0).abs() < 1e-9);
        // the other way round: a plate's bottom face lying on the anchor's cylinder (its axis
        // the world's x through the origin, radius 3)
        let mut plate = body(2, Geometry::Sphere { r: 1.0 }, [1.0, 2.0, 20.0]);
        plate.rot = [15.0, -10.0, 0.0];
        plate.mates = vec![mate_of(
            MateKind::TangentPlane,
            ([0.0; 3], [0.0, 0.0, -1.0]),
            1,
            ([0.0; 3], [1.0, 0.0, 0.0]),
            3.0,
        )];
        let mut bodies = vec![anchor, plate];
        assert!(solve_mates(&mut bodies));
        let w = bodies[1].world_xform();
        let (o, n) = (w.point(Vec3::ZERO), w.dir(Vec3::new(0.0, 0.0, -1.0)));
        assert!(n.x.abs() < 1e-10, "the face is parallel to the axis");
        assert!(
            ((Vec3::ZERO - o).dot(n) - 3.0).abs() < 1e-9,
            "three from the axis"
        );
    }

    #[test]
    fn mates_that_cannot_all_hold_are_reported_and_a_group_moves_as_one() {
        let anchor = body(1, Geometry::Sphere { r: 1.0 }, [0.0, 0.0, 0.0]);
        let z = [0.0, 0.0, 1.0];
        let down = [0.0, 0.0, -1.0];
        // its bottom on the anchor's top, and 5 above it: not both
        let mut b = body(2, Geometry::Sphere { r: 1.0 }, [1.0, 2.0, 3.0]);
        b.mates = vec![
            mate_of(
                MateKind::Face,
                ([0.0; 3], down),
                1,
                ([0.0, 0.0, 2.0], z),
                0.0,
            ),
            mate_of(MateKind::Flush, ([0.0; 3], z), 1, ([0.0, 0.0, 2.0], z), 5.0),
        ];
        // (the second asks the same face to look up: against the first)
        let bodies = vec![anchor.clone(), b];
        assert_eq!(
            mate_problem(&bodies, 2),
            Some("mates conflict: they cannot all hold")
        );
        // a body on an anchor, moved by hand: the anchor goes with it
        let mut b = body(2, Geometry::Sphere { r: 1.0 }, [1.0, 2.0, 3.0]);
        b.mates = vec![mate_of(
            MateKind::Face,
            ([0.0; 3], down),
            1,
            ([0.0, 0.0, 2.0], z),
            0.0,
        )];
        let third = body(3, Geometry::Sphere { r: 1.0 }, [50.0, 0.0, 0.0]);
        let mut bodies = vec![anchor, b, third];
        solve_mates(&mut bodies);
        assert_eq!(mate_group(&bodies, 2), vec![0, 1]);
        assert_eq!(mate_group(&bodies, 3), vec![2]);
        let (pos, rot) = (bodies[1].pos, bodies[1].rot);
        bodies[1].pos = [pos[0] + 6.0, pos[1] - 4.0, pos[2] + 1.5];
        bodies[1].rot = [rot[0], rot[1], rot[2] + 90.0];
        let stood = bodies[1].clone();
        move_group(&mut bodies, 2, pos, rot);
        // the mate still holds without anything moving, the body where the hand put it
        assert!(!solve_mates(&mut bodies));
        assert_eq!((bodies[1].pos, bodies[1].rot), (stood.pos, stood.rot));
        assert!((bodies[0].offset() - Vec3::new(6.0, -4.0, 1.5)).length() < 1e-9);
        assert!((bodies[0].rot[2] - 90.0).abs() < 1e-9);
        assert_eq!(bodies[2].pos, [50.0, 0.0, 0.0]);
    }

    #[test]
    fn face_edits_are_steps_of_the_history_that_follow_what_is_under_them() {
        let wrap = |g: Geometry, edit: FaceEdit| Geometry::FaceEdit {
            base: Arc::new(Operand {
                geom: g,
                xf: Xform::IDENTITY,
            }),
            edit,
        };
        let volume = |g: &Geometry| {
            let p = g.part().expect("built");
            let (m, _) = nurbix_brep::tessellate_part(&p, &nurbix_brep::TessParams::for_part(&p));
            m.signed_volume()
        };
        let block = Geometry::Box {
            sx: 10.0,
            sy: 6.0,
            sz: 4.0,
        };
        let part = block.part().unwrap();
        let top = (0..6)
            .find(|&i| FaceRef::middle(&part.faces[i]).z > 3.9)
            .unwrap();
        // the top raised by 2
        let raised = wrap(
            block.clone(),
            FaceEdit::Offset {
                face: FaceRef::of(&part, top).unwrap(),
                d: 2.0,
            },
        );
        assert!((volume(&raised) - 360.0).abs() < 1e-9);
        assert_eq!(raised.label(), "Move face");
        assert_eq!(
            history(&raised).last().map(String::as_str),
            Some("Move face 2.000")
        );
        // the box under it made wider: the face is found again and the step still holds
        let Geometry::FaceEdit { edit, .. } = &raised else {
            panic!()
        };
        let wider = wrap(
            Geometry::Box {
                sx: 20.0,
                sy: 6.0,
                sz: 4.0,
            },
            edit.clone(),
        );
        assert!((volume(&wider) - 720.0).abs() < 1e-9);
        // its walls drafted on top of that, then the step under it taken out again
        let walls: Vec<FaceRef> = {
            let p = raised.part().unwrap();
            (0..p.faces.len())
                .filter(|&i| (FaceRef::middle(&p.faces[i]).z - 3.0).abs() < 1e-9)
                .filter_map(|i| FaceRef::of(&p, i))
                .collect()
        };
        assert_eq!(walls.len(), 4);
        let drafted = wrap(
            raised.clone(),
            FaceEdit::Draft {
                faces: walls,
                neutral: [0.0; 3],
                pull: [0.0, 0.0, 1.0],
                angle: 10.0,
            },
        );
        let v = volume(&drafted);
        assert!(v < 360.0 && v > 250.0, "{v}");
        assert_eq!(history(&drafted).len(), 3);
        let under = without_last_round(&drafted).unwrap();
        assert_eq!(history(&under), history(&raised));
        assert!((volume(&under) - 360.0).abs() < 1e-9);
        // an edit that cannot be made says why
        let bad = wrap(
            block,
            FaceEdit::Offset {
                face: FaceRef::of(&part, top).unwrap(),
                d: -9.0,
            },
        );
        assert!(bad.part().is_none());
        assert!(
            explain_failure(&bad).contains("move face failed"),
            "{}",
            explain_failure(&bad)
        );
    }

    #[test]
    fn a_face_mate_keeps_its_gap_from_the_anchor_face() {
        let mut anchor = body(1, Geometry::Sphere { r: 1.0 }, [0.0; 3]);
        anchor.rot = [0.0, 25.0, 0.0];
        let loose = body(2, Geometry::Sphere { r: 1.0 }, [30.0, 4.0, 9.0]);
        let aw = anchor.world_xform();
        let anchor_face = (
            aw.point(Vec3::new(0.0, 0.0, 2.0)),
            aw.dir(Vec3::new(0.0, 0.0, 1.0)),
        );
        let lw = loose.world_xform();
        let own = (lw.point(Vec3::ZERO), lw.dir(Vec3::new(0.0, 0.0, -1.0)));
        let mut mate = loose.mate_to(MateKind::Face, own, &anchor, anchor_face);
        mate.gap = 3.0;
        let mut bodies = vec![
            anchor,
            Body {
                mates: vec![mate],
                ..loose
            },
        ];
        assert!(solve_mates(&mut bodies));
        let a = bodies[0].world_xform();
        let top = a.point(Vec3::new(0.0, 0.0, 2.0));
        let up = a.dir(Vec3::new(0.0, 0.0, 1.0));
        let bottom = bodies[1].world_xform().point(Vec3::ZERO);
        assert!(((bottom - top).dot(up) - 3.0).abs() < 1e-9);
        assert!((bottom - top - up * 3.0).length() < 1e-9);
        assert!(!solve_mates(&mut bodies));
    }

    #[test]
    fn a_face_mate_holds_its_twist_when_the_anchor_turns() {
        let mut anchor = body(1, Geometry::Sphere { r: 1.0 }, [0.0; 3]);
        anchor.rot = [15.0, 40.0, -20.0];
        let loose = body(2, Geometry::Sphere { r: 1.0 }, [30.0, 4.0, 9.0]);
        let aw = anchor.world_xform();
        let anchor_face = (
            aw.point(Vec3::new(0.0, 0.0, 2.0)),
            aw.dir(Vec3::new(0.0, 0.0, 1.0)),
        );
        let lw = loose.world_xform();
        let own = (lw.point(Vec3::ZERO), lw.dir(Vec3::new(0.0, 0.0, -1.0)));
        let mut mate = loose.mate_to(MateKind::Face, own, &anchor, anchor_face);
        let placed = loose.mated_to(own.0, own.1, anchor_face.0, anchor_face.1);
        mate.twist = Some(mate.twist_of(&placed, &anchor) + 30.0);
        let mut bodies = vec![
            anchor,
            Body {
                mates: vec![mate.clone()],
                ..loose
            },
        ];
        assert!(solve_mates(&mut bodies));
        let t = mate.twist.unwrap();
        let read = |bodies: &[Body]| mate.twist_of(&bodies[1], &bodies[0]);
        let diff = |a: f64, b: f64| ((a - b + 180.0).rem_euclid(360.0) - 180.0).abs();
        assert!(diff(read(&bodies), t) < 1e-6, "{} vs {t}", read(&bodies));
        let top = bodies[0].world_xform().point(Vec3::new(0.0, 0.0, 2.0));
        assert!((bodies[1].world_xform().point(Vec3::ZERO) - top).length() < 1e-9);
        assert!(!solve_mates(&mut bodies));
        bodies[0].rot = [70.0, 5.0, 15.0];
        assert!(solve_mates(&mut bodies));
        assert!(diff(read(&bodies), t) < 1e-6);
    }

    #[test]
    fn an_axis_mate_keeps_its_offset_and_direction() {
        let mut anchor = body(1, Geometry::Sphere { r: 1.0 }, [0.0; 3]);
        anchor.rot = [20.0, 35.0, 10.0];
        let loose = body(2, Geometry::Sphere { r: 1.0 }, [9.0, 4.0, -3.0]);
        let ax = |b: &Body| {
            let w = b.world_xform();
            (w.point(Vec3::ZERO), w.dir(Vec3::new(0.0, 0.0, 1.0)))
        };
        let mut mate = loose.mate_to(MateKind::Axis, ax(&loose), &anchor, ax(&anchor));
        mate.gap = 2.5;
        mate.twist = Some(40.0);
        let mut bodies = vec![
            anchor,
            Body {
                mates: vec![mate.clone()],
                ..loose
            },
        ];
        assert!(solve_mates(&mut bodies));
        let (ap, ad) = ax(&bodies[0]);
        let (bp, bd) = ax(&bodies[1]);
        assert!(bd.cross(ad).length() < 1e-9);
        let rel = bp - ap;
        let across = rel - ad * rel.dot(ad);
        assert!((across.length() - 2.5).abs() < 1e-9);
        assert!((across - mate.axis_offset(&bodies[0])).length() < 1e-9);
        assert!(!solve_mates(&mut bodies));
        // turning the anchor drags the offset with it
        bodies[0].rot = [60.0, -10.0, 25.0];
        assert!(solve_mates(&mut bodies));
        let (ap, ad) = ax(&bodies[0]);
        let rel = ax(&bodies[1]).0 - ap;
        let across = rel - ad * rel.dot(ad);
        assert!((across - mate.axis_offset(&bodies[0])).length() < 1e-9);
        assert_eq!(mate_problem(&bodies, 2), None);
    }

    #[test]
    fn assembly_paths_make_groups() {
        let names = [
            "as1/l-bracket-assembly_1/nut-bolt-assembly_1/bolt",
            "plate",
            "as1/l-bracket-assembly_1/l-bracket",
            "as1/l-bracket-assembly_1/nut-bolt-assembly_1/nut",
            "as1/plate",
            "as1/l-bracket-assembly_2/l-bracket",
        ];
        let top = AssemblyGroup::of(names);
        assert_eq!(top.bodies, vec![1]);
        assert_eq!(top.groups.len(), 1);
        let as1 = &top.groups[0];
        assert_eq!((as1.name.as_str(), as1.path.as_str()), ("as1", "as1"));
        assert_eq!(as1.bodies, vec![4]);
        let names_of =
            |g: &AssemblyGroup| g.groups.iter().map(|x| x.name.clone()).collect::<Vec<_>>();
        assert_eq!(
            names_of(as1),
            ["l-bracket-assembly_1", "l-bracket-assembly_2"]
        );
        let first = &as1.groups[0];
        assert_eq!(first.bodies, vec![2]);
        assert_eq!(
            first.groups[0].path,
            "as1/l-bracket-assembly_1/nut-bolt-assembly_1"
        );
        assert_eq!(first.groups[0].bodies, vec![0, 3]);
        let mut all = as1.members();
        all.sort_unstable();
        assert_eq!(all, vec![0, 2, 3, 4, 5]);
        assert_eq!(leaf_name(names[0]), "bolt");
        assert_eq!(leaf_name("plate"), "plate");
    }

    #[test]
    fn a_saved_revision_reads_back_and_compares_with_the_model() {
        let cube = || Geometry::Box {
            sx: 10.0,
            sy: 10.0,
            sz: 10.0,
        };
        let mut bodies = vec![body(1, cube(), [0.0; 3]), body(2, cube(), [20.0, 0.0, 0.0])];
        let settings = crate::doc::Settings::default();
        let dir = std::env::temp_dir().join(format!("nurbix-rev-model-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("two.nbx");
        let text = crate::doc::save_project(&bodies, &settings);
        let r = crate::revisions::add(&path, &text, "two cubes", 0).unwrap();
        // read back, the model it holds is the one saved
        let back = crate::revisions::text_of(&path, r.number).unwrap();
        let (loaded, _) = crate::doc::load_project(&back, 0).unwrap();
        assert_eq!(loaded.len(), 2);
        assert_eq!(loaded[1].pos, [20.0, 0.0, 0.0]);
        // moved and one taken away: the comparison says so
        bodies[1].pos = [25.0, 0.0, 0.0];
        bodies.remove(0);
        let now = crate::doc::save_project(&bodies, &settings);
        let d = crate::revisions::compare(&back, &now).unwrap();
        assert!(d.contains(&"b2: moved".to_string()), "{d:?}");
        assert!(d.contains(&"removed: b1".to_string()), "{d:?}");
        assert_eq!(d.len(), 2, "{d:?}");
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn a_motion_study_finds_where_a_slider_runs_into_a_stop() {
        // a 10 mm cube sliding along x from 0 to 60 through a stop at x = 30..40
        let cube = || Geometry::Box {
            sx: 10.0,
            sy: 10.0,
            sz: 10.0,
        };
        let anchor = body(1, Geometry::Sphere { r: 1.0 }, [0.0, 0.0, 100.0]);
        let mut loose = body(2, cube(), [0.0; 3]);
        loose.rot = [0.0, 90.0, 0.0];
        let ax = |b: &Body| {
            let w = b.world_xform();
            (w.point(Vec3::ZERO), w.dir(Vec3::new(0.0, 0.0, 1.0)))
        };
        let mut anchor_turned = anchor.clone();
        anchor_turned.rot = [0.0, 90.0, 0.0];
        anchor_turned.pos = [0.0, 0.0, 0.0];
        let slid = slider_mated(&loose, ax(&loose), &anchor_turned, ax(&anchor_turned));
        // (turned about y, the cube spans y 0..10 and z -10..0: the stop the same)
        let mut bodies = vec![anchor_turned, slid, body(3, cube(), [30.0, 0.0, -10.0])];
        bodies[1].mates[0].limits = Some([0.0, 60.0]);
        bodies[1].mates[0].gap = 0.0;
        solve_mates(&mut bodies);
        let mut cache = BuiltCache::default();
        refresh_cache(&bodies, &mut cache);
        let steps = motion_study(&bodies, &cache, 2, 0, 12).unwrap();
        assert_eq!(steps.len(), 13);
        // the cube's middle runs straight along the axis, 5 apart
        let mid = |s: &MotionStep| s.centres.iter().find(|c| c.0 == 2).unwrap().1;
        let (first, last) = (mid(&steps[0]), mid(&steps[12]));
        assert!(
            ((last - first).length() - 60.0).abs() < 1e-6,
            "{first:?} {last:?}"
        );
        // it overlaps the stop while their x ranges cross (strictly)
        for s in &steps {
            let x0 = mid(s).x - 5.0;
            let crossing = x0 + 10.0 > 30.0 + 1e-6 && x0 < 40.0 - 1e-6;
            let hit = s
                .clashes
                .iter()
                .any(|c| (c.0, c.1) == (2, 3) || (c.0, c.1) == (3, 2));
            assert_eq!(hit, crossing, "at {} (x from {x0})", s.value);
        }
        // the model is left as it was, and only a driven mate with limits will do
        assert_eq!(bodies[1].mates[0].gap, 0.0);
        bodies[1].mates[0].limits = None;
        assert!(motion_study(&bodies, &cache, 2, 0, 12).is_err());
        assert!(motion_study(&bodies, &cache, 3, 0, 12).is_err());
    }

    #[test]
    fn a_slider_with_limits_stops_at_them() {
        let anchor = body(1, Geometry::Sphere { r: 1.0 }, [0.0; 3]);
        let loose = body(2, Geometry::Sphere { r: 1.0 }, [0.0, 0.0, 5.0]);
        let ax = |b: &Body| {
            let w = b.world_xform();
            (w.point(Vec3::ZERO), w.dir(Vec3::new(0.0, 0.0, 1.0)))
        };
        let slid = slider_mated(&loose, ax(&loose), &anchor, ax(&anchor));
        let mut bodies = vec![anchor, slid];
        assert!((bodies[1].mates[0].gap - 5.0).abs() < 1e-9);
        let along = |bodies: &[Body]| ax(&bodies[1]).0.z;
        // limits [-2, 3]: a slide of 8 stops at 3, one of -10 at -2
        let m = &mut bodies[1].mates[0];
        m.limits = Some([3.0, -2.0]);
        m.gap = 8.0;
        assert_eq!(m.held_gap(), 3.0);
        solve_mates(&mut bodies);
        assert!((along(&bodies) - 3.0).abs() < 1e-9, "{}", along(&bodies));
        bodies[1].mates[0].gap = -10.0;
        solve_mates(&mut bodies);
        assert!((along(&bodies) + 2.0).abs() < 1e-9);
        // inside them it goes where it is told; without them, anywhere
        bodies[1].mates[0].gap = 1.5;
        solve_mates(&mut bodies);
        assert!((along(&bodies) - 1.5).abs() < 1e-9);
        let m = &mut bodies[1].mates[0];
        m.limits = None;
        m.gap = 40.0;
        solve_mates(&mut bodies);
        assert!((along(&bodies) - 40.0).abs() < 1e-9);
        assert_eq!(mate_problem(&bodies, 2), None);
    }

    #[test]
    fn a_slider_moves_only_along_its_axis() {
        let mut anchor = body(1, Geometry::Sphere { r: 1.0 }, [0.0; 3]);
        anchor.rot = [20.0, 35.0, 10.0];
        let mut loose = body(2, Geometry::Sphere { r: 1.0 }, [9.0, 4.0, -3.0]);
        loose.rot = [-15.0, 5.0, 70.0];
        let ax = |b: &Body| {
            let w = b.world_xform();
            (w.point(Vec3::ZERO), w.dir(Vec3::new(0.0, 0.0, 1.0)))
        };
        // a reference direction across the axis, to see the turn
        let across = |b: &Body| b.world_xform().dir(Vec3::new(1.0, 0.0, 0.0));
        let slid = slider_mated(&loose, ax(&loose), &anchor, ax(&anchor));
        let mate = slid.mates[0].clone();
        assert_eq!(mate.kind, MateKind::Slider);
        let mut bodies = vec![anchor, slid];
        // created on its place: nothing to move
        assert!(!solve_mates(&mut bodies));
        let (ap, ad) = ax(&bodies[0]);
        let (bp, bd) = ax(&bodies[1]);
        assert!(bd.cross(ad).length() < 1e-9);
        let rel = bp - ap;
        assert!((rel - ad * rel.dot(ad)).length() < 1e-9);
        assert!((rel.dot(ad) - mate.gap).abs() < 1e-9);
        // sliding moves it along the axis only, turned as before
        let turn = across(&bodies[1]);
        bodies[1].mates[0].gap += 7.5;
        assert!(solve_mates(&mut bodies));
        let (bp2, _) = ax(&bodies[1]);
        assert!((bp2 - (bp + ad * 7.5)).length() < 1e-9);
        assert!((across(&bodies[1]) - turn).length() < 1e-9);
        // a body pushed off the axis and turned comes back
        bodies[1].pos[0] += 3.0;
        bodies[1].rot[2] += 25.0;
        assert!(solve_mates(&mut bodies));
        assert!((ax(&bodies[1]).0 - (bp + ad * 7.5)).length() < 1e-9);
        assert!((across(&bodies[1]) - turn).length() < 1e-9);
        // turning the anchor carries the slider with it, the same distance along
        bodies[0].rot = [60.0, -10.0, 25.0];
        assert!(solve_mates(&mut bodies));
        let (ap, ad) = ax(&bodies[0]);
        let rel = ax(&bodies[1]).0 - ap;
        assert!((rel - ad * (mate.gap + 7.5)).length() < 1e-9);
        assert_eq!(mate_problem(&bodies, 2), None);
    }

    #[test]
    fn a_hinge_turns_all_the_way_round_and_keeps_its_place() {
        let mut anchor = body(1, Geometry::Sphere { r: 1.0 }, [0.0; 3]);
        anchor.rot = [20.0, 35.0, 10.0];
        let mut loose = body(2, Geometry::Sphere { r: 1.0 }, [9.0, 4.0, -3.0]);
        loose.rot = [-15.0, 5.0, 70.0];
        let ax = |b: &Body| {
            let w = b.world_xform();
            (w.point(Vec3::ZERO), w.dir(Vec3::new(0.0, 0.0, 1.0)))
        };
        let across = |b: &Body| b.world_xform().dir(Vec3::new(1.0, 0.0, 0.0));
        let hinged = hinge_mated(&loose, ax(&loose), &anchor, ax(&anchor));
        let mate = hinged.mates[0].clone();
        assert_eq!(mate.kind, MateKind::Revolute);
        let mut bodies = vec![anchor, hinged];
        assert!(!solve_mates(&mut bodies));
        let (ap, ad) = ax(&bodies[0]);
        let start = across(&bodies[1]);
        // turned by 100°, then 250° more (past where an angle mate's cosine turns back)
        for (turn, total) in [(100.0, 100.0f64), (250.0, 350.0)] {
            bodies[1].mates[0].gap += turn;
            assert!(solve_mates(&mut bodies));
            let now = across(&bodies[1]);
            let got = ad.dot(start.cross(now)).atan2(start.dot(now)).to_degrees();
            let want = (total + 180.0).rem_euclid(360.0) - 180.0;
            assert!((got - want).abs() < 1e-7, "{got} vs {want}");
            let rel = ax(&bodies[1]).0 - ap;
            assert!((rel - ad * mate.along).length() < 1e-9);
            assert!(ax(&bodies[1]).1.cross(ad).length() < 1e-9);
        }
    }

    /// A frame and, hinged on it about parallel z axes at x = 0 and x = 30, two bodies; and a
    /// third sliding along x on it.
    fn gear_train() -> Vec<Body> {
        let frame = body(1, Geometry::Sphere { r: 1.0 }, [0.0; 3]);
        let z = Vec3::new(0.0, 0.0, 1.0);
        let x = Vec3::new(1.0, 0.0, 0.0);
        let a = hinge_mated(
            &body(2, Geometry::Sphere { r: 1.0 }, [0.0; 3]),
            (Vec3::ZERO, z),
            &frame,
            (Vec3::ZERO, z),
        );
        let b = hinge_mated(
            &body(3, Geometry::Sphere { r: 1.0 }, [30.0, 0.0, 0.0]),
            (Vec3::new(30.0, 0.0, 0.0), z),
            &frame,
            (Vec3::new(30.0, 0.0, 0.0), z),
        );
        let mut rack = body(4, Geometry::Sphere { r: 1.0 }, [0.0, -20.0, 0.0]);
        rack.rot = [0.0, 90.0, 0.0];
        let rack = slider_mated(
            &rack,
            (Vec3::new(0.0, -20.0, 0.0), x),
            &frame,
            (Vec3::new(0.0, -20.0, 0.0), x),
        );
        vec![frame, a, b, rack]
    }

    /// The turn (degrees) of body `i`'s x axis about z.
    fn turn_of(bodies: &[Body], i: usize) -> f64 {
        let d = bodies[i].world_xform().dir(Vec3::new(1.0, 0.0, 0.0));
        d.y.atan2(d.x).to_degrees()
    }

    #[test]
    fn gears_a_belt_and_a_rack_follow_the_hinge_they_are_coupled_to() {
        let mut bodies = gear_train();
        assert!(!solve_mates(&mut bodies));
        let (a0, b0) = (turn_of(&bodies, 1), turn_of(&bodies, 2));
        let slide0 = bodies[3].mates[0].gap;
        // 20 teeth driving 40: half the turn, the other way; a pinion of radius 10 driving the
        // rack: 10 mm per radian
        bodies[2].mates[0].follow = Some(Follow {
            kind: Coupling::Gear,
            body: 2,
            mate: 0,
            a: 20.0,
            b: 40.0,
            offset: bodies[2].mates[0].gap + 0.5 * bodies[1].mates[0].gap,
        });
        bodies[3].mates[0].follow = Some(Follow {
            kind: Coupling::RackPinion,
            body: 2,
            mate: 0,
            a: 10.0,
            b: 0.0,
            offset: slide0 - 10.0 * bodies[1].mates[0].gap.to_radians(),
        });
        assert!(
            !solve_mates(&mut bodies),
            "coupled where they stand: nothing moves"
        );
        bodies[1].mates[0].gap += 60.0;
        assert!(solve_mates(&mut bodies));
        assert!((turn_of(&bodies, 1) - (a0 + 60.0)).abs() < 1e-7);
        assert!((turn_of(&bodies, 2) - (b0 - 30.0)).abs() < 1e-7);
        let x = bodies[3].world_xform().point(Vec3::ZERO).x;
        assert!((x - 10.0 * 60f64.to_radians()).abs() < 1e-9, "{x}");
        // a belt instead: the same way round, by the pulleys' diameters
        if let Some(f) = bodies[2].mates[0].follow.as_mut() {
            f.kind = Coupling::Belt;
            f.a = 30.0;
            f.b = 10.0;
        }
        let ratio = 3.0;
        let lead = bodies[1].mates[0].gap;
        let off = bodies[2].mates[0].gap - ratio * lead;
        if let Some(f) = bodies[2].mates[0].follow.as_mut() {
            f.offset = off;
        }
        let before = turn_of(&bodies, 2);
        bodies[1].mates[0].gap += 10.0;
        solve_mates(&mut bodies);
        assert!((turn_of(&bodies, 2) - (before + 30.0)).abs() < 1e-7);
        // a gear between a hinge and a slider joins nothing: the slider is left alone
        let f = Follow {
            kind: Coupling::Gear,
            body: 2,
            mate: 0,
            a: 1.0,
            b: 1.0,
            offset: 0.0,
        };
        assert_eq!(f.ratio(MateKind::Revolute, MateKind::Slider), None);
        // a gear in a ring of 60 teeth turns the same way; two rings do not mesh
        let two = |a: f64, b: f64| {
            let f = Follow { a, b, ..f.clone() };
            f.ratio(MateKind::Revolute, MateKind::Revolute)
        };
        assert_eq!(two(20.0, 60.0), Some(-1.0 / 3.0));
        assert_eq!(two(20.0, -60.0), Some(1.0 / 3.0));
        assert_eq!(two(-60.0, 20.0), Some(3.0));
        assert_eq!((two(-60.0, -20.0), two(0.0, 20.0)), (None, None));
    }

    #[test]
    fn a_screw_goes_in_as_it_turns() {
        let mut bodies = gear_train();
        // body 2 follows its own turn along its axis: 1.5 mm a turn
        let along0 = bodies[1].mates[0].along;
        let gap0 = bodies[1].mates[0].gap;
        bodies[1].mates[0].follow = Some(Follow {
            kind: Coupling::Screw,
            body: 2,
            mate: 0,
            a: 1.5,
            b: 0.0,
            offset: along0 - 1.5 / 360.0 * gap0,
        });
        assert!(!solve_mates(&mut bodies));
        bodies[1].mates[0].gap += 720.0;
        assert!(solve_mates(&mut bodies));
        let z = bodies[1].world_xform().point(Vec3::ZERO).z;
        assert!((z - 3.0).abs() < 1e-9, "{z}");
        // and a slider following a hinge as a nut on a lead screw: 2 mm a turn
        let slide0 = bodies[3].mates[0].gap;
        bodies[3].mates[0].follow = Some(Follow {
            kind: Coupling::Screw,
            body: 3,
            mate: 0,
            a: 2.0,
            b: 0.0,
            offset: slide0 - 2.0 / 360.0 * bodies[2].mates[0].gap,
        });
        solve_mates(&mut bodies);
        bodies[2].mates[0].gap += 180.0;
        solve_mates(&mut bodies);
        assert!((bodies[3].mates[0].gap - (slide0 + 1.0)).abs() < 1e-9);
    }

    #[test]
    fn a_ball_joint_holds_the_centre_and_leaves_the_turn() {
        let anchor = body(1, Geometry::Sphere { r: 1.0 }, [5.0, 6.0, 7.0]);
        let loose = body(2, Geometry::Sphere { r: 1.0 }, [0.0; 3]);
        let held = ball_mated(
            &loose,
            Vec3::new(1.0, 0.0, 0.0),
            &anchor,
            Vec3::new(5.0, 6.0, 7.0),
        );
        let mut bodies = vec![anchor, held];
        assert!(!solve_mates(&mut bodies));
        let at = |b: &Body| b.world_xform().point(Vec3::new(1.0, 0.0, 0.0));
        assert!((at(&bodies[1]) - Vec3::new(5.0, 6.0, 7.0)).length() < 1e-9);
        // turned, the centre stays where it is held; the turn is kept
        bodies[1].rot = [30.0, -20.0, 45.0];
        solve_mates(&mut bodies);
        assert!((at(&bodies[1]) - Vec3::new(5.0, 6.0, 7.0)).length() < 1e-9);
        assert_eq!(bodies[1].rot, [30.0, -20.0, 45.0]);
        // the anchor moved: the joint follows
        bodies[0].pos = [0.0, 0.0, 0.0];
        assert!(solve_mates(&mut bodies));
        assert!((at(&bodies[1]) - Vec3::ZERO).length() < 1e-9);
    }

    #[test]
    fn an_angle_mate_holds_the_angle_between_two_faces() {
        let mut anchor = body(1, Geometry::Sphere { r: 1.0 }, [0.0; 3]);
        anchor.rot = [20.0, 35.0, 10.0];
        let loose = body(2, Geometry::Sphere { r: 1.0 }, [9.0, 4.0, -3.0]);
        let n = |b: &Body| {
            let w = b.world_xform();
            (w.point(Vec3::ZERO), w.dir(Vec3::new(0.0, 0.0, 1.0)))
        };
        let mut mate = loose.mate_to(MateKind::Angle, n(&loose), &anchor, n(&anchor));
        for target in [30.0, 90.0, 0.0, 180.0, 135.0] {
            mate.gap = target;
            let mut bodies = vec![
                anchor.clone(),
                Body {
                    mates: vec![mate.clone()],
                    ..loose.clone()
                },
            ];
            solve_mates(&mut bodies);
            let (_, a) = n(&bodies[0]);
            let (p, b) = n(&bodies[1]);
            let got = a.dot(b).clamp(-1.0, 1.0).acos().to_degrees();
            assert!((got - target).abs() < 1e-6, "{target}: {got}");
            // turns about its own face origin: the body stays where it was
            assert!((p - n(&loose).0).length() < 1e-9);
            assert!(!solve_mates(&mut bodies));
        }
    }

    #[test]
    fn surfaces_meeting_at_their_edges_knit_into_a_solid() {
        let cube = prim::box_part(10.0, 10.0, 10.0);
        // each face a surface body of its own, moved by less than the tolerance
        let loose: Vec<Part> = cube
            .faces
            .iter()
            .enumerate()
            .map(|(i, f)| {
                Part {
                    faces: vec![f.clone()],
                    ..Default::default()
                }
                .transformed(&Xform::translation(Vec3::new(
                    1e-7 * i as f64,
                    0.0,
                    0.0,
                )))
            })
            .collect();
        assert!(loose.iter().all(is_open));
        let knit_parts = knit(&loose, 1e-4);
        assert_eq!(knit_parts.len(), 1);
        let (part, free) = &knit_parts[0];
        assert_eq!(*free, 0);
        assert!(!is_open(part));
        let v = build(&Geometry::Brep(Arc::new(part.clone()))).volume;
        assert!((v - 1000.0).abs() < 1e-2, "{v}");
        // five of them: one open piece, the missing face's four edges free
        let five = knit(&loose[..5], 1e-4);
        assert_eq!(five.len(), 1);
        assert_eq!(five[0].1, 4);
        // a second cube's faces far off: two solids
        let far: Vec<Part> = loose
            .iter()
            .map(|p| p.transformed(&Xform::translation(Vec3::new(50.0, 0.0, 0.0))))
            .collect();
        let both: Vec<Part> = loose.iter().chain(&far).cloned().collect();
        let two = knit(&both, 1e-4);
        assert_eq!(two.len(), 2);
        assert!(two.iter().all(|(_, free)| *free == 0));
        // a gap wider than the tolerance stays open
        assert!(knit(&loose, 1e-8).iter().all(|(_, free)| *free > 0));
    }

    #[test]
    fn the_bill_of_materials_counts_identical_bodies() {
        let mut a = body(1, Geometry::Sphere { r: 1.0 }, [0.0; 3]);
        a.name = "Bolt, M6".into();
        let mut b = a.clone();
        b.id = 2;
        b.name = "Bolt, M6 copy copy".into();
        let mut c = a.clone();
        c.id = 3;
        c.name = "Plate".into();
        let mut hidden = a.clone();
        hidden.id = 4;
        hidden.visible = false;
        // standard parts told apart by a number are the same part
        use crate::fastener::{Fastener, FastenerKind};
        let nut = Fastener::new(FastenerKind::HexNut, "M8", 0.0);
        let named = |id: u64, name: String| {
            let mut n = body(id, Geometry::Fastener(nut.clone()), [0.0; 3]);
            n.name = name;
            n
        };
        let own = nut.name();
        let nuts = [
            named(5, own.clone()),
            named(6, format!("{own}-2")),
            named(7, format!("{own}-13")),
            named(8, format!("{own} of the lid")),
        ];
        let lines = bom_lines(&nuts, |_| Some(1.0));
        assert_eq!(lines.len(), 2, "{lines:?}");
        assert_eq!((lines[0].name.as_str(), lines[0].qty), (own.as_str(), 3));
        let all = [a, b, c, hidden];
        let lines = bom_lines(&all, |b| Some(if b.id == 3 { 5.0 } else { 2.0 }));
        assert_eq!(lines.len(), 2);
        // each shown body on its line, a hidden one on none
        let (_, of) = bom_groups(&all, |b| Some(if b.id == 3 { 5.0 } else { 2.0 }));
        assert_eq!(of, vec![Some(0), Some(0), Some(1), None]);
        assert_eq!((lines[0].name.as_str(), lines[0].qty), ("Bolt, M6", 2));
        assert_eq!(lines[0].total_mass(), Some(4.0));
        assert_eq!(lines[1].qty, 1);
        let csv = bom_csv(&lines, |_| "Steel".into());
        let mut it = csv.lines();
        assert_eq!(
            it.next(),
            Some("Item,Name,Qty,Material,Unit mass,Total mass")
        );
        assert_eq!(it.next(), Some("1,\"Bolt, M6\",2,Steel,2.000000,4.000000"));
        assert_eq!(it.next(), Some("2,Plate,1,Steel,5.000000,5.000000"));
        // what is written about them: columns of its own, and lines apart where it differs
        let mut all = all;
        all[0].card.set(crate::card::NUMBER, "P-1");
        all[2].card.set(crate::card::DESCRIPTION, "a \"base\"");
        all[2].card.set("Finish", "zinc, blue");
        let lines = bom_lines(&all, |b| Some(if b.id == 3 { 5.0 } else { 2.0 }));
        assert_eq!(lines.iter().map(|l| l.qty).collect::<Vec<_>>(), [1, 1, 1]);
        let csv = bom_csv(&lines, |_| "Steel".into());
        let head = "Item,Part number,Name,Description,Qty,Material,Unit mass,Total mass,Finish";
        let mut it = csv.lines();
        assert_eq!(it.next(), Some(head));
        let first = "1,P-1,\"Bolt, M6\",,1,Steel,2.000000,2.000000,";
        assert_eq!(it.next(), Some(first));
        let last = "3,,Plate,\"a \"\"base\"\"\",1,Steel,5.000000,5.000000,\"zinc, blue\"";
        assert_eq!(it.next_back(), Some(last));
        // the same on both: one line again
        all[1].card.set(crate::card::NUMBER, "P-1 ");
        let lines = bom_lines(&all, |b| Some(if b.id == 3 { 5.0 } else { 2.0 }));
        assert_eq!((lines.len(), lines[0].bodies.len()), (2, 2));
    }

    #[test]
    fn curvature_colours_run_from_blue_through_green_to_red() {
        let (neg, flat, pos) = (
            curvature_color(-1.0),
            curvature_color(0.0),
            curvature_color(1.0),
        );
        assert!(neg[2] > neg[0] && pos[0] > pos[2] && flat[1] > flat[0] && flat[1] > flat[2]);
        assert_eq!(curvature_color(5.0), pos);
        // a torus has both signs: its inner side comes out bluish, the outer reddish
        let m = nurbix_mesh::shapes::torus(3.0, 1.0, 48);
        let cols = curvature_colors(&m, Analysis::Gaussian);
        assert_eq!(cols.len(), m.vertices.len());
        let at = |rho: f64| {
            let k = m
                .vertices
                .iter()
                .position(|v| {
                    v.z.abs() < 1e-9 && ((v.x * v.x + v.y * v.y).sqrt() - rho).abs() < 1e-6
                })
                .unwrap();
            cols[k]
        };
        assert!(at(2.0)[2] > at(2.0)[0], "inner: blue");
        assert!(at(4.0)[0] > at(4.0)[2], "outer: red");
    }

    #[test]
    fn mate_problems_are_reported() {
        let a = body(1, Geometry::Sphere { r: 1.0 }, [0.0; 3]);
        let b = body(2, Geometry::Sphere { r: 1.0 }, [5.0, 0.0, 0.0]);
        let face = |x: &Body, o: f64| {
            let w = x.world_xform();
            (
                w.point(Vec3::new(0.0, 0.0, o)),
                w.dir(Vec3::new(0.0, 0.0, 1.0)),
            )
        };
        let mate = b.mate_to(MateKind::Face, face(&b, 0.0), &a, face(&a, 2.0));
        let mut bodies = vec![
            a.clone(),
            Body {
                mates: vec![mate],
                ..b
            },
        ];
        solve_mates(&mut bodies);
        assert_eq!(mate_problem(&bodies, 2), None);
        assert_eq!(mate_problem(&bodies, 1), None);
        let alone = vec![bodies[1].clone()];
        assert_eq!(mate_problem(&alone, 2), Some("anchor body is gone"));
        // two bodies mated to each other with different gaps
        let mut x = bodies[0].clone();
        let mut y = bodies[1].clone();
        let mut m = x.mate_to(MateKind::Face, face(&x, 0.0), &y, face(&y, 2.0));
        m.gap = 1.0;
        x.mates = vec![m];
        let mut m = y.mate_to(MateKind::Face, face(&y, 0.0), &x, face(&x, 2.0));
        m.gap = 2.0;
        y.mates = vec![m];
        let mut two = [x, y];
        assert_eq!(
            mate_problem(&two, 1),
            Some("mates conflict: they cannot all hold")
        );
        // (and do not run after each other for ever)
        solve_mates(&mut two);
        let was = two[0].pos;
        assert!(!solve_mates(&mut two) && two[0].pos == was);
    }

    #[test]
    fn euler_angles_survive_the_gimbal_poles() {
        for rot in [[20.0, 90.0, 35.0], [-70.0, -90.0, 10.0], [0.0, 90.0, 0.0]] {
            let b = Body {
                rot,
                ..body(1, Geometry::Sphere { r: 1.0 }, [0.0; 3])
            };
            let m = b.rot_matrix();
            let back = Body {
                rot: euler_from_matrix(&m),
                ..b.clone()
            };
            let m2 = back.rot_matrix();
            for i in 0..3 {
                for j in 0..3 {
                    assert!((m[i][j] - m2[i][j]).abs() < 1e-9, "{rot:?}");
                }
            }
        }
    }

    #[test]
    fn mating_puts_a_face_on_another_plane_facing_the_opposite_way() {
        let local_origin = Vec3::new(2.0, 0.0, 1.0);
        let local_normal = Vec3::new(1.0, 0.0, 0.0);
        let anchor = (Vec3::new(5.0, 5.0, 5.0), Vec3::new(0.0, 0.0, 1.0));
        let mut b = body(1, Geometry::Sphere { r: 1.0 }, [3.0, -1.0, 2.0]);
        for rot in [[0.0, 0.0, 0.0], [0.0, 0.0, 90.0], [30.0, 40.0, 50.0]] {
            b.rot = rot;
            let w = b.world_xform();
            let (o, n) = (
                w.point(local_origin),
                w.point(local_normal) - w.point(Vec3::ZERO),
            );
            let moved = b.mated_to(o, n, anchor.0, anchor.1);
            let w = moved.world_xform();
            let o2 = w.point(local_origin);
            let n2 = w.point(local_normal) - w.point(Vec3::ZERO);
            assert!((o2 - anchor.0).length() < 1e-9, "{rot:?}: {o2:?}");
            assert!((n2 + anchor.1).length() < 1e-9, "{rot:?}: {n2:?}");
        }
        // the special cases: normals already opposite, and equal (a half turn is needed)
        b.rot = [0.0; 3];
        for n in [Vec3::new(0.0, 0.0, -1.0), Vec3::new(0.0, 0.0, 1.0)] {
            let moved = b.mated_to(Vec3::ZERO, n, anchor.0, anchor.1);
            let w = moved.world_xform();
            let turned = w.point(n) - w.point(Vec3::ZERO);
            assert!((turned + anchor.1).length() < 1e-9, "{n:?}: {turned:?}");
        }
    }

    #[test]
    fn pick_returns_nearest_body_and_none_on_miss() {
        let bodies = vec![
            body(
                1,
                Geometry::Box {
                    sx: 2.0,
                    sy: 2.0,
                    sz: 2.0,
                },
                [0.0, 0.0, 0.0],
            ),
            body(2, Geometry::Sphere { r: 1.0 }, [10.0, 1.0, 1.0]),
        ];
        let mut cache = BuiltCache::default();
        refresh_cache(&bodies, &mut cache);
        let dir = Vec3::new(1.0, 0.0, 0.0);
        // ray along +X at y=z=1 hits the box first (from x = -5)
        assert_eq!(
            pick(&bodies, &cache, Vec3::new(-5.0, 1.0, 1.0), dir),
            Some(1)
        );
        // from x = 5 only the sphere is ahead
        assert_eq!(
            pick(&bodies, &cache, Vec3::new(5.0, 1.0, 1.0), dir),
            Some(2)
        );
        assert_eq!(pick(&bodies, &cache, Vec3::new(-5.0, 50.0, 1.0), dir), None);
    }

    #[test]
    fn measuring_snaps_to_corners_first_then_to_edges() {
        let bodies = vec![body(
            1,
            Geometry::Box {
                sx: 10.0,
                sy: 10.0,
                sz: 10.0,
            },
            [0.0; 3],
        )];
        let mut cache = BuiltCache::default();
        refresh_cache(&bodies, &mut cache);
        // top view: one world unit is ten pixels, x and y map straight to the screen
        let project = |v: Vec3| Some([v.x * 10.0, v.y * 10.0]);
        let snap = |c: [f64; 2]| pick_snap(&bodies, &cache, &project, c, 12.0, 6.0);
        // near the corner (100, 100) the corner wins even though two edges are close too
        let corner = snap([97.0, 96.0]).unwrap();
        assert!((corner.x - 10.0).abs() < 1e-9 && (corner.y - 10.0).abs() < 1e-9);
        // halfway along an edge the point lies on the edge
        let on = snap([50.0, 102.0]).unwrap();
        assert!(
            (on.y - 10.0).abs() < 1e-9 && (on.x - 5.0).abs() < 1e-9,
            "{on:?}"
        );
        // in the middle of the face nothing is close
        assert!(snap([50.0, 50.0]).is_none());
    }

    #[test]
    fn an_edge_going_away_from_the_eye_is_picked_all_along() {
        let bar = Geometry::Box {
            sx: 400.0,
            sy: 20.0,
            sz: 20.0,
        };
        let bodies = vec![body(1, bar, [0.0; 3])];
        let mut cache = BuiltCache::default();
        refresh_cache(&bodies, &mut cache);
        let mut cam = crate::camera::Camera::default();
        // from close by the near end, along the bar
        let look = Vec3::new(1.0, 0.45, -0.35);
        cam.aim(
            Vec3::new(60.0, 10.0, 10.0),
            look,
            Vec3::new(0.0, 0.0, 1.0),
            140.0,
        );
        let (w, h) = (1200.0, 800.0);
        let project = |v: Vec3| cam.project(v, w, h);
        let mut seen = 0;
        for k in 1..40 {
            // the upper edge at the front
            let on = Vec3::new(10.0 * k as f64, 0.0, 20.0);
            let Some(c) =
                project(on).filter(|c| (0.0..w).contains(&c[0]) && (0.0..h).contains(&c[1]))
            else {
                continue;
            };
            seen += 1;
            let (eye, dir) = cam.ray(c[0] / w * 2.0 - 1.0, 1.0 - c[1] / h * 2.0, w / h);
            // (the surface met a hair below the edge)
            let ray = Some((eye, dir, Some(on)));
            let got = pick_edge(&bodies, &cache, &project, c, 6.0, ray, &|_, _| true);
            let poly = &cache.get(1).unwrap().edge_polys[got.expect("an edge").1];
            assert!(
                poly.iter()
                    .all(|p| p.y.abs() < 1e-9 && (p.z - 20.0).abs() < 1e-9),
                "{k}: {poly:?}"
            );
            // measuring there gives the point clicked, not one further along
            let at = pick_snap(&bodies, &cache, &project, c, 2.0, 6.0).unwrap();
            assert!((at - on).length() < 0.05, "{k}: {at:?} for {on:?}");
        }
        assert!(seen > 20, "{seen} in view");
        // the edges behind the bar are not taken through it
        let top = Vec3::new(100.0, 0.0, 10.0);
        let c = project(top).unwrap();
        let (eye, dir) = cam.ray(c[0] / w * 2.0 - 1.0, 1.0 - c[1] / h * 2.0, w / h);
        let ray = Some((eye, dir, Some(top)));
        let through = pick_edge(&bodies, &cache, &project, c, 1e4, ray, &|_, e| {
            let poly = &cache.get(1).unwrap().edge_polys[e];
            poly.iter()
                .all(|p| (p.y - 20.0).abs() < 1e-9 && p.z.abs() < 1e-9)
        });
        assert!(through.is_none());
    }

    #[test]
    fn parameter_edit_rebuilds_mesh_only_when_rev_changes() {
        let mut bodies = vec![body(1, Geometry::Cylinder { r: 1.0, h: 2.0 }, [0.0; 3])];
        let mut cache = BuiltCache::default();
        refresh_cache(&bodies, &mut cache);
        let v0 = cache.get(1).unwrap().volume;
        bodies[0].geom = Geometry::Cylinder { r: 2.0, h: 2.0 };
        refresh_cache(&bodies, &mut cache);
        assert_eq!(cache.get(1).unwrap().volume, v0); // rev unchanged → cache hit
        bodies[0].rev += 1;
        refresh_cache(&bodies, &mut cache);
        assert!((cache.get(1).unwrap().volume / v0 - 4.0).abs() < 0.02);
    }

    #[test]
    fn scene_has_geometry_and_grid() {
        let bodies = vec![body(
            1,
            Geometry::Torus {
                major: 3.0,
                minor: 1.0,
            },
            [0.0; 3],
        )];
        let mut cache = BuiltCache::default();
        refresh_cache(&bodies, &mut cache);
        let s = assemble_scene(
            &bodies,
            &cache,
            &[1],
            None,
            None,
            Analysis::Off,
            &CurvCache::new(),
            &Pmi::new(),
            None,
            None,
        );
        assert!(!s.tris.is_empty() && !s.indices.is_empty() && !s.grid.is_empty());
        assert!(s.indices.iter().all(|&i| (i as usize) < s.tris.len()));
    }

    #[test]
    fn instances_share_one_tessellation_and_honour_their_transform() {
        let part = Arc::new(prim::box_part(1.0, 1.0, 1.0));
        let mut a = body(1, Geometry::Brep(part.clone()), [0.0; 3]);
        let mut b = body(2, Geometry::Brep(part), [0.0; 3]);
        a.xf = Xform::translation(Vec3::new(10.0, 0.0, 0.0));
        b.xf = Xform {
            s: 3.0,
            ..Xform::IDENTITY
        };
        let bodies = vec![a, b];
        let mut cache = BuiltCache::default();
        refresh_cache(&bodies, &mut cache);
        assert!(
            Arc::ptr_eq(cache.get(1).unwrap(), cache.get(2).unwrap()),
            "same Part → one Built"
        );
        let (lo, hi) = world_bounds(&bodies, &cache, true).unwrap();
        assert!(
            (lo.x - 0.0).abs() < 1e-9 && (hi.x - 11.0).abs() < 1e-9,
            "{lo:?} {hi:?}"
        );
        // the scaled copy spans 3 units in z
        assert!((hi.z - 3.0).abs() < 1e-9);
        let hit = pick(
            &bodies,
            &cache,
            Vec3::new(2.0, 0.5, 5.0),
            Vec3::new(0.0, 0.0, -1.0),
        );
        assert_eq!(hit, Some(2), "ray through the 3x scaled box only");
        assert_eq!(
            pick(
                &bodies,
                &cache,
                Vec3::new(10.5, 0.5, 5.0),
                Vec3::new(0.0, 0.0, -1.0)
            ),
            Some(1)
        );
    }

    #[test]
    fn user_rotation_rotates_geometry_and_normals() {
        let mut b = body(
            1,
            Geometry::Box {
                sx: 2.0,
                sy: 1.0,
                sz: 1.0,
            },
            [0.0; 3],
        );
        b.rot = [0.0, 0.0, 90.0];
        let bodies = vec![b];
        let mut cache = BuiltCache::default();
        refresh_cache(&bodies, &mut cache);
        let (lo, hi) = world_bounds(&bodies, &cache, true).unwrap();
        // 2 × 1 footprint turned 90° about Z spans 1 in x and 2 in y (to the -x side)
        assert!(
            (hi.x - lo.x - 1.0).abs() < 1e-9 && (hi.y - lo.y - 2.0).abs() < 1e-9,
            "{lo:?} {hi:?}"
        );
        let s = assemble_scene(
            &bodies,
            &cache,
            &[],
            None,
            None,
            Analysis::Off,
            &CurvCache::new(),
            &Pmi::new(),
            None,
            None,
        );
        assert!(s
            .tris
            .iter()
            .all(|v| (v.normal.iter().map(|c| c * c).sum::<f32>() - 1.0).abs() < 1e-5));
    }

    #[test]
    fn mesh_bodies_have_no_part() {
        use nurbix_mesh::shapes;
        let g = Geometry::Mesh(Arc::new(shapes::cuboid(1.0, 1.0, 1.0)));
        assert!(g.part().is_none());
        let built = build(&g);
        assert!(built.flat && (built.volume - 1.0).abs() < 1e-12);
    }

    #[test]
    fn boolean_geometry_subtracts_volumes_and_keeps_edges() {
        let op = |g: Geometry, t: [f64; 3]| {
            Arc::new(Operand {
                geom: g,
                xf: Xform::translation(Vec3::new(t[0], t[1], t[2])),
            })
        };
        let plate = op(
            Geometry::Box {
                sx: 10.0,
                sy: 10.0,
                sz: 2.0,
            },
            [0.0; 3],
        );
        let pin = op(Geometry::Cylinder { r: 2.0, h: 4.0 }, [5.0, 5.0, -1.0]);
        let g = Geometry::Boolean {
            a: plate,
            b: pin,
            op: nurbix_mesh::csg::BoolOp::Subtract,
        };
        let built = build(&g);
        let exact = 200.0 - std::f64::consts::PI * 4.0 * 2.0;
        assert!(
            (built.volume - exact).abs() / exact < 5e-3,
            "{} vs {exact}",
            built.volume
        );
        assert!(!built.edges.is_empty());
        assert!(g.part().is_some(), "B-Rep operands give a B-Rep result");
        // a mesh operand falls back to the mesh boolean
        let mesh_op = Arc::new(Operand {
            geom: Geometry::Mesh(Arc::new(nurbix_mesh::shapes::cuboid(2.0, 2.0, 2.0))),
            xf: Xform::translation(Vec3::new(4.0, 4.0, -1.0)),
        });
        let Geometry::Boolean { a, .. } = &g else {
            unreachable!()
        };
        let g2 = Geometry::Boolean {
            a: a.clone(),
            b: mesh_op,
            op: nurbix_mesh::csg::BoolOp::Subtract,
        };
        assert!(g2.part().is_none());
        assert!(build(&g2).volume > 0.0);
    }

    #[test]
    fn circular_copies_rotate_about_the_axis_and_euler_roundtrips() {
        for angles in [
            [10.0, 20.0, 30.0],
            [-40.0, 75.0, 120.0],
            [0.0, 0.0, 0.0],
            [170.0, -60.0, -100.0],
        ] {
            let mut b = body(
                1,
                Geometry::Box {
                    sx: 1.0,
                    sy: 1.0,
                    sz: 1.0,
                },
                [0.0; 3],
            );
            b.rot = angles;
            let back = euler_from_matrix(&b.rot_matrix());
            let mut c = b.clone();
            c.rot = back;
            for (p, q) in b
                .rot_matrix()
                .iter()
                .flatten()
                .zip(c.rot_matrix().iter().flatten())
            {
                assert!((p - q).abs() < 1e-9, "{angles:?} → {back:?}");
            }
        }
        let mut b = body(
            1,
            Geometry::Box {
                sx: 1.0,
                sy: 1.0,
                sz: 1.0,
            },
            [4.0, 0.0, 1.0],
        );
        b.rot = [0.0; 3];
        let turned = b.rotated_about([0.0, 0.0, 1.0], 90.0);
        // (4,0,1) → (0,4,1); the box itself turns by 90° about Z
        assert!(
            (turned.pos[0]).abs() < 1e-9
                && (turned.pos[1] - 4.0).abs() < 1e-9
                && (turned.pos[2] - 1.0).abs() < 1e-9
        );
        let p = turned.world_xform().point(Vec3::new(1.0, 0.0, 0.0));
        assert!((p - Vec3::new(0.0, 5.0, 1.0)).length() < 1e-9, "{p:?}");
    }

    #[test]
    fn fillet_geometry_is_parametric_and_rejects_bad_edges() {
        let base = Arc::new(Operand {
            geom: Geometry::Box {
                sx: 10.0,
                sy: 10.0,
                sz: 10.0,
            },
            xf: Xform::IDENTITY,
        });
        let part = base.geom.part().unwrap();
        let edge = part
            .edges()
            .iter()
            .position(|e| {
                (e.start - Vec3::new(0.0, 0.0, 10.0)).length() < 1e-9
                    && (e.end - Vec3::new(10.0, 0.0, 10.0)).length() < 1e-9
            })
            .unwrap();
        let vol = |r: f64| {
            build(&Geometry::Fillet {
                base: base.clone(),
                edge: nurbix_brep::EdgeRef::of(&part, edge),
                size: r,
                size_end: None,
                chamfer: false,
                bevel: None,
                smooth: false,
                chain: false,
                more: Vec::new(),
            })
            .volume
        };
        let (v1, v2) = (vol(1.0), vol(2.0));
        assert!(
            (1000.0 - v1 - (1.0 - std::f64::consts::PI / 4.0) * 10.0).abs() < 0.1,
            "{v1}"
        );
        assert!(
            (1000.0 - v2 - (1.0 - std::f64::consts::PI / 4.0) * 40.0).abs() < 0.25,
            "{v2}"
        );
        // an out-of-range edge yields an empty body rather than a panic
        let bad = build(&Geometry::Fillet {
            base,
            edge: nurbix_brep::EdgeRef::index(999),
            size: 1.0,
            size_end: None,
            chamfer: false,
            bevel: None,
            smooth: false,
            chain: false,
            more: Vec::new(),
        });
        assert_eq!(bad.mesh.triangles.len(), 0);
    }

    #[test]
    fn circular_rims_can_be_rounded_and_keep_their_reference() {
        let base = Arc::new(Operand {
            geom: Geometry::Cylinder { r: 3.0, h: 5.0 },
            xf: Xform::IDENTITY,
        });
        let part = base.geom.part().unwrap();
        let rim = part
            .edges()
            .iter()
            .position(|e| {
                matches!(e.curve, nurbix_brep::Curve::Circle { .. })
                    && (e.start.z - 5.0).abs() < 1e-9
            })
            .unwrap();
        let edge = nurbix_brep::EdgeRef::of(&part, rim);
        let before = build(&base.geom).volume;
        let rounded = |h: f64, r: f64| {
            let base = Arc::new(Operand {
                geom: Geometry::Cylinder { r, h },
                xf: Xform::IDENTITY,
            });
            // a stale index must still find the rim of the resized cylinder
            let stale = nurbix_brep::EdgeRef {
                index: (rim + 1) % 3,
                ..edge
            };
            build(&Geometry::Fillet {
                base,
                edge: stale,
                size: 0.5,
                size_end: None,
                chamfer: false,
                bevel: None,
                smooth: false,
                chain: false,
                more: Vec::new(),
            })
            .volume
        };
        let removed = before - rounded(5.0, 3.0);
        assert!(removed > 0.8 && removed < 1.2, "{removed}");
        assert!(rounded(8.0, 3.0) > 0.0);
    }

    #[test]
    fn corner_blend_builds_and_follows_a_resized_box() {
        let boxed = |sx: f64| {
            Arc::new(Operand {
                geom: Geometry::Box {
                    sx,
                    sy: 30.0,
                    sz: 20.0,
                },
                xf: Xform::IDENTITY,
            })
        };
        let blend = |sx: f64| {
            build(&Geometry::FilletCorner {
                base: boxed(sx),
                vertex: [40.0, 30.0, 20.0],
                size: 5.0,
            })
            .volume
        };
        let (plain, rounded) = (40.0 * 30.0 * 20.0, blend(40.0));
        assert!(rounded < plain && plain - rounded > 100.0, "{rounded}");
        // the box grew along x: the blend still lands on the nearest corner
        let grown = blend(50.0);
        assert!(grown < 50.0 * 30.0 * 20.0 - 100.0, "{grown}");
        assert!(history(&Geometry::FilletCorner {
            base: boxed(40.0),
            vertex: [0.0; 3],
            size: 5.0
        })
        .ends_with(&["Corner blend 5.000".to_string()]));
    }

    #[test]
    fn round_sizes_can_be_edited_and_the_last_round_removed() {
        let base = Arc::new(Operand {
            geom: Geometry::Box {
                sx: 10.0,
                sy: 10.0,
                sz: 10.0,
            },
            xf: Xform::IDENTITY,
        });
        let part = base.geom.part().unwrap();
        let top = part
            .edges()
            .iter()
            .position(|e| {
                e.start.z == 10.0 && e.end.z == 10.0 && e.start.y == 0.0 && e.end.y == 0.0
            })
            .unwrap();
        let mut g = Geometry::Fillet {
            base,
            edge: nurbix_brep::EdgeRef::of(&part, top),
            size: 1.0,
            size_end: None,
            chamfer: false,
            bevel: None,
            smooth: false,
            chain: false,
            more: Vec::new(),
        };
        let v1 = build(&g).volume;
        {
            let mut sizes = round_sizes_mut(&mut g);
            assert_eq!(sizes.len(), 1);
            *sizes[0].1 = 2.0;
        }
        let v2 = build(&g).volume;
        assert!(v2 < v1 - 1.0, "{v1} {v2}");
        let plain = without_last_round(&g).unwrap();
        assert!((build(&plain).volume - 1000.0).abs() < 1e-6);
        assert!(without_last_round(&plain).is_none());
    }

    #[test]
    fn shells_follow_their_open_face_and_edit_in_place() {
        let base = Arc::new(Operand {
            geom: Geometry::Box {
                sx: 10.0,
                sy: 10.0,
                sz: 10.0,
            },
            xf: Xform::IDENTITY,
        });
        let part = base.geom.part().unwrap();
        let top = part
            .faces
            .iter()
            .position(|f| matches!(&f.surface, nurbix_brep::Surface::Plane(fr) if (fr.z * if f.same_sense { 1.0 } else { -1.0 }).z > 0.99))
            .unwrap();
        let open = vec![PlaneRef::of(&part, top).unwrap()];
        let mut g = Geometry::Shell {
            base: base.clone(),
            thickness: 1.0,
            open,
        };
        assert!((build(&g).volume - 424.0).abs() < 1e-3);
        assert_eq!(history(&g), ["Box", "Shell 1.000 (1 open)"]);
        *round_sizes_mut(&mut g)[0].1 = 2.0;
        // wall 2: cavity 6 × 6 × 8
        assert!((build(&g).volume - (1000.0 - 288.0)).abs() < 1e-3);
        // the open face is found again after the box grows
        let Geometry::Shell { open, .. } = &g else {
            panic!()
        };
        let taller = Geometry::Shell {
            base: Arc::new(Operand {
                geom: Geometry::Box {
                    sx: 10.0,
                    sy: 10.0,
                    sz: 14.0,
                },
                xf: Xform::IDENTITY,
            }),
            thickness: 1.0,
            open: open.clone(),
        };
        // the top plane moved from z = 10 to z = 14: nearest plane with the same normal
        assert!((build(&taller).volume - (1400.0 - 8.0 * 8.0 * 13.0)).abs() < 1e-3);
    }

    #[test]
    fn shells_work_on_non_convex_bodies_made_with_booleans() {
        let op = |geom| {
            Arc::new(Operand {
                geom,
                xf: Xform::IDENTITY,
            })
        };
        let l = Geometry::Boolean {
            a: op(Geometry::Box {
                sx: 10.0,
                sy: 10.0,
                sz: 5.0,
            }),
            b: op(Geometry::Box {
                sx: 5.0,
                sy: 10.0,
                sz: 10.0,
            }),
            op: nurbix_mesh::csg::BoolOp::Union,
        };
        let shelled = Geometry::Shell {
            base: op(l),
            thickness: 1.0,
            open: Vec::new(),
        };
        let built = build(&shelled);
        assert!(built.error.is_none(), "{:?}", built.error);
        assert!((built.volume - 438.0).abs() < 1e-3, "{}", built.volume);
    }

    #[test]
    fn variable_radius_fillets_build_and_show_both_sizes() {
        let base = Arc::new(Operand {
            geom: Geometry::Box {
                sx: 10.0,
                sy: 10.0,
                sz: 10.0,
            },
            xf: Xform::IDENTITY,
        });
        let part = base.geom.part().unwrap();
        let top = part
            .edges()
            .iter()
            .position(|e| {
                e.start.z == 10.0 && e.end.z == 10.0 && e.start.y == 0.0 && e.end.y == 0.0
            })
            .unwrap();
        let g = |end| Geometry::Fillet {
            base: base.clone(),
            edge: nurbix_brep::EdgeRef::of(&part, top),
            size: 1.0,
            size_end: end,
            chamfer: false,
            bevel: None,
            smooth: false,
            chain: false,
            more: Vec::new(),
        };
        let (uniform, ramp) = (build(&g(None)), build(&g(Some(3.0))));
        assert!(ramp.error.is_none(), "{:?}", ramp.error);
        assert!(ramp.volume < uniform.volume - 1.0);
        assert_eq!(history(&g(Some(3.0))), ["Box", "Fillet 1.000 to 3.000"]);
    }

    #[test]
    fn chamfers_not_alike_on_both_faces_build_and_say_so() {
        let base = Arc::new(Operand {
            geom: Geometry::Box {
                sx: 10.0,
                sy: 10.0,
                sz: 10.0,
            },
            xf: Xform::IDENTITY,
        });
        let part = base.geom.part().unwrap();
        let top = (part.edges().iter())
            .position(|e| e.start.z == 10.0 && e.end.z == 10.0)
            .unwrap();
        let g = |second, angle| Geometry::Fillet {
            base: base.clone(),
            edge: nurbix_brep::EdgeRef::of(&part, top),
            size: 1.0,
            size_end: None,
            chamfer: true,
            bevel: Some(Bevel {
                second,
                angle,
                swap: false,
            }),
            smooth: false,
            chain: true,
            more: Vec::new(),
        };
        let (two, slanted) = (g(3.0, false), g(60.0, true));
        assert!((build(&two).volume - 985.0).abs() < 1e-6);
        let off = 5.0 * 60f64.to_radians().tan();
        assert!((build(&slanted).volume - 1000.0 + off).abs() < 1e-6);
        assert_eq!(history(&two), ["Box", "Chamfer 1.000 x 3.000 (chain)"]);
        assert_eq!(history(&slanted), ["Box", "Chamfer 1.000 x 60.0° (chain)"]);
        // both widths are values to change, by themselves and by a parameter
        let mut now = two.clone();
        let sizes = round_sizes_mut(&mut now);
        let names: Vec<_> = sizes.iter().map(|s| s.0).collect();
        assert_eq!(names, ["Chamfer", "Chamfer, second distance"]);
        *crate::params::value_mut(&mut now, "Second distance").unwrap() = 4.0;
        assert!((build(&now).volume - 980.0).abs() < 1e-6);
        assert!(crate::params::value_mut(&mut now, "Angle (°)").is_none());
        // too wide for the face, or an angle past the other one, is told
        assert!(build(&g(30.0, false)).error.is_some());
        assert!(build(&g(95.0, true)).error.is_some());
    }

    #[test]
    fn a_body_scales_as_a_step_of_its_history() {
        let drilled = Geometry::Boolean {
            a: Arc::new(Operand {
                geom: Geometry::Box {
                    sx: 10.0,
                    sy: 10.0,
                    sz: 4.0,
                },
                xf: Xform::IDENTITY,
            }),
            b: Arc::new(Operand {
                geom: Geometry::Cylinder { r: 2.0, h: 8.0 },
                xf: Xform::translation(Vec3::new(5.0, 5.0, -2.0)),
            }),
            op: nurbix_mesh::csg::BoolOp::Subtract,
        };
        let was = build(&drilled).volume;
        let g = |by, each| Geometry::FaceEdit {
            base: Arc::new(Operand {
                geom: drilled.clone(),
                xf: Xform::IDENTITY,
            }),
            edit: FaceEdit::Scale {
                about: [5.0, 5.0, 0.0],
                by,
                each,
            },
        };
        let (even, long) = (g([2.0, 9.0, 9.0], false), g([3.0, 1.0, 1.0], true));
        assert!((build(&even).volume / was - 8.0).abs() < 0.01);
        assert!((build(&long).volume / was - 3.0).abs() < 0.01);
        let (lo, hi) = build(&long).bounds;
        assert!((lo.x + 10.0).abs() < 1e-9 && (hi.x - 20.0).abs() < 1e-9);
        assert_eq!(history(&even).last().unwrap(), "Scale 2");
        assert_eq!(history(&long).last().unwrap(), "Scale 3 × 1 × 1");
        // the factors are values to change, by themselves and by a parameter
        let mut now = long.clone();
        let names: Vec<_> = round_sizes_mut(&mut now).iter().map(|s| s.0).collect();
        assert_eq!(names, ["Scale X", "Scale Y", "Scale Z"]);
        *crate::params::value_mut(&mut now, "Factor Z").unwrap() = 2.0;
        assert!((build(&now).volume / was - 6.0).abs() < 0.02);
        // the faces keep their names, so what was picked on them is found again
        let part = |g: &Geometry| g.part().unwrap();
        assert_eq!(part(&drilled).names, part(&long).names);
        assert!(build(&g([0.0, 1.0, 1.0], true)).error.is_some());
    }

    #[test]
    fn curvature_continuous_fillets_build_and_say_so() {
        let base = Arc::new(Operand {
            geom: Geometry::Box {
                sx: 10.0,
                sy: 10.0,
                sz: 10.0,
            },
            xf: Xform::IDENTITY,
        });
        let part = base.geom.part().unwrap();
        let all: Vec<_> = (0..12)
            .map(|e| nurbix_brep::EdgeRef::of(&part, e))
            .collect();
        let g = |smooth, size| Geometry::Fillet {
            base: base.clone(),
            edge: all[0],
            size,
            size_end: None,
            chamfer: false,
            bevel: None,
            smooth,
            chain: true,
            more: all[1..].to_vec(),
        };
        let (ball, smooth) = (build(&g(false, 2.0)), build(&g(true, 2.0)));
        assert!(smooth.error.is_none(), "{:?}", smooth.error);
        assert!(ball.volume < smooth.volume && smooth.volume < 1000.0);
        let told = history(&g(true, 2.0));
        assert_eq!(told, ["Box", "Fillet 2.000 G2 (12 edges)"]);
        assert!(explain_failure(&g(true, 9.0)).starts_with("fillet failed: "));
    }

    #[test]
    fn a_tangent_chain_fillet_rounds_the_whole_outline() {
        // a box with its four vertical edges rounded: its top outline is one closed chain
        let mut geom = Geometry::Box {
            sx: 20.0,
            sy: 12.0,
            sz: 8.0,
        };
        for (x, y) in [(0.0, 0.0), (20.0, 0.0), (20.0, 12.0), (0.0, 12.0)] {
            let part = geom.part().unwrap();
            let e = part
                .edges()
                .iter()
                .position(|e| {
                    [e.start, e.end]
                        .iter()
                        .all(|p| (p.x - x).abs() < 1e-9 && (p.y - y).abs() < 1e-9)
                })
                .unwrap();
            geom = Geometry::Fillet {
                base: Arc::new(Operand {
                    geom,
                    xf: Xform::IDENTITY,
                }),
                edge: nurbix_brep::EdgeRef::of(&part, e),
                size: 3.0,
                size_end: None,
                chamfer: false,
                bevel: None,
                smooth: false,
                chain: false,
                more: Vec::new(),
            };
        }
        let part = geom.part().unwrap();
        let top = part
            .edges()
            .iter()
            .position(|e| {
                [e.start, e.end]
                    .iter()
                    .all(|p| (p.z - 8.0).abs() < 1e-9 && p.y.abs() < 1e-9)
            })
            .unwrap();
        let rounded = |chain| Geometry::Fillet {
            base: Arc::new(Operand {
                geom: geom.clone(),
                xf: Xform::IDENTITY,
            }),
            edge: nurbix_brep::EdgeRef::of(&part, top),
            size: 1.0,
            size_end: None,
            chamfer: false,
            bevel: None,
            smooth: false,
            chain,
            more: Vec::new(),
        };
        let (one, all) = (build(&rounded(false)), build(&rounded(true)));
        assert!(all.error.is_none(), "{:?}", all.error);
        // the chain takes the spandrel off the whole 64 - 24 + 6π outline
        let k = 1.0 - std::f64::consts::PI / 4.0;
        assert!(
            all.volume < one.volume - k * 40.0,
            "{} {}",
            all.volume,
            one.volume
        );
        assert_eq!(
            history(&rounded(true)).last().unwrap(),
            "Fillet 1.000 (chain)"
        );
        let faces = |g: &Geometry| g.part().unwrap().faces.len();
        assert_eq!(faces(&rounded(true)), part.faces.len() + 8);
    }

    /// A hole that comes right up to a side leaves a wall of no thickness: the body is there in
    /// triangles, and says why; a hole beside it has exact faces and nothing to say.
    #[test]
    fn a_body_in_triangles_only_says_why() {
        let holed = |x: f64| {
            let of = |geom, xf| Arc::new(Operand { geom, xf });
            let (sx, sy, sz) = (20.0, 14.0, 10.0);
            Geometry::Boolean {
                a: of(Geometry::Box { sx, sy, sz }, Xform::IDENTITY),
                b: of(
                    Geometry::Cylinder { r: 3.0, h: 10.0 },
                    Xform::translation(Vec3::new(x, 7.0, 0.0)),
                ),
                op: nurbix_mesh::csg::BoolOp::Subtract,
            }
        };
        let thin = build(&holed(3.0));
        let note = thin.note.expect("told");
        assert!(thin.part.is_none() && !thin.mesh.triangles.is_empty());
        assert!(note.starts_with("made of triangles only: "), "{note}");
        assert!(note.contains("touch along a line"), "{note}");
        assert!(!crate::i18n::tr_said(&note).is_empty());
        let beside = build(&holed(5.0));
        assert!(beside.part.is_some() && beside.note.is_none());
    }

    #[test]
    fn features_can_be_reordered() {
        let op = |geom| {
            Arc::new(Operand {
                geom,
                xf: Xform::IDENTITY,
            })
        };
        let base = Geometry::Box {
            sx: 10.0,
            sy: 10.0,
            sz: 10.0,
        };
        let part = base.part().unwrap();
        let top = part
            .edges()
            .iter()
            .position(|e| {
                e.start.z == 10.0 && e.end.z == 10.0 && e.start.y == 0.0 && e.end.y == 0.0
            })
            .unwrap();
        let drilled = Geometry::Boolean {
            a: op(base),
            b: op(Geometry::Cylinder { r: 2.0, h: 20.0 }),
            op: nurbix_mesh::csg::BoolOp::Subtract,
        };
        let rounded = Geometry::Fillet {
            base: op(drilled),
            edge: nurbix_brep::EdgeRef::of(&part, top),
            size: 1.0,
            size_end: None,
            chamfer: false,
            bevel: None,
            smooth: false,
            chain: false,
            more: Vec::new(),
        };
        let swapped = move_feature_up(&rounded, 2).unwrap();
        assert_eq!(history(&swapped), ["Box", "Fillet 1.000", "Cut Cylinder"]);
        // the bore and the fillet do not interact: same volume either way
        let (a, b) = (build(&rounded), build(&swapped));
        assert!(b.error.is_none(), "{:?}", b.error);
        assert!(
            (a.volume - b.volume).abs() < 1e-3 * a.volume,
            "{} {}",
            a.volume,
            b.volume
        );
        // moving the first feature or an out-of-range one does nothing
        assert!(move_feature_up(&rounded, 1).is_none());
        assert!(move_feature_up(&rounded, 3).is_none());
    }

    #[test]
    fn any_feature_can_be_removed_from_the_chain() {
        let op = |geom| {
            Arc::new(Operand {
                geom,
                xf: Xform::IDENTITY,
            })
        };
        let base = Geometry::Box {
            sx: 10.0,
            sy: 10.0,
            sz: 10.0,
        };
        let part = base.part().unwrap();
        let top = part
            .edges()
            .iter()
            .position(|e| {
                e.start.z == 10.0 && e.end.z == 10.0 && e.start.y == 0.0 && e.end.y == 0.0
            })
            .unwrap();
        let drilled = Geometry::Boolean {
            a: op(base),
            b: op(Geometry::Cylinder { r: 2.0, h: 20.0 }),
            op: nurbix_mesh::csg::BoolOp::Subtract,
        };
        let rounded = Geometry::Fillet {
            base: op(drilled),
            edge: nurbix_brep::EdgeRef::of(&part, top),
            size: 1.0,
            size_end: None,
            chamfer: false,
            bevel: None,
            smooth: false,
            chain: false,
            more: Vec::new(),
        };
        assert_eq!(history(&rounded).len(), 3);
        // drop the middle feature (the bore): the fillet stays
        let no_bore = remove_feature(&rounded, 1).unwrap();
        assert_eq!(history(&no_bore), ["Box", "Fillet 1.000"]);
        let v = build(&no_bore).volume;
        assert!(v < 1000.0 && v > 990.0, "{v}");
        // drop the last: the bore stays
        let no_fillet = remove_feature(&rounded, 2).unwrap();
        assert_eq!(history(&no_fillet), ["Box", "Cut Cylinder"]);
        assert!(remove_feature(&rounded, 0).is_none());
    }

    #[test]
    fn failed_features_explain_themselves() {
        let base = Arc::new(Operand {
            geom: Geometry::Box {
                sx: 4.0,
                sy: 4.0,
                sz: 4.0,
            },
            xf: Xform::IDENTITY,
        });
        let bad = Geometry::Fillet {
            base: base.clone(),
            edge: nurbix_brep::EdgeRef::index(999),
            size: 1.0,
            size_end: None,
            chamfer: false,
            bevel: None,
            smooth: false,
            chain: false,
            more: Vec::new(),
        };
        let built = build(&bad);
        assert!(built.mesh.triangles.is_empty());
        let msg = built.error.expect("error recorded");
        assert!(msg.contains("fillet failed"), "{msg}");
        // a failure upstream is reported for the dependent feature too
        let chained = Geometry::Fillet {
            base: Arc::new(Operand {
                geom: bad,
                xf: Xform::IDENTITY,
            }),
            edge: nurbix_brep::EdgeRef::index(0),
            size: 1.0,
            size_end: None,
            chamfer: false,
            bevel: None,
            smooth: false,
            chain: false,
            more: Vec::new(),
        };
        assert!(build(&chained)
            .error
            .unwrap()
            .contains("previous feature failed"));
        assert!(build(&base.geom).error.is_none());
    }

    #[test]
    fn a_body_rolls_back_and_forward_and_takes_features_in_between() {
        let op = |g: Geometry| {
            Arc::new(Operand {
                geom: g,
                xf: Xform::IDENTITY,
            })
        };
        let base = Geometry::Box {
            sx: 20.0,
            sy: 10.0,
            sz: 10.0,
        };
        let part = base.part().unwrap();
        let top = part
            .edges()
            .iter()
            .position(|e| {
                e.start.z == 10.0 && e.end.z == 10.0 && e.start.y == 0.0 && e.end.y == 0.0
            })
            .unwrap();
        let drilled = Geometry::Boolean {
            a: op(base),
            b: op(Geometry::Cylinder { r: 2.0, h: 20.0 }),
            op: nurbix_mesh::csg::BoolOp::Subtract,
        };
        let rounded = Geometry::Fillet {
            base: op(drilled),
            edge: nurbix_brep::EdgeRef::of(&part, top),
            size: 1.0,
            size_end: None,
            chamfer: false,
            bevel: None,
            smooth: false,
            chain: false,
            more: Vec::new(),
        };
        let mut b = body(1, rounded, [0.0; 3]);
        let whole = build(&b.geom).volume;
        assert_eq!(feature_tree(&b), (history(&b.geom), 3));
        // back to the bare box: two features set aside, the tree still lists all three
        assert!(roll_to(&mut b, 1));
        assert_eq!((history(&b.geom).len(), b.tail.len()), (1, 2));
        assert!((build(&b.geom).volume - 2000.0).abs() < 1e-9);
        let (tree, active) = feature_tree(&b);
        assert_eq!((tree.len(), active), (3, 1));
        assert!(!roll_to(&mut b, 1), "already there");
        // to after the bore
        assert!(roll_to(&mut b, 2));
        assert_eq!(b.tail.len(), 1);
        // a feature made now goes under the round: the far end face moved out by 5
        let p = b.geom.part().unwrap();
        let end = (0..p.faces.len())
            .find(|&i| FaceRef::middle(&p.faces[i]).x > 19.9)
            .unwrap();
        b.geom = Geometry::FaceEdit {
            base: op(b.geom.clone()),
            edit: FaceEdit::Offset {
                face: FaceRef::of(&p, end).unwrap(),
                d: 5.0,
            },
        };
        assert!(roll_to(&mut b, usize::MAX));
        assert!(b.tail.is_empty());
        let h = history(&b.geom);
        assert_eq!(h.len(), 4);
        assert_eq!(
            (h[2].as_str(), h[3].as_str()),
            ("Move face 5.000", "Fillet 1.000")
        );
        // the round now runs along the longer edge: 5 × 10 × 10 more, less a longer round
        let grown = build(&b.geom).volume;
        let round = (1.0 - std::f64::consts::PI / 4.0) * 5.0;
        assert!(
            (grown - (whole + 500.0 - round)).abs() < 0.1,
            "{grown} {whole}"
        );
        // what hangs on what: a mate
        let mut other = body(2, Geometry::Sphere { r: 1.0 }, [0.0; 3]);
        other.mates = vec![mate_of(
            MateKind::Parallel,
            ([0.0; 3], [0.0, 0.0, 1.0]),
            1,
            ([0.0; 3], [0.0, 0.0, 1.0]),
            0.0,
        )];
        assert_eq!(dependencies(&[b, other]), vec![(2, 1, "mate")]);
    }

    #[test]
    fn features_follow_named_faces_when_the_solid_under_them_changes() {
        let op = |g: Geometry| {
            Arc::new(Operand {
                geom: g,
                xf: Xform::IDENTITY,
            })
        };
        let block = |sy: f64| Geometry::Box {
            sx: 20.0,
            sy,
            sz: 10.0,
        };
        let part = block(10.0).part().unwrap();
        assert_eq!(part.names.len(), 6);
        // a round on the edge between the top and the far side (y = 10), a shell open at
        // the far side, the far side moved out: each refers to the block's faces
        let far_edge = part
            .edges()
            .iter()
            .position(|e| {
                e.start.z == 10.0 && e.end.z == 10.0 && e.start.y == 10.0 && e.end.y == 10.0
            })
            .unwrap();
        let far_face = (0..6)
            .find(|&i| FaceRef::middle(&part.faces[i]).y > 9.9)
            .unwrap();
        let edge = nurbix_brep::EdgeRef::of(&part, far_edge);
        let open = PlaneRef::of(&part, far_face).unwrap();
        let face = FaceRef::of(&part, far_face).unwrap();
        assert!(edge.faces.is_some() && open.name.is_some() && face.name.is_some());
        let rounded = |sy: f64| Geometry::Fillet {
            base: op(block(sy)),
            edge,
            size: 2.0,
            size_end: None,
            chamfer: false,
            bevel: None,
            smooth: false,
            chain: false,
            more: Vec::new(),
        };
        let shelled = |sy: f64| Geometry::Shell {
            base: op(block(sy)),
            thickness: 1.0,
            open: vec![open],
        };
        let moved = |sy: f64| Geometry::FaceEdit {
            base: op(block(sy)),
            edit: FaceEdit::Offset { face, d: 3.0 },
        };
        // the block made 30 deep: the near side (y = 0) is now the closer to where the far
        // one was, and its plane the nearer of the two with that normal... the names hold
        let round = rounded(30.0).part().unwrap();
        let axis_y = round
            .faces
            .iter()
            .find_map(|f| match &f.surface {
                nurbix_brep::Surface::Cylinder { frame, .. } => Some(frame.o.y),
                _ => None,
            })
            .unwrap();
        assert!(
            (axis_y - 28.0).abs() < 1e-9,
            "the round is at the far side: {axis_y}"
        );
        let shell = shelled(30.0).part().unwrap();
        let (_, hi) = shell.bounds().unwrap();
        let open_at_far = !shell
            .faces
            .iter()
            .any(|f| f.loops.len() == 1 && (FaceRef::middle(f).y - hi.y).abs() < 1e-9);
        assert!(open_at_far, "the shell is open at y = 30");
        let grown = moved(30.0).part().unwrap();
        assert!((grown.bounds().unwrap().1.y - 33.0).abs() < 1e-9);
        // the round's own faces are new ones of its place; the block's keep their names
        assert!(
            round.names.iter().any(|n| n.starts_with("1.n")),
            "{:?}",
            round.names
        );
        assert_eq!(
            round.names.iter().filter(|n| n.starts_with("0.f")).count(),
            6
        );
        // a feature on the rounded block names its edges by those faces in turn
        let again = nurbix_brep::EdgeRef::of(&round, 0);
        assert_eq!(
            again.resolve(&rounded(45.0).part().unwrap()),
            again.resolve(&round)
        );
    }

    #[test]
    fn a_configuration_leaves_features_out_and_puts_them_back() {
        let op = |geom: Geometry| {
            Arc::new(Operand {
                geom,
                xf: Xform::IDENTITY,
            })
        };
        let filleted = Geometry::Fillet {
            base: op(Geometry::Box {
                sx: 10.0,
                sy: 8.0,
                sz: 6.0,
            }),
            edge: nurbix_brep::EdgeRef::index(0),
            size: 1.0,
            size_end: None,
            chamfer: false,
            bevel: None,
            smooth: false,
            chain: false,
            more: Vec::new(),
        };
        let shelled = Geometry::Shell {
            base: op(filleted),
            thickness: 1.0,
            open: Vec::new(),
        };
        let mut b = body(1, shelled, [0.0; 3]);
        let all = history(&b.geom);
        assert_eq!(all.len(), 3);
        // the fillet left out: the shell sits on the box
        assert!(suppress(&mut b, &[1]));
        let out = |s: &String| format!("{s} (left out)");
        let volume = |b: &Body| build(&b.geom).volume;
        let shell = |sx: f64, sy: f64, sz: f64| sx * sy * sz - (sx - 2.0) * (sy - 2.0) * (sz - 2.0);
        assert!((volume(&b) - shell(10.0, 8.0, 6.0)).abs() < 1e-6);
        assert_eq!(
            history(&b.geom),
            [all[0].clone(), out(&all[1]), all[2].clone()]
        );
        assert_eq!(history(&whole_geometry(&b)), all);
        assert_eq!(crate::steps::out_of(&b.geom), [1]);
        // the tree says which are out; the base can not be left out
        assert_eq!(feature_tree(&b).0.len(), 3);
        assert!(!suppress(&mut b, &[1, 0]));
        // another configuration: the shell out, the fillet back
        assert!(suppress(&mut b, &[2]));
        assert_eq!(
            history(&b.geom),
            [all[0].clone(), all[1].clone(), out(&all[2])]
        );
        // rolled back and forward it is still out
        assert!(roll_to(&mut b, 1) && roll_to(&mut b, 3));
        assert_eq!(crate::steps::out_of(&b.geom), [2]);
        // none: everything back as it was
        assert!(suppress(&mut b, &[]));
        assert_eq!(history(&b.geom), all);
        assert!(crate::steps::out_of(&b.geom).is_empty());
    }

    #[test]
    fn history_lists_features_oldest_first() {
        let base = Arc::new(Operand {
            geom: Geometry::Box {
                sx: 4.0,
                sy: 4.0,
                sz: 4.0,
            },
            xf: Xform::IDENTITY,
        });
        let h = history(&Geometry::Fillet {
            base: Arc::new(Operand {
                geom: Geometry::Boolean {
                    a: base.clone(),
                    b: Arc::new(Operand {
                        geom: Geometry::Cylinder { r: 1.0, h: 2.0 },
                        xf: Xform::IDENTITY,
                    }),
                    op: nurbix_mesh::csg::BoolOp::Subtract,
                },
                xf: Xform::IDENTITY,
            }),
            edge: nurbix_brep::EdgeRef::index(0),
            size: 0.5,
            size_end: None,
            chamfer: false,
            bevel: None,
            smooth: false,
            chain: false,
            more: Vec::new(),
        });
        assert_eq!(h, ["Box", "Cut Cylinder", "Fillet 0.500"]);
    }

    #[test]
    fn pick_hit_returns_the_surface_point() {
        let bodies = vec![body(
            1,
            Geometry::Box {
                sx: 2.0,
                sy: 2.0,
                sz: 2.0,
            },
            [10.0, 0.0, 0.0],
        )];
        let mut cache = BuiltCache::default();
        refresh_cache(&bodies, &mut cache);
        let (id, p) = pick_hit(
            &bodies,
            &cache,
            Vec3::new(0.0, 1.0, 1.0),
            Vec3::new(1.0, 0.0, 0.0),
        )
        .unwrap();
        assert_eq!(id, 1);
        assert!((p - Vec3::new(10.0, 1.0, 1.0)).length() < 1e-9, "{p:?}");
    }

    #[test]
    fn sketch_on_a_picked_face_cuts_a_pocket() {
        use crate::sketch::{SketchData, SketchOp};
        let bodies = vec![body(
            1,
            Geometry::Box {
                sx: 10.0,
                sy: 10.0,
                sz: 4.0,
            },
            [0.0; 3],
        )];
        let mut cache = BuiltCache::default();
        refresh_cache(&bodies, &mut cache);
        // look straight down onto the top face
        let (id, face, hit) = pick_face(
            &bodies,
            &cache,
            Vec3::new(5.0, 5.0, 20.0),
            Vec3::new(0.0, 0.0, -1.0),
        )
        .unwrap();
        assert_eq!((id, hit.z.round()), (1, 4.0));
        let plane = face_plane(&bodies[0], cache.get(1).unwrap(), face).unwrap();
        // a 3 × 3 pocket 2 deep drawn on that face
        let mut d = SketchData::new(plane);
        let p = [
            d.sk.add_point(2.0, 2.0),
            d.sk.add_point(5.0, 2.0),
            d.sk.add_point(5.0, 5.0),
            d.sk.add_point(2.0, 5.0),
        ];
        for i in 0..4 {
            d.sk.add_line(p[i], p[(i + 1) % 4]);
        }
        let tool = Geometry::Sketch {
            data: Arc::new(d),
            op: SketchOp::Extrude { depth: -2.0 },
        };
        let cut = Geometry::Boolean {
            a: Arc::new(Operand {
                geom: bodies[0].geom.clone(),
                xf: Xform::IDENTITY,
            }),
            b: Arc::new(Operand {
                geom: tool,
                xf: Xform::IDENTITY,
            }),
            op: nurbix_mesh::csg::BoolOp::Subtract,
        };
        let v = build(&cut).volume;
        assert!((v - (400.0 - 9.0 * 2.0)).abs() < 1e-3, "{v}");
        // a curved face is not a sketch plane
        let cyl = vec![body(2, Geometry::Cylinder { r: 1.0, h: 2.0 }, [0.0; 3])];
        let mut c2 = BuiltCache::default();
        refresh_cache(&cyl, &mut c2);
        let built = c2.get(2).unwrap();
        let side = (0..built.part.as_ref().unwrap().faces.len())
            .filter(|&f| face_plane(&cyl[0], built, f).is_none())
            .count();
        assert_eq!(side, 1);
    }

    #[test]
    fn sketch_tools_in_a_chain_can_be_found_and_edited() {
        use crate::sketch::{SketchData, SketchOp, SketchPlane};
        let rect = |x0: f64, w: f64| {
            let mut d = SketchData::new(SketchPlane::Xy);
            let p = [
                d.sk.add_point(x0, 1.0),
                d.sk.add_point(x0 + w, 1.0),
                d.sk.add_point(x0 + w, 1.0 + w),
                d.sk.add_point(x0, 1.0 + w),
            ];
            for i in 0..4 {
                d.sk.add_line(p[i], p[(i + 1) % 4]);
            }
            Geometry::Sketch {
                data: Arc::new(d),
                op: SketchOp::Extrude { depth: 8.0 },
            }
        };
        let op = |geom| {
            Arc::new(Operand {
                geom,
                xf: Xform::IDENTITY,
            })
        };
        let step1 = Geometry::Boolean {
            a: op(Geometry::Box {
                sx: 10.0,
                sy: 10.0,
                sz: 4.0,
            }),
            b: op(rect(1.0, 2.0)),
            op: nurbix_mesh::csg::BoolOp::Subtract,
        };
        let mut chain = Geometry::Boolean {
            a: op(step1),
            b: op(rect(6.0, 1.0)),
            op: nurbix_mesh::csg::BoolOp::Subtract,
        };
        assert_eq!(sketch_tool_count(&chain), 2);
        let before = build(&chain).volume; // through-pockets 2×2 and 1×1: 400/ ... 10·10·4 − 4·4 − 1·4
        assert!((before - (400.0 - 16.0 - 4.0)).abs() < 1e-3, "{before}");
        // widen the first (oldest) pocket's tool in place
        if let Some(Geometry::Sketch { op, .. }) = sketch_tool_mut(&mut chain, 0) {
            *op = SketchOp::Extrude { depth: 1.0 };
        }
        let after = build(&chain).volume;
        assert!((after - (400.0 - 4.0 - 4.0)).abs() < 1e-3, "{after}");
        assert!(sketch_tool_mut(&mut chain, 2).is_none());
    }
}
