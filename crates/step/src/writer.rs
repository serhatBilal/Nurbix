//! B-Rep → STEP AP214 (`AUTOMOTIVE_DESIGN`) writer; with PMI, AP242.

use crate::given::Given;
use crate::part21::{Entity, Param, Record};
use crate::reader::{records, references, Anchor, Annotation, PmiSource, SavedView};
use crate::{Product, Tree};
use nurbix_brep::{Curve, Edge, Face, Frame, Part, Surface, Xform};
use nurbix_nurbs::Vec3;
use std::collections::{HashMap, HashSet};
use std::fmt::Write;
use std::sync::Arc;

pub(crate) struct W {
    out: String,
    next: u64,
    points: HashMap<[u64; 3], u64>,
    dirs: HashMap<[u64; 3], u64>,
    verts: HashMap<[u64; 3], u64>,
    edges: HashMap<*const Edge, u64>,
    /// The faces of the part written last, in its order, and its edges by where they are
    /// (face, loop, coedge).
    face_ids: Vec<u64>,
    edge_at: HashMap<(usize, usize, usize), u64>,
}

/// The semantic PMI of one file read, to write with the parts it hangs on: for each part of
/// that model, the part written for it (index into the parts written) and how it was placed
/// (from the file's coordinates to those written; `None` when it is not written or has
/// changed since, and its items are left out), and the callouts written for the model's (its
/// annotations' indices, to those of the annotations written).
pub struct SemanticOut<'a> {
    pub source: &'a PmiSource,
    pub parts: Vec<Option<(usize, Xform)>>,
    pub callouts: HashMap<usize, usize>,
}

/// The entities written for a part, which anchors of semantic PMI stand for.
#[derive(Default)]
pub(crate) struct PartIds {
    /// Its faces by index (empty when the faces written are not those of the part given).
    pub(crate) faces: Vec<u64>,
    edges: HashMap<(usize, usize, usize), u64>,
    solid: u64,
    pub(crate) shape: u64,
    definition: u64,
    pub(crate) representation: u64,
    pub(crate) context: u64,
    /// Its draughting model of all its callouts, when it has callouts.
    pub(crate) model: Option<u64>,
}

fn key(v: Vec3) -> [u64; 3] {
    [v.x.to_bits(), v.y.to_bits(), v.z.to_bits()]
}

/// STEP real: always contains a decimal point.
pub(crate) fn r(x: f64) -> String {
    if x == 0.0 {
        return "0.".into();
    }
    let s = format!("{x:E}");
    match s.split_once('E') {
        Some((m, e)) if !m.contains('.') => format!("{m}.E{e}"),
        _ => s,
    }
}

pub(crate) fn esc(s: &str) -> String {
    crate::part21::encode_string(s)
}

impl W {
    fn new() -> W {
        W {
            out: String::new(),
            next: 1,
            points: HashMap::new(),
            dirs: HashMap::new(),
            verts: HashMap::new(),
            edges: HashMap::new(),
            face_ids: Vec::new(),
            edge_at: HashMap::new(),
        }
    }

    pub(crate) fn emit(&mut self, body: impl AsRef<str>) -> u64 {
        let id = self.next;
        self.next += 1;
        let _ = writeln!(self.out, "#{id}={};", body.as_ref());
        id
    }

    fn point(&mut self, p: Vec3) -> u64 {
        if let Some(&id) = self.points.get(&key(p)) {
            return id;
        }
        let id = self.emit(format!(
            "CARTESIAN_POINT('',({},{},{}))",
            r(p.x),
            r(p.y),
            r(p.z)
        ));
        self.points.insert(key(p), id);
        id
    }

    fn dir(&mut self, d: Vec3) -> u64 {
        if let Some(&id) = self.dirs.get(&key(d)) {
            return id;
        }
        let id = self.emit(format!("DIRECTION('',({},{},{}))", r(d.x), r(d.y), r(d.z)));
        self.dirs.insert(key(d), id);
        id
    }

    fn placement(&mut self, f: &Frame) -> u64 {
        let (o, z, x) = (self.point(f.o), self.dir(f.z), self.dir(f.x));
        self.emit(format!("AXIS2_PLACEMENT_3D('',#{o},#{z},#{x})"))
    }

    fn vertex(&mut self, p: Vec3) -> u64 {
        if let Some(&id) = self.verts.get(&key(p)) {
            return id;
        }
        let pt = self.point(p);
        let id = self.emit(format!("VERTEX_POINT('',#{pt})"));
        self.verts.insert(key(p), id);
        id
    }

    fn knots(k: &[f64]) -> (String, String) {
        let mut vals: Vec<(f64, usize)> = Vec::new();
        for &x in k {
            match vals.last_mut() {
                Some((v, m)) if *v == x => *m += 1,
                _ => vals.push((x, 1)),
            }
        }
        (
            vals.iter()
                .map(|(_, m)| m.to_string())
                .collect::<Vec<_>>()
                .join(","),
            vals.iter()
                .map(|(v, _)| r(*v))
                .collect::<Vec<_>>()
                .join(","),
        )
    }

    fn curve(&mut self, c: &Curve) -> u64 {
        match c {
            Curve::Line { o, dir } => {
                let len = dir.length();
                let (p, d) = (self.point(*o), self.dir(*dir / len));
                let v = self.emit(format!("VECTOR('',#{d},{})", r(len)));
                self.emit(format!("LINE('',#{p},#{v})"))
            }
            Curve::Circle { frame, radius } => {
                let a = self.placement(frame);
                self.emit(format!("CIRCLE('',#{a},{})", r(*radius)))
            }
            Curve::Ellipse { frame, a, b } => {
                let pl = self.placement(frame);
                self.emit(format!("ELLIPSE('',#{pl},{},{})", r(*a), r(*b)))
            }
            Curve::Polyline(p) => {
                let pts: Vec<String> = p.iter().map(|v| format!("#{}", self.point(*v))).collect();
                self.emit(format!("POLYLINE('',({}))", pts.join(",")))
            }
            Curve::Nurbs(n) => {
                let pts: Vec<String> = n
                    .control_points()
                    .iter()
                    .map(|c| format!("#{}", self.point(c.project())))
                    .collect();
                let (m, k) = Self::knots(n.knots());
                let rational = n.control_points().iter().any(|c| (c.w - 1.0).abs() > 1e-14);
                let deg = n.degree();
                if rational {
                    let w: Vec<String> = n.control_points().iter().map(|c| r(c.w)).collect();
                    self.emit(format!(
                        "(BOUNDED_CURVE() B_SPLINE_CURVE({deg},({}),.UNSPECIFIED.,.F.,.F.) B_SPLINE_CURVE_WITH_KNOTS(({m}),({k}),.UNSPECIFIED.) CURVE() GEOMETRIC_REPRESENTATION_ITEM() RATIONAL_B_SPLINE_CURVE(({})) REPRESENTATION_ITEM(''))",
                        pts.join(","),
                        w.join(",")
                    ))
                } else {
                    self.emit(format!(
                        "B_SPLINE_CURVE_WITH_KNOTS('',{deg},({}),.UNSPECIFIED.,.F.,.F.,({m}),({k}),.UNSPECIFIED.)",
                        pts.join(",")
                    ))
                }
            }
        }
    }

    /// Presentation style chain (colour) understood by CAD systems, attached to `target`.
    /// A callout of graphical PMI: its lines and filled triangles as one tessellated
    /// annotation, styled with its colour. `None` when it draws nothing.
    fn callout(&mut self, a: &Annotation) -> Option<u64> {
        // the points, each once (the triangles of text share their corners)
        let mut index: HashMap<[u64; 3], usize> = HashMap::new();
        let mut pts: Vec<Vec3> = Vec::new();
        let mut at = |p: Vec3| -> String {
            let k = *index.entry(key(p)).or_insert_with(|| {
                pts.push(p);
                pts.len()
            });
            k.to_string()
        };
        let strips: Vec<String> = a
            .lines
            .iter()
            .filter(|l| l.len() >= 2)
            .map(|l| {
                format!(
                    "({})",
                    l.iter().map(|p| at(*p)).collect::<Vec<_>>().join(",")
                )
            })
            .collect();
        // (a triangle with a corner twice draws nothing)
        let tris: Vec<String> = a
            .fills
            .iter()
            .filter(|t| t[0] != t[1] && t[1] != t[2] && t[2] != t[0])
            .map(|t| {
                format!(
                    "({})",
                    t.iter().map(|p| at(*p)).collect::<Vec<_>>().join(",")
                )
            })
            .collect();
        if strips.is_empty() && tris.is_empty() {
            return None;
        }
        let coords: Vec<String> = pts
            .iter()
            .map(|p| format!("({},{},{})", r(p.x), r(p.y), r(p.z)))
            .collect();
        let list = self.emit(format!(
            "COORDINATES_LIST('',{},({}))",
            pts.len(),
            coords.join(",")
        ));
        let mut sets = Vec::new();
        if !strips.is_empty() {
            sets.push(self.emit(format!(
                "TESSELLATED_CURVE_SET('',#{list},({}))",
                strips.join(",")
            )));
        }
        if !tris.is_empty() {
            sets.push(self.emit(format!(
                "TRIANGULATED_SURFACE_SET('',#{list},{},(),(),({}))",
                pts.len(),
                tris.join(",")
            )));
        }
        let sets: Vec<String> = sets.iter().map(|id| format!("#{id}")).collect();
        let set = self.emit(format!(
            "TESSELLATED_GEOMETRIC_SET('',({}))",
            sets.join(",")
        ));
        let style = match a.color {
            Some([r_, g, b]) => {
                let colour = self.emit(format!(
                    "COLOUR_RGB('',{},{},{})",
                    r(r_ as f64),
                    r(g as f64),
                    r(b as f64)
                ));
                let curve = self.emit(format!(
                    "CURVE_STYLE('',$,POSITIVE_LENGTH_MEASURE(0.1),#{colour})"
                ));
                format!(
                    "#{}",
                    self.emit(format!("PRESENTATION_STYLE_ASSIGNMENT((#{curve}))"))
                )
            }
            None => String::new(),
        };
        let name = esc(&a.name);
        let occurrence = self.emit(format!(
            "TESSELLATED_ANNOTATION_OCCURRENCE('{name}',({style}),#{set})"
        ));
        Some(self.emit(format!("DRAUGHTING_CALLOUT('{name}',(#{occurrence}))")))
    }

    /// A saved view's camera: its view reference system has the eye at the origin and the
    /// line of sight along z, up along z × x, the window centred on z at the target's distance
    /// (as the reader takes cameras).
    fn camera(&mut self, v: &SavedView) -> u64 {
        let sight = v.target - v.eye;
        let d = sight.length().max(1e-12);
        let z = sight / d;
        let up = v.up - z * v.up.dot(z);
        let y = if up.length() > 1e-12 {
            up / up.length()
        } else {
            Frame::new(Vec3::ZERO, z, Vec3::new(1.0, 0.0, 0.0)).y
        };
        let vrs = self.placement(&Frame {
            o: v.eye,
            x: y.cross(z),
            y,
            z,
        });
        let (w, h) = v.window;
        let corner = self.point(Vec3::new(-w / 2.0, -h / 2.0, d));
        let (nz, nx) = (
            self.dir(Vec3::new(0.0, 0.0, 1.0)),
            self.dir(Vec3::new(1.0, 0.0, 0.0)),
        );
        let at = self.emit(format!("AXIS2_PLACEMENT_3D('',#{corner},#{nz},#{nx})"));
        let window = self.emit(format!("PLANAR_BOX('',{},{},#{at})", r(w), r(h)));
        let eye = self.point(Vec3::ZERO);
        let kind = if v.parallel { "PARALLEL" } else { "CENTRAL" };
        let volume = self.emit(format!(
            "VIEW_VOLUME(.{kind}.,#{eye},{},0.,.F.,0.,.F.,.F.,#{window})",
            r(d)
        ));
        self.emit(format!(
            "CAMERA_MODEL_D3('{}',#{vrs},#{volume})",
            esc(&v.name)
        ))
    }

    /// The graphical PMI of part `part` (shape representation `rep` in context `ctx`): its
    /// callouts in a draughting model of the part's context, and each saved view as a draughting
    /// model holding its camera and the callouts it shows.
    #[allow(clippy::too_many_arguments)]
    fn pmi(
        &mut self,
        part: usize,
        ctx: u64,
        rep: u64,
        annotations: &[Annotation],
        views: &[SavedView],
        callout_ids: &mut HashMap<usize, u64>,
    ) -> Option<u64> {
        let mut ids: Vec<(usize, u64)> = Vec::new();
        for (k, a) in annotations
            .iter()
            .enumerate()
            .filter(|(_, a)| a.part == part)
        {
            if let Some(id) = self.callout(a) {
                ids.push((k, id));
                callout_ids.insert(k, id);
            }
        }
        let refs = |ids: &mut dyn Iterator<Item = u64>| -> String {
            ids.map(|id| format!("#{id}")).collect::<Vec<_>>().join(",")
        };
        let mut models = Vec::new();
        if !ids.is_empty() {
            let all = refs(&mut ids.iter().map(|&(_, id)| id));
            models.push(self.emit(format!("DRAUGHTING_MODEL('',({all}),#{ctx})")));
        }
        for v in views.iter().filter(|v| v.part == part) {
            let camera = self.camera(v);
            let shown = refs(
                &mut std::iter::once(camera).chain(
                    v.callouts
                        .iter()
                        .filter_map(|c| ids.iter().find(|(k, _)| k == c).map(|&(_, id)| id)),
                ),
            );
            models.push(self.emit(format!(
                "DRAUGHTING_MODEL('{}',({shown}),#{ctx})",
                esc(&v.name)
            )));
        }
        let base = (!ids.is_empty()).then(|| models[0]);
        for dm in models {
            self.emit(format!(
                "MECHANICAL_DESIGN_AND_DRAUGHTING_RELATIONSHIP('','',#{dm},#{rep})"
            ));
        }
        base
    }

    /// The semantic PMI of a file read, written again: its entities, with the anchors they
    /// hang on as written for the parts (`ids`) and geometry placed as the parts are (values
    /// keep their own units). Whatever leans on an anchor not written (a part left out or
    /// changed) is left out, and all that leans on it.
    fn semantic(&mut self, out: &SemanticOut, ids: &[PartIds], callout_ids: &HashMap<usize, u64>) {
        let src = out.source;
        // a part placed at a scale other than its file's unit is left out (its values, kept in
        // their own units, would not scale with it)
        let placed = |p: usize| {
            out.parts
                .get(p)
                .copied()
                .flatten()
                .filter(|(_, x)| (x.s / src.mm_per_unit.max(1e-300) - 1.0).abs() < 1e-9)
        };
        let resolve = |a: &Anchor| -> Option<u64> {
            let at = |p: usize| placed(p).and_then(|(i, _)| ids.get(i));
            match *a {
                Anchor::Face { part, face } => at(part)?.faces.get(face).copied(),
                Anchor::Edge {
                    part,
                    face,
                    lp,
                    coedge,
                } => {
                    let pi = at(part)?;
                    if pi.faces.is_empty() {
                        return None;
                    }
                    pi.edges.get(&(face, lp, coedge)).copied()
                }
                Anchor::Solid(p) => at(p).map(|x| x.solid),
                Anchor::Shape(p) => at(p).map(|x| x.shape),
                Anchor::Definition(p) => at(p).map(|x| x.definition),
                Anchor::Representation(p) => at(p).map(|x| x.representation),
                Anchor::Context(p) => at(p).map(|x| x.context),
                Anchor::Model(p) => at(p)?.model,
                Anchor::Callout(c) => out
                    .callouts
                    .get(&c)
                    .and_then(|w| callout_ids.get(w))
                    .copied(),
            }
        };
        let anchor_ids: HashMap<u64, u64> = src
            .anchors
            .iter()
            .filter_map(|(id, a)| Some((*id, resolve(a)?)))
            .collect();
        let entity: HashMap<u64, &Entity> = src.entities.iter().map(|(id, e)| (*id, e)).collect();
        let refs: HashMap<u64, Vec<u64>> = src
            .entities
            .iter()
            .map(|(id, e)| (*id, references(e)))
            .collect();

        // the parts each entity is of: those of the anchors it reaches (through other
        // entities), else those of the entities reaching it (a datum target's point is of the
        // part the target is)
        let mut of: HashMap<u64, HashSet<usize>> = src
            .entities
            .iter()
            .map(|(id, _)| {
                let set = refs[id]
                    .iter()
                    .filter_map(|r| src.anchors.get(r).and_then(Anchor::part))
                    .collect();
                (*id, set)
            })
            .collect();
        loop {
            let mut changed = false;
            for (id, _) in &src.entities {
                let add: Vec<usize> = refs[id]
                    .iter()
                    .filter_map(|r| of.get(r))
                    .flatten()
                    .copied()
                    .collect();
                let set = of.get_mut(id).expect("entity");
                for p in add {
                    changed |= set.insert(p);
                }
            }
            if !changed {
                break;
            }
        }
        loop {
            let mut add: Vec<(u64, usize)> = Vec::new();
            for (id, _) in &src.entities {
                for r in &refs[id] {
                    if of.get(r).is_some_and(HashSet::is_empty) {
                        add.extend(of[id].iter().map(|&p| (*r, p)));
                    }
                }
            }
            if add.is_empty() {
                break;
            }
            for (r, p) in add {
                of.get_mut(&r).expect("entity").insert(p);
            }
        }
        // the placement of an entity's part (one, or several placed alike)
        let place_of = |id: u64| -> Option<Xform> {
            let mut ps = of.get(&id)?.iter();
            let first = placed(*ps.next()?)?.1;
            for p in ps {
                let x = placed(*p)?.1;
                if x.r != first.r || (x.t - first.t).length() > 1e-9 || x.s != first.s {
                    return None;
                }
            }
            Some(first)
        };
        // the scale of geometry of no part (the parts of one file share it)
        let scale = out
            .parts
            .iter()
            .flatten()
            .map(|(_, x)| x.s)
            .next()
            .unwrap_or(1.0);

        // what is written: every reference resolved, every point and direction placed
        let mut alive: HashSet<u64> = src.entities.iter().map(|(id, _)| *id).collect();
        for (id, e) in &src.entities {
            let geometric = records(e)
                .iter()
                .any(|r| matches!(r.name.as_str(), "CARTESIAN_POINT" | "DIRECTION"));
            if geometric && place_of(*id).is_none() {
                alive.remove(id);
            }
        }
        loop {
            let gone: Vec<u64> = alive
                .iter()
                .copied()
                .filter(|id| {
                    refs[id]
                        .iter()
                        .any(|r| !alive.contains(r) && !anchor_ids.contains_key(r))
                })
                .collect();
            if gone.is_empty() {
                break;
            }
            for g in gone {
                alive.remove(&g);
            }
        }
        let order: Vec<u64> = src
            .entities
            .iter()
            .map(|(id, _)| *id)
            .filter(|id| alive.contains(id))
            .collect();
        let new_ids: HashMap<u64, u64> = order
            .iter()
            .enumerate()
            .map(|(k, &id)| (id, self.next + k as u64))
            .collect();
        let map = |id: u64| -> u64 {
            new_ids
                .get(&id)
                .or_else(|| anchor_ids.get(&id))
                .copied()
                .unwrap_or(0)
        };
        for id in order {
            let x = place_of(id);
            let s = x.map_or(scale, |x| x.s);
            let body = match entity[&id] {
                Entity::Simple(r) => record_text(r, x, s, &map, true),
                Entity::Complex(rs) => format!(
                    "({})",
                    rs.iter()
                        .map(|r| record_text(r, x, s, &map, false))
                        .collect::<Vec<_>>()
                        .join(" ")
                ),
            };
            let written = self.emit(body);
            debug_assert_eq!(written, new_ids[&id]);
        }
    }

    fn style(&mut self, [r_, g, b]: [f32; 3], target: u64) {
        let c = self.emit(format!(
            "COLOUR_RGB('',{},{},{})",
            r(r_ as f64),
            r(g as f64),
            r(b as f64)
        ));
        let fasc = self.emit(format!("FILL_AREA_STYLE_COLOUR('',#{c})"));
        let fas = self.emit(format!("FILL_AREA_STYLE('',(#{fasc}))"));
        let ssfa = self.emit(format!("SURFACE_STYLE_FILL_AREA(#{fas})"));
        let sss = self.emit(format!("SURFACE_SIDE_STYLE('',(#{ssfa}))"));
        let ssu = self.emit(format!("SURFACE_STYLE_USAGE(.BOTH.,#{sss})"));
        let psa = self.emit(format!("PRESENTATION_STYLE_ASSIGNMENT((#{ssu}))"));
        self.emit(format!("STYLED_ITEM('color',(#{psa}),#{target})"));
    }

    /// A torus, or, where it runs through its axis, the outer or the inner part of it.
    fn torus(&mut self, frame: &Frame, major: f64, minor: f64, outer: bool) -> u64 {
        let a = self.placement(frame);
        let (big, small) = (r(major), r(minor));
        self.emit(if major < minor {
            let outer = if outer { ".T." } else { ".F." };
            format!("DEGENERATE_TOROIDAL_SURFACE('',#{a},{big},{small},{outer})")
        } else {
            format!("TOROIDAL_SURFACE('',#{a},{big},{small})")
        })
    }

    fn surface(&mut self, s: &Surface) -> u64 {
        match s {
            Surface::Plane(f) => {
                let a = self.placement(f);
                self.emit(format!("PLANE('',#{a})"))
            }
            Surface::Cylinder { frame, radius } => {
                let a = self.placement(frame);
                self.emit(format!("CYLINDRICAL_SURFACE('',#{a},{})", r(*radius)))
            }
            Surface::Cone {
                frame,
                radius,
                semi_angle,
            } => {
                let a = self.placement(frame);
                self.emit(format!(
                    "CONICAL_SURFACE('',#{a},{},{})",
                    r(*radius),
                    r(*semi_angle)
                ))
            }
            Surface::Sphere { frame, radius } => {
                let a = self.placement(frame);
                self.emit(format!("SPHERICAL_SURFACE('',#{a},{})", r(*radius)))
            }
            Surface::Torus {
                frame,
                major,
                minor,
            } => self.torus(frame, *major, *minor, true),
            Surface::Revolution {
                curve,
                origin,
                axis,
            } => {
                let c = self.curve(curve);
                let (o, d) = (self.point(*origin), self.dir(*axis));
                let a = self.emit(format!("AXIS1_PLACEMENT('',#{o},#{d})"));
                self.emit(format!("SURFACE_OF_REVOLUTION('',#{c},#{a})"))
            }
            Surface::Screw { .. } => unreachable!("screw faces are converted before writing"),
            Surface::Mesh(_) => unreachable!("mesh faces are split before writing"),
            Surface::Offset { base, d } => {
                let b = self.surface(base);
                self.emit(format!("OFFSET_SURFACE('',#{b},{},.F.)", r(*d)))
            }
            Surface::Extrusion { curve, dir } => {
                let c = self.curve(curve);
                let d = self.dir(*dir);
                let v = self.emit(format!("VECTOR('',#{d},1.)"));
                self.emit(format!("SURFACE_OF_LINEAR_EXTRUSION('',#{c},#{v})"))
            }
            Surface::Nurbs(n) => {
                let (du, dv) = n.degrees();
                let ctrl = n.control_points();
                let nv = n.net_size().1;
                let rows: Vec<String> = ctrl
                    .chunks(nv)
                    .map(|row| {
                        format!(
                            "({})",
                            row.iter()
                                .map(|c| format!("#{}", self.point(c.project())))
                                .collect::<Vec<_>>()
                                .join(",")
                        )
                    })
                    .collect();
                let (um, uk) = Self::knots(n.knots_u());
                let (vm, vk) = Self::knots(n.knots_v());
                let rational = ctrl.iter().any(|c| (c.w - 1.0).abs() > 1e-14);
                if rational {
                    let w: Vec<String> = ctrl
                        .chunks(nv)
                        .map(|row| {
                            format!(
                                "({})",
                                row.iter().map(|c| r(c.w)).collect::<Vec<_>>().join(",")
                            )
                        })
                        .collect();
                    self.emit(format!(
                        "(BOUNDED_SURFACE() B_SPLINE_SURFACE({du},{dv},({}),.UNSPECIFIED.,.F.,.F.,.F.) B_SPLINE_SURFACE_WITH_KNOTS(({um}),({vm}),({uk}),({vk}),.UNSPECIFIED.) GEOMETRIC_REPRESENTATION_ITEM() RATIONAL_B_SPLINE_SURFACE(({})) REPRESENTATION_ITEM('') SURFACE())",
                        rows.join(","),
                        w.join(",")
                    ))
                } else {
                    self.emit(format!(
                        "B_SPLINE_SURFACE_WITH_KNOTS('',{du},{dv},({}),.UNSPECIFIED.,.F.,.F.,.F.,({um}),({vm}),({uk}),({vk}),.UNSPECIFIED.)",
                        rows.join(",")
                    ))
                }
            }
        }
    }

    fn edge(&mut self, e: &Arc<Edge>) -> u64 {
        if let Some(&id) = self.edges.get(&Arc::as_ptr(e)) {
            return id;
        }
        let (a, b) = (self.vertex(e.start), self.vertex(e.end));
        let c = self.curve(&e.curve);
        let id = self.emit(format!(
            "EDGE_CURVE('',#{a},#{b},#{c},{})",
            if e.same_sense() { ".T." } else { ".F." }
        ));
        self.edges.insert(Arc::as_ptr(e), id);
        id
    }

    /// Curves in space as one set of bounded curves.
    fn wires(&mut self, p: &Part) -> u64 {
        let curves: Vec<String> = p
            .wires
            .iter()
            .map(|e| format!("#{}", self.bounded(e)))
            .collect();
        self.emit(format!(
            "GEOMETRIC_CURVE_SET('{}',({}))",
            esc(&p.name),
            curves.join(",")
        ))
    }

    /// An edge's stretch of its curve, from its start to its end.
    fn bounded(&mut self, e: &Edge) -> u64 {
        let (ta, tb) = e.range();
        let round = (tb - ta).abs() >= std::f64::consts::TAU - 1e-12;
        // (a full turn has no two ends to trim it at: it begins where the axis points)
        let from = |f: &Frame| Frame {
            x: f.x * ta.cos() + f.y * ta.sin(),
            y: f.y * ta.cos() - f.x * ta.sin(),
            ..*f
        };
        match &e.curve {
            Curve::Circle { frame, radius } if round && tb > ta => {
                let (frame, radius) = (from(frame), *radius);
                self.curve(&Curve::Circle { frame, radius })
            }
            Curve::Ellipse { .. } if round && tb > ta && ta == 0.0 => self.curve(&e.curve),
            Curve::Line { .. } | Curve::Circle { .. } | Curve::Ellipse { .. } if !round => {
                let c = self.curve(&e.curve);
                let (a, b) = (self.point(e.start), self.point(e.end));
                self.emit(format!(
                    "TRIMMED_CURVE('',#{c},(#{a},PARAMETER_VALUE({})),(#{b},PARAMETER_VALUE({})),{},.PARAMETER.)",
                    r(ta),
                    r(tb),
                    if tb >= ta { ".T." } else { ".F." }
                ))
            }
            _ => match e.to_nurbs() {
                Some(c) => self.curve(&Curve::Nurbs(Arc::new(c))),
                None => self.curve(&Curve::Polyline(Arc::new(e.polyline(1e-4)))),
            },
        }
    }

    fn part(&mut self, p: &Part) -> u64 {
        let mut face_ids = Vec::new();
        self.face_ids.clear();
        self.edge_at.clear();
        // the faces of voids go out facing away from them, in shells that are turned over
        let voids = voids(p);
        let turned = |fi: &usize| voids.iter().any(|v| v.contains(fi));
        for (fi, f) in p.faces.iter().enumerate() {
            let over = turned(&fi).then(|| f.turned_over());
            let f = over.as_ref().unwrap_or(f);
            let mut bounds = Vec::new();
            for (i, l) in f.loops.iter().enumerate() {
                let oes: Vec<String> = l
                    .coedges
                    .iter()
                    .enumerate()
                    .map(|(ci, ce)| {
                        let e = self.edge(&ce.edge);
                        let own = match over {
                            Some(_) => l.coedges.len() - 1 - ci,
                            None => ci,
                        };
                        self.edge_at.entry((fi, i, own)).or_insert(e);
                        format!(
                            "#{}",
                            self.emit(format!(
                                "ORIENTED_EDGE('',*,*,#{e},{})",
                                if ce.forward { ".T." } else { ".F." }
                            ))
                        )
                    })
                    .collect();
                let lp = self.emit(format!("EDGE_LOOP('',({}))", oes.join(",")));
                let kind = if i == 0 {
                    "FACE_OUTER_BOUND"
                } else {
                    "FACE_BOUND"
                };
                bounds.push(format!("#{}", self.emit(format!("{kind}('',#{lp},.T.)"))));
            }
            if let Some(tip) = tip_inside(f) {
                let v = self.vertex(tip);
                let lp = self.emit(format!("VERTEX_LOOP('',#{v})"));
                bounds.push(format!(
                    "#{}",
                    self.emit(format!("FACE_BOUND('',#{lp},.T.)"))
                ));
            }
            // STEP has no screw surface: written as the B-spline it is all but exactly
            let screw_as_nurbs;
            let surf = if matches!(f.surface, Surface::Screw { .. }) {
                screw_as_nurbs = screw_to_nurbs(f);
                &screw_as_nurbs
            } else {
                &f.surface
            };
            let s = match surf {
                Surface::Torus {
                    frame,
                    major,
                    minor,
                } if major < minor => self.torus(frame, *major, *minor, !on_the_inside(f)),
                _ => self.surface(surf),
            };
            let face = self.emit(format!(
                "ADVANCED_FACE('',({}),#{s},{})",
                bounds.join(","),
                if f.same_sense { ".T." } else { ".F." }
            ));
            self.face_ids.push(face);
            face_ids.push(format!("#{face}"));
        }
        let list = face_ids.join(",");
        let solid = if p.is_sheet() {
            let shell = self.emit(format!("OPEN_SHELL('',({list}))"));
            self.emit(format!(
                "SHELL_BASED_SURFACE_MODEL('{}',(#{shell}))",
                esc(&p.name)
            ))
        } else if voids.is_empty() {
            let shell = self.emit(format!("CLOSED_SHELL('',({list}))"));
            self.emit(format!("MANIFOLD_SOLID_BREP('{}',#{shell})", esc(&p.name)))
        } else {
            let shell = |of: &[usize]| {
                let ids: Vec<&str> = of.iter().map(|&i| face_ids[i].as_str()).collect();
                format!("CLOSED_SHELL('',({}))", ids.join(","))
            };
            let rest: Vec<usize> = (0..p.faces.len()).filter(|i| !turned(i)).collect();
            let outer = self.emit(shell(&rest));
            let mut within = Vec::new();
            for v in &voids {
                let id = self.emit(shell(v));
                let over = format!("ORIENTED_CLOSED_SHELL('',*,#{id},.F.)");
                within.push(format!("#{}", self.emit(over)));
            }
            let within = within.join(",");
            self.emit(format!(
                "BREP_WITH_VOIDS('{}',#{outer},({within}))",
                esc(&p.name)
            ))
        };
        if let Some(c) = p.color {
            self.style(c, solid);
        }
        // faces with their own colour (from STEP styling) keep it
        for (fid, col) in face_ids.iter().zip(&p.face_colors) {
            if let (Some(c), Ok(id)) = (col, fid.trim_start_matches('#').parse::<u64>()) {
                self.style(*c, id);
            }
        }
        solid
    }
}

/// The faces of each void of a solid in one piece; none for any other part.
fn voids(p: &Part) -> Vec<Vec<usize>> {
    let shells = nurbix_brep::sew::components(&p.faces);
    if shells.len() < 2 || p.is_sheet() {
        return Vec::new();
    }
    let volume = |of: &Vec<usize>| {
        let part = Part {
            faces: of.iter().map(|&i| p.faces[i].clone()).collect(),
            ..Default::default()
        };
        let params = nurbix_brep::TessParams::for_part(&part);
        nurbix_brep::tessellate_part(&part, &params)
            .0
            .signed_volume()
    };
    let (voids, solid): (Vec<_>, Vec<_>) = shells.into_iter().partition(|of| volume(of) < 0.0);
    match solid.len() {
        1 => voids,
        _ => Vec::new(),
    }
}

/// Whether a face of a torus that runs through its axis is on the inner part of it.
fn on_the_inside(f: &nurbix_brep::Face) -> bool {
    let Surface::Torus {
        frame,
        major,
        minor,
    } = &f.surface
    else {
        return false;
    };
    let z = frame.z / frame.z.length();
    let off = |p: Vec3| {
        let d = p - frame.o;
        let h = d.dot(z);
        let rho = (d - z * h).length();
        let from = |to: f64| (((rho - to).powi(2) + h * h).sqrt() - minor).abs();
        from(-*major) - from(*major)
    };
    let coedges = f.loops.iter().flat_map(|l| &l.coedges);
    let mids = coedges.map(|c| {
        let (a, b) = c.edge.range();
        off(c.edge.curve.point((a + b) * 0.5))
    });
    mids.sum::<f64>() < -1e-9 * minor
}

/// Degree-1 B-spline surface sampled from a screw face over the parameter box of its loops.
/// A parameter as STEP writes it, references renumbered by `map`.
fn param_text(p: &Param, map: &dyn Fn(u64) -> u64) -> String {
    match p {
        Param::Null => "$".into(),
        Param::Derived => "*".into(),
        Param::Int(i) => i.to_string(),
        Param::Real(v) => r(*v),
        Param::Str(t) => format!("'{}'", esc(t)),
        Param::Enum(e) => format!(".{e}."),
        Param::Ref(id) => format!("#{}", map(*id)),
        Param::List(l) => format!(
            "({})",
            l.iter()
                .map(|q| param_text(q, map))
                .collect::<Vec<_>>()
                .join(",")
        ),
        Param::Typed(n, l) => format!(
            "{n}({})",
            l.iter()
                .map(|q| param_text(q, map))
                .collect::<Vec<_>>()
                .join(",")
        ),
    }
}

/// A value scaled by `f` (a measure, typed or plain; anything else is left).
fn scale_value(p: &mut Param, f: f64) {
    match p {
        Param::Real(v) => *v *= f,
        Param::Int(v) => *p = Param::Real(*v as f64 * f),
        Param::Typed(_, l) => {
            if let Some(q) = l.first_mut() {
                scale_value(q, f);
            }
        }
        _ => {}
    }
}

/// A record of semantic PMI written again: references renumbered, points and directions
/// placed by `x`, raw lengths of geometry scaled by `s` (the part's scale from the file's
/// units; measures keep theirs, with their units). A link to a callout through an annotation
/// placeholder becomes a plain one (placeholders are not written).
fn record_text(
    rec: &Record,
    x: Option<Xform>,
    s: f64,
    map: &dyn Fn(u64) -> u64,
    simple: bool,
) -> String {
    let mut params = rec.params.clone();
    let mut name = rec.name.as_str();
    let coords = |p: &Param| -> Option<Vec3> {
        let l = p.list()?;
        Some(Vec3::new(
            l.first()?.f64()?,
            l.get(1)?.f64()?,
            l.get(2)?.f64()?,
        ))
    };
    match name {
        "CARTESIAN_POINT" | "DIRECTION" => {
            if let (Some(x), Some(c)) = (x, params.get(1).and_then(coords)) {
                let q = if name == "DIRECTION" {
                    let d = x.dir(c);
                    d / d.length().max(1e-300)
                } else {
                    x.point(c)
                };
                params[1] = Param::List(vec![Param::Real(q.x), Param::Real(q.y), Param::Real(q.z)]);
            }
        }
        "VECTOR" | "CIRCLE" | "CYLINDRICAL_SURFACE" | "SPHERICAL_SURFACE" | "CONICAL_SURFACE" => {
            if let Some(p) = params.get_mut(2) {
                scale_value(p, s);
            }
        }
        "TOROIDAL_SURFACE" | "DEGENERATE_TOROIDAL_SURFACE" | "ELLIPSE" => {
            for k in [2, 3] {
                if let Some(p) = params.get_mut(k) {
                    scale_value(p, s);
                }
            }
        }
        "PLANAR_BOX" => {
            for k in [1, 2] {
                if let Some(p) = params.get_mut(k) {
                    scale_value(p, s);
                }
            }
        }
        "DRAUGHTING_MODEL_ITEM_ASSOCIATION_WITH_PLACEHOLDER" if simple => {
            name = "DRAUGHTING_MODEL_ITEM_ASSOCIATION";
            params.truncate(5);
        }
        _ => {}
    }
    format!(
        "{name}({})",
        params
            .iter()
            .map(|p| param_text(p, map))
            .collect::<Vec<_>>()
            .join(",")
    )
}

fn screw_to_nurbs(f: &nurbix_brep::Face) -> Surface {
    let mut hint = None;
    let (mut lo, mut hi) = ([f64::MAX; 2], [f64::MIN; 2]);
    for l in &f.loops {
        for p in l.polyline(1e-3) {
            let (u, v) = f.surface.inverse(p, hint);
            hint = Some((u, v));
            lo = [lo[0].min(u), lo[1].min(v)];
            hi = [hi[0].max(u), hi[1].max(v)];
        }
    }
    (f.surface.screw_nurbs([lo[0], hi[0]], [lo[1], hi[1]]))
        .map(Surface::nurbs)
        .expect("a stretch of a screw surface")
}

/// Serialise parts as an AP214 file with one `PRODUCT` per part.
pub fn write_step(parts: &[Part], name: &str) -> String {
    write(parts, None, None, name)
}

/// The PMI written with parts.
#[derive(Clone, Copy, Default)]
pub struct PmiOut<'a, 'b> {
    /// The callouts (each naming its part, in the parts' coordinates), as tessellated
    /// annotations.
    pub annotations: &'a [Annotation],
    /// The saved views (their callouts index `annotations`), as cameras in draughting models.
    pub views: &'a [SavedView],
    /// Semantic PMI of the files the parts were read from.
    pub semantic: &'a [SemanticOut<'b>],
    /// PMI given in the program.
    pub given: &'a [Given],
}

impl PmiOut<'_, '_> {
    pub fn is_empty(&self) -> bool {
        self.annotations.is_empty()
            && self.views.is_empty()
            && self.semantic.is_empty()
            && self.given.is_empty()
    }
}

/// Serialise parts with their PMI as an AP242 file; each part gets its own representation
/// context, which tells whose callouts are whose.
pub fn write_step_pmi(parts: &[Part], pmi: &PmiOut, name: &str) -> String {
    write(parts, None, Some(*pmi), name)
}

/// Serialise parts as the assembly `tree`: each part once, in the coordinates of its product,
/// the products placed in one another; with their PMI, if any, as [`write_step_pmi`] does.
/// (Callouts name their part's product: one with callouts should be the only part of its.)
pub fn write_step_tree(parts: &[Part], tree: &Tree, pmi: &PmiOut, name: &str) -> String {
    write(parts, Some(tree), (!pmi.is_empty()).then_some(*pmi), name)
}

fn write(parts: &[Part], tree: Option<&Tree>, pmi: Option<PmiOut>, name: &str) -> String {
    let mut w = W::new();
    let app = w.emit(if pmi.is_some() {
        "APPLICATION_CONTEXT('managed model based 3d engineering')"
    } else {
        "APPLICATION_CONTEXT('core data for automotive mechanical design processes')"
    });
    w.emit(if pmi.is_some() {
        format!("APPLICATION_PROTOCOL_DEFINITION('international standard','ap242_managed_model_based_3d_engineering',2014,#{app})")
    } else {
        format!("APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#{app})")
    });
    let pctx = w.emit(format!("PRODUCT_CONTEXT('',#{app},'mechanical')"));
    let pdctx = w.emit(format!(
        "PRODUCT_DEFINITION_CONTEXT('part definition',#{app},'design')"
    ));

    // units and uncertainty
    let len = w.emit("(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.))");
    let ang = w.emit("(NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.))");
    let sa = w.emit("(NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT())");
    let unc = w.emit(format!("UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-07),#{len},'distance_accuracy_value','confusion accuracy')"));
    let context = |w: &mut W| {
        w.emit(format!(
            "(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{unc})) GLOBAL_UNIT_ASSIGNED_CONTEXT((#{len},#{ang},#{sa})) REPRESENTATION_CONTEXT('Context #1','3D Context with UNIT and UNCERTAINTY'))"
        ))
    };
    // one context for all, or each part its own (whose callouts are whose)
    let shared = pmi.is_none().then(|| context(&mut w));
    let mut ids: Vec<PartIds> = parts.iter().map(|_| PartIds::default()).collect();
    let mut callout_ids: HashMap<usize, u64> = HashMap::new();

    // a product to each part, or those of the tree
    let flat: Vec<Product> = match tree {
        Some(_) => Vec::new(),
        None => (0..parts.len())
            .map(|i| Product {
                name: match parts[i].name.as_str() {
                    "" => format!("{name}_{}", i + 1),
                    own => own.to_string(),
                },
                parts: vec![i],
                ..Product::default()
            })
            .collect(),
    };
    let products = tree.map_or(&flat, |t| &t.products);
    // the assemblies' context (they have no callouts)
    let mut whole = shared;
    // of each product: its definition, its representation, the placement it is in, and where
    // the products in it are
    let mut made: Vec<(u64, u64, u64, Vec<u64>)> = Vec::with_capacity(products.len());
    for product in products {
        let ctx = match shared {
            Some(c) => c,
            None if product.parts.is_empty() => *whole.get_or_insert_with(|| context(&mut w)),
            None => context(&mut w),
        };
        let origin = w.placement(&Frame::world());
        let mut items = vec![format!("#{origin}")];
        let mut solids: Vec<(usize, PartIds)> = Vec::with_capacity(product.parts.len());
        for &i in &product.parts {
            let p = &parts[i];
            if p.is_wire() {
                items.push(format!("#{}", w.wires(p)));
                continue;
            }
            // faces given by triangles go out as their triangles
            let split = p.split_mesh_faces();
            let brep = w.part(&split);
            items.push(format!("#{brep}"));
            let mut part_ids = PartIds {
                solid: brep,
                context: ctx,
                ..Default::default()
            };
            // the faces written are the part's own unless faces of triangles were split
            if split.faces.len() == p.faces.len() {
                part_ids.faces = std::mem::take(&mut w.face_ids);
                part_ids.edges = std::mem::take(&mut w.edge_at);
            }
            solids.push((i, part_ids));
        }
        let places: Vec<u64> = product
            .kids
            .iter()
            .map(|u| {
                let x = &u.xform;
                w.placement(&Frame {
                    o: x.t,
                    x: x.dir(Vec3::new(1.0, 0.0, 0.0)),
                    y: x.dir(Vec3::new(0.0, 1.0, 0.0)),
                    z: x.dir(Vec3::new(0.0, 0.0, 1.0)),
                })
            })
            .collect();
        items.extend(places.iter().map(|p| format!("#{p}")));
        // (what it is called says what is in it: solids, surfaces, curves, or any of them)
        let all = |f: &dyn Fn(&Part) -> bool| product.parts.iter().all(|&i| f(&parts[i]));
        let kind = if product.parts.is_empty() {
            "SHAPE_REPRESENTATION"
        } else if all(&|p| p.is_wire()) {
            "GEOMETRICALLY_BOUNDED_WIREFRAME_SHAPE_REPRESENTATION"
        } else if all(&|p| p.is_sheet()) {
            "MANIFOLD_SURFACE_SHAPE_REPRESENTATION"
        } else if all(&|p| !p.is_wire() && !p.is_sheet()) {
            "ADVANCED_BREP_SHAPE_REPRESENTATION"
        } else {
            "SHAPE_REPRESENTATION"
        };
        let rep = w.emit(format!("{kind}('',({}),#{ctx})", items.join(",")));
        // (the id is its part number, or its name again)
        let number = match product.number.trim() {
            "" => &product.name,
            own => own,
        };
        let prod = w.emit(format!(
            "PRODUCT('{}','{}','{}',(#{pctx}))",
            esc(number),
            esc(&product.name),
            esc(product.description.trim())
        ));
        let form = w.emit(format!("PRODUCT_DEFINITION_FORMATION('','',#{prod})"));
        let def = w.emit(format!("PRODUCT_DEFINITION('design','',#{form},#{pdctx})"));
        let pds = w.emit(format!("PRODUCT_DEFINITION_SHAPE('','',#{def})"));
        w.emit(format!("SHAPE_DEFINITION_REPRESENTATION(#{pds},#{rep})"));
        for (i, mut part_ids) in solids {
            part_ids.shape = pds;
            part_ids.definition = def;
            part_ids.representation = rep;
            if let Some(p) = pmi {
                part_ids.model = w.pmi(i, ctx, rep, p.annotations, p.views, &mut callout_ids);
            }
            ids[i] = part_ids;
        }
        made.push((def, rep, origin, places));
    }
    // the products placed in one another
    let mut count = 0;
    for (product, (def, rep, _, places)) in products.iter().zip(&made) {
        for (u, place) in product.kids.iter().zip(places) {
            let (kid, kid_rep, kid_origin, _) = &made[u.product];
            count += 1;
            let occurrence = w.emit(format!(
                "NEXT_ASSEMBLY_USAGE_OCCURRENCE('{count}','{}','',#{def},#{kid},$)",
                esc(&u.name)
            ));
            let shape = w.emit(format!(
                "PRODUCT_DEFINITION_SHAPE('Placement','Placement of an item',#{occurrence})"
            ));
            let moved = w.emit(format!(
                "ITEM_DEFINED_TRANSFORMATION('','',#{kid_origin},#{place})"
            ));
            let relation = w.emit(format!(
                "(REPRESENTATION_RELATIONSHIP('','',#{kid_rep},#{rep}) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#{moved}) SHAPE_REPRESENTATION_RELATIONSHIP())"
            ));
            w.emit(format!(
                "CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#{relation},#{shape})"
            ));
        }
    }
    if let Some(p) = pmi {
        for out in p.semantic {
            w.semantic(out, &ids, &callout_ids);
        }
        w.given(p.given, &ids, [len, ang], &callout_ids);
    }

    let schema = if pmi.is_some() {
        "AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF { 1 0 10303 442 1 1 4 }"
    } else {
        "AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }"
    };
    format!(
        "ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION(('Nurbix export'),'2;1');\nFILE_NAME('{}','',(''),(''),'Nurbix','Nurbix','');\nFILE_SCHEMA(('{schema}'));\nENDSEC;\nDATA;\n{}ENDSEC;\nEND-ISO-10303-21;\n",
        esc(name),
        w.out
    )
}

/// The tip of a cone the face `f` reaches without an edge there (the bottom of a drilled hole):
/// a bound of its own in STEP, without which other programs find no inside.
fn tip_inside(f: &Face) -> Option<Vec3> {
    let Surface::Cone {
        frame,
        radius,
        semi_angle,
    } = &f.surface
    else {
        return None;
    };
    let tip = frame.at(0.0, 0.0, -radius / semi_angle.tan());
    let edges = || f.loops.iter().flat_map(|l| &l.coedges).map(|c| &c.edge);
    let far = edges().fold(0.0f64, |m, e| m.max((e.start - tip).length()));
    let at_tip = |p: Vec3| (p - tip).length() < 1e-9 * far;
    if far <= 0.0 || edges().any(|e| at_tip(e.start) || at_tip(e.end)) {
        return None;
    }
    let turns = nurbix_brep::tess::diagnose_loops(f, 0.01 * far);
    (turns.iter().map(|t| t.1).sum::<i32>() != 0).then_some(tip)
}
