//! Modify ▸ Faces of a scan: the planes, cylinders and other surfaces a scanned mesh shows,
//! each in its color, with their sizes; the scan put on the axes by them, its section drawn as
//! a sketch of lines and arcs, and a solid made of them.

use super::{NurbixApp, SketchSession};
use crate::files::PALETTE;
use crate::gpu::{Instance, Instanced};
use crate::i18n::{tf, tr, tr_said};
use crate::model::{euler_from_matrix, Built, Geometry};
use crate::regions::{self, short, Rounds};
use crate::sketch::SketchOp;
use crate::ui::{self, icons, icons::Icon};
use eframe::egui::{self, Color32, Pos2, Rect, Stroke};
use nurbix_brep::recognize::scan::round::Rounding;
use nurbix_brep::recognize::scan::{Outline, Piece, Regions, Seek, Ties};
use nurbix_brep::topo::Part;
use nurbix_brep::Xform;
use nurbix_mesh::tree::Tree;
use nurbix_mesh::TriMesh;
use nurbix_nurbs::Vec3;
use std::sync::Arc;

/// The faces found of a body.
struct Found {
    body: u64,
    rev: u64,
    /// As the points say, and with what they have in common made exact.
    raw: Arc<Regions>,
    even: Arc<Regions>,
    ties: Ties,
    /// The triangles of each face.
    shown: Vec<Arc<Built>>,
    tree: Arc<Tree>,
}

/// The solid made of the scan, and the edges the scan shows rounded.
struct Solid {
    body: u64,
    rev: u64,
    part: Arc<Part>,
    all: Vec<Rounding>,
    groups: Vec<Rounds>,
}

/// What a frame on the part is put on.
#[derive(Clone, Copy, Default)]
struct Seat {
    floor: Option<usize>,
    side: Option<usize>,
    at: Option<usize>,
}

pub struct RegionsState {
    pub open: bool,
    found: Option<Found>,
    how: Seek,
    /// Whether what the faces have in common is made exact, and the step sizes are rounded to.
    tied: bool,
    round: bool,
    step: f64,
    picked: Option<usize>,
    seat: Seat,
    axis: usize,
    offset: f64,
    /// Whether the section is drawn over the scan.
    cuts: bool,
    /// The section, with the axis and the offset it is at.
    cut: Option<(usize, f64, Xform, Vec<Outline>)>,
    said: String,
    /// The scan a body was made of last, and the solid that was.
    last: Option<u64>,
    solid: Option<Solid>,
    /// How a freeform body is laid over the scan: about how many faces, or as many as it takes
    /// to lie so near, and from what angle on its edges stay sharp.
    faces: usize,
    near: bool,
    within: f64,
    sharp: bool,
    angle: f64,
}

impl Default for RegionsState {
    fn default() -> Self {
        RegionsState {
            open: false,
            found: None,
            how: Seek::default(),
            tied: true,
            round: false,
            step: 0.5,
            picked: None,
            seat: Seat::default(),
            axis: 2,
            offset: 0.0,
            cuts: false,
            cut: None,
            said: String::new(),
            last: None,
            solid: None,
            faces: 600,
            near: false,
            within: 0.1,
            sharp: true,
            angle: 35.0,
        }
    }
}

enum Ask {
    Find,
    Even,
    Pick(usize),
    Seat,
    Middle,
    Sketch,
    Solid,
    Round,
    Drape,
}

fn color(i: usize) -> [f32; 3] {
    PALETTE[(i + 1) % PALETTE.len()]
}

/// The triangles of each face as meshes of their own.
fn apart(r: &Regions) -> Vec<Arc<Built>> {
    let mut all: Vec<TriMesh> = vec![TriMesh::default(); r.faces.len()];
    let mut name = vec![(u32::MAX, 0u32); r.mesh.vertices.len()];
    let mut by: Vec<Vec<usize>> = vec![Vec::new(); r.faces.len()];
    for (t, g) in r.of.iter().enumerate() {
        by[*g as usize].push(t);
    }
    for (g, tris) in by.iter().enumerate() {
        let m = &mut all[g];
        for t in tris {
            let t = r.mesh.triangles[*t].map(|v| {
                let n = &mut name[v as usize];
                if n.0 != g as u32 {
                    *n = (g as u32, m.vertices.len() as u32);
                    m.vertices.push(r.mesh.vertices[v as usize]);
                    m.normals.push(Vec3::ZERO);
                }
                n.1
            });
            let [a, b, c] = t.map(|i| m.vertices[i as usize]);
            let n = (b - a).cross(c - a);
            t.iter().for_each(|i| m.normals[*i as usize] += n);
            m.triangles.push(t);
        }
        for n in &mut m.normals {
            *n = *n * (1.0 / n.length().max(1e-300));
        }
    }
    (all.into_iter())
        .map(|m| {
            let mut b = Built::empty();
            b.bounds = m.bounds().unwrap_or((Vec3::ZERO, Vec3::ZERO));
            b.mesh = Arc::new(m);
            Arc::new(b)
        })
        .collect()
}

impl NurbixApp {
    pub(super) fn open_regions(&mut self) {
        self.regions.open = true;
        self.regions.said.clear();
        self.upload_pending = true;
    }

    /// The body the faces are of, where it is as it was.
    fn regions_body(&self) -> Option<&crate::model::Body> {
        let f = self.regions.found.as_ref()?;
        (self.bodies.iter()).find(|b| b.id == f.body && b.rev == f.rev)
    }

    /// The body the window shows in its stead.
    pub(super) fn regions_anew(&self) -> Option<u64> {
        let b = self.regions_body()?;
        (self.regions.open && b.visible).then_some(b.id)
    }

    /// How far what the window shows reaches.
    pub(super) fn regions_shown(&self) -> Option<(Vec3, Vec3)> {
        self.regions_anew()?;
        let at = self.regions_body()?.world_xform();
        let (lo, hi) = self.regions.found.as_ref()?.raw.mesh.bounds()?;
        let corner = |k: usize| {
            let pick = |bit: usize, a: f64, b: f64| if k >> bit & 1 == 0 { a } else { b };
            at.point(Vec3::new(
                pick(0, lo.x, hi.x),
                pick(1, lo.y, hi.y),
                pick(2, lo.z, hi.z),
            ))
        };
        let first = corner(0);
        Some((1..8).map(corner).fold((first, first), |(a, b), p| {
            (
                Vec3::new(a.x.min(p.x), a.y.min(p.y), a.z.min(p.z)),
                Vec3::new(b.x.max(p.x), b.y.max(p.y), b.z.max(p.z)),
            )
        }))
    }

    pub(super) fn regions_drawn(&self) -> Vec<Instanced> {
        let s = &self.regions;
        let (Some(f), true) = (&s.found, self.regions_anew().is_some()) else {
            return Vec::new();
        };
        let Some(at) = self.regions_body().map(|b| b.world_xform()) else {
            return Vec::new();
        };
        let (t, k) = ([at.t.x, at.t.y, at.t.z], at.s);
        let row = |i: usize| {
            let [a, b, c] = at.r[i].map(|v| (v * k) as f32);
            [a, b, c, t[i] as f32]
        };
        (f.shown.iter().enumerate())
            .map(|(i, built)| {
                let mut c = color(i);
                // (one picked stands out of the others)
                if s.picked.is_some_and(|p| p != i) {
                    c = c.map(|v| 0.62 + 0.18 * v);
                }
                Instanced {
                    built: built.clone(),
                    instances: vec![Instance {
                        rows: [row(0), row(1), row(2)],
                        color: [c[0], c[1], c[2], 1.0],
                        edge: [0.0; 4],
                        skin: [0; 2],
                    }],
                }
            })
            .collect()
    }

    /// The mesh to look at: the body selected, or the only mesh there is.
    fn regions_of(&self) -> Option<u64> {
        let mesh = |id: u64| {
            let b = self.bodies.iter().find(|b| b.id == id)?;
            matches!(b.geom, Geometry::Mesh(_)).then_some(id)
        };
        let only = || {
            let all = self.bodies.iter().filter(|b| b.visible);
            let mut all = all.filter_map(|b| mesh(b.id));
            all.next().filter(|_| all.next().is_none())
        };
        // (what was made of a scan is selected then: the scan is still meant)
        let last = || self.regions.last.and_then(mesh);
        self.selected.and_then(mesh).or_else(last).or_else(only)
    }

    pub(super) fn regions_find(&mut self) {
        let Some(id) = self.regions_of() else {
            self.regions.said = tr("Select the mesh of a scan first").into();
            return;
        };
        let Some(b) = self.bodies.iter().find(|b| b.id == id) else {
            return;
        };
        let Geometry::Mesh(mesh) = &b.geom else {
            return;
        };
        let (mesh, rev, how, step) = (mesh.clone(), b.rev, self.regions.how, self.regions_step());
        let scale = b.world_xform().s.abs();
        let how = Seek {
            tol: how.tol.map(|t| t / scale),
            least: how.least.map(|t| t / scale),
        };
        self.run_task(tr("Faces of the scan").into(), &[id], move || {
            let t = std::time::Instant::now();
            let got = regions::find(&mesh, how).map(|raw| {
                let (even, ties) = match step {
                    Some(step) => raw.evened(step.map(|s| s / scale)),
                    None => (raw.clone(), Ties::default()),
                };
                Found {
                    body: id,
                    rev,
                    shown: apart(&raw),
                    tree: Arc::new(Tree::new(&raw.mesh)),
                    raw: Arc::new(raw),
                    even: Arc::new(even),
                    ties,
                }
            });
            let took = t.elapsed();
            Box::new(move |app| {
                let s = &mut app.regions;
                (s.picked, s.cut) = (None, None);
                match got {
                    Ok(f) => {
                        let [flat, round, free] = regions::counts(&f.even);
                        app.status = tf!(
                            "{} faces found in {}: {} flat, {} round, {} freeform",
                            f.even.faces.len(),
                            format!("{took:.1?}"),
                            flat,
                            round,
                            free
                        );
                        let usual = f.even.usual_seat();
                        s.seat = Seat {
                            floor: usual.map(|u| u.0),
                            side: usual.and_then(|u| u.1),
                            at: None,
                        };
                        s.said.clear();
                        s.found = Some(f);
                        app.regions_middle();
                    }
                    Err(e) => {
                        s.found = None;
                        s.said = tr_said(&e);
                    }
                }
                app.upload_pending = true;
            })
        });
    }

    /// The section put through the middle of the part.
    fn regions_middle(&mut self) {
        let Some(at) = self.regions_body().map(|b| b.world_xform()) else {
            return;
        };
        let s = &mut self.regions;
        let Some(f) = &s.found else { return };
        let (mut lo, mut hi) = (f64::MAX, f64::MIN);
        for p in &f.raw.mesh.vertices {
            let p = at.point(*p);
            let v = [p.x, p.y, p.z][s.axis];
            (lo, hi) = (lo.min(v), hi.max(v));
        }
        s.offset = (0.5 * (lo + hi) * 100.0).round() / 100.0;
        s.cut = None;
    }

    /// What is made exact: nothing without one, and the step sizes are rounded to.
    fn regions_step(&self) -> Option<Option<f64>> {
        let s = &self.regions;
        s.tied.then_some(s.round.then_some(s.step))
    }

    fn regions_even(&mut self) {
        let step = self.regions_step();
        let scale = self.regions_body().map_or(1.0, |b| b.world_xform().s.abs());
        let Some(raw) = self.regions.found.as_ref().map(|f| f.raw.clone()) else {
            return;
        };
        self.run_task(tr("Faces of the scan").into(), &[], move || {
            let (even, ties) = match step {
                Some(step) => raw.evened(step.map(|s| s / scale)),
                None => ((*raw).clone(), Ties::default()),
            };
            Box::new(move |app| {
                let s = &mut app.regions;
                if let Some(f) = s.found.as_mut().filter(|f| Arc::ptr_eq(&f.raw, &raw)) {
                    (f.even, f.ties) = (Arc::new(even), ties);
                    s.cut = None;
                }
            })
        });
    }

    /// The scan turned and moved so that it stands on the faces chosen.
    fn regions_seat(&mut self) {
        let s = &self.regions;
        let (Some(f), Some(b)) = (&s.found, self.regions_body()) else {
            return;
        };
        let Some(floor) = s.seat.floor else {
            self.regions.said = tr("Choose the face at the bottom first").into();
            return;
        };
        let Some((o, x, z)) = f.even.seat(floor, s.seat.side, s.seat.at) else {
            self.regions.said = tr("The part cannot be put on these faces").into();
            return;
        };
        let mut to = regions::seated(o, x, z);
        // (as large as it was)
        let k = b.world_xform().s.abs();
        (to.s, to.t) = (k, to.t * k);
        let (id, rest) = (b.id, b.xf.inverse().then(&to));
        let before = self.bodies.clone();
        if let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) {
            b.rot = euler_from_matrix(&rest.r);
            b.pos = [rest.t.x, rest.t.y, rest.t.z];
        }
        self.push_undo(before);
        self.regions_middle();
        self.regions.said = tr("The scan stands on the axes now.").into();
        self.upload_pending = true;
        self.fit_view();
    }

    /// The outlines of the section, worked out anew where it has moved.
    fn regions_cut(&mut self) {
        let Some(at) = self.regions_body().map(|b| b.world_xform()) else {
            return;
        };
        let s = &mut self.regions;
        let Some(f) = &s.found else { return };
        let same =
            |c: &(usize, f64, Xform, Vec<Outline>)| c.0 == s.axis && c.1 == s.offset && c.2 == at;
        if !s.cut.as_ref().is_some_and(same) {
            let all = regions::outlines(&f.even, &at, s.axis, s.offset);
            s.cut = Some((s.axis, s.offset, at, all));
        }
    }

    fn regions_sketch(&mut self) {
        self.regions_cut();
        let scale = self.regions_body().map_or(1.0, |b| b.world_xform().s.abs());
        let s = &self.regions;
        let (Some(f), Some((axis, offset, _, all))) = (&s.found, &s.cut) else {
            return;
        };
        if all.is_empty() {
            self.regions.said = tr("The section plane cuts nothing").into();
            return;
        }
        let data = regions::sketch(all, *axis, *offset, 4.0 * f.even.side * scale);
        self.sketch = Some(SketchSession::new(
            data,
            None,
            SketchOp::Extrude { depth: 5.0 },
        ));
        self.regions.open = false;
        self.upload_pending = true;
        self.status = tr("Sketch from section: edit the outlines, then Finish").into();
    }

    pub(super) fn regions_solid(&mut self) {
        let Some(b) = self.regions_body() else {
            return;
        };
        let Some(even) = self.regions.found.as_ref().map(|f| f.even.clone()) else {
            return;
        };
        let (id, mut body) = (b.id, b.clone());
        let scale = b.world_xform().s.abs();
        let step = (self.regions.tied && self.regions.round).then(|| self.regions.step / scale);
        self.run_task(tr("Solid of the scan").into(), &[id], move || {
            let t = std::time::Instant::now();
            let got = even.solid(&body.name).map(|m| {
                let all = even.roundings(&m.part, step);
                (m, all)
            });
            let took = t.elapsed();
            Box::new(move |app| match got {
                Ok((m, all)) => {
                    let before = app.bodies.clone();
                    let part = Arc::new(m.part);
                    let new = app.add(Geometry::Brep(part.clone()), [0.0; 3]);
                    if let Some(b) = app.bodies.iter_mut().find(|b| b.id == new) {
                        (b.pos, b.rot, b.xf) = (body.pos, body.rot, body.xf);
                        b.name = std::mem::take(&mut body.name) + " " + tr("solid");
                    }
                    // (the scan stays, hidden, to compare with)
                    if let Some(b) = app.bodies.iter_mut().find(|b| b.id == id) {
                        b.visible = false;
                    }
                    app.push_undo(before);
                    app.selected = Some(new);
                    app.regions.last = Some(id);
                    let rev = app.bodies.iter().find(|b| b.id == new).map(|b| b.rev);
                    app.regions.solid = Some(Solid {
                        body: new,
                        rev: rev.unwrap_or(0),
                        part,
                        groups: regions::by_size(&all),
                        all,
                    });
                    let n = &m.count;
                    let exact = n.planes + n.cylinders + n.cones + n.spheres + n.tori;
                    let mut said = tf!(
                        "A solid of {} exact faces and {} of triangles, in {}. The scan lies within {} mm of it at 95 of 100 places, {} mm at most.",
                        exact,
                        n.facets,
                        format!("{took:.1?}"),
                        short(m.off[1] * scale),
                        short(m.off[2] * scale)
                    );
                    if !m.given_up.is_empty() {
                        let all: Vec<String> = (m.given_up.iter()).map(|g| (g + 1).to_string()).collect();
                        said += " ";
                        said += &tf!("The borders of these faces could not be drawn, and they stay triangles: {}", all.join(", "));
                    }
                    app.status.clone_from(&said);
                    app.regions.said = said;
                    app.upload_pending = true;
                }
                Err(e) => {
                    app.regions.said = tr_said(&e);
                    app.status = tr_said(&e);
                }
            })
        });
    }

    /// The solid's edges rounded as the scan shows them.
    pub(super) fn regions_round(&mut self) {
        let Some(s) = self.regions.solid.as_ref() else {
            return;
        };
        let (id, rev) = (s.body, s.rev);
        let (part, all, groups) = (s.part.clone(), s.all.clone(), s.groups.clone());
        self.run_task_told(tr("Edges rounded as measured").into(), &[id], move |p| {
            let t = std::time::Instant::now();
            let told = |x: f64| {
                p.told(x);
            };
            let r = regions::rounded(&part, &all, &groups, &told);
            let took = t.elapsed();
            Box::new(move |app| {
                let mut said = tf!(
                    "{} edges rounded in {} steps, in {}.",
                    r.edges,
                    r.steps,
                    format!("{took:.1?}")
                );
                if r.left > 0 {
                    said += " ";
                    said += &tf!("{} edges could not be and stay sharp.", r.left);
                }
                let (before, new) = (app.bodies.clone(), app.rev());
                let body = app.bodies.iter_mut().find(|b| b.id == id && b.rev == rev);
                if let Some(b) = body.filter(|_| r.steps > 0) {
                    (b.geom, b.rev) = (r.geom, new);
                    app.push_undo(before);
                    app.upload_pending = true;
                    if let Some(s) = &mut app.regions.solid {
                        s.rev = new;
                    }
                }
                app.status.clone_from(&said);
                app.regions.said = said;
            })
        });
    }

    /// A freeform body laid over the scan.
    pub(super) fn regions_drape(&mut self) {
        let of = self.regions_of();
        let Some(b) = self.bodies.iter().find(|b| Some(b.id) == of) else {
            self.regions.said = tr("Select the mesh of a scan first").into();
            return;
        };
        let Geometry::Mesh(mesh) = &b.geom else {
            return;
        };
        let (id, mesh, mut body) = (b.id, mesh.clone(), b.clone());
        let scale = b.world_xform().s.abs();
        let s = &self.regions;
        let how = nurbix_brep::drape::Drape {
            faces: s.faces,
            even: 0.001,
            within: s.near.then_some(s.within / scale),
            sharp: s.sharp.then(|| s.angle.to_radians()),
        };
        let name = tr("Freeform body over the scan");
        self.run_task(name.into(), &[id], move || {
            let t = std::time::Instant::now();
            let got = nurbix_brep::drape::draped(&mesh, &how);
            let took = t.elapsed();
            Box::new(move |app| match got {
                Ok(d) => {
                    let before = app.bodies.clone();
                    let faces = d.cage.faces.len();
                    let geom = Geometry::Freeform {
                        cage: Arc::new(d.cage),
                        rough: false,
                    };
                    let new = app.add(geom, [0.0; 3]);
                    if let Some(b) = app.bodies.iter_mut().find(|b| b.id == new) {
                        (b.pos, b.rot, b.xf) = (body.pos, body.rot, body.xf);
                        b.name = std::mem::take(&mut body.name) + " " + tr("freeform");
                    }
                    if let Some(b) = app.bodies.iter_mut().find(|b| b.id == id) {
                        b.visible = false;
                    }
                    app.push_undo(before);
                    app.selected = Some(new);
                    app.regions.last = Some(id);
                    let said = tf!(
                        "A freeform body of {} faces, in {}. The scan lies within {} mm of it at 95 of 100 places, {} mm at most.",
                        faces,
                        format!("{took:.1?}"),
                        short(d.off[1] * scale),
                        short(d.off[2] * scale)
                    );
                    app.status.clone_from(&said);
                    app.regions.said = said;
                    app.upload_pending = true;
                }
                Err(e) => {
                    app.regions.said = tr_said(&e);
                    app.status = tr_said(&e);
                }
            })
        });
    }

    /// A click on a face of the scan picks it.
    pub(super) fn regions_click(&mut self, rect: Rect, at: Pos2) -> bool {
        if self.regions_anew().is_none() {
            return false;
        }
        let (o, dir) = self.view_ray(rect, at);
        let Some(back) = self.regions_body().map(|b| b.world_xform().inverse()) else {
            return false;
        };
        let (o, dir) = (back.point(o), back.dir(dir));
        let Some(f) = &self.regions.found else {
            return false;
        };
        let way = dir * (1.0 / dir.length().max(1e-300));
        let Some((_, t)) = f.tree.first(o, way, f64::INFINITY) else {
            return false;
        };
        let g = f.raw.of.get(t).map(|g| *g as usize);
        let s = &mut self.regions;
        s.picked = g.filter(|g| s.picked != Some(*g));
        self.upload_pending = true;
        true
    }

    /// The section drawn over the scan.
    pub(super) fn draw_regions(&self, ui: &egui::Ui, rect: Rect) {
        let s = &self.regions;
        let on = s.cuts && self.regions_anew().is_some();
        let (Some((axis, offset, at, all)), true) = (&s.cut, on) else {
            return;
        };
        if self.regions_body().map(|b| b.world_xform()) != Some(*at) {
            return;
        }
        let (o, x, y) = regions::plane(*axis, *offset);
        let painter = ui.painter_at(rect);
        let p = ui::palette(ui.ctx());
        let (w, h) = (rect.width() as f64, rect.height() as f64);
        let on = |q: [f64; 2]| {
            let q = self.camera.project(o + x * q[0] + y * q[1], w, h)?;
            Some(Pos2::new(
                rect.left() + q[0] as f32,
                rect.top() + q[1] as f32,
            ))
        };
        for piece in all.iter().flat_map(|o| &o.pieces) {
            let line: Vec<Pos2> = drawn(piece).into_iter().filter_map(on).collect();
            // (light under it, so that it is seen on any color)
            painter.add(egui::Shape::line(line.clone(), Stroke::new(5.0, p.panel)));
            painter.add(egui::Shape::line(line, Stroke::new(2.0, p.text)));
        }
    }

    pub(super) fn regions_ui(&mut self, ctx: &egui::Context) {
        if !self.regions.open {
            return;
        }
        let mut open = true;
        let mut ask = None;
        let busy = self.work.busy();
        let of = self
            .regions_of()
            .and_then(|id| self.bodies.iter().find(|b| b.id == id));
        let of = of.map(|b| b.name.clone());
        let body = self
            .regions_body()
            .map(|b| (b.name.clone(), b.world_xform().s.abs()));
        // (a body changed or taken away has other faces)
        if body.is_none() && self.regions.found.is_some() && !busy {
            self.regions.found = None;
            self.regions.cut = None;
            self.upload_pending = true;
        }
        // (a solid changed otherwise is not rounded from here; taken back to what it was, it is)
        let solid = self.regions.solid.as_ref().and_then(|s| {
            let b = self.bodies.iter().find(|b| b.id == s.body)?;
            let own = match &b.geom {
                Geometry::Brep(p) => Arc::ptr_eq(p, &s.part),
                _ => b.rev == s.rev,
            };
            own.then(|| (b.rev, b.world_xform().s.abs()))
        });
        if let (Some(s), Some((rev, _))) = (&mut self.regions.solid, solid) {
            s.rev = rev;
        }
        let s = &mut self.regions;
        ui::task_window(tr("Faces of a scan"))
            .open(&mut open)
            .show(ctx, |ui| {
                ui.add_enabled_ui(!busy, |ui| {
                    find_ui(ui, s, of.as_deref(), &mut ask);
                    if let Some((_, scale)) = &body {
                        faces_ui(ui, s, *scale, &mut ask);
                        steps_ui(ui, s, &mut ask);
                    }
                    if let (Some(own), Some((_, scale))) = (&mut s.solid, solid) {
                        rounds_ui(ui, own, scale, &mut ask);
                    }
                    if of.is_some() {
                        drape_ui(ui, s, &mut ask);
                    }
                });
                if !s.said.is_empty() {
                    ui.add_space(6.0);
                    ui.label(&s.said);
                }
            });
        if !open {
            self.regions.open = false;
            self.upload_pending = true;
        }
        match ask {
            None => {}
            Some(Ask::Find) => self.regions_find(),
            Some(Ask::Even) => self.regions_even(),
            Some(Ask::Pick(i)) => {
                let p = &mut self.regions.picked;
                *p = (*p != Some(i)).then_some(i);
                self.upload_pending = true;
            }
            Some(Ask::Seat) => self.regions_seat(),
            Some(Ask::Middle) => self.regions_middle(),
            Some(Ask::Sketch) => self.regions_sketch(),
            Some(Ask::Solid) => self.regions_solid(),
            Some(Ask::Round) => self.regions_round(),
            Some(Ask::Drape) => self.regions_drape(),
        }
        if self.regions.open && self.regions.cuts && !self.work.busy() {
            self.regions_cut();
        }
    }
}

/// The edges the scan shows rounded, by their sizes.
fn rounds_ui(ui: &mut egui::Ui, s: &mut Solid, scale: f64, ask: &mut Option<Ask>) {
    if !ui::section(ui, tr("Rounded edges")) {
        return;
    }
    if s.groups.is_empty() {
        ui.weak(tr(
            "The scan shows no edges of the solid rounded by enough to measure.",
        ));
        return;
    }
    ui.weak(tr("Edges the scan shows rounded by too little to be faces, measured on it. They become fillets and chamfers that can be changed."));
    egui::Grid::new("regions_rounds")
        .num_columns(3)
        .show(ui, |ui| {
            for (i, g) in s.groups.iter_mut().enumerate() {
                ui.horizontal(|ui| {
                    ui.checkbox(&mut g.on, "");
                    let mut v = g.size * scale;
                    let field = egui::DragValue::new(&mut v)
                        .speed(0.01)
                        .range(0.001..=1e3)
                        .max_decimals(3)
                        .suffix(" mm");
                    if ui.add_enabled(g.on, field).changed() {
                        g.size = v / scale;
                    }
                });
                let name = |chamfer: bool| tr(if chamfer { "Chamfer" } else { "Fillet" });
                ui.add_enabled_ui(g.on, |ui| {
                    egui::ComboBox::from_id_salt(("regions_round", i))
                        .selected_text(name(g.chamfer))
                        .width(90.0)
                        .show_ui(ui, |ui| {
                            for c in [false, true] {
                                ui.selectable_value(&mut g.chamfer, c, name(c));
                            }
                        });
                });
                ui.weak(tf!("{} edges", g.edges))
                    .on_hover_text(tf!("{} mm in all", short(g.long * scale)));
                ui.end_row();
            }
        });
    let any = s.groups.iter().any(|g| g.on);
    let button = egui::Button::new(tr("Round these edges"));
    if ui.add_enabled(any, button).clicked() {
        *ask = Some(Ask::Round);
    }
}

/// A freeform body laid over the scan: how many faces, how near, which edges sharp.
fn drape_ui(ui: &mut egui::Ui, s: &mut RegionsState, ask: &mut Option<Ask>) {
    if !ui::section(ui, tr("Freeform body")) {
        return;
    }
    ui.weak(tr("For what is no row of planes and cylinders: a net of quads whose smooth surface lies on the scan. It is pulled and pushed on as any freeform body."));
    ui::rows(ui, "regions_drape", |ui| {
        ui::named(ui, tr("Cage faces"));
        let most = nurbix_brep::drape::MOST;
        ui.add(
            egui::DragValue::new(&mut s.faces)
                .range(20..=most)
                .speed(5.0),
        )
        .on_hover_text(tr(
            "about how many; fewer make a calmer surface that is easier to edit",
        ));
        ui.end_row();
    });
    ui.horizontal(|ui| {
        ui.checkbox(&mut s.near, tr("More, until it lies within"))
            .on_hover_text(tr(
                "twice as many faces at a time until ninety-five of a hundred points are as near",
            ));
        let v = egui::DragValue::new(&mut s.within).speed(0.005);
        ui.add_enabled(
            s.near,
            v.range(0.0001..=100.0).max_decimals(4).suffix(" mm"),
        );
    });
    ui.horizontal(|ui| {
        ui.checkbox(&mut s.sharp, tr("Keep edges sharp from"))
            .on_hover_text(tr("edges of the part that turn by this much or more; a scan rounds them a little, here they meet again"));
        let v = egui::DragValue::new(&mut s.angle).speed(0.5);
        ui.add_enabled(s.sharp, v.range(15.0..=90.0).max_decimals(0).suffix("°"));
    });
    if ui.button(tr("Make the freeform body")).clicked() {
        *ask = Some(Ask::Drape);
    }
}

/// The points a piece of an outline is drawn through.
fn drawn(p: &Piece) -> Vec<[f64; 2]> {
    match p {
        Piece::Line(a, b) => vec![*a, *b],
        Piece::Free(all) => all.clone(),
        Piece::Arc {
            c,
            r,
            from,
            to,
            left,
        } => {
            let angle = |p: &[f64; 2]| (p[1] - c[1]).atan2(p[0] - c[0]);
            let (a, b) = (angle(from), angle(to));
            let round = std::f64::consts::TAU;
            let mut by = if *left { b - a } else { a - b }.rem_euclid(round);
            if by < 1e-9 {
                by = round;
            }
            let n = (by / 0.08).ceil().max(2.0) as usize;
            let by = if *left { by } else { -by };
            (0..=n)
                .map(|k| a + by * k as f64 / n as f64)
                .map(|t| [c[0] + r * t.cos(), c[1] + r * t.sin()])
                .collect()
        }
    }
}

/// A length that is worked out until it is set: its field, and a button to let it go again.
fn auto(ui: &mut egui::Ui, value: &mut Option<f64>, usual: f64, hint: &str) {
    ui.horizontal(|ui| {
        let mut v = value.unwrap_or(usual);
        let field = egui::DragValue::new(&mut v)
            .speed(0.01 * usual.max(1e-3))
            .range(1e-5..=1e4)
            .max_decimals(4)
            .suffix(" mm");
        if ui.add(field).on_hover_text(hint).changed() {
            *value = Some(v);
        }
        if value.is_some() {
            let b = icons::button(ui, Icon::Undo, None, 18.0, false, true);
            if b.on_hover_text(tr("By the mesh's noise again")).clicked() {
                *value = None;
            }
        }
    });
}

fn find_ui(ui: &mut egui::Ui, s: &mut RegionsState, of: Option<&str>, ask: &mut Option<Ask>) {
    if s.found.is_none() {
        ui.label(tr("The planes, cylinders, cones, spheres and tori a scanned mesh shows are found with their sizes. By them the scan is put on the axes, cut into sketches, and made a solid."));
        ui.add_space(6.0);
    }
    let usual = s
        .found
        .as_ref()
        .map_or((0.05, 1.0), |f| (f.raw.tol, 3.0 * f.raw.side));
    ui::rows(ui, "regions_find", |ui| {
        ui::named(ui, tr("Accuracy"));
        auto(ui, &mut s.how.tol, usual.0, tr("how far a point may lie from the surface it was measured on; by the mesh's noise unless it is set"));
        ui.end_row();
        ui::named(ui, tr("Smallest face"));
        auto(
            ui,
            &mut s.how.least,
            usual.1,
            tr("faces narrower than this are left to those beside them"),
        );
        ui.end_row();
    });
    let label = match of {
        Some(name) => tf!("Find the faces of {}", name),
        None => tr("Find the faces").to_string(),
    };
    let b = ui.add_enabled(of.is_some(), egui::Button::new(label));
    let b = b.on_disabled_hover_text(tr("Select the mesh of a scan first"));
    if b.clicked() {
        *ask = Some(Ask::Find);
    }
}

fn faces_ui(ui: &mut egui::Ui, s: &RegionsState, scale: f64, ask: &mut Option<Ask>) {
    let Some(f) = &s.found else { return };
    if !ui::section(ui, tr("Faces")) {
        return;
    }
    let [flat, round, free] = regions::counts(&f.even);
    ui.strong(tf!("{} flat, {} round, {} freeform", flat, round, free));
    ui.weak(tf!(
        "noise {} mm, faces within {} mm",
        short(f.raw.noise * scale),
        short(f.raw.tol * scale)
    ));
    let p = ui::palette(ui.ctx());
    let area = egui::ScrollArea::vertical()
        .max_height(210.0)
        .auto_shrink([false, true]);
    let high = 20.0;
    area.show_rows(ui, high, f.even.faces.len(), |ui, seen| {
        for i in seen {
            let face = &f.even.faces[i];
            let wide = ui.available_width();
            let (r, resp) = ui.allocate_exact_size(egui::vec2(wide, high), egui::Sense::click());
            let painter = ui.painter_at(r);
            if s.picked == Some(i) {
                painter.rect_filled(r, 3.0, p.accent.gamma_multiply(0.25));
            } else if resp.hovered() {
                painter.rect_filled(r, 3.0, p.text.gamma_multiply(0.08));
            }
            let [x, y, z] = color(i).map(|v| (255.0 * v) as u8);
            let dot = Rect::from_center_size(
                Pos2::new(r.left() + 9.0, r.center().y),
                egui::vec2(11.0, 11.0),
            );
            painter.rect_filled(dot, 2.0, Color32::from_rgb(x, y, z));
            let font = egui::TextStyle::Body.resolve(ui.style());
            let small = egui::TextStyle::Small.resolve(ui.style());
            painter.text(
                Pos2::new(r.left() + 21.0, r.center().y),
                egui::Align2::LEFT_CENTER,
                regions::named(&f.even, i, scale),
                font,
                p.text,
            );
            // (off in places by more than noise: not quite the face's own surface)
            let wavy = face.bias > 0.2 * f.even.tol;
            let off = match face.shape {
                Some(_) => format!("± {}", short(face.rms * scale)),
                None => String::new(),
            };
            painter.text(
                Pos2::new(r.right() - 4.0, r.center().y),
                egui::Align2::RIGHT_CENTER,
                off,
                small,
                if wavy { p.warn } else { p.text_dim },
            );
            let resp = match wavy {
                true => resp.on_hover_text(tr("This surface is off the scan in places by more than its noise: the face may be another, or bent.")),
                false => resp,
            };
            if resp.clicked() {
                *ask = Some(Ask::Pick(i));
            }
        }
    });
}

fn steps_ui(ui: &mut egui::Ui, s: &mut RegionsState, ask: &mut Option<Ask>) {
    let Some(f) = &s.found else { return };
    let mut anew = ui
        .checkbox(&mut s.tied, tr("Make exact what is nearly so"))
        .on_hover_text(tr("faces all but parallel, square, level or on one axis, and radii all but equal, are made so where the points allow it"))
        .changed();
    ui.add_enabled_ui(s.tied, |ui| {
        ui.horizontal(|ui| {
            anew |= ui
                .checkbox(&mut s.round, tr("Round the sizes to"))
                .on_hover_text(tr(
                    "diameters and radii that lie near a multiple of this become it",
                ))
                .changed();
            let v = egui::DragValue::new(&mut s.step)
                .speed(0.01)
                .range(1e-3..=100.0);
            let v = ui.add_enabled(s.round, v.max_decimals(3).suffix(" mm"));
            anew |= s.round && (v.drag_stopped() || v.lost_focus());
        });
    });
    let t = &f.ties;
    if s.tied && t.any() {
        ui.weak(tf!(
            "{} parallel, {} directions square, {} level, {} on shared axes, {} of equal size, {} of a round size",
            t.parallel,
            t.square,
            t.level,
            t.coaxial,
            t.equal,
            t.round
        ));
    }
    if anew {
        *ask = Some(Ask::Even);
    }
    if ui::section(ui, tr("Put on the axes")) {
        ui.weak(tr("Click a face of the scan, then the place it has."));
        let even = f.even.clone();
        let name = |i: Option<usize>, none: &str| match i {
            Some(i) => regions::named(&even, i, 1.0),
            None => none.to_string(),
        };
        let picked = s.picked;
        ui::rows(ui, "regions_seat", |ui| {
            let all = [
                (
                    tr("Bottom face"),
                    &mut s.seat.floor,
                    tr("none"),
                    tr("the face it stands on; a round one stands on its end"),
                ),
                (
                    tr("Side face"),
                    &mut s.seat.side,
                    tr("none"),
                    tr("the face turned to −X"),
                ),
                (
                    tr("Origin"),
                    &mut s.seat.at,
                    tr("the corner"),
                    tr("the axis the origin comes to"),
                ),
            ];
            for (title, slot, none, hint) in all {
                ui::named(ui, title).on_hover_text(hint);
                ui.horizontal(|ui| {
                    if ui.button(name(*slot, none)).on_hover_text(hint).clicked() {
                        *slot = picked;
                    }
                });
                ui.end_row();
            }
        });
        if ui.button(tr("Put the scan on the axes")).clicked() {
            *ask = Some(Ask::Seat);
        }
    }
    if ui::section(ui, tr("Section to a sketch")) {
        ui.horizontal(|ui| {
            for (k, n) in ["X", "Y", "Z"].into_iter().enumerate() {
                let b = ui.selectable_label(s.cuts && s.axis == k, n);
                if b.on_hover_text(tr("the axis the section is square to"))
                    .clicked()
                {
                    s.cuts = !(s.cuts && s.axis == k);
                    if s.axis != k {
                        s.axis = k;
                        *ask = Some(Ask::Middle);
                    }
                }
            }
            let v = egui::DragValue::new(&mut s.offset).speed(0.05);
            if ui.add(v.max_decimals(3).suffix(" mm")).changed() {
                s.cuts = true;
            }
            if ui
                .button(tr("Sketch"))
                .on_hover_text(tr(
                    "its outlines as lines, arcs and circles that meet; freeform faces as splines",
                ))
                .clicked()
            {
                *ask = Some(Ask::Sketch);
            }
        });
        if let Some((.., all)) = s.cut.as_ref().filter(|_| s.cuts) {
            let n: usize = all.iter().map(|o| o.pieces.len()).sum();
            ui.weak(tf!("{} outlines of {} lines and curves", all.len(), n));
        }
    }
    if ui::section(ui, tr("Solid")) {
        ui.weak(tr("Exact faces that meet at exact edges. Freeform faces, and those whose borders cannot be drawn, stay triangles."));
        if ui.button(tr("Make the solid")).clicked() {
            *ask = Some(Ask::Solid);
        }
    }
}
