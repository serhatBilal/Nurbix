//! The Mate tool: a face, axis, sphere or path of a body that stays, one of the body that
//! moves, and how the two hold together. The kinds offered are those the two picks allow.

use super::picking::Sub;
use super::NurbixApp;
use crate::i18n::{tf, tr, tr_said};
use crate::mating::{give, grip_of_edges, grip_of_faces, kinds, make, Grip};
use crate::model::{Geometry, MateKind};
use crate::ui::icons::{self, Icon};
use eframe::egui::{self, pos2, Pos2, Rect, Stroke};
use nurbix_nurbs::Vec3;

/// What is picked of a body.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum By {
    #[default]
    Face,
    /// Two faces: what lies midway between them.
    Middle,
    /// Edges that run on from one to the next.
    Path,
}

#[derive(Clone, Debug, Default, PartialEq)]
struct Pick {
    by: By,
    of: Option<u64>,
    faces: Vec<usize>,
    edges: Vec<usize>,
}

impl Pick {
    fn clear(&mut self) {
        *self = Pick {
            by: self.by,
            ..Pick::default()
        };
    }

    /// Whether a click on it has nothing left to add.
    fn full(&self) -> bool {
        match self.by {
            By::Face => self.faces.len() == 1,
            By::Middle => self.faces.len() == 2,
            By::Path => !self.edges.is_empty(),
        }
    }

    /// Face `f` of body `id` taken, beside the one there is where two are wanted.
    fn take(&mut self, id: u64, f: usize) {
        let more = self.by == By::Middle
            && self.of == Some(id)
            && self.faces.len() == 1
            && self.faces[0] != f;
        if !more {
            self.faces.clear();
        }
        self.of = Some(id);
        self.faces.push(f);
    }
}

/// The tool while it is open.
#[derive(Clone, Default)]
pub(super) struct MateTool {
    /// Of the body that stays, and of the one that moves.
    picks: [Pick; 2],
    /// Whether faces and edges were being picked before the tool opened.
    before: (bool, bool),
}

impl MateTool {
    /// Whether the body that stays is known.
    pub fn anchored(&self) -> bool {
        self.picks[0].full()
    }
}

impl NurbixApp {
    /// Opens the Mate tool; a face already picked is its anchor.
    pub(super) fn open_mate(&mut self) {
        let mut t = MateTool {
            before: (self.face_mode, self.edge_mode),
            ..MateTool::default()
        };
        if let Some((id, f)) = self.selected_face.take() {
            t.picks[0].take(id, f);
        }
        self.measure_mode = false;
        self.mate_tool = Some(t);
        self.mate_modes();
        self.upload_pending = true;
    }

    /// The view lights up what the next click takes: faces, or edges for a path.
    fn mate_modes(&mut self) {
        let Some(t) = &self.mate_tool else { return };
        let edges = t.picks[0].by == By::Path && !t.picks[0].full();
        (self.face_mode, self.edge_mode) = (!edges, edges);
    }

    /// What `pick` offers a mate.
    fn grip(&self, pick: &Pick) -> Option<Result<Grip, &'static str>> {
        let id = pick.of.filter(|_| pick.full())?;
        let b = self.bodies.iter().find(|b| b.id == id)?;
        let c = self.cache.get(id)?;
        Some(match pick.by {
            By::Path => grip_of_edges(b, c, &pick.edges),
            By::Face => grip_of_faces(b, c, &pick.faces).ok_or("this face cannot be mated"),
            By::Middle => {
                grip_of_faces(b, c, &pick.faces).ok_or("nothing lies midway between these two")
            }
        })
    }

    /// A click while the tool is open: an edge of the path, or a face of one of the two.
    pub(super) fn mate_click(&mut self, rect: Rect, p: Pos2, ctrl: bool) -> bool {
        let Some(mut t) = self.mate_tool.take() else {
            return false;
        };
        let stays = &mut t.picks[0];
        let wants_edges = stays.by == By::Path && (!stays.full() || ctrl);
        if wants_edges {
            if let Some((id, e)) = self.edge_at(rect, p) {
                let chain = match self.part_of(id) {
                    Some(part) if !part.is_wire() && !ctrl => nurbix_brep::tangent_chain(&part, e),
                    _ => vec![e],
                };
                if stays.of != Some(id) {
                    stays.edges.clear();
                }
                stays.of = Some(id);
                match stays.edges.contains(&e) {
                    true => stays.edges.retain(|x| !chain.contains(x)),
                    false => {
                        for x in chain {
                            if !stays.edges.contains(&x) {
                                stays.edges.push(x);
                            }
                        }
                    }
                }
            }
        } else if let Some((id, f, _)) = self.face_at(rect, p) {
            // the first picked stays; one of the same body picked again replaces it
            let path = stays.by == By::Path;
            let stay = !stays.full() || (stays.of == Some(id) && !path);
            let other = stays.of != Some(id);
            if stay {
                stays.take(id, f);
            } else if other {
                t.picks[1].take(id, f);
                self.selected = Some(id);
            }
        }
        self.mate_tool = Some(t);
        self.mate_modes();
        true
    }

    /// Lines round what is picked: of the body that stays one colour, of the one that moves
    /// another.
    pub(super) fn draw_mate(&self, ui: &egui::Ui, rect: Rect) {
        let Some(t) = &self.mate_tool else { return };
        let pal = crate::ui::palette(ui.ctx());
        let (w, h) = (rect.width() as f64, rect.height() as f64);
        let painter = ui.painter_at(rect);
        for (pick, color) in t
            .picks
            .iter()
            .zip([egui::Color32::from_rgb(255, 170, 40), pal.accent])
        {
            let Some(id) = pick.of else { continue };
            let faces = pick.faces.iter().map(|f| Sub::Face(id, *f));
            let all = faces.chain(pick.edges.iter().map(|e| Sub::Edge(id, *e)));
            for line in all.flat_map(|s| self.outline_of(s)) {
                let pts: Vec<Pos2> = line
                    .iter()
                    .filter_map(|v| self.camera.project(*v, w, h))
                    .map(|p| pos2(rect.left() + p[0] as f32, rect.top() + p[1] as f32))
                    .collect();
                painter.add(egui::Shape::line(pts, Stroke::new(3.0_f32, color)));
            }
        }
    }

    /// Mates the body of `own` to that of `to`.
    fn mate_picks(&mut self, kind: MateKind, to: (u64, &Grip), own: (u64, &Grip)) {
        let at = |id: u64| self.bodies.iter().position(|b| b.id == id);
        let (Some(i), Some(k)) = (at(own.0), at(to.0)) else {
            return;
        };
        let unit = self.bodies[i].unit();
        if unit.is_some() && unit == self.bodies[k].unit() {
            self.status =
                tr("Both move as one: edit in place the component they are in to mate them").into();
            return;
        }
        let Some(m) = make(kind, (&self.bodies[i], own.1), (&self.bodies[k], to.1)) else {
            return;
        };
        let before = self.bodies.clone();
        give(&mut self.bodies, i, m.mate, m.placed);
        self.push_undo(before);
        self.upload_pending = true;
        self.status = tr(m.said).into();
    }

    /// Takes the selected body's mates away.
    pub(super) fn release_mates(&mut self) {
        let before = self.bodies.clone();
        // (those within a closed component stay)
        if let Some(b) = self.bodies.iter_mut().find(|b| Some(b.id) == self.selected) {
            let own = b.clone();
            b.mates
                .retain(|m| crate::model::within_one(&before, &own, m));
        }
        self.push_undo(before);
        self.upload_pending = true;
        self.status = tr("Mate released").into();
    }

    /// The tool's panel: the two picks, then the mates they allow.
    pub(super) fn mate_ui(&mut self, ctx: &egui::Context) {
        let Some(mut t) = self.mate_tool.clone() else {
            return;
        };
        // (a body deleted meanwhile, or built anew with other faces)
        for p in &mut t.picks {
            let part = p.of.and_then(|id| self.part_of(id));
            let gone = p.of.is_some()
                && part.is_none_or(|part| {
                    p.faces.iter().any(|f| *f >= part.faces.len())
                        || p.edges.iter().any(|e| *e >= part.edges().len())
                });
            if gone {
                p.clear();
            }
        }
        let grips = [self.grip(&t.picks[0]), self.grip(&t.picks[1])];
        let name = |k: usize| -> Option<String> {
            let b = self.bodies.iter().find(|b| Some(b.id) == t.picks[k].of)?;
            Some(match &grips[k] {
                Some(Ok(g)) => format!("{} · {}", b.name, tr(g.hold.name())),
                Some(Err(why)) => format!("{} · {}", b.name, tr_said(why)),
                None => tf!("{} · one more face", b.name),
            })
        };
        let asks = |k: usize| match (k, t.picks[k].by) {
            (0, By::Face) => "click a face of the body that stays",
            (0, By::Middle) => "click two faces of the body that stays",
            (0, By::Path) => {
                "click an edge: those it runs on into smoothly come along, Ctrl + click adds others"
            }
            (_, By::Middle) => "click two faces of the body to place",
            _ => "click a face of the body to place",
        };
        let picks = [
            ("Stays", asks(0), name(0), t.picks[0].full()),
            ("Moves", asks(1), name(1), t.picks[1].full()),
        ];
        let next = picks.iter().position(|p| !p.3);
        let (mut open, mut over, mut swap) = (true, false, false);
        let mut made = None;
        let mut by = [t.picks[0].by, t.picks[1].by];
        crate::ui::task_window(tr("Mate"))
            .open(&mut open)
            .show(ctx, |ui| {
                let pal = crate::ui::palette(ui.ctx());
                for (k, (what, ask, picked, _)) in picks.iter().enumerate() {
                    let on = next == Some(k);
                    egui::Frame::new()
                        .fill(if on { pal.accent_soft } else { pal.surface })
                        .corner_radius(6.0)
                        .inner_margin(8.0)
                        .show(ui, |ui| {
                            ui.set_width(ui.available_width());
                            ui.small(tr(what));
                            match picked {
                                Some(p) => ui.label(p),
                                None => {
                                    ui.label(egui::RichText::new(tr(ask)).color(if on {
                                        pal.text
                                    } else {
                                        pal.text_faint
                                    }))
                                }
                            };
                            ui.horizontal_wrapped(|ui| {
                                let all = [
                                    (By::Face, "One face", "a plane, a cylinder or a sphere"),
                                    (By::Middle, "Two faces", "what lies midway between them: the middle of a slot, of a plate, of two holes"),
                                    (By::Path, "Path or cam", "edges one after another: something runs along them, or touches the outline they make"),
                                ];
                                for (b, label, what) in &all[..if k == 0 { 3 } else { 2 }] {
                                    ui.selectable_value(&mut by[k], *b, tr(label))
                                        .on_hover_text(tr(what));
                                }
                            });
                        });
                }
                ui.horizontal(|ui| {
                    let any = t.picks[0].of.is_some();
                    over = ui
                        .add_enabled(any, egui::Button::new(tr("Start over")))
                        .clicked();
                    let may = t.picks[0].by != By::Path && t.picks.iter().all(Pick::full);
                    swap = ui
                        .add_enabled(may, egui::Button::new(tr("Swap")))
                        .on_hover_text(tr("the body that stays and the one that moves change places"))
                        .clicked();
                });
                ui.add_space(4.0);
                let [Some(Ok(a)), Some(Ok(b))] = &grips else {
                    ui.weak(tr("The mates the two faces allow are offered here."));
                    return;
                };
                let offered = kinds(a.hold, b.hold);
                if offered.is_empty() {
                    ui.colored_label(
                        pal.warn,
                        tr("No mate joins these two: pick two planes, two cylinders, two spheres, or one of each."),
                    );
                }
                for (kind, label, what) in offered {
                    let r = icons::row(ui, icon_of(*kind), tr(label), false);
                    if r.on_hover_text(tr(what)).clicked() {
                        made = Some(*kind);
                    }
                }
            });
        for (p, by) in t.picks.iter_mut().zip(by) {
            if p.by != by {
                *p = Pick {
                    by,
                    ..Pick::default()
                };
            }
        }
        let ids = [t.picks[0].of, t.picks[1].of];
        if let (Some(kind), [Some(Ok(a)), Some(Ok(b))], [Some(to), Some(own)]) = (made, &grips, ids)
        {
            self.mate_picks(kind, (to, a), (own, b));
            self.selected = Some(own);
            t.picks.iter_mut().for_each(Pick::clear);
        }
        if over {
            t.picks.iter_mut().for_each(Pick::clear);
        }
        if swap {
            t.picks.swap(0, 1);
        }
        let before = t.before;
        self.mate_tool = open.then_some(t);
        if open {
            self.mate_modes();
        } else {
            (self.face_mode, self.edge_mode) = before;
            self.selected_face = None;
            self.upload_pending = true;
        }
    }
}

fn icon_of(k: MateKind) -> Icon {
    match k {
        MateKind::Face => Icon::Knit,
        MateKind::Flush => Icon::SkCollinear,
        MateKind::Parallel => Icon::SkParallel,
        MateKind::Perpendicular => Icon::SkPerpendicular,
        MateKind::Angle => Icon::Draft,
        MateKind::Revolute => Icon::Redo,
        MateKind::Slider => Icon::SkExtend,
        MateKind::Axis | MateKind::PointLine | MateKind::LinePoint => Icon::SkConcentric,
        MateKind::Ball => Icon::Sphere,
        MateKind::Path => Icon::Sweep,
        _ => Icon::SkTangent,
    }
}

/// Scenes to look at.
impl NurbixApp {
    /// Edge `want` of body `id` as it is built.
    fn demo_edges(&mut self, id: u64, want: impl Fn(&nurbix_brep::Edge) -> bool) -> Vec<usize> {
        crate::model::refresh_cache(&self.bodies, &mut self.cache);
        let edges = self.part_of(id).map_or_else(Vec::new, |p| p.edges());
        (0..edges.len()).filter(|i| want(&edges[*i])).collect()
    }

    /// The face of body `id` that looks along `d` (in its own coordinates), farthest out.
    fn demo_face(&mut self, id: u64, d: Vec3) -> usize {
        crate::model::refresh_cache(&self.bodies, &mut self.cache);
        let part = self.part_of(id);
        let all = part.iter().flat_map(|p| {
            (0..p.faces.len()).filter_map(|f| Some((f, crate::seat::plane_of(p, f)?)))
        });
        let out = all.filter(|(_, (_, n))| n.dot(d) > 0.99);
        out.max_by(|a, b| a.1 .0.dot(d).total_cmp(&b.1 .0.dot(d)))
            .map_or(0, |f| f.0)
    }

    fn demo_mate(&mut self, kind: MateKind, (own, f): (u64, usize), (to, on): (u64, Pick)) {
        let mine = Pick {
            of: Some(own),
            faces: vec![f],
            ..Pick::default()
        };
        if let (Some(Ok(a)), Some(Ok(b))) = (self.grip(&on), self.grip(&mine)) {
            self.mate_picks(kind, (to, &a), (own, &b));
        }
    }

    /// An egg-shaped cam on its shaft, lifting a roller above it and a flat follower below.
    pub(super) fn demo_cam_mate(&mut self) {
        use nurbix_brep::profile::{extrude, Loop2, Profile, Seg2};
        let (big, small, far) = (25.0, 10.0, 32.0);
        let lean = f64::asin((big - small) / far);
        let pi = std::f64::consts::PI;
        let on = |c: f64, r: f64, a: f64| [r * a.cos(), c + r * a.sin()];
        let arc = |c: f64, r: f64, a0: f64, a1: f64| Seg2::Arc {
            center: [0.0, c],
            r,
            a0,
            a1,
        };
        let egg = Profile {
            outer: Loop2 {
                segs: vec![
                    arc(0.0, big, pi - lean, 2.0 * pi + lean),
                    Seg2::Line {
                        a: on(0.0, big, lean),
                        b: on(far, small, lean),
                    },
                    arc(far, small, lean, pi - lean),
                    Seg2::Line {
                        a: on(far, small, pi - lean),
                        b: on(0.0, big, pi - lean),
                    },
                ],
            },
            holes: Vec::new(),
        };
        let Ok(cam) = extrude(&egg, &nurbix_brep::Frame::world(), 12.0) else {
            return;
        };
        let part = |p| Geometry::Brep(std::sync::Arc::new(p));
        let plate = Geometry::Box {
            sx: 110.0,
            sy: 190.0,
            sz: 6.0,
        };
        let (z, y) = (Vec3::new(0.0, 0.0, 1.0), Vec3::new(0.0, 1.0, 0.0));
        let plate = self.add(plate, [-55.0, -80.0, -12.0]);
        let cam = self.add(part(cam), [0.0; 3]);
        let roller = self.add(Geometry::Cylinder { r: 8.0, h: 12.0 }, [0.0, 70.0, 0.0]);
        let foot = Geometry::Box {
            sx: 50.0,
            sy: 8.0,
            sz: 12.0,
        };
        let foot = self.add(foot, [-25.0, -60.0, 0.0]);
        for (id, name) in [
            (plate, "Frame"),
            (cam, "Cam"),
            (roller, "Roller"),
            (foot, "Foot"),
        ] {
            self.rename(id, name.into());
        }
        let get = |a: &Self, id: u64| a.bodies.iter().find(|b| b.id == id).cloned();
        let (Some(frame), Some(c), Some(r), Some(f)) = (
            get(self, plate),
            get(self, cam),
            get(self, roller),
            get(self, foot),
        ) else {
            return;
        };
        let up = Vec3::new(0.0, 70.0, 0.0);
        let made = [
            crate::model::hinge_mated(&c, (Vec3::ZERO, z), &frame, (Vec3::ZERO, z)),
            crate::model::slider_mated(&r, (up, y), &frame, (Vec3::ZERO, y)),
            crate::model::slider_mated(&f, (Vec3::ZERO, y), &frame, (Vec3::ZERO, y)),
        ];
        for b in made {
            if let Some(old) = self.bodies.iter_mut().find(|o| o.id == b.id) {
                *old = b;
            }
        }
        let end = self.demo_face(cam, z);
        let edges = self
            .cache
            .get(cam)
            .and_then(|c| crate::mating::outline_at(c, end));
        let path = Pick {
            by: By::Path,
            of: Some(cam),
            edges: edges.unwrap_or_default(),
            ..Pick::default()
        };
        crate::model::refresh_cache(&self.bodies, &mut self.cache);
        let side = self
            .part_of(roller)
            .and_then(|p| (0..p.faces.len()).find(|f| crate::seat::plane_of(&p, *f).is_none()));
        self.demo_mate(
            MateKind::Cam,
            (roller, side.unwrap_or(0)),
            (cam, path.clone()),
        );
        let top = self.demo_face(foot, y);
        self.demo_mate(MateKind::CamFlat, (foot, top), (cam, path));
        if let Some(b) = self.bodies.iter_mut().find(|b| b.id == cam) {
            b.mates[0].gap = 50.0;
        }
        crate::model::solve_mates(&mut self.bodies);
        self.selected = Some(cam);
        self.camera.set_view(-75.0, 55.0);
        self.fit_view();
    }

    /// A car that runs along the edge of a rounded rail and turns with it.
    pub(super) fn demo_trolley(&mut self) {
        use nurbix_brep::profile::{extrude, Profile};
        let Ok(rail) = extrude(
            &Profile::rounded_rectangle(160.0, 80.0, 30.0),
            &nurbix_brep::Frame::world(),
            10.0,
        ) else {
            return;
        };
        let rail = self.add(Geometry::Brep(std::sync::Arc::new(rail)), [0.0; 3]);
        let car = Geometry::Box {
            sx: 24.0,
            sy: 14.0,
            sz: 12.0,
        };
        let car = self.add(car, [0.0, -60.0, 30.0]);
        self.rename(rail, "Rail".into());
        self.rename(car, "Car".into());
        let edges = self.demo_edges(rail, |e| e.start.z > 9.0 && e.end.z > 9.0);
        let path = Pick {
            by: By::Path,
            of: Some(rail),
            edges,
            ..Pick::default()
        };
        let front = self.demo_face(car, Vec3::new(1.0, 0.0, 0.0));
        self.demo_mate(MateKind::Path, (car, front), (rail, path));
        if let Some(m) =
            (self.bodies.iter_mut().find(|b| b.id == car)).and_then(|b| b.mates.first_mut())
        {
            m.gap = 200.0;
            m.twist = Some(0.0);
        }
        crate::model::solve_mates(&mut self.bodies);
        self.selected = Some(car);
        self.fit_view();
    }

    /// An arm on a base, held by a ram that is a flexible component, and the same ram at rest.
    pub(super) fn demo_lift(&mut self) {
        let (x, z) = (Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 1.0));
        let block = |sx, sy, sz| Geometry::Box { sx, sy, sz };
        let base = self.add(block(260.0, 200.0, 6.0), [-130.0, -130.0, -6.0]);
        let arm = self.add(block(14.0, 130.0, 12.0), [53.0, -57.0, 0.0]);
        let lying = |r, h| Geometry::Cylinder { r, h };
        let barrel = self.add(lying(11.0, 100.0), [-100.0, 10.0, 24.0]);
        let rod = self.add(lying(5.0, 126.0), [-60.0, 10.0, 24.0]);
        for (id, name) in [
            (base, "Base"),
            (arm, "Arm"),
            (barrel, "Barrel"),
            (rod, "Rod"),
        ] {
            self.rename(id, name.into());
        }
        for b in self
            .bodies
            .iter_mut()
            .filter(|b| [barrel, rod].contains(&b.id))
        {
            b.rot[1] = 90.0;
        }
        let of = |app: &Self, id: u64| app.bodies.iter().find(|b| b.id == id).cloned();
        let give = |app: &mut Self, id: u64, to: u64, p: Vec3, slides: bool| {
            let (Some(own), Some(to)) = (of(app, id), of(app, to)) else {
                return;
            };
            let bare = crate::model::Body {
                mates: Vec::new(),
                ..own
            };
            let made = match slides {
                true => crate::model::slider_mated(&bare, (p, x), &to, (p, x)),
                false => crate::model::hinge_mated(&bare, (p, z), &to, (p, z)),
            };
            if let Some(b) = app.bodies.iter_mut().find(|b| b.id == id) {
                b.mates.extend(made.mates);
            }
        };
        let at = |x, y| Vec3::new(x, y, 24.0);
        give(self, rod, barrel, at(-60.0, 10.0), true);
        self.pick_bodies(&[barrel, rod]);
        self.make_component();
        let ram = self.bodies.assembly.comps.last().map_or(0, |c| c.id);
        self.rename_component(ram, tr("Ram"));
        let here = self.bodies.assembly.comp(ram).map(|c| c.at);
        let step = nurbix_brep::Xform::translation(Vec3::new(0.0, -100.0, 0.0));
        self.insert_like(ram, here.unwrap_or(step).then(&step));
        self.bend_component(ram, true);
        give(self, barrel, base, at(-100.0, 10.0), false);
        give(self, arm, base, at(60.0, -50.0), false);
        give(self, arm, rod, at(60.0, 10.0), false);
        self.settle_components();
        crate::model::solve_mates(&mut self.bodies);
        self.pick_component(ram);
        self.camera.set_view(-80.0, 52.0);
        self.fit_view();
    }

    /// The tool with the two sides of a slot and those of a tongue picked.
    pub(super) fn demo_centred(&mut self) {
        let block = |sx, sy, sz| Geometry::Box { sx, sy, sz };
        let wide = self.add(block(90.0, 50.0, 16.0), [0.0; 3]);
        let small = self.add(block(20.0, 24.0, 30.0), [20.0, -70.0, 10.0]);
        self.rename(wide, "Base".into());
        self.rename(small, "Post".into());
        self.open_mate();
        let sides = |a: &mut Self, id: u64| {
            let y = Vec3::new(0.0, 1.0, 0.0);
            Pick {
                by: By::Middle,
                of: Some(id),
                faces: vec![a.demo_face(id, y), a.demo_face(id, -y)],
                ..Pick::default()
            }
        };
        let picks = [sides(self, wide), sides(self, small)];
        if let Some(t) = &mut self.mate_tool {
            t.picks = picks;
        }
        self.selected = Some(small);
        self.fit_view();
    }
}
