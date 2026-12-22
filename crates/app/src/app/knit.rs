//! Modify ▸ Knit and heal surfaces…: surface bodies (open shells: surfaces from curves, sheets from a
//! file) sewn where their edges meet into one body per connected piece, a solid when the piece
//! closes a volume; and healed: the faces made to meet exactly, small holes closed.

use super::NurbixApp;
use crate::derived::{Make, Source};
use crate::i18n::{tf, tr};
use crate::model::{is_open, knit_of, refresh_cache, Geometry, Piece};
use eframe::egui;
use nurbix_brep::heal::Healed;

/// The Knit window: the surface bodies shown (id, name, taken), and the tolerance.
#[derive(Clone)]
pub(super) struct KnitDialog {
    picks: Vec<(u64, String, bool)>,
    tol: f64,
    /// The faces made to meet exactly, and holes with a border up to this length closed.
    heal: bool,
    holes: f64,
}

/// What healing did, in words.
fn told(h: &Healed) -> String {
    let mm = |v: f64| match v < 5e-7 {
        true => "0".to_string(),
        false => crate::expr::show((v * 1e6).round() / 1e6),
    };
    let mut out = tf!("largest gap {} → {} mm", mm(h.gap), mm(h.left));
    for (n, text) in [
        (h.crossed, "{} edges made exact"),
        (h.bent, "{} surfaces bent to meet"),
        (h.slivers, "{} slivers removed"),
        (h.filled, "{} holes closed"),
    ] {
        if n > 0 {
            out += &format!(", {}", tr(text).replacen("{}", &n.to_string(), 1));
        }
    }
    out
}

/// The pieces of a sewing as bodies that follow the surfaces each is made from (all of them
/// where one surface went into several pieces).
fn pieces(
    knit: Vec<Piece>,
    from: &[Source],
    tol: f64,
    heal: Option<f64>,
) -> Vec<(Geometry, usize)> {
    (0..knit.len())
        .map(|k| {
            let own = &knit[k].2;
            let meets = |of: &[usize]| of.iter().any(|i| own.contains(i));
            let alone = (0..knit.len()).all(|j| j == k || !meets(&knit[j].2));
            let (from, piece) = if alone {
                (own.iter().map(|&i| from[i].clone()).collect(), 0)
            } else {
                (from.to_vec(), k)
            };
            let make = Make::Knit { tol, piece, heal };
            (Geometry::Linked { from, make }, knit[k].1)
        })
        .collect()
}

impl NurbixApp {
    /// `--demo heal`, `heal-ui`: the faces of a block with a round boss, each a little out of
    /// place, and one missing: sewn, healed and closed.
    pub(super) fn demo_heal(&mut self, open: bool) {
        use nurbix_brep::{primitives, Part, Xform};
        let boss = primitives::cylinder_part(12.0, 24.0).transformed(&Xform::translation(
            nurbix_nurbs::Vec3::new(30.0, 20.0, 6.0),
        ));
        let block = primitives::box_part(60.0, 40.0, 15.0);
        let union = nurbix_mesh::csg::BoolOp::Union;
        let Ok(whole) = nurbix_brep::boolean(&block, &boss, union) else {
            return;
        };
        for (i, f) in whole.faces.iter().enumerate() {
            let middle = nurbix_brep::naming::face_middle(f);
            // (one side is not there)
            if middle.x > 59.0 {
                continue;
            }
            let way = |k: f64| (i as f64 * k).sin() * 0.03;
            let d = nurbix_nurbs::Vec3::new(way(3.1), way(5.3), way(7.7));
            let part = Part {
                faces: vec![f.clone()],
                ..Default::default()
            };
            let geom = Geometry::Brep(std::sync::Arc::new(
                part.transformed(&Xform::translation(d)),
            ));
            self.add(geom, [0.0; 3]);
        }
        refresh_cache(&self.bodies, &mut self.cache);
        self.open_knit();
        if let Some(d) = &mut self.knit_dialog {
            (d.tol, d.holes) = (0.2, 120.0);
        }
        if !open {
            if let Some(d) = self.knit_dialog.take() {
                self.apply_knit(&d);
            }
        }
        self.fit_view();
    }

    /// The visible bodies that are surfaces (some edge on one face only).
    fn surface_bodies(&self) -> Vec<u64> {
        self.bodies
            .iter()
            .filter(|b| b.visible)
            .filter(|b| {
                self.cache
                    .get(b.id)
                    .and_then(|c| c.part.as_ref())
                    .is_some_and(|p| is_open(p))
            })
            .map(|b| b.id)
            .collect()
    }

    /// Opens Modify ▸ Knit surfaces… with every surface body shown taken.
    pub(super) fn open_knit(&mut self) {
        refresh_cache(&self.bodies, &mut self.cache);
        let mut ids = self.surface_bodies();
        // (a body picked may be closed and still have gaps in it)
        for id in self.picked_bodies() {
            let part = self.cache.get(id).and_then(|c| c.part.as_ref());
            if !ids.contains(&id) && part.is_some_and(|p| !p.is_wire()) {
                ids.push(id);
            }
        }
        if ids.is_empty() {
            self.status = tr("Knit: no surface bodies are shown").into();
            return;
        }
        // a ten-thousandth of their size, as files are sewn
        let mut lo = nurbix_nurbs::Vec3::new(f64::MAX, f64::MAX, f64::MAX);
        let mut hi = lo * -1.0;
        for id in &ids {
            if let (Some(b), Some(c)) = (
                self.bodies.iter().find(|b| b.id == *id),
                self.cache.get(*id),
            ) {
                let wx = b.world_xform();
                for p in [c.bounds.0, c.bounds.1] {
                    let q = wx.point(p);
                    lo = nurbix_nurbs::Vec3::new(lo.x.min(q.x), lo.y.min(q.y), lo.z.min(q.z));
                    hi = nurbix_nurbs::Vec3::new(hi.x.max(q.x), hi.y.max(q.y), hi.z.max(q.z));
                }
            }
        }
        let tol = ((hi - lo).length() * 1e-4).max(1e-6);
        let picks = ids
            .iter()
            .filter_map(|id| self.bodies.iter().find(|b| b.id == *id))
            .map(|b| (b.id, b.name.clone(), true))
            .collect();
        self.knit_dialog = Some(KnitDialog {
            picks,
            tol,
            heal: true,
            holes: 0.0,
        });
    }

    pub(super) fn knit_ui(&mut self, ctx: &egui::Context) {
        let Some(mut d) = self.knit_dialog.take() else {
            return;
        };
        let mut open = true;
        let mut apply = false;
        let mut cancel = false;
        crate::ui::task_window(tr("Knit and heal"))
            .open(&mut open)
            .show(ctx, |ui| {
                ui.label(tr("Surface bodies to sew together:"));
                egui::ScrollArea::vertical()
                    .max_height(200.0)
                    .show(ui, |ui| {
                        for (_, name, take) in &mut d.picks {
                            ui.checkbox(take, name.as_str());
                        }
                    });
                ui.horizontal_wrapped(|ui| {
                    ui.label(tr("Tolerance"));
                    let speed = d.tol * 0.05;
                    ui.add(
                        egui::DragValue::new(&mut d.tol)
                            .speed(speed)
                            .range(1e-9..=10.0)
                            .max_decimals(7),
                    )
                    .on_hover_text(tr("edges whose ends and middles lie this close become one"));
                });
                ui.checkbox(&mut d.heal, tr("Close the gaps between the faces (heal)"))
                    .on_hover_text(tr("edges are made the curve the two surfaces cross in, and surfaces that run on into each other are bent to meet"));
                if d.heal {
                    ui.horizontal_wrapped(|ui| {
                        ui.label(tr("Close holes up to"));
                        ui.add(crate::units::len(&mut d.holes).speed(0.5).range(0.0..=1e6))
                            .on_hover_text(tr("the length of the border of the largest hole to close (0: none)"));
                    });
                }
                ui.weak(tr(
                    "Each connected piece becomes one body: a solid when it closes a volume.",
                ));
                let any = d.picks.iter().any(|p| p.2);
                ui.horizontal_wrapped(|ui| {
                    if ui.add_enabled(any, egui::Button::new(tr("Knit"))).clicked() {
                        apply = true;
                    }
                    if ui.button(tr("Cancel")).clicked() {
                        cancel = true;
                    }
                });
            });
        if apply {
            let d = d.clone();
            self.when_built(move |app| app.apply_knit(&d));
            return;
        }
        if open && !cancel {
            self.knit_dialog = Some(d);
        }
    }

    /// Sews the bodies taken into new bodies, hiding them, as one undo step.
    pub(super) fn apply_knit(&mut self, d: &KnitDialog) {
        refresh_cache(&self.bodies, &mut self.cache);
        let taken: Vec<u64> = d.picks.iter().filter(|p| p.2).map(|p| p.0).collect();
        let from: Vec<Source> = taken
            .iter()
            .filter_map(|id| self.bodies.iter().find(|b| b.id == *id))
            .map(|b| Source::new(b, nurbix_brep::Xform::IDENTITY))
            .collect();
        if from.is_empty() {
            return;
        }
        let (tol, heal) = (d.tol, d.heal.then_some(d.holes));
        let reads = taken.clone();
        self.run_task(tr("Knit").into(), &reads, move || {
            let made = from
                .iter()
                .map(Source::part)
                .collect::<Result<Vec<_>, _>>()
                .map(|parts| {
                    let (knit, said) = knit_of(&parts, tol, heal);
                    (pieces(knit, &from, tol, heal), said)
                });
            Box::new(move |app| match made {
                Ok((made, said)) => {
                    app.knit_take(&taken, made);
                    if let Some(said) = said {
                        app.status += &format!(" · {}", told(&said));
                    }
                }
                Err(e) => app.status = format!("{}: {}", tr("Knit"), tr(&e)),
            })
        });
    }

    /// Adds the pieces (each with how many free edges it has left).
    fn knit_take(&mut self, taken: &[u64], pieces: Vec<(Geometry, usize)>) {
        let before = self.bodies.clone();
        let (mut solids, mut open, mut free) = (0, 0, 0);
        let mut last = None;
        for (geom, left) in pieces {
            let id = self.add(geom, [0.0; 3]);
            if let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) {
                b.name = if left == 0 {
                    solids += 1;
                    tf!("Knit solid {}", id)
                } else {
                    open += 1;
                    free += left;
                    tf!("Knit surface {}", id)
                };
            }
            last = Some(id);
        }
        for b in self.bodies.iter_mut().filter(|b| taken.contains(&b.id)) {
            b.visible = false;
        }
        self.selected = last;
        self.push_undo(before);
        self.upload_pending = true;
        self.status =
            match (solids, open) {
                (s, 0) => tf!("Knit: {} closed solid(s)", s),
                (s, o) => {
                    tf!("Knit: {} closed solid(s), {} open piece(s) with {} free edge(s) (a larger \
                 tolerance may close them)", s, o, free)
                }
            };
    }
}
