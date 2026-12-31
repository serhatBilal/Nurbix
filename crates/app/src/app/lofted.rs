//! Create ▸ Sheet metal ▸ Sheet between outlines…: a sheet from one outline to another (sketches,
//! curves, flat faces), as a body that follows them (see `nurbix_brep::loft_sheet`). What comes
//! out is drawn while its values change.

use super::NurbixApp;
use crate::derived::{Make, Source};
use crate::i18n::{tf, tr, tr_said};
use crate::model::{is_open, refresh_cache, FaceRef, Geometry};
use eframe::egui::{self, Rect};
use nurbix_brep::loft_sheet::LoftedSheet;
use nurbix_brep::{Part, Surface};
use nurbix_nurbs::Vec3;

/// An outline: a body of curves or a flat sheet, or a flat face of a body.
#[derive(Clone, Debug, PartialEq)]
struct End {
    /// The body; none once it is gone (the sheet holds what it last was).
    body: Option<u64>,
    /// Where the body is gone: the source the sheet has.
    kept: Option<Source>,
    face: Option<FaceRef>,
    name: String,
}

type Ends = [Option<End>; 2];

pub(super) struct LoftedDialog {
    ends: Ends,
    how: LoftedSheet,
    edit: Option<u64>,
    tried: Option<(Ends, LoftedSheet)>,
    /// The lines of what came out, in the world, or why nothing did.
    lines: Result<Vec<Vec<Vec3>>, String>,
}

/// Whether a body as it is can be an outline: curves alone, or one flat face alone.
fn is_outline(p: &Part) -> bool {
    let flat = |p: &Part| matches!(p.faces[..], [ref f] if matches!(f.surface, Surface::Plane(_)));
    p.is_wire() || flat(p) && is_open(p)
}

impl NurbixApp {
    /// The bodies that can be outlines, those shown first.
    pub(super) fn outlines(&self, edit: Option<u64>) -> Vec<(u64, String)> {
        let of = |b: &&crate::model::Body| {
            let part = self.cache.get(b.id).and_then(|c| c.part.as_ref());
            Some(b.id) != edit && part.is_some_and(|p| is_outline(p))
        };
        let mut all: Vec<&crate::model::Body> = self.bodies.iter().filter(of).collect();
        all.sort_by_key(|b| !b.visible || b.used);
        all.iter().map(|b| (b.id, b.name.clone())).collect()
    }

    /// The flat face picked, as an outline of the sheet `edit`.
    fn picked_outline(&self, edit: Option<u64>) -> Option<End> {
        let (id, face) = self.selected_face?;
        let pick = self.loft_pick(id, face, &self.loft_space(edit))?;
        (Some(id) != edit).then_some(End {
            body: pick.body,
            kept: None,
            face: Some(pick.face),
            name: tf!("{}, a face", pick.name),
        })
    }

    /// Opens the window: on the face picked and the outlines shown.
    pub(super) fn open_lofted(&mut self) {
        refresh_cache(&self.bodies, &mut self.cache);
        let mut ends: Vec<End> = self.picked_outline(None).into_iter().collect();
        let mut all = self.outlines(None);
        all.sort_by_key(|(id, _)| Some(*id) != self.selected);
        for (id, name) in all {
            if ends.len() < 2 && !ends.iter().any(|e| e.body == Some(id)) {
                ends.push(End {
                    body: Some(id),
                    kept: None,
                    face: None,
                    name,
                });
            }
        }
        let mut ends = ends.into_iter();
        self.lofted = Some(LoftedDialog {
            ends: [ends.next(), ends.next()],
            how: LoftedSheet::default(),
            edit: None,
            tried: None,
            lines: Ok(Vec::new()),
        });
    }

    /// Opens it again on the sheet `id`.
    pub(super) fn open_lofted_of(&mut self, id: u64) {
        let Some(b) = self.bodies.iter().find(|b| b.id == id) else {
            return;
        };
        let Geometry::Linked {
            from,
            make: Make::LoftedSheet { ends, how },
        } = &b.geom
        else {
            return;
        };
        let end = |(k, face): &(usize, Option<FaceRef>)| {
            let s = from.get(*k)?;
            let of = (s.body).and_then(|id| self.bodies.iter().find(|b| b.id == id));
            let name = of.map_or(tr("(deleted body)").to_string(), |b| b.name.clone());
            Some(End {
                body: of.map(|b| b.id),
                kept: of.is_none().then(|| s.clone()),
                face: *face,
                name: match face {
                    Some(_) => tf!("{}, a face", name),
                    None => name,
                },
            })
        };
        self.lofted = Some(LoftedDialog {
            ends: ends.each_ref().map(end),
            how: how.clone(),
            edit: Some(id),
            tried: None,
            lines: Ok(Vec::new()),
        });
    }

    /// What the window asks for, as the geometry of a body.
    fn lofted_geom(&self, d: &LoftedDialog) -> Result<(Vec<Source>, Make), String> {
        let to = self.loft_space(d.edit);
        let mut from: Vec<Source> = Vec::new();
        let mut end = |e: &Option<End>| -> Result<(usize, Option<FaceRef>), String> {
            let none = || "choose two outlines".to_string();
            let e = e.as_ref().ok_or_else(none)?;
            let k = self.loft_source(&mut from, e.body, &e.kept, d.edit, to)?;
            Ok((k.ok_or_else(none)?, e.face))
        };
        let ends = [end(&d.ends[0])?, end(&d.ends[1])?];
        let how = d.how.clone();
        Ok((from, Make::LoftedSheet { ends, how }))
    }

    pub(super) fn lofted_ui(&mut self, ctx: &egui::Context) {
        let Some(mut d) = self.lofted.take() else {
            return;
        };
        let now = (d.ends.clone(), d.how.clone());
        if d.tried.as_ref() != Some(&now) {
            let world = self.loft_space(d.edit).inverse();
            d.lines = (self.lofted_geom(&d))
                .and_then(|(from, make)| make.part(&from))
                .map(|p| super::bends::lines_of(&p, &world));
            d.tried = Some(now);
        }
        let (mut open, mut apply, mut cancel) = (true, false, false);
        let (all, picked) = (self.outlines(d.edit), self.picked_outline(d.edit));
        crate::ui::task_window(tr("Sheet between outlines"))
            .open(&mut open)
            .show(ctx, |ui| {
                egui::Grid::new("lofted").num_columns(2).show(ui, |ui| {
                    for (k, name) in ["First outline", "Second outline"].into_iter().enumerate() {
                        ui.label(tr(name));
                        let end = &mut d.ends[k];
                        let now = end.as_ref().map_or(tr("none"), |e| e.name.as_str());
                        egui::ComboBox::from_id_salt(("lofted-end", k))
                            .selected_text(now.to_string())
                            .show_ui(ui, |ui| {
                                for (id, name) in &all {
                                    let one = End {
                                        body: Some(*id),
                                        kept: None,
                                        face: None,
                                        name: name.clone(),
                                    };
                                    ui.selectable_value(end, Some(one), name);
                                }
                                if let Some(p) = &picked {
                                    ui.selectable_value(end, Some(p.clone()), &p.name);
                                }
                            });
                        ui.end_row();
                    }
                    lofted_rows(ui, &mut d.how);
                });
                ui.weak(tr("The outlines lie in parallel planes and are of lines and arcs: sketches left as curves or as a flat face (in the sketch: Operation), or a flat face picked with F2. Where both run the same way straight lines join them, so that the sheet can be laid flat without being stretched."));
                if let Err(why) = &d.lines {
                    ui.colored_label(ui.visuals().error_fg_color, tr_said(why));
                }
                ui.horizontal_wrapped(|ui| {
                    let made = ui.add_enabled(d.lines.is_ok(), egui::Button::new(tr("Apply")));
                    apply = made.clicked();
                    cancel = ui.button(tr("Cancel")).clicked();
                });
            });
        if apply {
            self.when_built(move |app| app.apply_lofted(d));
        } else if open && !cancel {
            self.lofted = Some(d);
        }
    }

    /// Makes the sheet, or puts it in the place of the one changed.
    pub(super) fn apply_lofted(&mut self, d: LoftedDialog) {
        match self.lofted_geom(&d) {
            Ok((from, make)) => {
                let sheets: Vec<u64> = (d.ends.iter().flatten())
                    .filter(|e| e.face.is_none())
                    .filter_map(|e| e.body)
                    .collect();
                let name = tr(make.label());
                self.take_made(Geometry::Linked { from, make }, d.edit, &sheets);
                // (curves alone have done their work as well)
                for b in self.bodies.iter_mut().filter(|b| sheets.contains(&b.id)) {
                    b.visible = false;
                }
                if let (None, Some(id)) = (d.edit, self.selected) {
                    self.rename(id, format!("{name} {id}"));
                }
                self.status = name.into();
            }
            Err(e) => {
                self.status = tr_said(&e);
                self.lofted = Some(d);
            }
        }
    }

    pub(super) fn draw_lofted(&self, ui: &egui::Ui, rect: Rect) {
        if let Some(LoftedDialog { lines: Ok(l), .. }) = &self.lofted {
            self.draw_over(ui, rect, l);
        }
    }

    /// For the pictures: the sheet inside of its outlines.
    pub(super) fn show_lofted(&mut self, how: LoftedSheet) {
        if let Some(d) = &mut self.lofted {
            d.how = how;
        }
    }
}

/// The rows of a sheet between outlines; whether one was changed.
pub(super) fn lofted_rows(ui: &mut egui::Ui, how: &mut LoftedSheet) -> bool {
    use super::bends::len_row;
    let before = how.clone();
    len_row(ui, "Thickness", &mut how.thickness, 1e-3);
    ui.label(tr("The sheet lies"));
    ui.vertical(|ui| {
        ui.radio_value(&mut how.outside, true, tr("outside of the outlines"));
        ui.radio_value(&mut how.outside, false, tr("inside of them"));
    });
    ui.end_row();
    len_row(ui, "Bend radius", &mut how.radius, 1e-3);
    len_row(ui, "Slit width", &mut how.gap, 1e-3);
    ui.label(tr("Slit placed by hand"));
    let mut by_hand = how.slit.is_some();
    let hint = tr("Closed outlines leave a sheet that is cut open along a line: in the middle of the longest straight stretch of the first, or anywhere round it");
    if ui.checkbox(&mut by_hand, "").on_hover_text(hint).changed() {
        how.slit = by_hand.then_some(0.0);
    }
    ui.end_row();
    if let Some(s) = &mut how.slit {
        ui.label(tr("Slit at (% of the way round)"));
        let mut share = *s * 100.0;
        let v = egui::DragValue::new(&mut share)
            .speed(0.2)
            .range(0.0..=100.0);
        if ui.add(v).changed() {
            *s = share / 100.0;
        }
        ui.end_row();
    }
    *how != before
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::build;

    /// A sheet between a square and a round follows them and is laid flat.
    #[test]
    fn a_sheet_between_outlines_follows_them() {
        use crate::derived::tests_support::outline;
        let how = LoftedSheet::default();
        let made = |r: f64| {
            let from = vec![outline(1, 40.0, 0.0, false), outline(2, r, 60.0, true)];
            let ends = [(0, None), (1, None)];
            let make = Make::LoftedSheet {
                ends,
                how: how.clone(),
            };
            let geom = Geometry::Linked { from, make };
            (build(&geom), geom)
        };
        let ((a, geom), (b, _)) = (made(20.0), made(30.0));
        assert!(a.error.is_none() && b.error.is_none(), "{:?}", a.error);
        assert!(b.volume > 1.02 * a.volume);
        let part = a.part.unwrap();
        let face = nurbix_brep::unfold::main_face(&part).unwrap();
        let rule = nurbix_brep::bend_rule::BendRule::K(0.44);
        let flat = nurbix_brep::unfold::unfold(&part, face, &rule).unwrap();
        assert!(flat.bends.len() >= 4);
        // saved with its outlines and read again
        let saved = crate::doc::save_string(&[crate::holding::body(3, geom)]);
        let read = crate::doc::load_string(&saved, 1).unwrap();
        let again = build(&read[0].geom);
        assert!((again.volume - a.volume).abs() < 1e-9 * a.volume);
    }
}
