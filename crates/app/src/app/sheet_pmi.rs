//! What was given to the model's faces (see `crate::callout`) on the drawing: the sheet and the
//! view each stands on, moved by hand, and the Drawing window's part on them.

use super::drawing::{draws, Preview};
use crate::callout::{self, Callout};
use crate::i18n::{tf, tr};
use crate::model::{Body, BuiltCache};
use eframe::egui;
use nurbix_mesh::drawing::{gdt, Drawing, Given, GivenAt, View};

/// One of those given, and the sheet it stands on; none when no view shows it.
#[derive(Clone, Debug)]
pub(crate) struct Standing {
    pub text: String,
    pub sheet: Option<usize>,
    pub given: Given,
}

/// The part the sheet `k` draws, when it draws one alone.
fn only_part<'a>(
    bodies: &'a [Body],
    cache: &BuiltCache,
    drawing: &Drawing,
    k: usize,
) -> Option<&'a Body> {
    let there = |b: &&Body| {
        let built = cache.get(b.id);
        draws(&drawing.sheets[k], b) && built.is_some_and(|c| !c.mesh.triangles.is_empty())
    };
    let mut its = bodies.iter().filter(there);
    let one = its.next()?;
    its.next().is_none().then_some(one)
}

/// What is given to the faces of the parts drawn, each once: on the view chosen by hand, else
/// on the first of all sheets' views it is read best on. (Assembly drawings show none.)
pub(crate) fn standing(bodies: &[Body], cache: &BuiltCache, drawing: &Drawing) -> Vec<Standing> {
    let alone: Vec<Option<&Body>> = (0..drawing.sheets.len())
        .map(|k| {
            let b = only_part(bodies, cache, drawing, k)?;
            (!drawing.sheets[k].without_model && !b.callouts.is_empty()).then_some(b)
        })
        .collect();
    let mut out: Vec<Standing> = Vec::new();
    let mut done: Vec<u64> = Vec::new();
    for b in alone.iter().copied().flatten() {
        if done.contains(&b.id) {
            continue;
        }
        done.push(b.id);
        let Some(built) = cache.get(b.id) else {
            continue;
        };
        let Some(part) = built.part.as_deref() else {
            continue;
        };
        let its: Vec<usize> = (0..alone.len())
            .filter(|k| alone[*k].is_some_and(|o| o.id == b.id))
            .collect();
        for (members, mut g) in callout::for_drawing(built, &b.callouts, &b.world_xform()) {
            let by_hand = its.iter().find_map(|&k| {
                let sheet = &drawing.sheets[k];
                let at = sheet.given.iter().find(|a| a.key == g.key)?;
                sheet.view(&at.view)?;
                Some((k, at.view.clone(), at.place))
            });
            let best = || {
                its.iter()
                    .flat_map(|&k| drawing.sheets[k].views.iter().map(move |v| (k, v)))
                    .filter_map(|(k, v)| {
                        let (dir, up) = v.looks()?;
                        Some((g.suits(dir, up)?, k, v.name()))
                    })
                    // (the first of equal ones)
                    .min_by_key(|(fit, k, _)| (*fit, *k))
                    .map(|(_, k, view)| (k, view, None))
            };
            let at = if g.block.loose {
                its.first().map(|k| (*k, String::new(), None))
            } else {
                by_hand.or_else(best)
            };
            let sheet = at.as_ref().map(|a| a.0);
            if let Some((_, view, place)) = at {
                (g.view, g.place) = (view, place);
            }
            let said: Vec<String> = members
                .iter()
                .map(|m| callout::text(part, &b.callouts[*m]))
                .collect();
            out.push(Standing {
                text: said.join(", "),
                sheet,
                given: g,
            });
        }
    }
    out
}

/// Those of `all` that stand on the sheet `k`.
pub(crate) fn on_sheet(all: &[Standing], k: usize) -> Vec<Given> {
    let here = all.iter().filter(|s| s.sheet == Some(k));
    here.map(|s| s.given.clone()).collect()
}

/// The callouts of all bodies: what is given on a drawing changes with them.
pub(super) fn given_to(bodies: &[Body]) -> Vec<Callout> {
    bodies.iter().flat_map(|b| b.callouts.clone()).collect()
}

/// The one named `key` with where it stands on its view, the view, its corner on the sheet and
/// its scale.
fn lying<'a>(p: &'a Preview, key: &str) -> Option<(Given, &'a View, [f64; 2], f64)> {
    let mut g = p.given.iter().find(|s| s.given.key == key)?.given.clone();
    let at = p
        .sheet
        .items
        .iter()
        .find_map(|i| i.given.as_ref().filter(|i| i.key == key))?;
    g.block.place = at.place;
    if let Some(d) = &mut g.block.size {
        d.place = at.place;
    }
    let (v, o, s) = super::dims::lies(&p.views.as_ref()?.0, &p.sheet, &g.view)?;
    Some((g, v, o, s))
}

/// What of the one named `key` was gripped at `p` on the sheet: from its anchor to there.
pub(super) fn grip(p: &Preview, key: &str, at: [f64; 2]) -> [f64; 2] {
    let grip = lying(p, key).and_then(|(g, v, o, s)| {
        let a = gdt::anchor(v, s, &g.block, &g.held, g.spot)?;
        Some([at[0] - o[0] - a[0], at[1] - o[1] - a[1]])
    });
    grip.unwrap_or([0.0; 2])
}

/// The view and the place of the one named `key` taken to `to` on the sheet.
pub(super) fn taken(p: &Preview, key: &str, grip: [f64; 2], to: [f64; 2]) -> Option<GivenAt> {
    let (g, v, o, s) = lying(p, key)?;
    let to = [to[0] - o[0] - grip[0], to[1] - o[1] - grip[1]];
    Some(GivenAt {
        key: key.into(),
        view: g.view.clone(),
        place: Some(gdt::place_at(v, s, &g.block, &g.held, g.spot, to)),
    })
}

/// `t` with the program's words in the chosen language.
fn said(t: &str) -> String {
    let one = |t: &str| match t.strip_prefix("Datum ") {
        Some(l) => tf!("Datum {}", l),
        None => crate::i18n::tr_lead(t),
    };
    t.split(", ").map(one).collect::<Vec<_>>().join(", ")
}

/// The words of the item `key` of the sheet when it is one of those given.
pub(super) fn named(p: &Preview, key: &str) -> Option<String> {
    let it = p
        .sheet
        .items
        .iter()
        .find(|i| i.key == key)?
        .given
        .as_ref()?;
    let s = p.given.iter().find(|s| s.given.key == it.key)?;
    Some(said(&s.text))
}

/// The Drawing window's part on what is given to the model's faces.
pub(super) fn given_ui(ui: &mut egui::Ui, drawing: &mut Drawing, p: &Preview) {
    let k = p.at;
    let mut on = !drawing.sheets[k].without_model;
    if p.given.is_empty() && on {
        return;
    }
    ui.checkbox(&mut on, tr("callouts of the model")).on_hover_text(tr(
        "The datums, sizes, tolerances and notes given to the faces in the model, in place of the program's own",
    ));
    drawing.sheets[k].without_model = !on;
    let nowhere = p.given.iter().filter(|s| s.sheet.is_none()).count();
    if nowhere > 0 {
        ui.colored_label(
            ui.visuals().warn_fg_color,
            tf!("{} of them can be read on no view", nowhere),
        );
    }
    if p.given.is_empty() {
        return;
    }
    let views: Vec<String> = drawing.sheets[k].views.iter().map(|v| v.name()).collect();
    let views: Vec<&String> = views.iter().filter(|v| *v != "Isometric").collect();
    let mut change: Option<(String, Option<String>)> = None;
    let title = tf!("Callouts of the model: {}", p.given.len());
    egui::CollapsingHeader::new(title)
        .id_salt("given_list")
        .show(ui, |ui| {
            for s in &p.given {
                ui.horizontal(|ui| {
                    let size = egui::vec2(170.0, ui.spacing().interact_size.y);
                    let left = egui::Layout::left_to_right(egui::Align::Center);
                    ui.allocate_ui_with_layout(size, left, |ui| {
                        ui.set_min_width(size.x);
                        ui.add(egui::Label::new(said(&s.text)).truncate())
                    })
                    .inner
                    .on_hover_text(said(&s.text));
                    if s.given.block.loose {
                        ui.weak(tr("on the title block"));
                        return;
                    }
                    let at = match s.sheet {
                        None => tr("no view").to_string(),
                        Some(o) if o != k => super::sheets::title(&drawing.sheets[o], o),
                        Some(_) => super::sheets::said(&s.given.view),
                    };
                    let by_hand = drawing
                        .sheets
                        .iter()
                        .any(|d| d.given.iter().any(|g| g.key == s.given.key));
                    egui::ComboBox::from_id_salt(("given", &s.given.key))
                        .selected_text(at)
                        .width(90.0)
                        .show_ui(ui, |ui| {
                            if ui.selectable_label(!by_hand, tr("automatic")).clicked() {
                                change = Some((s.given.key.clone(), None));
                            }
                            for v in &views {
                                let here = s.sheet == Some(k) && s.given.view == **v;
                                let label = super::sheets::said(v);
                                if ui.selectable_label(here, label).clicked() {
                                    change = Some((s.given.key.clone(), Some(v.to_string())));
                                }
                            }
                        });
                    let drawn = |i: &nurbix_mesh::drawing::Item| {
                        i.given.as_ref().is_some_and(|g| g.key == s.given.key)
                    };
                    if s.sheet == Some(k) && !p.sheet.items.iter().any(drawn) {
                        ui.colored_label(ui.visuals().warn_fg_color, "⚠")
                            .on_hover_text(tr("It cannot be read on that view"));
                    }
                });
            }
        });
    if let Some((key, view)) = change {
        for s in &mut drawing.sheets {
            s.given.retain(|g| g.key != key);
        }
        if let Some(view) = view {
            drawing.sheets[k].given.push(GivenAt {
                key,
                view,
                place: None,
            });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::super::drawing::{drawing_views_of, held_of, sheet_of};
    use super::*;
    use crate::callout::tests::{plate, Bench};
    use crate::callout::{Says, Size};
    use crate::model::refresh_cache;
    use nurbix_mesh::drawing::gdt::{Characteristic, Frame, Material};
    use nurbix_mesh::drawing::{Drawn, Edit, Shown, Side};
    use nurbix_nurbs::Vec3;

    const X: Vec3 = Vec3 {
        x: 1.0,
        y: 0.0,
        z: 0.0,
    };
    const Z: Vec3 = Vec3 {
        x: 0.0,
        y: 0.0,
        z: 1.0,
    };

    /// A plate with datums, a distance and a toleranced pattern of two holes.
    fn toleranced() -> Bench {
        let mut b = Bench::new(plate(60.0));
        let (low, left, right) = (b.flat(Z * -1.0), b.flat(X * -1.0), b.flat(X));
        let holes = b.holes();
        b.give(vec![low], None, Says::Datum("A".into()));
        b.give(vec![left], None, Says::Datum("B".into()));
        b.give(holes.clone(), None, Says::Size(Size::default()));
        let at = Frame {
            what: Characteristic::Position,
            zone: 0.25,
            round: true,
            datums: ["A", "B"].map(|l| (l.into(), Material::Any)).into(),
            ..Frame::default()
        };
        b.give(holes, None, Says::Frame(at));
        let wide = Size {
            limits: Some([0.1, -0.1]),
            ..Size::default()
        };
        b.give(vec![left], Some(right), Says::Size(wide));
        b.give(Vec::new(), None, Says::Note("Deburr all over".into()));
        b
    }

    /// The sheet `k` as the Drawing window has it.
    fn shown(b: &Bench, drawing: &Drawing, k: usize) -> Preview {
        let mut p = Preview::default();
        p.at = k;
        p.views = drawing_views_of(&b.bodies, &b.cache, drawing, k);
        p.held = held_of(&b.bodies, &b.cache, &drawing.sheets[k]);
        p.given = standing(&b.bodies, &b.cache, drawing);
        let (views, ann) = p.views.as_ref().unwrap();
        p.sheet = sheet_of(views, ann, drawing, k, "t", &p.held, &p.given);
        p
    }

    fn texts(p: &Preview) -> Vec<&str> {
        p.sheet.texts.iter().map(|t| t.text.as_str()).collect()
    }

    #[test]
    fn what_is_given_stands_in_for_the_programs_own() {
        let mut b = toleranced();
        let plain = {
            let mut d = Drawing::default();
            d.sheets[0].without_model = true;
            shown(&b, &d, 0)
        };
        // the program's own: three datums, their tolerances and the holes'
        assert!(texts(&plain).contains(&"2× Ø8 THRU") && texts(&plain).contains(&"C"));
        assert!(plain.sheet.items.iter().all(|i| i.given.is_none()));
        let mut drawing = Drawing::default();
        let p = shown(&b, &drawing, 0);
        let t = texts(&p);
        assert!(p.given.iter().all(|s| s.sheet == Some(0)), "{:?}", p.given);
        // the letters in their boxes and in the one frame, no third datum
        let count = |w: &str| t.iter().filter(|x| **x == w).count();
        assert_eq!((count("A"), count("B"), count("C")), (2, 2, 0), "{t:?}");
        assert!(t.contains(&"2× Ø8") && t.contains(&"THRU") && t.contains(&"Deburr all over"));
        assert!(!t.contains(&"2× Ø8 THRU") && !t.contains(&"0.05"), "{t:?}");
        // the length once, as given; the holes from datum B, exact
        assert_eq!(count("60 ±0.1") + count("60"), 1, "{t:?}");
        assert_eq!((count("15"), count("45")), (2, 1), "{t:?}");
        // nothing covers anything of the others
        let boxes: Vec<[f64; 4]> = p
            .sheet
            .items
            .iter()
            .filter_map(|i| Some(i.given.as_ref()?.area))
            .collect();
        assert_eq!(boxes.len(), 4);
        for (i, a) in boxes.iter().enumerate() {
            for o in &boxes[..i] {
                let apart = a[0] >= o[2] || o[0] >= a[2] || a[1] >= o[3] || o[1] >= a[3];
                assert!(apart, "{a:?} {o:?}");
            }
        }
        // the plate longer: the same places, the new value
        let keys =
            |p: &Preview| -> Vec<String> { p.given.iter().map(|s| s.given.key.clone()).collect() };
        let before = keys(&p);
        (b.bodies[0].geom, b.bodies[0].rev) = (plate(80.0), 7);
        refresh_cache(&b.bodies, &mut b.cache);
        let p = shown(&b, &drawing, 0);
        assert_eq!(before, keys(&p));
        assert!(texts(&p).contains(&"80 ±0.1"), "{:?}", texts(&p));
        // a second sheet does not say it all again
        let two = drawing.add_sheet(0);
        drawing.sheets[two].views = vec![Shown::side(Side::Front), Shown::side(Side::Top)];
        assert!(shown(&b, &drawing, 1)
            .sheet
            .items
            .iter()
            .all(|i| i.given.is_none()));
    }

    #[test]
    fn they_are_moved_hidden_and_put_on_other_views_by_hand() {
        let b = toleranced();
        let mut drawing = Drawing::default();
        let p = shown(&b, &drawing, 0);
        let find = |p: &Preview, word: &str| {
            let s = p.given.iter().find(|s| s.text.contains(word)).unwrap();
            s.given.clone()
        };
        let area = |p: &Preview, key: &str| {
            let mut its = p.sheet.items.iter().filter_map(|i| i.given.as_ref());
            its.find(|g| g.key == key).map(|g| g.area)
        };
        // the holes' block gripped and taken 20 mm right and 12 down: just that far
        let holes = find(&p, "Position");
        assert_eq!(holes.view, "Top");
        let was = area(&p, &holes.key).unwrap();
        let from = [was[0] + 3.0, was[1] + 2.0];
        let to = [from[0] + 20.0, from[1] - 12.0];
        let gripped = grip(&p, &holes.key, from);
        let moved = taken(&p, &holes.key, gripped, to).unwrap();
        drawing.sheets[0].given.push(moved);
        let q = shown(&b, &drawing, 0);
        let is = area(&q, &holes.key).unwrap();
        let by = [is[0] - was[0], is[1] - was[1]];
        assert!((by[1] + 12.0).abs() < 0.5, "{was:?} {is:?}");
        assert!(by[0] > 0.0, "{was:?} {is:?}");
        // nothing else went anywhere
        for s in p.given.iter().filter(|s| s.given.key != holes.key) {
            assert_eq!(area(&p, &s.given.key), area(&q, &s.given.key));
        }
        // hidden, and back
        let item = |p: &Preview| {
            let mut its = p.sheet.items.iter();
            its.find(|i| i.given.as_ref().is_some_and(|g| g.key == holes.key))
                .cloned()
                .unwrap()
        };
        assert_eq!(named(&q, &item(&q).key).unwrap(), find_text(&q, &holes.key));
        drawing.sheets[0].edits.push(Edit {
            view: "Top".into(),
            key: item(&q).key,
            hidden: true,
            shift: 0.0,
        });
        let h = shown(&b, &drawing, 0);
        assert!(!texts(&h).contains(&"2× Ø8") && item(&h).lines[0] == item(&h).lines[1]);
        drawing.sheets[0].edits.clear();
        // on the front view, where the holes are seen from the side
        drawing.sheets[0].given[0] = GivenAt {
            key: holes.key.clone(),
            view: "Front".into(),
            place: None,
        };
        let f = shown(&b, &drawing, 0);
        assert_eq!(item(&f).view, "Front");
        assert!(texts(&f).contains(&"2× Ø8"));
        // with the isometric view alone none can be read; one along another direction does
        drawing.sheets[0].given.clear();
        drawing.sheets[0].views = vec![Shown::side(Side::Isometric)];
        let i = shown(&b, &drawing, 0);
        let nowhere = i.given.iter().filter(|s| s.sheet.is_none()).count();
        assert_eq!(nowhere, 4, "{:?}", i.given);
        let down = Drawn::Auxiliary {
            dir: [0.0, 0.0, -1.0],
            up: None,
        };
        drawing.sheets[0].views.push(Shown::new("D", down));
        let i = shown(&b, &drawing, 0);
        assert_eq!(find(&i, "Position").view, "Auxiliary D");
        assert!(texts(&i).contains(&"2× Ø8"));
    }

    fn find_text(p: &Preview, key: &str) -> String {
        let s = p.given.iter().find(|s| s.given.key == key).unwrap();
        s.text.clone()
    }
}
