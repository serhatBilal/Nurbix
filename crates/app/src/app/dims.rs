//! Dimensions placed by hand on a drawing: picking on the sheet what they hold to, placing
//! their value, and what is set on them in the Drawing window.

use super::drawing::{draws, paint, Placement, Preview, ACCENT};
use crate::holding::Piece;
use crate::i18n::{tf, tr};
use crate::model::{Body, BuiltCache};
use eframe::egui;
use nurbix_mesh::drawing::placed::{self, Held, Look, Placed, Target, Way};
use nurbix_mesh::drawing::{Annotations, Drawing, Setup, Sheet, View};
use std::collections::HashMap;

type P2 = [f64; 2];

/// Names a piece of a body so that it is found again.
pub(super) type Key<'a> = dyn Fn(u64, Piece) -> Option<Target> + 'a;

/// Something on a view a dimension can hold to.
#[derive(Clone)]
pub(super) struct Hold {
    body: u64,
    pub piece: Piece,
    pub held: Held,
    /// Where the view draws it (in the view's coordinates).
    lines: Vec<Vec<P2>>,
}

/// What there is to hold to on each view of the sheet, and what of it was made.
#[derive(Default)]
pub(super) struct Near {
    made_of: String,
    views: HashMap<String, Vec<Hold>>,
}

impl Near {
    /// What there is on the view `name`.
    pub fn of(&self, name: &str) -> &[Hold] {
        self.views.get(name).map_or(&[], |n| n)
    }
}

/// The dimension being placed: the view it is on, what was picked, and once there are two
/// things which of what lies there they are.
#[derive(Default)]
pub(super) struct Tool {
    view: String,
    first: Vec<Hold>,
    pair: Option<[Hold; 2]>,
}

/// The sheet on the screen.
pub(super) struct Paper<'a> {
    pub painter: &'a egui::Painter,
    pub resp: &'a egui::Response,
    /// Points a sheet millimetre.
    pub k: f32,
    pub to: &'a dyn Fn(P2) -> egui::Pos2,
    pub from: &'a dyn Fn(egui::Pos2) -> P2,
}

/// The view `name` as it lies on the sheet: its lower left corner and its scale.
pub(super) fn lies<'a>(
    views: &'a [View],
    sheet: &Sheet,
    name: &str,
) -> Option<(&'a View, P2, f64)> {
    let v = views.iter().find(|v| v.name == name)?;
    let f = sheet.frames.iter().find(|f| f.name == name)?;
    let (w, h) = (v.max[0] - v.min[0], v.max[1] - v.min[1]);
    let s = if w >= h {
        (f.max[0] - f.min[0]) / w
    } else {
        (f.max[1] - f.min[1]) / h
    };
    (s.is_finite() && s > 0.0).then_some((v, f.min, s))
}

/// The distance of `p` from the polyline `l`.
fn off(l: &[P2], p: P2) -> f64 {
    let to = |a: P2, b: P2| {
        let d = [b[0] - a[0], b[1] - a[1]];
        let w = [p[0] - a[0], p[1] - a[1]];
        let t = (w[0] * d[0] + w[1] * d[1]) / (d[0] * d[0] + d[1] * d[1]).max(1e-300);
        let t = t.clamp(0.0, 1.0);
        (w[0] - t * d[0]).hypot(w[1] - t * d[1])
    };
    match l {
        [] => f64::MAX,
        [a] => to(*a, *a),
        _ => l
            .windows(2)
            .map(|w| to(w[0], w[1]))
            .fold(f64::MAX, f64::min),
    }
}

/// What lies within `tol` of `p` (in the coordinates of the view `v`), the likeliest first: an
/// end of an edge close by, then faces, then edges.
fn under(v: &View, near: &[Hold], p: P2, tol: f64) -> Vec<Hold> {
    let mut hits: Vec<(f64, &Hold)> = near
        .iter()
        .filter_map(|h| {
            let d = h.lines.iter().map(|l| off(l, p)).fold(f64::MAX, f64::min);
            let rank = match h.piece {
                Piece::End(..) if d <= 0.6 * tol => d - tol,
                Piece::End(..) => return None,
                Piece::Face(_) => d,
                Piece::Edge(_) => d + 0.3 * tol,
            };
            (d <= tol).then_some((rank, h))
        })
        .collect();
    hits.sort_by(|a, b| a.0.total_cmp(&b.0));
    // looking at a corner, things drawn on one another are of different sizes: the nearest of
    // them, and of each kind that alone
    let corner = placed::at_a_corner(v);
    if corner {
        let key = |(rank, h): &(f64, &Hold)| {
            let step = (rank / (0.1 * tol)).round();
            (step, placed::depth(v, &h.held, p))
        };
        hits.sort_by(|a, b| {
            let (a, b) = (key(a), key(b));
            a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1))
        });
    }
    let most = if corner { 1 } else { 3 };
    let mut out: Vec<Hold> = Vec::new();
    for (_, h) in hits {
        // (of each kind a few: what lies behind one another measures the same)
        let kind = std::mem::discriminant(&h.piece);
        let same = |o: &&Hold| std::mem::discriminant(&o.piece) == kind;
        if out.iter().filter(same).count() < most {
            out.push(h.clone());
        }
    }
    out
}

/// The first two of what was picked that something can be measured between.
fn pair(v: &View, a: &[Hold], b: &[Hold]) -> Option<[Hold; 2]> {
    let mut order: Vec<(usize, usize)> = (0..a.len())
        .flat_map(|i| (0..b.len()).map(move |j| (i, j)))
        .collect();
    order.sort_by_key(|(i, j)| i + j);
    order.into_iter().find_map(|(i, j)| {
        let (a, b) = (&a[i], &b[j]);
        if (a.body, a.piece) == (b.body, b.piece) {
            return None;
        }
        let held = [a.held.clone(), b.held.clone()];
        Way::ALL
            .iter()
            .any(|w| placed::measure(v, &held, *w).is_ok())
            .then(|| [a.clone(), b.clone()])
    })
}

/// A dimension of `held` on the view `v` with its value taken to `p` (sheet millimetres from
/// the view's corner).
fn reaching(v: &View, s: f64, held: &[Held], p: P2) -> Option<Placed> {
    let meant = placed::way_towards(v, s, held, p);
    [meant, Way::Level, Way::Upright, Way::Along]
        .into_iter()
        .find_map(|way| {
            let m = placed::measure(v, held, way).ok()?;
            Some(Placed {
                view: v.name.clone(),
                way,
                place: placed::place_at(v, s, &m, p),
                ..Placed::default()
            })
        })
}

/// Where the `which`-th dimension stands with its value taken to `p` on the sheet.
pub(super) fn moved(
    views: &Option<(Vec<View>, Annotations)>,
    sheet: &Sheet,
    held: &[Placement],
    which: usize,
    p: P2,
) -> Option<[f64; 3]> {
    let (_, d, held) = held.iter().find(|h| h.0 == which)?;
    let (v, o, s) = lies(&views.as_ref()?.0, sheet, &d.view)?;
    let m = placed::measure(v, held, d.way).ok()?;
    Some(placed::place_at(v, s, &m, [p[0] - o[0], p[1] - o[1]]))
}

impl Preview {
    /// Pick the `k`-th dimension placed by hand.
    pub(super) fn pick_placed(&mut self, view: &str, k: usize) {
        self.picked = Some((view.into(), format!("P{k}#0")));
    }

    /// Find what there is to hold to on the views shown, while a dimension is being placed.
    pub(super) fn near_up_to_date(
        &mut self,
        bodies: &[Body],
        cache: &BuiltCache,
        drawing: &Drawing,
    ) {
        let picking = self.tool.is_some() || self.cutter.is_some();
        if !picking || self.near.made_of == self.made_of {
            return;
        }
        self.near = Near {
            made_of: self.made_of.clone(),
            views: HashMap::new(),
        };
        self.tool = self.tool.take().map(|_| Tool::default());
        let (Some((views, _)), Some(setup)) = (&self.views, drawing.sheets.get(self.at)) else {
            return;
        };
        let mut all: Vec<(u64, Piece, Held)> = Vec::new();
        for b in bodies.iter().filter(|b| draws(setup, b)) {
            let Some(part) = cache.get(b.id).and_then(|c| c.part.as_ref()) else {
                continue;
            };
            let (edges, x) = (part.edges(), b.world_xform());
            let pieces = (0..part.faces.len())
                .map(Piece::Face)
                .chain((0..edges.len()).map(Piece::Edge))
                .chain((0..edges.len()).flat_map(|i| [Piece::End(i, false), Piece::End(i, true)]));
            all.extend(
                pieces.filter_map(|p| Some((b.id, p, crate::holding::held(part, &edges, &x, p)?))),
            );
        }
        for v in views {
            let shown = all.iter().filter_map(|(body, piece, held)| {
                let lines = placed::outline(v, held);
                (!lines.is_empty()).then(|| Hold {
                    body: *body,
                    piece: *piece,
                    held: held.clone(),
                    lines,
                })
            });
            self.near.views.insert(v.name.clone(), shown.collect());
        }
    }

    /// The tool that places a dimension: a click picks what it holds to, a second click another
    /// thing or, away from the lines, the place of its value.
    pub(super) fn place(&mut self, ui: &egui::Ui, on: &Paper, setup: &mut Setup, key: &Key) {
        let Some(tool) = &mut self.tool else { return };
        if ui.input(|i| i.key_pressed(egui::Key::Escape)) {
            // first what was picked is let go, then the tool
            if tool.first.is_empty() {
                self.tool = None;
            } else {
                *tool = Tool::default();
            }
            return;
        }
        let Some((views, _)) = &self.views else {
            return;
        };
        let Some(p) = on.resp.hover_pos().map(on.from) else {
            return;
        };
        ui.ctx().set_cursor_icon(egui::CursorIcon::Crosshair);
        // six points on the screen, at least a millimetre on the paper
        let tol = (6.0 / on.k as f64).max(1.0);
        let name = if tool.first.is_empty() {
            let over = |f: &&nurbix_mesh::drawing::ViewBox| {
                (0..2).all(|i| p[i] >= f.min[i] - tol && p[i] <= f.max[i] + tol)
            };
            self.sheet.frames.iter().find(over).map(|f| f.name.clone())
        } else {
            Some(tool.view.clone())
        };
        let Some((v, o, s)) = name.and_then(|n| lies(views, &self.sheet, &n)) else {
            return;
        };
        let local = [p[0] - o[0], p[1] - o[1]];
        let hits = if tool.pair.is_some() {
            Vec::new()
        } else {
            let q = [local[0] / s + v.min[0], local[1] / s + v.min[1]];
            under(v, self.near.of(&v.name), q, tol / s)
        };
        let mark = |h: &Hold| {
            for l in &h.lines {
                let at =
                    |p: &P2| (on.to)([(p[0] - v.min[0]) * s + o[0], (p[1] - v.min[1]) * s + o[1]]);
                if let [one] = l[..] {
                    on.painter.circle_filled(at(&one), 4.0, ACCENT);
                } else {
                    let line = l.iter().map(at).collect();
                    on.painter
                        .add(egui::Shape::line(line, egui::Stroke::new(2.5, ACCENT)));
                }
            }
        };
        let clicked = on.resp.clicked();
        // two picked already, or one and another under the pointer, or one alone
        let two = tool.pair.clone().or_else(|| {
            (!tool.first.is_empty())
                .then(|| pair(v, &tool.first, &hits))
                .flatten()
        });
        let chosen: Vec<Hold> = match &two {
            Some(two) => two.to_vec(),
            None => tool
                .first
                .iter()
                .find(|h| reaching(v, s, std::slice::from_ref(&h.held), local).is_some())
                .or(tool.first.first())
                .cloned()
                .into_iter()
                .collect(),
        };
        if chosen.is_empty() {
            if let Some(h) = hits.first() {
                mark(h);
                if clicked {
                    tool.view = v.name.clone();
                    tool.first = hits;
                }
            }
            return;
        }
        chosen.iter().for_each(mark);
        let picking = tool.pair.is_none() && two.is_some();
        if picking {
            if clicked {
                tool.pair = two;
            }
            return;
        }
        let held: Vec<Held> = chosen.iter().map(|h| h.held.clone()).collect();
        let Some(mut d) = reaching(v, s, &held, local) else {
            return;
        };
        let mut ghost = Sheet::default();
        if placed::draw(&mut ghost, v, s, &d, &held, 0).is_ok() {
            let to = |p: P2| (on.to)([p[0] + o[0], p[1] + o[1]]);
            paint(on.painter, &ghost, on.k, &to, ACCENT, None);
        }
        if clicked {
            let of: Option<Vec<Target>> = chosen.iter().map(|h| key(h.body, h.piece)).collect();
            if let Some(of) = of {
                d.of = of;
                self.picked = Some((d.view.clone(), format!("P{}#0", setup.placed.len())));
                setup.placed.push(d);
            }
            *tool = Tool::default();
        }
    }
}

/// Which of the sheet's dimensions placed by hand is picked.
fn picked(p: &Preview) -> Option<usize> {
    let key = &p.picked.as_ref()?.1;
    key.strip_prefix('P')?.split('#').next()?.parse().ok()
}

/// Take the picked dimension off the sheet, if it was placed by hand.
pub(super) fn remove_picked(setup: &mut Setup, p: &mut Preview) -> bool {
    match picked(p).filter(|k| *k < setup.placed.len()) {
        Some(k) => {
            setup.placed.remove(k);
            p.picked = None;
            true
        }
        None => false,
    }
}

/// The Drawing window's part on dimensions placed by hand.
pub(super) fn dims_ui(ui: &mut egui::Ui, setup: &mut Setup, p: &mut Preview) {
    ui.horizontal_wrapped(|ui| {
        let on = p.tool.is_none();
        if ui
            .add(egui::Button::new(tr("Add dimension")).selected(!on))
            .on_hover_text(tr(
                "Click an edge, a face seen from the side, a circle or a corner on the sheet, then another or the place of the value. The dimension follows the model. On the isometric view it gives true lengths.",
            ))
            .clicked()
        {
            p.tool = on.then(Tool::default);
            p.cutter = None;
            p.near = Near::default();
        }
        let mut auto = !setup.bare;
        ui.checkbox(&mut auto, tr("automatic dimensions"))
            .on_hover_text(tr(
                "The dimensions, callouts and tolerances the program puts on the sheet by itself",
            ));
        setup.bare = !auto;
    });
    if let Some(tool) = &p.tool {
        ui.weak(if tool.first.is_empty() {
            tr("Click what to measure (Esc ends)")
        } else if tool.pair.is_none() {
            tr("Click a second thing, or where the value goes")
        } else {
            tr("Click where the value goes")
        });
    }
    // those that show nothing, and why
    let mut gone = None;
    let views = p.views.as_ref().map_or(&[][..], |v| &v.0);
    if !views.is_empty() {
        for (k, d) in setup.placed.iter().enumerate() {
            let why = match p.held.iter().find(|h| h.0 == k) {
                None => tr("what it measured is gone").to_string(),
                Some((_, _, held)) => match views.iter().find(|v| v.name == d.view) {
                    None => tr("its view shows nothing").to_string(),
                    Some(v) => match placed::measure(v, held, d.way) {
                        Ok(_) => continue,
                        Err(e) => crate::i18n::tr_said(e),
                    },
                },
            };
            ui.horizontal_wrapped(|ui| {
                ui.colored_label(
                    ui.visuals().warn_fg_color,
                    tf!(
                        "Dimension {} ({}): {}",
                        k + 1,
                        super::sheets::said(&d.view),
                        why
                    ),
                );
                if ui.small_button(tr("Remove")).clicked() {
                    gone = Some(k);
                }
            });
        }
    }
    if let Some((k, d)) = picked(p).and_then(|k| Some((k, setup.placed.get_mut(k)?))) {
        let m = p.held.iter().find(|h| h.0 == k).and_then(|(_, _, held)| {
            let v = views.iter().find(|v| v.name == d.view)?;
            Some((v, held, placed::measure(v, held, d.way).ok()?))
        });
        if one_ui(ui, d, m.as_ref().map(|(v, h, m)| (*v, &h[..], m))) {
            gone = Some(k);
        }
    }
    if let Some(k) = gone {
        setup.placed.remove(k);
        p.picked = None;
    }
}

/// What is set on one dimension; whether it is to be taken off.
fn one_ui(
    ui: &mut egui::Ui,
    d: &mut Placed,
    m: Option<(&View, &[Held], &placed::Measured)>,
) -> bool {
    use placed::Measured;
    let mut remove = false;
    ui.group(|ui| {
        ui.horizontal_wrapped(|ui| {
            ui.strong(tr("Dimension"));
            if ui.button(tr("Remove")).clicked() {
                remove = true;
            }
        });
        // the ways it can be taken in this view
        if let Some((v, held, _)) = m {
            let ways: Vec<(Way, f64)> = Way::ALL
                .into_iter()
                .filter_map(|w| match placed::measure(v, held, w).ok()? {
                    Measured::Distance {
                        value,
                        diameter: false,
                        ..
                    } => Some((w, value)),
                    _ => None,
                })
                .collect();
            let differ = ways.iter().any(|w| (w.1 - ways[0].1).abs() > 1e-9);
            // (the same length can stand in two planes of the model there)
            let turns = !differ && ways.len() == 2 && placed::at_a_corner(v);
            if differ || turns {
                ui.horizontal_wrapped(|ui| {
                    for (k, (w, _)) in ways.into_iter().enumerate() {
                        let said = match w {
                            _ if turns && k == 0 => tr("in one plane"),
                            _ if turns => tr("in the other"),
                            Way::Level => tr("horizontal"),
                            Way::Upright => tr("vertical"),
                            Way::Along => tr("aligned"),
                        };
                        ui.radio_value(&mut d.way, w, said);
                    }
                });
            }
        }
        let round = m.and_then(|(_, _, m)| match m {
            Measured::Round { arc, .. } => {
                Some(arc.is_some_and(|a| a.1 <= std::f64::consts::PI + 1e-6))
            }
            Measured::Distance { diameter: true, .. } => Some(false),
            _ => None,
        });
        if let Some(small) = round {
            let mut radius = d.radius.unwrap_or(small);
            ui.horizontal_wrapped(|ui| {
                ui.radio_value(&mut radius, false, tr("diameter"));
                ui.radio_value(&mut radius, true, tr("radius"));
            });
            d.radius = (radius != small).then_some(radius);
        }
        ui.horizontal_wrapped(|ui| {
            for (look, said) in [
                (Look::Plain, tr("plain")),
                (Look::Basic, tr("exact (boxed)")),
                (Look::Reference, tr("for reference")),
            ] {
                ui.radio_value(&mut d.look, look, said);
            }
        });
        ui.horizontal_wrapped(|ui| {
            ui.label(tr("Before"));
            ui.add(
                egui::TextEdit::singleline(&mut d.before)
                    .desired_width(50.0)
                    .hint_text("4× "),
            );
            ui.label(tr("After"));
            ui.add(
                egui::TextEdit::singleline(&mut d.after)
                    .desired_width(70.0)
                    .hint_text(" H7"),
            );
        });
        limits_ui(ui, &mut d.limits);
    });
    remove
}

/// An upper and a lower deviation, or none.
pub(super) fn limits_ui(ui: &mut egui::Ui, limits: &mut Option<[f64; 2]>) {
    ui.horizontal_wrapped(|ui| {
        let mut on = limits.is_some();
        ui.checkbox(&mut on, tr("Tolerance"));
        if on {
            let [up, low] = limits.get_or_insert([0.1, -0.1]);
            for (v, which) in [(up, tr("upper")), (low, tr("lower"))] {
                ui.weak(which);
                ui.add(
                    egui::DragValue::new(v)
                        .speed(0.005)
                        .range(-100.0..=100.0)
                        .max_decimals(3),
                );
            }
        } else {
            *limits = None;
        }
    });
}

#[cfg(test)]
mod tests {
    use super::super::drawing::{drawing_views_of, held_of, sheet_of};
    use super::*;
    use crate::model::{refresh_cache, Geometry};
    use nurbix_mesh::drawing::to_svg;

    #[test]
    fn a_dimension_is_picked_placed_and_follows_its_body() {
        let slab = |x: f64| Geometry::Box {
            sx: x,
            sy: 30.0,
            sz: 20.0,
        };
        let mut bodies = vec![crate::holding::body(1, slab(40.0))];
        let mut cache = BuiltCache::default();
        refresh_cache(&bodies, &mut cache);
        let mut drawing = Drawing::default();
        drawing.sheets[0].bare = true;
        let shown = drawing_views_of(&bodies, &cache, &drawing, 0);
        let mut p = Preview::default();
        (p.made_of, p.views) = ("1".into(), shown);
        p.tool = Some(Tool::default());
        p.near_up_to_date(&bodies, &cache, &drawing);
        let v = &p.views.as_ref().unwrap().0[0];
        assert_eq!(v.name, "Front");
        let near = &p.near.views["Front"];
        // the two ends of the slab from the side are its faces, a corner its corner
        let (left, right) = (
            under(v, near, [0.1, 10.0], 0.5),
            under(v, near, [39.9, 10.0], 0.5),
        );
        assert!(matches!(left[0].piece, Piece::Face(_)));
        assert!(matches!(
            under(v, near, [0.1, 0.1], 0.5)[0].piece,
            Piece::End(..)
        ));
        assert!(under(v, near, [20.0, 10.0], 0.5).is_empty());
        let two = pair(v, &left, &right).unwrap();
        let held: Vec<Held> = two.iter().map(|h| h.held.clone()).collect();
        let mut d = reaching(v, 1.0, &held, [20.0, -15.0]).unwrap();
        assert_eq!(d.place, [0.0, -15.0, 0.0]);
        let part = cache.get(1).unwrap().part.clone().unwrap();
        d.of = two
            .iter()
            .map(|h| crate::holding::target(1, &part, h.piece).unwrap())
            .collect();
        drawing.sheets[0].placed.push(d);
        let says = |bodies: &[Body], cache: &BuiltCache, drawing: &Drawing| {
            let (views, ann) = drawing_views_of(bodies, cache, drawing, 0).unwrap();
            let held = held_of(bodies, cache, &drawing.sheets[0]);
            let sheet = sheet_of(&views, &ann, drawing, 0, "t", &held, &[]);
            to_svg(&sheet)
        };
        let svg = says(&bodies, &cache, &drawing);
        assert!(svg.contains(">40<") && !svg.contains(">30<"), "{svg}");
        bodies[0].geom = slab(55.5);
        bodies[0].rev += 1;
        refresh_cache(&bodies, &mut cache);
        assert!(says(&bodies, &cache, &drawing).contains(">55.5<"));
        // taken off with the picked one only
        p.picked = Some(("Front".into(), "H40#0".into()));
        assert!(!remove_picked(&mut drawing.sheets[0], &mut p));
        p.picked = Some(("Front".into(), "P0#0".into()));
        assert!(remove_picked(&mut drawing.sheets[0], &mut p));
        assert!(drawing.sheets[0].placed.is_empty() && p.picked.is_none());
    }

    #[test]
    fn the_isometric_view_is_dimensioned_in_true_lengths() {
        // a cube, whose far corner is drawn on its near one
        let cube = Geometry::Box {
            sx: 30.0,
            sy: 30.0,
            sz: 30.0,
        };
        let bodies = vec![crate::holding::body(1, cube)];
        let mut cache = BuiltCache::default();
        refresh_cache(&bodies, &mut cache);
        let mut drawing = Drawing::default();
        drawing.sheets[0].bare = true;
        let mut p = Preview::default();
        (p.made_of, p.views) = ("1".into(), drawing_views_of(&bodies, &cache, &drawing, 0));
        p.tool = Some(Tool::default());
        p.near_up_to_date(&bodies, &cache, &drawing);
        let views = &p.views.as_ref().unwrap().0;
        let v = views.iter().find(|v| v.name == "Isometric").unwrap();
        let near = &p.near.views["Isometric"];
        // every edge, those behind dashed
        let mut all = std::collections::HashSet::new();
        for h in near.iter().filter(|h| matches!(h.piece, Piece::Edge(_))) {
            let [a, b] = h.lines[0][..] else { panic!() };
            let mid = [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])];
            let hits = under(v, near, mid, 1.0);
            assert_eq!(hits.len(), 1);
            let Piece::Edge(i) = hits[0].piece else {
                panic!()
            };
            all.insert(i);
            // its length is 30, though it is drawn shorter
            let held = [hits[0].held.clone()];
            let d = reaching(v, 1.0, &held, [mid[0] - v.min[0], -10.0]).unwrap();
            let mut sh = Sheet::default();
            placed::draw(&mut sh, v, 1.0, &d, &held, 0).unwrap();
            assert_eq!(sh.texts[0].text, "30");
            assert!((a[0] - b[0]).hypot(a[1] - b[1]) < 25.0);
        }
        assert_eq!(all.len(), 12);
        // the corner in the middle is the near one, and no face is picked
        let mid = [0.5 * (v.min[0] + v.max[0]), 0.5 * (v.min[1] + v.max[1])];
        let hit = &under(v, near, mid, 1.0)[0];
        let Held::Point(q) = hit.held else { panic!() };
        let ends = near.iter().filter_map(|h| match h.held {
            Held::Point(p) => Some(p.dot(v.dir)),
            _ => None,
        });
        assert!(q.dot(v.dir) < ends.fold(f64::MAX, f64::min) + 1e-9);
        assert!(near.iter().all(|h| !matches!(h.piece, Piece::Face(_))));
    }

    #[test]
    fn clicks_on_the_sheet_place_a_dimension_and_a_drag_moves_it() {
        use egui::{pos2, Event, Modifiers, PointerButton, Pos2, RawInput, Rect};
        let bodies = vec![crate::holding::body(
            1,
            Geometry::Box {
                sx: 40.0,
                sy: 30.0,
                sz: 20.0,
            },
        )];
        let mut cache = BuiltCache::default();
        refresh_cache(&bodies, &mut cache);
        let mut drawing = Drawing::default();
        drawing.sheets[0].bare = true;
        let mut p = Preview::default();
        (p.made_of, p.views) = ("1".into(), drawing_views_of(&bodies, &cache, &drawing, 0));
        let ctx = egui::Context::default();
        let area = Rect::from_min_size(Pos2::ZERO, egui::vec2(1200.0, 900.0));
        let part = cache.get(1).unwrap().part.clone().unwrap();
        let mut time = 0.0;
        // one frame of the window with the pointer's events
        let mut frame = |p: &mut Preview, drawing: &mut Drawing, events: Vec<Event>| {
            // (quick enough for a click, too slow for a double one)
            time += 0.35;
            p.near_up_to_date(&bodies, &cache, drawing);
            let (views, ann) = p.views.clone().unwrap();
            p.held = held_of(&bodies, &cache, &drawing.sheets[0]);
            p.sheet = sheet_of(&views, &ann, drawing, 0, "t", &p.held, &p.given);
            let input = RawInput {
                screen_rect: Some(area),
                time: Some(time),
                events,
                ..Default::default()
            };
            let key = |id: u64, piece: Piece| crate::holding::target(id, &part, piece);
            let mut out = ctx.run_ui(input, |ui| {
                egui::CentralPanel::default()
                    .frame(egui::Frame::NONE)
                    .show(ui, |ui| p.show(ui, &mut drawing.sheets[0], &key));
            });
            out.textures_delta.clear();
        };
        let press = |at: Pos2, pressed: bool| Event::PointerButton {
            pos: at,
            button: PointerButton::Primary,
            pressed,
            modifiers: Modifiers::NONE,
        };
        frame(&mut p, &mut drawing, Vec::new());
        // a place of the front view (its own mm) on the screen
        let (w, h) = (p.sheet.width as f32, p.sheet.height as f32);
        let k = (1196.0 / w).min(896.0 / h);
        let front = p.sheet.frames.iter().find(|f| f.name == "Front").unwrap();
        let (o, s) = (front.min, (front.max[0] - front.min[0]) / 40.0);
        let on = |x: f64, y: f64| {
            let (x, y) = ((o[0] + x * s) as f32, (o[1] + y * s) as f32);
            pos2(600.0 + (x - 0.5 * w) * k, 450.0 - (y - 0.5 * h) * k)
        };
        let click = |frame: &mut dyn FnMut(&mut Preview, &mut Drawing, Vec<Event>),
                     p: &mut Preview,
                     d: &mut Drawing,
                     at: Pos2| {
            frame(p, d, vec![Event::PointerMoved(at)]);
            frame(p, d, vec![press(at, true)]);
            frame(p, d, vec![press(at, false)]);
        };
        // left side, right side, over the view
        p.tool = Some(Tool::default());
        p.near = Near::default();
        for (x, y) in [(0.0, 10.0), (40.0, 10.0), (20.0, 32.0)] {
            assert!(drawing.sheets[0].placed.is_empty());
            click(&mut frame, &mut p, &mut drawing, on(x, y));
        }
        let placed = &drawing.sheets[0].placed;
        assert_eq!((placed.len(), placed[0].of.len()), (1, 2));
        assert_eq!(placed[0].view, "Front");
        assert!((placed[0].place[1] - 12.0 * s).abs() < 0.5, "{placed:?}");
        // the bottom edge alone: its length, under the view
        for (x, y) in [(20.0, 0.0), (20.0, -9.0)] {
            click(&mut frame, &mut p, &mut drawing, on(x, y));
        }
        let placed = &drawing.sheets[0].placed;
        assert_eq!((placed.len(), placed[1].of.len()), (2, 1));
        assert!((placed[1].place[1] + 9.0 * s).abs() < 0.5, "{placed:?}");
        // the tool off, the first one dragged farther out
        p.tool = None;
        let (from, to) = (on(20.0, 32.5), on(20.0, 38.0));
        frame(&mut p, &mut drawing, vec![Event::PointerMoved(from)]);
        frame(&mut p, &mut drawing, vec![press(from, true)]);
        for t in [0.3, 0.7, 1.0] {
            let at = from + (to - from) * t;
            frame(&mut p, &mut drawing, vec![Event::PointerMoved(at)]);
        }
        frame(&mut p, &mut drawing, vec![press(to, false)]);
        let placed = &drawing.sheets[0].placed;
        assert!((placed[0].place[1] - 18.0 * s).abs() < 1.0, "{placed:?}");
        assert_eq!(picked(&p), Some(0));
    }
}
