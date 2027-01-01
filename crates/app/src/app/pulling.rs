//! Dragging a body itself while Move is on: one held by mates goes as those let it, with all
//! that hangs on it, like a mechanism moved by hand; any other goes along the plane of the
//! view. Where wanted it stops at what it runs into.

use super::NurbixApp;
use crate::assembly::Model;
use crate::contact::{Contact, Hit, Skins};
use crate::i18n::{tf, tr};
use crate::linkage::Drag;
use crate::model::{mate_group, pick_hit, Body, BuiltCache};
use eframe::egui::{self, pos2, Pos2, Rect, Stroke, Vec2};
use nurbix_nurbs::Vec3;
use std::collections::HashMap;

/// No more strides than these from one picture to the next: what is left is made up for.
const STRIDES: f64 = 24.0;

enum How {
    Mates(Box<Drag>),
    /// The bodies with where they stood, the point taken, how far they have gone.
    Free(Vec<(u64, [f64; 3])>, Vec3, Vec3),
}

/// A body held by the pointer.
pub(super) struct Pull {
    id: u64,
    how: How,
    /// The bodies as they were, until the drag is an undo step.
    before: Option<Model>,
    contact: Option<Contact>,
    hit: Option<Hit>,
    /// Where the pointer took it, and whether that has led to anything.
    from: Pos2,
    went: bool,
}

/// What dragging keeps between one time and the next.
#[derive(Default)]
pub(super) struct Pulling {
    pub stop: bool,
    pub held: Option<Pull>,
    skins: Skins,
}

/// Shifts the bodies `stood` by `off` as far as `hit` lets them, sliding along what they meet;
/// what was met last.
fn slide(
    bodies: &mut [Body],
    stood: &[(u64, [f64; 3])],
    gone: &mut Vec3,
    off: Vec3,
    stride: f64,
    mut hit: impl FnMut(&[Body]) -> Option<Hit>,
) -> Option<Hit> {
    let place: HashMap<u64, [f64; 3]> = stood.iter().copied().collect();
    let put = |bodies: &mut [Body], by: Vec3| {
        for b in bodies.iter_mut() {
            if let Some(p) = place.get(&b.id) {
                b.pos = [p[0] + by.x, p[1] + by.y, p[2] + by.z];
            }
        }
    };
    let (mut rest, mut met) = (off, None);
    for _ in 0..4 {
        let long = rest.length();
        if long < 1e-9 {
            break;
        }
        let n = (long / stride).ceil().clamp(1.0, STRIDES);
        let way = rest * (stride.min(long / n) / long);
        let (start, mut stopped) = (*gone, None);
        for _ in 0..n as usize {
            put(bodies, *gone + way);
            let Some(h) = hit(bodies) else {
                *gone += way;
                continue;
            };
            // as far as it goes
            let (mut lo, mut hi, mut at) = (0.0, 1.0, h);
            while (hi - lo) * way.length() > 1e-3 {
                let mid = 0.5 * (lo + hi);
                put(bodies, *gone + way * mid);
                match hit(bodies) {
                    Some(h) => (hi, at) = (mid, h),
                    None => lo = mid,
                }
            }
            *gone += way * lo;
            stopped = Some(at);
            break;
        }
        put(bodies, *gone);
        let Some(h) = stopped else { break };
        met = Some(h);
        // on along the face it met
        rest = rest - (*gone - start);
        rest = rest - h.normal * rest.dot(h.normal);
    }
    met
}

impl NurbixApp {
    /// Takes the body under `p`; whether there is one that can be moved.
    pub(super) fn pull_start(&mut self, rect: Rect, p: Pos2) -> bool {
        let (o, dir) = self.view_ray(rect, p);
        let Some((id, at)) = pick_hit(&self.shown_bodies(), &self.cache, o, dir) else {
            return false;
        };
        // (while a component is open the rest stands)
        if let Some(open) = self.bodies.assembly.open {
            let under = self.bodies.assembly.under(open);
            let its = |b: &Body| b.id == id && b.member.is_some_and(|p| under.contains(&p.comp));
            if !self.bodies.iter().any(its) {
                return false;
            }
        }
        let how = match Drag::new(&self.bodies, id, at) {
            Some(d) => How::Mates(Box::new(d)),
            None => {
                let all = mate_group(&self.bodies, id).into_iter();
                let stood = all.map(|i| (self.bodies[i].id, self.bodies[i].pos));
                How::Free(stood.collect(), at, Vec3::ZERO)
            }
        };
        let contact = self.pulling.stop.then(|| {
            let moving: HashMap<u64, usize> = match &how {
                How::Mates(d) => d.moving().collect(),
                How::Free(stood, ..) => stood.iter().map(|s| (s.0, 0)).collect(),
            };
            let skins = std::mem::take(&mut self.pulling.skins);
            Contact::new(&self.bodies, &self.cache, &moving, skins)
        });
        self.pulling.held = Some(Pull {
            id,
            how,
            before: Some(self.bodies.clone()),
            contact,
            hit: None,
            from: p,
            went: false,
        });
        if !self.picked_bodies().contains(&id) {
            self.selected = Some(id);
            self.upload_pending = true;
        }
        true
    }

    /// The body held goes after the pointer at `p`.
    pub(super) fn pull_to(&mut self, rect: Rect, p: Pos2) {
        let Some(mut pull) = self.pulling.held.take() else {
            return;
        };
        let ray = self.view_ray(rect, p);
        let stood: Vec<([f64; 3], [f64; 3])> =
            (self.bodies.iter()).map(|b| (b.pos, b.rot)).collect();
        let cache: &BuiltCache = &self.cache;
        let stride = pull.contact.as_ref().map_or(f64::INFINITY, |c| c.stride);
        let contact = &mut pull.contact;
        let mut hit = |bodies: &[Body]| contact.as_mut().and_then(|c| c.hit(bodies, cache));
        pull.hit = match &mut pull.how {
            How::Mates(d) => {
                let mut last = None;
                d.pull(&mut self.bodies, ray, (stride, STRIDES), |bodies| {
                    let h = hit(bodies);
                    last = h.or(last);
                    h.is_none()
                })
                .then_some(last)
                .flatten()
            }
            How::Free(stood, at, gone) => {
                // (in the plane across the line of sight)
                let (f, ..) = self.camera.basis();
                match super::mover::on_plane(*at + *gone, f, ray) {
                    Some(off) => slide(&mut self.bodies, stood, gone, off, stride, hit),
                    None => None,
                }
            }
        };
        let moved = (self.bodies.iter().zip(&stood)).any(|(b, s)| (b.pos, b.rot) != *s);
        if moved {
            pull.went = true;
            if let Some(before) = pull.before.take() {
                self.push_undo(before);
            }
            self.dirty = true;
            self.upload_pending = true;
        }
        let name = |id: u64| {
            let b = self.bodies.iter().find(|b| b.id == id);
            b.map_or(String::new(), |b| b.name.clone())
        };
        if let Some(h) = pull.hit {
            self.status = tf!("{} touches {}", name(h.of[0]), name(h.of[1]));
        } else if !pull.went && (p - pull.from).length() > 25.0 {
            self.status = tf!("{} is held still by its mates", name(pull.id));
        } else if moved {
            self.status.clear();
        }
        self.pulling.held = Some(pull);
    }

    /// The body is let go.
    pub(super) fn pull_end(&mut self) {
        if let Some(c) = self.pulling.held.take().and_then(|p| p.contact) {
            self.pulling.skins = c.into_skins();
        }
        self.pulling
            .skins
            .retain(|id, _| self.bodies.iter().any(|b| b.id == *id));
    }

    /// The bar over the view, and the edges of what was run into.
    pub(super) fn pull_ui(&mut self, ui: &egui::Ui, rect: Rect) {
        let pal = crate::ui::palette(ui.ctx());
        if let Some(h) = self.pulling.held.as_ref().and_then(|p| p.hit) {
            let painter = ui.painter_at(rect);
            let (w, hgt) = (rect.width() as f64, rect.height() as f64);
            let met = self.bodies.iter().find(|b| b.id == h.of[1]);
            if let Some((b, c)) = met.and_then(|b| Some((b, self.cache.get(b.id)?))) {
                let x = b.world_xform();
                for line in c.edge_polys.iter().take(600) {
                    let at = |v: &Vec3| self.camera.project(x.point(*v), w, hgt);
                    let pts: Vec<Pos2> = (line.iter().filter_map(at))
                        .map(|p| pos2(rect.left() + p[0] as f32, rect.top() + p[1] as f32))
                        .collect();
                    painter.add(egui::Shape::line(pts, Stroke::new(2.5_f32, pal.danger)));
                }
            }
        }
        egui::Area::new(egui::Id::unique("move-bar"))
            .fixed_pos(rect.center_top() + Vec2::new(0.0, 12.0))
            .pivot(egui::Align2::CENTER_TOP)
            .constrain_to(rect)
            .show(ui.ctx(), |ui| {
                let says = match self.picked_bodies().is_empty() {
                    true => tr("Move: click a body (T or Esc leaves)"),
                    false => tr("Drag a body: it goes as its mates let it"),
                };
                egui::Frame::popup(ui.style()).show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.label(egui::RichText::new(says).color(pal.text_dim));
                        ui.separator();
                        ui.checkbox(&mut self.pulling.stop, tr("Stop at contact"))
                            .on_hover_text(tr("what is dragged stops at the bodies it runs into, or slides along them; what stands in each other already does not count"));
                    });
                });
            });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::holding::body;
    use crate::model::{refresh_cache, Geometry};

    #[test]
    fn a_body_pushed_against_another_slides_along_it() {
        let block = |x: f64, y: f64, z: f64| Geometry::Box {
            sx: x,
            sy: y,
            sz: z,
        };
        let mut all = vec![
            body(1, block(10.0, 200.0, 20.0)),
            body(2, block(10.0, 10.0, 10.0)),
        ];
        all[0].pos = [50.0, -100.0, 0.0];
        let mut cache = BuiltCache::default();
        refresh_cache(&all, &mut cache);
        let moving = HashMap::from([(2, 0)]);
        let mut c = Contact::new(&all, &cache, &moving, Skins::new());
        let (stood, mut gone) = (vec![(2, [0.0; 3])], Vec3::ZERO);
        let stride = c.stride;
        let off = Vec3::new(70.0, 30.0, 0.0);
        let met = slide(&mut all, &stood, &mut gone, off, stride, |b| {
            c.hit(b, &cache)
        });
        assert_eq!(met.unwrap().of, [2, 1]);
        // up to the wall (its near side at 50, ten wide), and on along it
        assert!((gone.x - 40.0).abs() < 2e-3 + 1e-3, "{gone:?}");
        assert!((gone.y - 30.0).abs() < 1e-2, "{gone:?}");
        assert!((all[1].pos[0] - gone.x).abs() < 1e-12);
        // nothing in the way: all the way, also over many strides
        let met = slide(
            &mut all,
            &stood,
            &mut gone,
            Vec3::new(-60.0, 0.0, 0.0),
            4.0,
            |b| c.hit(b, &cache),
        );
        assert!(met.is_none() && (gone.x + 20.0).abs() < 1e-2, "{gone:?}");
    }
}
