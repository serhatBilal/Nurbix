//! The model behind a sketch: the edges of the bodies as they are seen along the sketch's
//! normal, faint, those that lie in its plane a little stronger. What is drawn near a corner or
//! an edge in the plane is caught by it.

use super::marks::Level;
use super::*;
use nurbix_brep::{Edge, Frame, Part, Xform};
use nurbix_nurbs::Vec3;
use std::collections::HashMap;
use std::sync::Arc;

/// How near (in pixels) a corner and an edge catch what is drawn.
const CORNER: f64 = 10.0;
const EDGE: f64 = 8.0;

/// The edges of the model, in the sketch's coordinates.
#[derive(Default)]
pub struct Behind {
    /// What is seen of each: a chain of points, and whether it lies in the plane.
    pub lines: Vec<(Vec<[f64; 2]>, bool)>,
    /// The edges that lie in the plane (at z = 0).
    pub rims: Vec<Edge>,
}

impl Behind {
    /// Adds the edges of `part`, which lies in the coordinates of the sketch's plane `frame`
    /// (`scale` of its units to one of the sketch), as far as `room` points go; whether all
    /// went in.
    pub fn add(&mut self, part: &Part, frame: &Frame, scale: f64, room: usize) -> bool {
        let to = Xform::from_frames(frame, &Frame::world()).then(&Xform {
            s: 1.0 / scale,
            ..Xform::IDENTITY
        });
        // (a seam is no edge to see)
        let mut uses: HashMap<*const Edge, Vec<usize>> = HashMap::new();
        for (i, f) in part.faces.iter().enumerate() {
            for ce in f.loops.iter().flat_map(|l| &l.coedges) {
                uses.entry(Arc::as_ptr(&ce.edge)).or_default().push(i);
            }
        }
        let size = (part.bounds()).map_or(1.0, |(lo, hi)| (hi - lo).length().max(1e-9));
        let mut count: usize = self.lines.iter().map(|(l, _)| l.len()).sum();
        for e in part.edges() {
            let seam = uses
                .get(&Arc::as_ptr(&e))
                .is_some_and(|u| matches!(u[..], [a, b] if a == b));
            if seam || e.is_degenerate() {
                continue;
            }
            let line: Vec<Vec3> = (e.polyline(5e-4 * size).into_iter())
                .map(|p| to.point(p))
                .collect();
            let flat = 1e-6 * size / scale;
            let first = line[0];
            if (line.iter()).all(|p| (p.x - first.x).hypot(p.y - first.y) < flat) {
                continue;
            }
            let on = line.iter().all(|p| p.z.abs() < flat);
            count += line.len();
            if count > room {
                return false;
            }
            if on {
                let (a, b) = (to.point(e.start), to.point(e.end));
                self.rims
                    .push(Edge::new(to.curve(&e.curve), a, b, e.same_sense()));
            }
            self.lines
                .push((line.into_iter().map(|p| [p.x, p.y]).collect(), on));
        }
        true
    }

    /// Adds the outlines of a face laid out flat; `size` is the body's.
    pub fn add_sheet(&mut self, outlines: Vec<Vec<[f64; 2]>>, size: f64) {
        for line in outlines {
            let (a, b) = (line[0], line[line.len() - 1]);
            let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
            let long = dx.hypot(dy);
            let off = |p: &[f64; 2]| ((p[0] - a[0]) * dy - (p[1] - a[1]) * dx).abs() / long;
            // (a straight one catches what is drawn)
            if long > 1e-6 * size && line.iter().all(|p| off(p) < 1e-7 * size) {
                let (o, to) = (Vec3::new(a[0], a[1], 0.0), Vec3::new(b[0], b[1], 0.0));
                let curve = nurbix_brep::Curve::Line {
                    o,
                    dir: (to - o) * (1.0 / long),
                };
                self.rims.push(Edge::new(curve, o, to, true));
            }
            self.lines.push((line, true));
        }
    }

    /// The corner in the plane nearest `w`, within `reach`.
    fn corner(&self, w: [f64; 2], reach: f64) -> Option<[f64; 2]> {
        (self.rims.iter())
            .flat_map(|e| [e.start, e.end])
            .map(|p| ([p.x, p.y], (p.x - w[0]).hypot(p.y - w[1])))
            .filter(|(_, d)| *d <= reach)
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .map(|(p, _)| p)
    }

    /// The point of an edge in the plane nearest `w`, within `reach`.
    fn edge(&self, w: [f64; 2], reach: f64) -> Option<[f64; 2]> {
        let q = Vec3::new(w[0], w[1], 0.0);
        (self.rims.iter())
            .map(|e| {
                let (a, b) = e.range();
                let (lo, hi) = (a.min(b), a.max(b));
                let mut t = e.curve.inverse(q);
                if let Some(turn) = e.curve.period() {
                    t = lo + (t - lo).rem_euclid(turn);
                    // (past its end: the end that is nearer)
                    if t > hi && t - hi > lo + turn - t {
                        t = lo;
                    }
                }
                e.curve.point(t.clamp(lo, hi))
            })
            .map(|p| ([p.x, p.y], (p.x - w[0]).hypot(p.y - w[1])))
            .filter(|(_, d)| *d <= reach)
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .map(|(p, _)| p)
    }

    /// Where the line from `from` through `w`, level or upright, meets an edge near `w`.
    fn along(&self, from: [f64; 2], w: [f64; 2], reach: f64) -> Option<[f64; 2]> {
        let mut p = self.edge(w, reach)?;
        // (from the foot on the edge to where the line crosses it: a few steps to and fro)
        for _ in 0..30 {
            let on = match (w[1] - from[1]).abs() < 1e-12 {
                true => [p[0], from[1]],
                false => [from[0], p[1]],
            };
            let next = self.edge(on, 2.0 * reach)?;
            let moved = (next[0] - p[0]).hypot(next[1] - p[1]);
            p = next;
            if moved < 1e-12 {
                break;
            }
        }
        let off = match (w[1] - from[1]).abs() < 1e-12 {
            true => (p[1] - from[1]).abs(),
            false => (p[0] - from[0]).abs(),
        };
        (off < 1e-9 && (p[0] - w[0]).hypot(p[1] - w[1]) <= 2.0 * reach).then_some(p)
    }

    fn bounds(&self) -> Option<[[f64; 2]; 2]> {
        let mut out: Option<[[f64; 2]; 2]> = None;
        // (what lies in the plane is what is drawn on; all of it where nothing does)
        let near = self.lines.iter().any(|(_, on)| *on);
        let seen = self.lines.iter().filter(|(_, on)| *on || !near);
        for p in seen.flat_map(|(l, _)| l) {
            let [lo, hi] = out.get_or_insert([*p, *p]);
            for k in 0..2 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        }
        out
    }
}

impl SketchSession {
    /// The model behind the sketch is `behind`: an empty sketch opens on it, one opened again
    /// on both, unless its own drawing would be lost in it.
    pub fn put_behind(&mut self, behind: Behind) {
        self.behind = behind;
        let wide = |[lo, hi]: [[f64; 2]; 2]| (hi[0] - lo[0]).max(hi[1] - lo[1]);
        if self.data.sk.num_points() == 0 {
            self.fit();
        } else if let (Some(own), Some(around)) = (self.extent(), self.behind_extent()) {
            let both = [
                [own[0][0].min(around[0][0]), own[0][1].min(around[0][1])],
                [own[1][0].max(around[1][0]), own[1][1].max(around[1][1])],
            ];
            if wide(both) <= 6.0 * wide(own) {
                self.fit_to(both);
            }
        }
    }

    /// What an empty sketch is fitted to.
    pub(super) fn behind_extent(&self) -> Option<[[f64; 2]; 2]> {
        self.behind.bounds().filter(|_| self.behind_shown)
    }

    /// The corner or edge of the model that catches `w`, drawn on from `from`, and whether that
    /// keeps the line level or upright.
    pub(super) fn caught(
        &self,
        w: [f64; 2],
        from: Option<[f64; 2]>,
    ) -> Option<([f64; 2], Option<Level>)> {
        if !self.behind_shown {
            return None;
        }
        if let Some(p) = self.behind.corner(w, CORNER / self.scale) {
            return Some((p, None));
        }
        let reach = EDGE / self.scale;
        if let Some((from, (p, l))) = from.and_then(|a| Some((a, super::marks::level(a, w)?))) {
            return Some((self.behind.along(from, p, reach)?, Some(l)));
        }
        self.behind.edge(w, reach).map(|p| (p, None))
    }

    pub(super) fn draw_behind(&self, painter: &egui::Painter, rect: Rect, ink: Color32) {
        if !self.behind_shown {
            return;
        }
        let page = rect.expand(4.0);
        for (line, on) in &self.behind.lines {
            let points: Vec<Pos2> = line.iter().map(|p| self.to_screen(rect, *p)).collect();
            if !Rect::from_points(&points).intersects(page) {
                continue;
            }
            let (width, strength) = if *on {
                (1.6_f32, 0.75)
            } else {
                (1.0_f32, 0.35)
            };
            let stroke = Stroke::new(width, ink.gamma_multiply(strength));
            painter.add(egui::Shape::line(points, stroke));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use nurbix_brep::primitives::{box_part, cylinder_part};

    fn session(part: &nurbix_brep::Part, z: f64) -> SketchSession {
        let plane = crate::sketch::SketchPlane::Custom {
            origin: [0.0, 0.0, z],
            normal: [0.0, 0.0, 1.0],
            x: [1.0, 0.0, 0.0],
        };
        let mut s = SketchSession::new(SketchData::new(plane), None, SketchOp::Curves);
        let mut behind = Behind::default();
        behind.add(part, &plane.frame(), 1.0, usize::MAX);
        s.put_behind(behind);
        s
    }

    #[test]
    fn a_sketch_opens_on_the_face_behind_it_and_is_caught_by_its_edges() {
        let mut s = session(&box_part(80.0, 50.0, 20.0), 20.0);
        assert_eq!(s.center, [40.0, 25.0]);
        assert_eq!(s.behind.lines.iter().filter(|l| l.1).count(), 4);
        assert_eq!(
            s.behind.lines.len(),
            8,
            "the walls' edges are points from above"
        );
        s.tool = Tool::Line;
        let near = 3.0 / s.scale;
        // a corner, an edge, and nothing out on the face
        assert_eq!(s.aimed([80.0 - near, 50.0 + near]).0, [80.0, 50.0]);
        assert_eq!(s.aimed([80.0 + near, 31.0]).0, [80.0, 31.0]);
        assert_eq!(s.aimed([61.0, 31.0]).0, [61.0, 31.0]);
        // a line drawn level ends on the edge and stays level
        s.draw_click([0.0, 31.0], false);
        let (end, level) = s.aimed([80.0 - near, 31.3]);
        assert_eq!((end, level.is_some()), ([80.0, 31.0], true));
        s.behind_shown = false;
        assert_eq!(s.aimed([80.0 - near, 31.3]).0, [80.0 - near, 31.0]);
    }

    #[test]
    fn a_round_edge_catches_on_the_circle_itself() {
        let mut s = session(&cylinder_part(20.0, 10.0), 10.0);
        s.tool = Tool::Line;
        let on = |p: [f64; 2]| (p[0].hypot(p[1]) - 20.0).abs() < 1e-9;
        for a in [0.3, 1.9, 3.0, 5.5f64] {
            let r = 20.0 - 2.0 / s.scale;
            let p = s.aimed([r * a.cos(), r * a.sin()]).0;
            assert!(on(p) && (p[0] - 20.0 * a.cos()).abs() < 1e-6, "{p:?}");
        }
        // level with a start inside: where the level line meets the circle
        s.draw_click([0.5, 7.0], false);
        let x = (400.0f64 - 49.0).sqrt();
        let (end, level) = s.aimed([x - 2.0 / s.scale, 7.02]);
        assert!(level.is_some() && on(end), "{end:?}");
        assert!(
            (end[1] - 7.0).abs() < 1e-9 && (end[0] - x).abs() < 1e-6,
            "{end:?}"
        );
    }
}
