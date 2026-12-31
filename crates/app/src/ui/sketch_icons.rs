//! The sketcher's icons: what each tool draws, and the constraints' signs. The geometry is in
//! the text's colour, its points and the mark that matters in the accent.

use super::icons::Icon;
use eframe::egui::{self, pos2, Color32, Painter, Pos2, Rect, Stroke};
use std::f32::consts::{PI, TAU};

/// Lines and marks in the unit square of `rect`.
struct Pen<'a> {
    painter: &'a Painter,
    o: Pos2,
    s: f32,
    color: Color32,
    accent: Color32,
    w: f32,
}

impl Pen<'_> {
    fn at(&self, (x, y): (f32, f32)) -> Pos2 {
        pos2(self.o.x + x * self.s, self.o.y + y * self.s)
    }
    fn stroke(&self, pts: &[(f32, f32)], c: Color32, w: f32) {
        let pts = pts.iter().map(|&p| self.at(p)).collect();
        self.painter
            .add(egui::Shape::line(pts, Stroke::new(self.w * w, c)));
    }
    fn line(&self, pts: &[(f32, f32)]) {
        self.stroke(pts, self.color, 1.0);
    }
    /// In the accent colour.
    fn mark(&self, pts: &[(f32, f32)]) {
        self.stroke(pts, self.accent, 1.0);
    }
    fn faint(&self, pts: &[(f32, f32)]) {
        self.stroke(pts, self.color.gamma_multiply(0.55), 0.8);
    }
    /// A sketch point.
    fn dot(&self, p: (f32, f32)) {
        self.painter
            .circle_filled(self.at(p), 0.075 * self.s, self.accent);
    }
    fn circle(&self, p: (f32, f32), r: f32) {
        self.painter
            .circle_stroke(self.at(p), r * self.s, Stroke::new(self.w, self.color));
    }
    fn curve(&self, f: impl Fn(f32) -> (f32, f32)) -> Vec<(f32, f32)> {
        (0..=20).map(|k| f(k as f32 / 20.0)).collect()
    }
    /// The arc about `c`, radii `rx` and `ry`, from `a0` to `a1` (y down).
    fn arc(&self, c: (f32, f32), rx: f32, ry: f32, a0: f32, a1: f32) -> Vec<(f32, f32)> {
        self.curve(|t| {
            let a = a0 + (a1 - a0) * t;
            (c.0 + rx * a.cos(), c.1 + ry * a.sin())
        })
    }
    fn dashes(&self, a: (f32, f32), b: (f32, f32), n: usize) {
        for k in 0..n {
            let t = |j: f32| {
                let t = j / (n as f32 - 0.4);
                (a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t)
            };
            self.line(&[t(k as f32), t(k as f32 + 0.6)]);
        }
    }
}

/// Draws `icon` if it is one of the sketcher's; returns whether it is.
pub(super) fn paint(
    painter: &Painter,
    rect: Rect,
    icon: Icon,
    color: Color32,
    accent: Color32,
) -> bool {
    let s = rect.width().min(rect.height());
    let p = Pen {
        painter,
        o: rect.center() - egui::Vec2::splat(s * 0.5),
        s,
        color,
        accent,
        w: (s / 13.0).clamp(1.1, 2.4),
    };
    match icon {
        Icon::Cursor => {
            p.line(&[
                (0.26, 0.12),
                (0.26, 0.76),
                (0.42, 0.62),
                (0.54, 0.88),
                (0.66, 0.82),
                (0.54, 0.57),
                (0.76, 0.55),
                (0.26, 0.12),
            ]);
        }
        Icon::SkLine => {
            p.line(&[(0.18, 0.80), (0.82, 0.20)]);
            p.dot((0.18, 0.80));
            p.dot((0.82, 0.20));
        }
        Icon::SkRect => {
            p.line(&[
                (0.14, 0.26),
                (0.86, 0.26),
                (0.86, 0.74),
                (0.14, 0.74),
                (0.14, 0.26),
            ]);
            p.dot((0.14, 0.74));
            p.dot((0.86, 0.26));
        }
        Icon::SkCircle => {
            p.circle((0.5, 0.5), 0.36);
            p.dot((0.5, 0.5));
        }
        Icon::SkCircle3 => {
            p.circle((0.5, 0.5), 0.34);
            for a in [-PI * 0.5, PI * 0.17, PI * 0.83] {
                p.dot((0.5 + 0.34 * a.cos(), 0.5 + 0.34 * a.sin()));
            }
        }
        Icon::SkArc => {
            let a = p.arc((0.24, 0.78), 0.56, 0.56, -PI * 0.5, 0.0);
            p.line(&a);
            p.dot((0.24, 0.78));
            p.dot((0.24, 0.22));
            p.dot((0.80, 0.78));
        }
        Icon::SkArc3 => {
            let a = p.arc((0.5, 0.66), 0.38, 0.38, -PI, 0.0);
            p.line(&a);
            p.dot((0.12, 0.66));
            p.dot((0.5, 0.28));
            p.dot((0.88, 0.66));
        }
        Icon::SkTangentArc => {
            p.line(&[(0.10, 0.80), (0.46, 0.80)]);
            let a = p.arc((0.46, 0.46), 0.34, 0.34, PI * 0.5, -PI * 0.35);
            p.mark(&a);
            p.dot((0.46, 0.80));
        }
        Icon::SkPolygon => {
            let a: Vec<_> = (0..=6)
                .map(|k| {
                    let a = k as f32 * TAU / 6.0;
                    (0.5 + 0.38 * a.cos(), 0.5 + 0.38 * a.sin())
                })
                .collect();
            p.line(&a);
            p.dot((0.5, 0.5));
        }
        Icon::SkSlot => {
            let mut a = p.arc((0.32, 0.5), 0.20, 0.20, PI * 0.5, PI * 1.5);
            a.extend(p.arc((0.68, 0.5), 0.20, 0.20, -PI * 0.5, PI * 0.5));
            a.push(a[0]);
            p.line(&a);
            p.dot((0.32, 0.5));
            p.dot((0.68, 0.5));
        }
        Icon::SkSpline => {
            let c = p.curve(|t| (0.12 + 0.76 * t, 0.5 - 0.30 * (t * TAU).sin()));
            p.line(&c);
            p.dot((0.12, 0.5));
            p.dot((0.5, 0.5));
            p.dot((0.88, 0.5));
        }
        Icon::SkEllipse => {
            let a = p.arc((0.5, 0.5), 0.40, 0.25, 0.0, TAU);
            p.line(&a);
            p.dot((0.5, 0.5));
            p.dot((0.90, 0.5));
        }
        Icon::SkText => {
            p.line(&[(0.22, 0.32), (0.22, 0.20), (0.78, 0.20), (0.78, 0.32)]);
            p.line(&[(0.5, 0.20), (0.5, 0.80)]);
            p.line(&[(0.38, 0.80), (0.62, 0.80)]);
        }
        Icon::SkTrim => {
            // scissors
            p.line(&[(0.34, 0.66), (0.74, 0.12)]);
            p.line(&[(0.66, 0.66), (0.26, 0.12)]);
            for x in [0.28, 0.72] {
                painter.circle_stroke(p.at((x, 0.76)), 0.12 * s, Stroke::new(p.w, accent));
            }
        }
        Icon::SkExtend => {
            p.line(&[(0.84, 0.14), (0.84, 0.86)]);
            p.line(&[(0.10, 0.5), (0.40, 0.5)]);
            p.mark(&[(0.44, 0.5), (0.76, 0.5)]);
            p.mark(&[(0.64, 0.38), (0.76, 0.5), (0.64, 0.62)]);
        }
        Icon::SkBreak => {
            p.line(&[(0.10, 0.74), (0.42, 0.55)]);
            p.line(&[(0.58, 0.45), (0.90, 0.26)]);
            p.mark(&[(0.40, 0.32), (0.60, 0.68)]);
        }
        Icon::SkOffset => {
            p.line(&[(0.14, 0.88), (0.14, 0.14), (0.88, 0.14)]);
            p.mark(&[(0.38, 0.88), (0.38, 0.38), (0.88, 0.38)]);
        }
        Icon::SkCloseGaps => {
            p.line(&[(0.10, 0.70), (0.42, 0.70)]);
            p.line(&[(0.58, 0.70), (0.90, 0.70)]);
            p.dot((0.42, 0.70));
            p.dot((0.58, 0.70));
            p.mark(&[(0.22, 0.36), (0.40, 0.36)]);
            p.mark(&[(0.32, 0.28), (0.40, 0.36), (0.32, 0.44)]);
            p.mark(&[(0.78, 0.36), (0.60, 0.36)]);
            p.mark(&[(0.68, 0.28), (0.60, 0.36), (0.68, 0.44)]);
        }
        Icon::SkTangentCircle => {
            p.line(&[(0.08, 0.86), (0.92, 0.86)]);
            p.line(&[(0.10, 0.90), (0.52, 0.08)]);
            p.line(&[(0.90, 0.90), (0.48, 0.08)]);
            painter.circle_stroke(p.at((0.5, 0.62)), 0.23 * s, Stroke::new(p.w, accent));
        }
        Icon::SkPicture => {
            p.line(&[
                (0.10, 0.18),
                (0.90, 0.18),
                (0.90, 0.82),
                (0.10, 0.82),
                (0.10, 0.18),
            ]);
            p.dot((0.68, 0.38));
            p.mark(&[
                (0.18, 0.74),
                (0.40, 0.44),
                (0.56, 0.64),
                (0.66, 0.54),
                (0.82, 0.74),
            ]);
        }
        Icon::SkProject => {
            p.line(&[(0.12, 0.20), (0.62, 0.10), (0.88, 0.24)]);
            p.faint(&[(0.12, 0.24), (0.12, 0.70)]);
            p.faint(&[(0.62, 0.14), (0.62, 0.62)]);
            p.faint(&[(0.88, 0.28), (0.88, 0.74)]);
            p.mark(&[(0.12, 0.76), (0.62, 0.66), (0.88, 0.80)]);
        }
        Icon::SkConstruction => {
            p.dashes((0.14, 0.86), (0.86, 0.14), 4);
        }
        Icon::SkHorizontal => {
            p.line(&[(0.14, 0.62), (0.86, 0.62)]);
            p.dot((0.14, 0.62));
            p.dot((0.86, 0.62));
            p.mark(&[(0.40, 0.18), (0.40, 0.44)]);
            p.mark(&[(0.60, 0.18), (0.60, 0.44)]);
            p.mark(&[(0.40, 0.31), (0.60, 0.31)]);
        }
        Icon::SkVertical => {
            p.line(&[(0.36, 0.14), (0.36, 0.86)]);
            p.dot((0.36, 0.14));
            p.dot((0.36, 0.86));
            p.mark(&[(0.56, 0.38), (0.68, 0.64), (0.80, 0.38)]);
        }
        Icon::SkCoincident => {
            p.line(&[(0.10, 0.24), (0.5, 0.56), (0.90, 0.24)]);
            painter.circle_filled(p.at((0.5, 0.56)), 0.12 * s, accent);
        }
        Icon::SkFixed => {
            // a padlock
            p.line(&[
                (0.24, 0.46),
                (0.76, 0.46),
                (0.76, 0.86),
                (0.24, 0.86),
                (0.24, 0.46),
            ]);
            let mut a = p.arc((0.5, 0.32), 0.17, 0.17, -PI, 0.0);
            a.insert(0, (0.33, 0.46));
            a.push((0.67, 0.46));
            p.line(&a);
            p.dot((0.5, 0.66));
        }
        Icon::SkParallel => {
            p.line(&[(0.16, 0.72), (0.56, 0.16)]);
            p.mark(&[(0.44, 0.84), (0.84, 0.28)]);
        }
        Icon::SkPerpendicular => {
            p.line(&[(0.14, 0.82), (0.86, 0.82)]);
            p.mark(&[(0.5, 0.82), (0.5, 0.16)]);
            p.faint(&[(0.5, 0.64), (0.68, 0.64), (0.68, 0.82)]);
        }
        Icon::SkEqual => {
            p.line(&[(0.20, 0.38), (0.80, 0.38)]);
            p.line(&[(0.20, 0.62), (0.80, 0.62)]);
        }
        Icon::SkTangent => {
            p.circle((0.56, 0.60), 0.27);
            p.mark(&[(0.08, 0.33), (0.92, 0.33)]);
            p.dot((0.56, 0.33));
        }
        Icon::SkSmooth => {
            let c = p.curve(|t| (0.12 + 0.38 * t, 0.78 - 0.36 * t * t));
            p.line(&c);
            let c = p.curve(|t| (0.5 + 0.38 * t, 0.42 - 0.72 * t * 0.5 + 0.10 * t * t));
            p.mark(&c);
            p.dot((0.5, 0.42));
        }
        Icon::SkFreeEnd => {
            let c = p.curve(|t| (0.12 + 0.5 * t, 0.78 - 0.46 * t * t));
            p.line(&c);
            painter.circle_stroke(p.at((0.70, 0.24)), 0.10 * s, Stroke::new(p.w, accent));
        }
        Icon::SkOnLine => {
            p.line(&[(0.10, 0.74), (0.90, 0.26)]);
            painter.circle_filled(p.at((0.5, 0.5)), 0.12 * s, accent);
        }
        Icon::SkMidpoint => {
            p.line(&[(0.10, 0.68), (0.90, 0.68)]);
            p.line(&[(0.10, 0.56), (0.10, 0.80)]);
            p.line(&[(0.90, 0.56), (0.90, 0.80)]);
            p.mark(&[(0.5, 0.58), (0.38, 0.34), (0.62, 0.34), (0.5, 0.58)]);
        }
        Icon::SkConcentric => {
            p.circle((0.5, 0.5), 0.38);
            painter.circle_stroke(p.at((0.5, 0.5)), 0.20 * s, Stroke::new(p.w, accent));
            painter.circle_filled(p.at((0.5, 0.5)), 0.05 * s, accent);
        }
        Icon::SkCollinear => {
            p.line(&[(0.08, 0.76), (0.40, 0.56)]);
            p.mark(&[(0.60, 0.44), (0.92, 0.24)]);
            p.faint(&[(0.44, 0.54), (0.56, 0.46)]);
        }
        Icon::SkDimension => {
            p.line(&[(0.12, 0.24), (0.12, 0.80)]);
            p.line(&[(0.88, 0.24), (0.88, 0.80)]);
            p.mark(&[(0.14, 0.42), (0.86, 0.42)]);
            p.mark(&[(0.28, 0.32), (0.14, 0.42), (0.28, 0.52)]);
            p.mark(&[(0.72, 0.32), (0.86, 0.42), (0.72, 0.52)]);
        }
        Icon::SkArcLength => {
            let a = p.arc((0.5, 0.92), 0.36, 0.36, -PI * 0.92, -PI * 0.08);
            p.line(&a);
            let a = p.arc((0.5, 0.92), 0.58, 0.62, -PI * 0.86, -PI * 0.14);
            p.mark(&a);
            p.dot(a[0]);
            p.dot(a[a.len() - 1]);
        }
        Icon::SkCombs => {
            let c = p.arc((0.5, 0.98), 0.44, 0.44, -PI * 0.92, -PI * 0.08);
            p.line(&c);
            for k in 0..7 {
                let a = -PI * (0.92 - 0.14 * k as f32);
                let h = 0.16 + 0.12 * (k as f32 * PI / 6.0).sin();
                let r = |r: f32| (0.5 + r * a.cos(), 0.98 + r * a.sin());
                p.stroke(&[r(0.44), r(0.44 + h)], accent, 0.7);
            }
        }
        Icon::Check => p.stroke(&[(0.16, 0.54), (0.40, 0.78), (0.84, 0.26)], color, 1.5),
        Icon::Cross => {
            p.stroke(&[(0.22, 0.22), (0.78, 0.78)], color, 1.1);
            p.stroke(&[(0.78, 0.22), (0.22, 0.78)], color, 1.1);
        }
        Icon::Down => p.stroke(&[(0.24, 0.38), (0.5, 0.64), (0.76, 0.38)], color, 1.1),
        Icon::More => {
            for x in [0.24, 0.5, 0.76] {
                painter.circle_filled(p.at((x, 0.5)), 0.07 * s, color);
            }
        }
        Icon::SketchXy | Icon::SketchXz | Icon::SketchYz => {
            // the plane among the three, lit, with its letters' axes
            let (cx, cy) = (0.5, 0.56);
            let (x, y, z) = ((-0.36, 0.20), (0.36, 0.20), (0.0, -0.44));
            let q = |a: (f32, f32), b: (f32, f32)| {
                [
                    (cx, cy),
                    (cx + a.0, cy + a.1),
                    (cx + a.0 + b.0, cy + a.1 + b.1),
                    (cx + b.0, cy + b.1),
                ]
            };
            for (i, (a, b)) in [
                (Icon::SketchXy, (x, y)),
                (Icon::SketchXz, (x, z)),
                (Icon::SketchYz, (y, z)),
            ] {
                let mut pts = q(a, b).to_vec();
                if i == icon {
                    painter.add(egui::Shape::convex_polygon(
                        pts.iter().map(|&v| p.at(v)).collect(),
                        accent.gamma_multiply(0.45),
                        Stroke::NONE,
                    ));
                    pts.push(pts[0]);
                    p.line(&pts);
                } else {
                    pts.push(pts[0]);
                    p.faint(&pts);
                }
            }
        }
        _ => return false,
    }
    true
}
