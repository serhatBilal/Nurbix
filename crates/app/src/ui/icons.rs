//! The program's icons, drawn as lines on the painter (no image or font files): crisp at any
//! scale, in the theme's colours. Each is laid out in a unit square, y down.

use eframe::egui::{self, pos2, Color32, Painter, Pos2, Rect, Response, Sense, Stroke, Vec2};

/// An icon.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Icon {
    Comment,
    People,
    Pen,
    ArrowMark,
    New,
    Open,
    Save,
    Import,
    Export,
    Undo,
    Redo,
    Box,
    Cylinder,
    Sphere,
    Cone,
    Torus,
    Freeform,
    Sketch,
    Plane,
    Fillet,
    Chamfer,
    Shell,
    Hole,
    Pattern,
    Mirror,
    Boolean,
    Split,
    SplitFace,
    FullRound,
    Thread,
    MeshSolid,
    Scan,
    ScanFaces,
    MeshRepair,
    Mold,
    Measure,
    Tolerance,
    Section,
    Interference,
    Motion,
    Zebra,
    Curvature,
    Draft,
    Fea,
    Deviation,
    Roughing,
    Turning,
    WireCut,
    Finishing,
    Drilling,
    Cut2d,
    Nesting,
    Simulate,
    Gcode,
    Tools,
    Drawing,
    Bom,
    Fit,
    Iso,
    Front,
    Top,
    Right,
    Ortho,
    Shaded,
    Edges,
    Grid,
    Render,
    Film,
    Brush,
    Settings,
    Search,
    Plugins,
    Record,
    Macro,
    ManyFiles,
    Help,
    Eye,
    EyeOff,
    Sun,
    Moon,
    Faces,
    EdgePick,
    Relief,
    Minkowski,
    Lattice,
    Parameters,
    Unify,
    Knit,
    NetPoints,
    Loft,
    Sweep,
    Component,
    StandardPart,
    Gear,
    Bearing,
    Chain,
    Changes,
    PanelLeft,
    PanelRight,
    // the sketcher's and small signs (drawn in sketch_icons.rs)
    Cursor,
    SkLine,
    SkRect,
    SkCircle,
    SkCircle3,
    SkArc,
    SkArc3,
    SkTangentArc,
    SkPolygon,
    SkSlot,
    SkSpline,
    SkEllipse,
    SkText,
    SkTrim,
    SkExtend,
    SkBreak,
    SkOffset,
    SkCloseGaps,
    SkTangentCircle,
    SkProject,
    SkPicture,
    SkConstruction,
    SkHorizontal,
    SkVertical,
    SkCoincident,
    SkFixed,
    SkParallel,
    SkPerpendicular,
    SkEqual,
    SkTangent,
    SkSmooth,
    SkFreeEnd,
    SkOnLine,
    SkMidpoint,
    SkConcentric,
    SkCollinear,
    SkDimension,
    SkArcLength,
    SkCombs,
    Check,
    Cross,
    Down,
    More,
    SketchXy,
    SketchXz,
    SketchYz,
    Pocket,
    Sheet,
    ToSheet,
    LoftedSheet,
    Pipes,
    Hose,
    Harness,
    Skeleton,
    Frame,
    Gusset,
    EndPlate,
    Weld,
    CutPlan,
    EdgeWall,
    BendLine,
    SheetTabs,
    PunchForm,
    Unfold,
    MoveFace,
    Move,
    Axes,
    Mate,
    Copy,
    Explode,
    Thicken,
    Scale,
    Flex,
    Equation,
    Trash,
    Pencil,
    Up,
}

/// `icon` drawn in `rect`: its lines in `color`, its lit faces in the accent colour (all in
/// `color` where that is not the text's, as on a disabled or a lit button).
pub fn paint(painter: &Painter, rect: Rect, icon: Icon, color: Color32) {
    let pal = crate::ui::palette(painter.ctx());
    let accent = if color == pal.text { pal.accent } else { color };
    if super::sketch_icons::paint(painter, rect, icon, color, accent) {
        return;
    }
    let s = rect.width().min(rect.height());
    let o = rect.center() - Vec2::splat(s * 0.5);
    let at = |x: f32, y: f32| -> Pos2 { o + Vec2::new(x * s, y * s) };
    let w = (s / 13.0).clamp(1.1, 2.4);
    let st = Stroke::new(w, color);
    let thin = Stroke::new(w * 0.7, color);
    let line = |pts: &[(f32, f32)]| {
        painter.add(egui::Shape::line(
            pts.iter().map(|&(x, y)| at(x, y)).collect(),
            st,
        ));
    };
    let thin_line = |pts: &[(f32, f32)]| {
        painter.add(egui::Shape::line(
            pts.iter().map(|&(x, y)| at(x, y)).collect(),
            thin,
        ));
    };
    let closed = |pts: &[(f32, f32)]| {
        painter.add(egui::Shape::closed_line(
            pts.iter().map(|&(x, y)| at(x, y)).collect(),
            st,
        ));
    };
    let fill = |pts: &[(f32, f32)], c: Color32| {
        painter.add(egui::Shape::convex_polygon(
            pts.iter().map(|&(x, y)| at(x, y)).collect(),
            c,
            Stroke::NONE,
        ));
    };
    let circle = |x: f32, y: f32, r: f32| {
        painter.circle_stroke(at(x, y), r * s, st);
    };
    let dot = |x: f32, y: f32, r: f32| {
        painter.circle_filled(at(x, y), r * s, color);
    };
    // an arc about (x, y) of radius r from angle a0 to a1 (radians, y down)
    let arc = |x: f32, y: f32, r: f32, a0: f32, a1: f32| {
        let n = 16;
        let pts: Vec<Pos2> = (0..=n)
            .map(|k| {
                let a = a0 + (a1 - a0) * k as f32 / n as f32;
                at(x + r * a.cos(), y + r * a.sin())
            })
            .collect();
        painter.add(egui::Shape::line(pts, st));
    };
    // an ellipse about (x, y), radii rx, ry
    let ellipse = |x: f32, y: f32, rx: f32, ry: f32, a0: f32, a1: f32| {
        let n = 20;
        let pts: Vec<Pos2> = (0..=n)
            .map(|k| {
                let a = a0 + (a1 - a0) * k as f32 / n as f32;
                at(x + rx * a.cos(), y + ry * a.sin())
            })
            .collect();
        painter.add(egui::Shape::line(pts, st));
    };
    let soft = accent.gamma_multiply(0.42);
    use std::f32::consts::{PI, TAU};
    // a filled ellipse
    let disc = |x: f32, y: f32, rx: f32, ry: f32, c: Color32| {
        let pts: Vec<(f32, f32)> = (0..24)
            .map(|k| {
                let a = TAU * k as f32 / 24.0;
                (x + rx * a.cos(), y + ry * a.sin())
            })
            .collect();
        fill(&pts, c);
    };
    // an isometric cube's outline
    let cube = |cx: f32, cy: f32, k: f32| {
        let (a, b) = (0.30 * k, 0.17 * k);
        let top = [
            (cx, cy - 2.0 * b),
            (cx + a, cy - b),
            (cx, cy),
            (cx - a, cy - b),
        ];
        let h = 2.0 * a * 0.62;
        fill(&top, accent.gamma_multiply(0.50));
        fill(
            &[
                (cx, cy),
                (cx + a, cy - b),
                (cx + a, cy - b + h),
                (cx, cy + h),
            ],
            accent.gamma_multiply(0.20),
        );
        closed(&top);
        line(&[
            (cx - a, cy - b),
            (cx - a, cy - b + 2.0 * a * 0.62),
            (cx, cy + 2.0 * a * 0.62),
            (cx + a, cy - b + 2.0 * a * 0.62),
            (cx + a, cy - b),
        ]);
        line(&[(cx, cy), (cx, cy + 2.0 * a * 0.62)]);
    };
    match icon {
        Icon::New => {
            line(&[
                (0.62, 0.12),
                (0.26, 0.12),
                (0.26, 0.88),
                (0.76, 0.88),
                (0.76, 0.28),
                (0.62, 0.12),
                (0.62, 0.28),
                (0.76, 0.28),
            ]);
            thin_line(&[(0.51, 0.45), (0.51, 0.71)]);
            thin_line(&[(0.38, 0.58), (0.64, 0.58)]);
        }
        Icon::Open => {
            line(&[
                (0.14, 0.78),
                (0.14, 0.24),
                (0.38, 0.24),
                (0.46, 0.32),
                (0.80, 0.32),
                (0.80, 0.44),
            ]);
            closed(&[(0.14, 0.78), (0.26, 0.46), (0.90, 0.46), (0.78, 0.78)]);
        }
        Icon::Save => {
            closed(&[
                (0.18, 0.16),
                (0.70, 0.16),
                (0.84, 0.30),
                (0.84, 0.84),
                (0.18, 0.84),
            ]);
            closed(&[(0.32, 0.16), (0.62, 0.16), (0.62, 0.36), (0.32, 0.36)]);
            closed(&[(0.30, 0.56), (0.72, 0.56), (0.72, 0.84), (0.30, 0.84)]);
        }
        Icon::Import => {
            line(&[(0.14, 0.60), (0.14, 0.86), (0.86, 0.86), (0.86, 0.60)]);
            line(&[(0.50, 0.12), (0.50, 0.66)]);
            line(&[(0.32, 0.48), (0.50, 0.66), (0.68, 0.48)]);
        }
        Icon::Export => {
            line(&[(0.14, 0.60), (0.14, 0.86), (0.86, 0.86), (0.86, 0.60)]);
            line(&[(0.50, 0.66), (0.50, 0.12)]);
            line(&[(0.32, 0.30), (0.50, 0.12), (0.68, 0.30)]);
        }
        Icon::Undo => {
            arc(0.54, 0.56, 0.28, -PI * 0.95, PI * 0.45);
            line(&[(0.16, 0.30), (0.26, 0.54), (0.44, 0.38)]);
        }
        Icon::Redo => {
            arc(0.46, 0.56, 0.28, PI * 0.55, PI * 1.95);
            line(&[(0.84, 0.30), (0.74, 0.54), (0.56, 0.38)]);
        }
        Icon::Box => cube(0.5, 0.42, 1.0),
        Icon::Cylinder => {
            disc(0.5, 0.26, 0.28, 0.11, accent.gamma_multiply(0.50));
            ellipse(0.5, 0.26, 0.28, 0.11, 0.0, TAU);
            line(&[(0.22, 0.26), (0.22, 0.74)]);
            line(&[(0.78, 0.26), (0.78, 0.74)]);
            ellipse(0.5, 0.74, 0.28, 0.11, 0.0, PI);
        }
        Icon::Sphere => {
            disc(0.5, 0.5, 0.34, 0.34, accent.gamma_multiply(0.30));
            circle(0.5, 0.5, 0.34);
            ellipse(0.5, 0.5, 0.34, 0.12, 0.0, PI);
            painter.circle_filled(at(0.40, 0.38), 0.07 * s, soft);
        }
        Icon::Cone => {
            fill(
                &[(0.22, 0.76), (0.5, 0.14), (0.78, 0.76), (0.5, 0.86)],
                accent.gamma_multiply(0.30),
            );
            line(&[(0.22, 0.76), (0.5, 0.14), (0.78, 0.76)]);
            ellipse(0.5, 0.76, 0.28, 0.10, 0.0, PI);
        }
        Icon::Torus => {
            disc(0.5, 0.52, 0.38, 0.22, accent.gamma_multiply(0.30));
            ellipse(0.5, 0.52, 0.38, 0.22, 0.0, TAU);
            ellipse(0.5, 0.50, 0.15, 0.07, 0.0, TAU);
        }
        Icon::Freeform => {
            // a smooth shape in its cage
            disc(0.5, 0.56, 0.27, 0.25, accent.gamma_multiply(0.30));
            ellipse(0.5, 0.56, 0.27, 0.25, 0.0, TAU);
            thin_line(&[(0.14, 0.34), (0.46, 0.14), (0.88, 0.28), (0.86, 0.72)]);
            thin_line(&[(0.14, 0.34), (0.16, 0.80), (0.54, 0.92), (0.86, 0.72)]);
            thin_line(&[(0.14, 0.34), (0.56, 0.44), (0.88, 0.28)]);
            thin_line(&[(0.56, 0.44), (0.54, 0.92)]);
            for (x, y) in [(0.14, 0.34), (0.46, 0.14), (0.88, 0.28), (0.56, 0.44)] {
                disc(x, y, 0.055, 0.055, accent);
            }
        }
        Icon::Sketch => {
            closed(&[(0.10, 0.70), (0.40, 0.52), (0.90, 0.70), (0.60, 0.88)]);
            line(&[
                (0.40, 0.66),
                (0.78, 0.18),
                (0.88, 0.26),
                (0.50, 0.74),
                (0.38, 0.78),
                (0.40, 0.66),
            ]);
        }
        Icon::Plane => {
            closed(&[(0.10, 0.62), (0.42, 0.40), (0.90, 0.56), (0.58, 0.80)]);
            fill(
                &[(0.10, 0.62), (0.42, 0.40), (0.90, 0.56), (0.58, 0.80)],
                soft,
            );
            line(&[(0.50, 0.60), (0.50, 0.16)]);
            line(&[(0.42, 0.26), (0.50, 0.16), (0.58, 0.26)]);
        }
        Icon::Fillet => {
            let mut body = vec![(0.84, 0.84), (0.16, 0.84), (0.16, 0.50)];
            body.extend((1..=8).map(|k| {
                let a = PI + PI * 0.5 * k as f32 / 8.0;
                (0.50 + 0.34 * a.cos(), 0.50 + 0.34 * a.sin())
            }));
            body.push((0.84, 0.16));
            fill(&body, soft);
            line(&[(0.16, 0.84), (0.16, 0.50)]);
            arc(0.50, 0.50, 0.34, PI, PI * 1.5);
            line(&[(0.50, 0.16), (0.84, 0.16)]);
            thin_line(&[(0.16, 0.16), (0.40, 0.16)]);
            thin_line(&[(0.16, 0.16), (0.16, 0.40)]);
        }
        Icon::Chamfer => {
            fill(
                &[
                    (0.84, 0.84),
                    (0.16, 0.84),
                    (0.16, 0.44),
                    (0.44, 0.16),
                    (0.84, 0.16),
                ],
                soft,
            );
            line(&[(0.16, 0.84), (0.16, 0.44), (0.44, 0.16), (0.84, 0.16)]);
            thin_line(&[(0.16, 0.16), (0.30, 0.16)]);
            thin_line(&[(0.16, 0.16), (0.16, 0.30)]);
        }
        Icon::Shell => {
            cube(0.5, 0.42, 1.0);
            closed(&[(0.5, 0.15), (0.68, 0.25), (0.5, 0.35), (0.32, 0.25)]);
        }
        Icon::Hole => {
            let plate = [(0.14, 0.14), (0.86, 0.14), (0.86, 0.86), (0.14, 0.86)];
            fill(&plate, accent.gamma_multiply(0.22));
            closed(&plate);
            circle(0.5, 0.5, 0.18);
            thin_line(&[(0.5, 0.22), (0.5, 0.78)]);
            thin_line(&[(0.22, 0.5), (0.78, 0.5)]);
        }
        Icon::Pattern => {
            for y in [0.24, 0.5, 0.76] {
                for x in [0.24, 0.5, 0.76] {
                    painter.rect_stroke(
                        Rect::from_center_size(at(x, y), Vec2::splat(0.14 * s)),
                        1.0,
                        st,
                        egui::StrokeKind::Middle,
                    );
                }
            }
        }
        Icon::Mirror => {
            closed(&[(0.42, 0.22), (0.42, 0.78), (0.12, 0.78)]);
            fill(&[(0.58, 0.22), (0.58, 0.78), (0.88, 0.78)], soft);
            closed(&[(0.58, 0.22), (0.58, 0.78), (0.88, 0.78)]);
            for k in 0..6 {
                let y = 0.10 + k as f32 * 0.15;
                thin_line(&[(0.5, y), (0.5, y + 0.08)]);
            }
        }
        Icon::Boolean => {
            painter.circle_filled(at(0.40, 0.5), 0.24 * s, soft);
            circle(0.40, 0.5, 0.24);
            circle(0.62, 0.5, 0.24);
        }
        Icon::Split => {
            cube(0.5, 0.44, 1.0);
            thin_line(&[(0.08, 0.50), (0.92, 0.38)]);
        }
        Icon::FullRound => {
            // a rib with its whole top one round, the flat top it had over it
            let mut rib = vec![(0.24, 0.86), (0.24, 0.44)];
            rib.extend((0..=12).map(|k| {
                let a = PI + PI * k as f32 / 12.0;
                (0.50 + 0.26 * a.cos(), 0.44 + 0.26 * a.sin())
            }));
            rib.push((0.76, 0.86));
            fill(&rib, soft);
            closed(&rib);
            thin_line(&[(0.18, 0.18), (0.82, 0.18)]);
        }
        Icon::SplitFace => {
            // a face, one side of a line across it marked
            fill(
                &[(0.08, 0.56), (0.40, 0.28), (0.62, 0.40), (0.42, 0.74)],
                soft,
            );
            closed(&[(0.08, 0.56), (0.40, 0.28), (0.92, 0.48), (0.60, 0.82)]);
            thin_line(&[(0.62, 0.40), (0.56, 0.52), (0.48, 0.60), (0.42, 0.74)]);
        }
        Icon::Thread => {
            for k in 0..4 {
                let y = 0.24 + k as f32 * 0.16;
                line(&[(0.28, y), (0.72, y + 0.08)]);
            }
            line(&[(0.28, 0.16), (0.28, 0.84)]);
            line(&[(0.72, 0.16), (0.72, 0.84)]);
        }
        // a part under a scanner's light: dots along a curve, the beam
        Icon::Scan => {
            line(&[(0.50, 0.10), (0.20, 0.52)]);
            line(&[(0.50, 0.10), (0.80, 0.52)]);
            closed(&[(0.38, 0.06), (0.62, 0.06), (0.62, 0.16), (0.38, 0.16)]);
            for k in 0..7 {
                let t = k as f32 / 6.0;
                let x = 0.12 + 0.76 * t;
                circle(x, 0.84 - 0.26 * (PI * t).sin(), 0.022);
            }
        }
        // measured points, and the plane and the round face found in them
        Icon::Comment => {
            closed(&[
                (0.12, 0.18),
                (0.88, 0.18),
                (0.88, 0.66),
                (0.46, 0.66),
                (0.28, 0.86),
                (0.28, 0.66),
                (0.12, 0.66),
            ]);
            line(&[(0.28, 0.36), (0.72, 0.36)]);
            line(&[(0.28, 0.50), (0.58, 0.50)]);
        }
        Icon::Record => {
            circle(0.5, 0.5, 0.38);
            closed(&[
                (0.50, 0.32),
                (0.63, 0.37),
                (0.68, 0.50),
                (0.63, 0.63),
                (0.50, 0.68),
                (0.37, 0.63),
                (0.32, 0.50),
                (0.37, 0.37),
            ]);
        }
        Icon::Macro => {
            line(&[(0.10, 0.20), (0.90, 0.20)]);
            line(&[(0.10, 0.44), (0.44, 0.44)]);
            line(&[(0.10, 0.68), (0.44, 0.68)]);
            closed(&[(0.56, 0.40), (0.90, 0.63), (0.56, 0.86)]);
        }
        Icon::ManyFiles => {
            closed(&[(0.12, 0.30), (0.56, 0.30), (0.56, 0.88), (0.12, 0.88)]);
            line(&[
                (0.26, 0.30),
                (0.26, 0.19),
                (0.70, 0.19),
                (0.70, 0.76),
                (0.56, 0.76),
            ]);
            line(&[
                (0.40, 0.19),
                (0.40, 0.08),
                (0.86, 0.08),
                (0.86, 0.65),
                (0.70, 0.65),
            ]);
        }
        Icon::People => {
            circle(0.36, 0.32, 0.15);
            arc(0.36, 0.86, 0.28, PI, TAU);
            line(&[(0.08, 0.86), (0.64, 0.86)]);
            arc(0.66, 0.34, 0.12, -0.5 * PI, 0.5 * PI);
            arc(0.68, 0.86, 0.24, -0.5 * PI, 0.0);
        }
        Icon::Pen => {
            closed(&[
                (0.16, 0.84),
                (0.22, 0.62),
                (0.70, 0.14),
                (0.86, 0.30),
                (0.38, 0.78),
            ]);
            line(&[(0.60, 0.24), (0.76, 0.40)]);
        }
        Icon::ArrowMark => {
            line(&[(0.16, 0.84), (0.84, 0.16)]);
            line(&[(0.50, 0.16), (0.84, 0.16), (0.84, 0.50)]);
        }
        Icon::ScanFaces => {
            closed(&[(0.10, 0.62), (0.44, 0.46), (0.44, 0.84), (0.10, 0.90)]);
            line(&[(0.56, 0.42), (0.56, 0.82)]);
            line(&[(0.90, 0.42), (0.90, 0.82)]);
            arc(0.73, 0.42, 0.17, 0.0, TAU);
            arc(0.73, 0.82, 0.17, 0.0, PI);
            for k in 0..5 {
                let t = k as f32 / 4.0;
                circle(0.12 + 0.32 * t, 0.30 - 0.14 * t, 0.022);
            }
        }
        Icon::MeshSolid => {
            closed(&[(0.12, 0.80), (0.30, 0.30), (0.56, 0.62)]);
            closed(&[(0.30, 0.30), (0.58, 0.18), (0.56, 0.62)]);
            line(&[(0.62, 0.70), (0.88, 0.70)]);
            line(&[(0.80, 0.62), (0.88, 0.70), (0.80, 0.78)]);
        }
        Icon::MeshRepair => {
            closed(&[(0.12, 0.82), (0.28, 0.36), (0.56, 0.66)]);
            line(&[(0.28, 0.36), (0.50, 0.24)]);
            line(&[(0.58, 0.48), (0.86, 0.20)]);
            circle(0.80, 0.26, 0.08);
            line(&[(0.58, 0.48), (0.50, 0.56)]);
        }
        Icon::Mold => {
            closed(&[(0.12, 0.20), (0.88, 0.20), (0.88, 0.46), (0.12, 0.46)]);
            closed(&[(0.12, 0.54), (0.88, 0.54), (0.88, 0.80), (0.12, 0.80)]);
            arc(0.5, 0.46, 0.16, PI, TAU);
            arc(0.5, 0.54, 0.16, 0.0, PI);
        }
        Icon::Measure => {
            closed(&[(0.10, 0.62), (0.62, 0.10), (0.90, 0.38), (0.38, 0.90)]);
            for k in 1..5 {
                let t = k as f32 / 5.0;
                let (x, y) = (0.10 + 0.52 * t, 0.62 - 0.52 * t);
                thin_line(&[(x, y), (x + 0.09, y + 0.09)]);
            }
        }
        Icon::Tolerance => {
            closed(&[(0.10, 0.34), (0.90, 0.34), (0.90, 0.66), (0.10, 0.66)]);
            line(&[(0.40, 0.34), (0.40, 0.66)]);
            circle(0.25, 0.50, 0.07);
            thin_line(&[(0.16, 0.50), (0.34, 0.50)]);
            thin_line(&[(0.25, 0.41), (0.25, 0.59)]);
            thin_line(&[(0.50, 0.50), (0.80, 0.50)]);
        }
        Icon::Section => {
            cube(0.5, 0.44, 1.0);
            fill(
                &[(0.20, 0.40), (0.62, 0.20), (0.80, 0.56), (0.38, 0.76)],
                soft,
            );
        }
        Icon::Interference => {
            closed(&[(0.12, 0.30), (0.56, 0.30), (0.56, 0.74), (0.12, 0.74)]);
            closed(&[(0.44, 0.18), (0.88, 0.18), (0.88, 0.62), (0.44, 0.62)]);
            fill(
                &[(0.44, 0.30), (0.56, 0.30), (0.56, 0.62), (0.44, 0.62)],
                Color32::from_rgb(230, 80, 80),
            );
        }
        Icon::Zebra => {
            circle(0.5, 0.5, 0.36);
            for k in 0..3 {
                let x = 0.30 + k as f32 * 0.18;
                line(&[(x, 0.22), (x + 0.10, 0.78)]);
            }
        }
        Icon::Curvature => {
            arc(0.5, 1.10, 0.80, -PI * 0.78, -PI * 0.22);
            for k in 0..5 {
                let a = -PI * 0.70 + k as f32 * PI * 0.10;
                let (x, y) = (0.5 + 0.80 * a.cos(), 1.10 + 0.80 * a.sin());
                thin_line(&[(x, y), (x + 0.18 * a.cos(), y + 0.18 * a.sin())]);
            }
        }
        Icon::Draft => {
            closed(&[(0.30, 0.20), (0.70, 0.20), (0.84, 0.80), (0.16, 0.80)]);
            thin_line(&[(0.70, 0.20), (0.70, 0.80)]);
        }
        Icon::Fea => {
            closed(&[(0.12, 0.80), (0.50, 0.16), (0.88, 0.80)]);
            thin_line(&[(0.31, 0.48), (0.69, 0.48)]);
            thin_line(&[(0.31, 0.48), (0.50, 0.80)]);
            thin_line(&[(0.69, 0.48), (0.50, 0.80)]);
            painter.circle_filled(at(0.5, 0.16), 0.06 * s, Color32::from_rgb(230, 90, 70));
        }
        Icon::Deviation => {
            arc(0.5, 0.90, 0.56, -PI * 0.85, -PI * 0.15);
            for (k, c) in [
                Color32::from_rgb(70, 200, 100),
                Color32::from_rgb(240, 180, 60),
                Color32::from_rgb(230, 80, 80),
            ]
            .iter()
            .enumerate()
            {
                painter.circle_filled(
                    at(
                        0.30 + 0.20 * k as f32,
                        0.30 + if k == 1 { -0.06 } else { 0.02 },
                    ),
                    0.055 * s,
                    *c,
                );
            }
        }
        Icon::Roughing => {
            closed(&[(0.38, 0.12), (0.62, 0.12), (0.62, 0.62), (0.38, 0.62)]);
            thin_line(&[(0.38, 0.30), (0.62, 0.40)]);
            thin_line(&[(0.38, 0.46), (0.62, 0.56)]);
            line(&[(0.10, 0.82), (0.90, 0.82)]);
            line(&[(0.10, 0.70), (0.30, 0.70), (0.30, 0.82)]);
        }
        Icon::Turning => {
            // a stepped shaft in a chuck, and the tool at it
            line(&[
                (0.10, 0.10),
                (0.10, 0.78),
                (0.24, 0.78),
                (0.24, 0.10),
                (0.10, 0.10),
            ]);
            line(&[(0.24, 0.26), (0.56, 0.26), (0.56, 0.34), (0.88, 0.34)]);
            line(&[
                (0.24, 0.62),
                (0.56, 0.62),
                (0.56, 0.54),
                (0.88, 0.54),
                (0.88, 0.34),
            ]);
            thin_line(&[(0.04, 0.44), (0.96, 0.44)]);
            closed(&[(0.60, 0.60), (0.80, 0.70), (0.68, 0.90)]);
        }
        Icon::WireCut => {
            // a wire between its guides, the block it goes through and its way in it
            line(&[(0.62, 0.04), (0.62, 0.96)]);
            closed(&[(0.52, 0.04), (0.72, 0.04), (0.62, 0.16)]);
            closed(&[(0.52, 0.96), (0.72, 0.96), (0.62, 0.84)]);
            closed(&[(0.08, 0.32), (0.92, 0.32), (0.92, 0.68), (0.08, 0.68)]);
            thin_line(&[(0.26, 0.32), (0.26, 0.56), (0.62, 0.56)]);
        }
        Icon::Finishing => {
            line(&[(0.40, 0.10), (0.40, 0.48)]);
            line(&[(0.60, 0.10), (0.60, 0.48)]);
            arc(0.5, 0.48, 0.10, 0.0, PI);
            line(&[
                (0.08, 0.80),
                (0.22, 0.70),
                (0.36, 0.76),
                (0.5, 0.66),
                (0.64, 0.74),
                (0.78, 0.68),
                (0.92, 0.78),
            ]);
        }
        Icon::Drilling => {
            line(&[
                (0.40, 0.10),
                (0.40, 0.56),
                (0.5, 0.70),
                (0.60, 0.56),
                (0.60, 0.10),
            ]);
            thin_line(&[(0.40, 0.26), (0.60, 0.36)]);
            thin_line(&[(0.40, 0.42), (0.60, 0.52)]);
            line(&[(0.14, 0.86), (0.86, 0.86)]);
        }
        Icon::Cut2d => {
            closed(&[(0.12, 0.40), (0.88, 0.40), (0.88, 0.86), (0.12, 0.86)]);
            line(&[(0.5, 0.08), (0.5, 0.40)]);
            dot(0.5, 0.40, 0.05);
            thin_line(&[(0.26, 0.62), (0.50, 0.62), (0.50, 0.74), (0.74, 0.74)]);
        }
        Icon::Nesting => {
            // parts close together on a sheet
            closed(&[(0.10, 0.16), (0.90, 0.16), (0.90, 0.86), (0.10, 0.86)]);
            thin_line(&[
                (0.20, 0.26),
                (0.20, 0.76),
                (0.50, 0.76),
                (0.50, 0.60),
                (0.36, 0.60),
                (0.36, 0.26),
                (0.20, 0.26),
            ]);
            thin_line(&[
                (0.46, 0.26),
                (0.46, 0.50),
                (0.62, 0.50),
                (0.62, 0.76),
                (0.78, 0.76),
                (0.78, 0.26),
                (0.46, 0.26),
            ]);
        }
        Icon::Motion => {
            // a crank going round, and the rod it swings
            arc(0.36, 0.60, 0.26, -PI * 0.42, PI * 1.25);
            closed(&[(0.34, 0.24), (0.52, 0.34), (0.36, 0.44)]);
            line(&[(0.36, 0.60), (0.56, 0.72), (0.90, 0.24)]);
            painter.circle_filled(at(0.36, 0.60), 0.055 * s, color);
            painter.circle_filled(at(0.56, 0.72), 0.055 * s, color);
            painter.circle_filled(at(0.90, 0.24), 0.055 * s, color);
        }
        Icon::Simulate => {
            cube(0.5, 0.40, 1.0);
            painter.circle_filled(at(0.72, 0.74), 0.15 * s, color);
            fill(
                &[(0.68, 0.66), (0.80, 0.74), (0.68, 0.82)],
                Color32::BLACK.gamma_multiply(0.75),
            );
        }
        Icon::Gcode => {
            line(&[
                (0.62, 0.12),
                (0.22, 0.12),
                (0.22, 0.88),
                (0.78, 0.88),
                (0.78, 0.28),
                (0.62, 0.12),
            ]);
            thin_line(&[(0.34, 0.40), (0.62, 0.40)]);
            thin_line(&[(0.34, 0.54), (0.66, 0.54)]);
            thin_line(&[(0.34, 0.68), (0.54, 0.68)]);
        }
        Icon::Tools => {
            line(&[(0.20, 0.82), (0.58, 0.44)]);
            circle(0.68, 0.32, 0.16);
            line(&[(0.80, 0.82), (0.36, 0.38)]);
            closed(&[(0.18, 0.16), (0.36, 0.20), (0.40, 0.38), (0.22, 0.34)]);
        }
        Icon::Drawing => {
            closed(&[(0.10, 0.18), (0.90, 0.18), (0.90, 0.82), (0.10, 0.82)]);
            closed(&[(0.20, 0.30), (0.44, 0.30), (0.44, 0.52), (0.20, 0.52)]);
            closed(&[(0.56, 0.30), (0.80, 0.30), (0.80, 0.52), (0.56, 0.52)]);
            thin_line(&[(0.56, 0.66), (0.80, 0.66)]);
            thin_line(&[(0.56, 0.72), (0.80, 0.72)]);
        }
        Icon::Bom => {
            for k in 0..4 {
                let y = 0.22 + k as f32 * 0.19;
                dot(0.20, y, 0.04);
                thin_line(&[(0.32, y), (0.84, y)]);
            }
        }
        Icon::Fit => {
            for (x, y, dx, dy) in [
                (0.14, 0.14, 1.0, 1.0),
                (0.86, 0.14, -1.0, 1.0),
                (0.14, 0.86, 1.0, -1.0),
                (0.86, 0.86, -1.0, -1.0),
            ] {
                line(&[(x + 0.22 * dx, y), (x, y), (x, y + 0.22 * dy)]);
            }
            closed(&[(0.36, 0.36), (0.64, 0.36), (0.64, 0.64), (0.36, 0.64)]);
        }
        Icon::Iso => cube(0.5, 0.42, 1.0),
        Icon::Front => {
            closed(&[(0.22, 0.22), (0.78, 0.22), (0.78, 0.78), (0.22, 0.78)]);
            fill(
                &[(0.22, 0.22), (0.78, 0.22), (0.78, 0.78), (0.22, 0.78)],
                soft,
            );
        }
        Icon::Top => {
            closed(&[(0.10, 0.50), (0.50, 0.26), (0.90, 0.50), (0.50, 0.74)]);
            fill(
                &[(0.10, 0.50), (0.50, 0.26), (0.90, 0.50), (0.50, 0.74)],
                soft,
            );
        }
        Icon::Right => {
            closed(&[(0.30, 0.14), (0.70, 0.30), (0.70, 0.86), (0.30, 0.70)]);
            fill(
                &[(0.30, 0.14), (0.70, 0.30), (0.70, 0.86), (0.30, 0.70)],
                soft,
            );
        }
        Icon::Ortho => {
            closed(&[(0.16, 0.30), (0.84, 0.30), (0.84, 0.70), (0.16, 0.70)]);
            thin_line(&[(0.16, 0.50), (0.84, 0.50)]);
        }
        Icon::Shaded => {
            painter.circle_filled(at(0.5, 0.5), 0.34 * s, soft);
            circle(0.5, 0.5, 0.34);
            painter.circle_filled(at(0.40, 0.40), 0.10 * s, color.gamma_multiply(0.6));
        }
        Icon::Edges => {
            cube(0.5, 0.42, 1.0);
            dot(0.5, 0.42, 0.035);
        }
        Icon::Grid => {
            for k in 0..4 {
                let t = 0.16 + k as f32 * 0.227;
                thin_line(&[(t, 0.16), (t, 0.84)]);
                thin_line(&[(0.16, t), (0.84, t)]);
            }
        }
        Icon::Brush => {
            // a brush: its handle, its bristles, and the stroke it has drawn
            closed(&[(0.56, 0.44), (0.82, 0.10), (0.92, 0.18), (0.66, 0.53)]);
            closed(&[
                (0.53, 0.46),
                (0.67, 0.57),
                (0.60, 0.72),
                (0.44, 0.78),
                (0.28, 0.76),
                (0.40, 0.66),
                (0.43, 0.54),
            ]);
            line(&[(0.10, 0.90), (0.40, 0.92), (0.66, 0.90), (0.88, 0.92)]);
        }
        Icon::Render => {
            circle(0.5, 0.5, 0.20);
            for k in 0..8 {
                let a = k as f32 * TAU / 8.0;
                thin_line(&[
                    (0.5 + 0.28 * a.cos(), 0.5 + 0.28 * a.sin()),
                    (0.5 + 0.40 * a.cos(), 0.5 + 0.40 * a.sin()),
                ]);
            }
        }
        Icon::Film => {
            closed(&[(0.14, 0.40), (0.86, 0.40), (0.86, 0.84), (0.14, 0.84)]);
            closed(&[(0.14, 0.34), (0.84, 0.16), (0.87, 0.28), (0.17, 0.46)]);
            for x in [0.32, 0.54] {
                thin_line(&[(x, 0.30), (x + 0.10, 0.38)]);
            }
            closed(&[(0.43, 0.52), (0.60, 0.62), (0.43, 0.72)]);
        }
        Icon::Settings => {
            circle(0.5, 0.5, 0.13);
            for k in 0..8 {
                let a = k as f32 * TAU / 8.0;
                line(&[
                    (0.5 + 0.24 * a.cos(), 0.5 + 0.24 * a.sin()),
                    (0.5 + 0.36 * a.cos(), 0.5 + 0.36 * a.sin()),
                ]);
            }
            circle(0.5, 0.5, 0.25);
        }
        Icon::Search => {
            circle(0.42, 0.42, 0.24);
            line(&[(0.60, 0.60), (0.86, 0.86)]);
        }
        Icon::Plugins => {
            closed(&[
                (0.18, 0.30),
                (0.40, 0.30),
                (0.40, 0.18),
                (0.60, 0.18),
                (0.60, 0.30),
                (0.82, 0.30),
                (0.82, 0.82),
                (0.18, 0.82),
            ]);
            circle(0.50, 0.56, 0.08);
        }
        Icon::Help => {
            circle(0.5, 0.5, 0.38);
            arc(0.5, 0.40, 0.12, PI, TAU + PI * 0.5);
            line(&[(0.5, 0.52), (0.5, 0.60)]);
            dot(0.5, 0.71, 0.035);
        }
        Icon::Eye | Icon::EyeOff => {
            // two lids meeting in the corners at the sides
            let lid = |up: f32| -> Vec<(f32, f32)> {
                (0..=12)
                    .map(|k| {
                        let t = k as f32 / 12.0;
                        (0.06 + 0.88 * t, 0.5 + up * 0.27 * (t * PI).sin())
                    })
                    .collect()
            };
            line(&lid(-1.0));
            line(&lid(1.0));
            dot(0.5, 0.5, 0.13);
            if icon == Icon::EyeOff {
                line(&[(0.16, 0.86), (0.84, 0.14)]);
            }
        }
        Icon::Sun => {
            circle(0.5, 0.5, 0.16);
            for k in 0..8 {
                let a = k as f32 * TAU / 8.0;
                line(&[
                    (0.5 + 0.26 * a.cos(), 0.5 + 0.26 * a.sin()),
                    (0.5 + 0.38 * a.cos(), 0.5 + 0.38 * a.sin()),
                ]);
            }
        }
        Icon::Moon => {
            arc(0.5, 0.5, 0.34, -PI * 0.15, PI * 1.35);
            arc(0.64, 0.38, 0.24, PI * 0.42, PI * 1.08);
        }
        Icon::Faces => {
            cube(0.5, 0.42, 1.0);
            fill(&[(0.5, 0.25), (0.8, 0.33), (0.5, 0.42), (0.2, 0.33)], soft);
        }
        Icon::EdgePick => {
            cube(0.5, 0.42, 1.0);
            line(&[(0.5, 0.42), (0.5, 0.79)]);
            line(&[(0.5, 0.42), (0.5, 0.79)]);
        }
        Icon::Relief => {
            line(&[
                (0.08, 0.80),
                (0.20, 0.56),
                (0.32, 0.66),
                (0.46, 0.32),
                (0.60, 0.60),
                (0.72, 0.44),
                (0.92, 0.80),
            ]);
            line(&[(0.08, 0.80), (0.92, 0.80)]);
        }
        Icon::Lattice => {
            // a block whose inside is struts
            closed(&[(0.14, 0.14), (0.86, 0.14), (0.86, 0.86), (0.14, 0.86)]);
            for (a, b) in [(0.14, 0.50), (0.50, 0.86)] {
                for (c, d) in [(0.14, 0.50), (0.50, 0.86)] {
                    thin_line(&[(a, c), (b, d)]);
                    thin_line(&[(b, c), (a, d)]);
                }
            }
            fill(
                &[(0.50, 0.42), (0.58, 0.50), (0.50, 0.58), (0.42, 0.50)],
                soft,
            );
            closed(&[(0.50, 0.42), (0.58, 0.50), (0.50, 0.58), (0.42, 0.50)]);
        }
        Icon::Minkowski => {
            closed(&[(0.20, 0.30), (0.62, 0.30), (0.62, 0.72), (0.20, 0.72)]);
            arc(0.66, 0.30, 0.16, -PI * 0.5, 0.0);
            line(&[(0.66, 0.14), (0.24, 0.14)]);
            line(&[(0.82, 0.30), (0.82, 0.72)]);
            circle(0.78, 0.82, 0.08);
        }
        Icon::Parameters => {
            for (k, x) in [0.34f32, 0.62, 0.46].iter().enumerate() {
                let y = 0.24 + k as f32 * 0.26;
                thin_line(&[(0.14, y), (0.86, y)]);
                painter.circle_filled(at(*x, y), 0.07 * s, color);
            }
        }
        Icon::Unify => {
            closed(&[(0.14, 0.30), (0.86, 0.30), (0.86, 0.70), (0.14, 0.70)]);
            for x in [0.38, 0.62] {
                for k in 0..3 {
                    let y = 0.34 + k as f32 * 0.13;
                    thin_line(&[(x, y), (x, y + 0.06)]);
                }
            }
        }
        Icon::NetPoints => {
            // a net pulled up in the middle, its points
            line(&[(0.10, 0.74), (0.36, 0.40), (0.64, 0.40), (0.90, 0.74)]);
            thin_line(&[(0.10, 0.74), (0.90, 0.74)]);
            thin_line(&[(0.36, 0.40), (0.36, 0.74)]);
            thin_line(&[(0.64, 0.40), (0.64, 0.74)]);
            for (x, y) in [(0.10, 0.74), (0.36, 0.40), (0.64, 0.40), (0.90, 0.74)] {
                closed(&[
                    (x - 0.06, y - 0.06),
                    (x + 0.06, y - 0.06),
                    (x + 0.06, y + 0.06),
                    (x - 0.06, y + 0.06),
                ]);
            }
        }
        Icon::Knit => {
            closed(&[(0.12, 0.30), (0.46, 0.20), (0.46, 0.80), (0.12, 0.70)]);
            closed(&[(0.54, 0.20), (0.88, 0.30), (0.88, 0.70), (0.54, 0.80)]);
            for k in 0..3 {
                let y = 0.36 + k as f32 * 0.14;
                thin_line(&[(0.44, y), (0.56, y)]);
            }
        }
        Icon::Sweep => {
            // two sections with the bent sides between them
            closed(&[(0.10, 0.62), (0.34, 0.62), (0.34, 0.90), (0.10, 0.90)]);
            closed(&[(0.70, 0.10), (0.90, 0.22), (0.90, 0.46), (0.70, 0.34)]);
            line(&[
                (0.10, 0.62),
                (0.14, 0.40),
                (0.26, 0.22),
                (0.46, 0.12),
                (0.70, 0.10),
            ]);
            line(&[
                (0.34, 0.90),
                (0.40, 0.68),
                (0.52, 0.54),
                (0.70, 0.47),
                (0.90, 0.46),
            ]);
            thin_line(&[(0.34, 0.62), (0.40, 0.48), (0.52, 0.38), (0.70, 0.34)]);
        }
        Icon::Loft => {
            // a small section over a large one, the sides between them
            closed(&[(0.36, 0.22), (0.50, 0.14), (0.64, 0.22), (0.50, 0.30)]);
            closed(&[(0.10, 0.70), (0.50, 0.50), (0.90, 0.70), (0.50, 0.90)]);
            line(&[(0.36, 0.22), (0.10, 0.70)]);
            line(&[(0.64, 0.22), (0.90, 0.70)]);
            thin_line(&[(0.50, 0.30), (0.50, 0.90)]);
        }
        Icon::Component => {
            // a block held in the corners of a frame
            fill(
                &[(0.50, 0.24), (0.74, 0.37), (0.50, 0.50), (0.26, 0.37)],
                soft,
            );
            closed(&[
                (0.50, 0.24),
                (0.74, 0.37),
                (0.74, 0.63),
                (0.50, 0.76),
                (0.26, 0.63),
                (0.26, 0.37),
            ]);
            line(&[(0.26, 0.37), (0.50, 0.50), (0.74, 0.37)]);
            line(&[(0.50, 0.50), (0.50, 0.76)]);
            for (x, y) in [(0.10, 0.10), (0.90, 0.10), (0.90, 0.90), (0.10, 0.90)] {
                let (dx, dy) = (0.16 * (0.5f32 - x).signum(), 0.16 * (0.5f32 - y).signum());
                thin_line(&[(x + dx, y), (x, y), (x, y + dy)]);
            }
        }
        Icon::PanelLeft | Icon::PanelRight => {
            closed(&[(0.12, 0.20), (0.88, 0.20), (0.88, 0.80), (0.12, 0.80)]);
            let (x0, x1) = if icon == Icon::PanelLeft {
                (0.12, 0.40)
            } else {
                (0.60, 0.88)
            };
            fill(&[(x0, 0.20), (x1, 0.20), (x1, 0.80), (x0, 0.80)], soft);
            let x = if icon == Icon::PanelLeft { x1 } else { x0 };
            line(&[(x, 0.20), (x, 0.80)]);
        }
        Icon::StandardPart => {
            let hex: Vec<(f32, f32)> = (0..6)
                .map(|k| {
                    let a = k as f32 * TAU / 6.0;
                    (0.5 + 0.34 * a.cos(), 0.5 + 0.34 * a.sin())
                })
                .collect();
            closed(&hex);
            circle(0.5, 0.5, 0.15);
        }
        Icon::Gear => {
            // eight teeth round a bore
            let mut rim = Vec::new();
            for k in 0..8 {
                for (by, r) in [(-0.30, 0.30), (-0.17, 0.42), (0.17, 0.42), (0.30, 0.30)] {
                    let a = (k as f32 + by) * TAU / 8.0;
                    rim.push((0.5 + r * a.cos(), 0.5 + r * a.sin()));
                }
            }
            closed(&rim);
            circle(0.5, 0.5, 0.11);
        }
        Icon::Bearing => {
            circle(0.5, 0.5, 0.40);
            circle(0.5, 0.5, 0.17);
            for k in 0..6 {
                let a = (k as f32 + 0.5) * TAU / 6.0;
                circle(0.5 + 0.285 * a.cos(), 0.5 + 0.285 * a.sin(), 0.075);
            }
        }
        Icon::Changes => {
            // one outline in another, and the way from the one to the other
            line(&[(0.12, 0.12), (0.60, 0.12), (0.60, 0.40)]);
            line(&[(0.12, 0.12), (0.12, 0.60), (0.40, 0.60)]);
            line(&[
                (0.40, 0.40),
                (0.88, 0.40),
                (0.88, 0.88),
                (0.40, 0.88),
                (0.40, 0.40),
            ]);
            line(&[(0.50, 0.64), (0.78, 0.64)]);
            line(&[(0.64, 0.50), (0.64, 0.78)]);
        }
        Icon::Chain => {
            // steps of lengths between two walls
            line(&[(0.12, 0.14), (0.12, 0.86)]);
            line(&[(0.88, 0.14), (0.88, 0.86)]);
            line(&[(0.12, 0.28), (0.56, 0.28)]);
            line(&[(0.48, 0.21), (0.56, 0.28), (0.48, 0.35)]);
            line(&[(0.56, 0.52), (0.32, 0.52)]);
            line(&[(0.40, 0.45), (0.32, 0.52), (0.40, 0.59)]);
            line(&[(0.32, 0.76), (0.88, 0.76)]);
            line(&[(0.80, 0.69), (0.88, 0.76), (0.80, 0.83)]);
        }
        Icon::Pocket => {
            // a block with a pocket sunk in its top
            closed(&[
                (0.10, 0.34),
                (0.30, 0.34),
                (0.30, 0.60),
                (0.70, 0.60),
                (0.70, 0.34),
                (0.90, 0.34),
                (0.90, 0.84),
                (0.10, 0.84),
            ]);
            fill(
                &[(0.10, 0.60), (0.90, 0.60), (0.90, 0.84), (0.10, 0.84)],
                soft,
            );
            line(&[(0.50, 0.10), (0.50, 0.48)]);
            line(&[(0.40, 0.38), (0.50, 0.48), (0.60, 0.38)]);
        }
        Icon::Sheet => {
            fill(
                &[(0.10, 0.62), (0.34, 0.44), (0.80, 0.44), (0.56, 0.62)],
                soft,
            );
            closed(&[(0.10, 0.62), (0.34, 0.44), (0.80, 0.44), (0.56, 0.62)]);
            line(&[(0.80, 0.44), (0.90, 0.18), (0.66, 0.36), (0.56, 0.62)]);
            line(&[(0.10, 0.62), (0.10, 0.70), (0.56, 0.70), (0.56, 0.62)]);
        }
        Icon::ToSheet => {
            closed(&[
                (0.10, 0.36),
                (0.46, 0.18),
                (0.88, 0.34),
                (0.88, 0.72),
                (0.50, 0.90),
                (0.10, 0.74),
            ]);
            line(&[(0.10, 0.36), (0.50, 0.54), (0.88, 0.34)]);
            line(&[(0.50, 0.54), (0.50, 0.90)]);
            let mouth = [(0.22, 0.36), (0.46, 0.25), (0.75, 0.35), (0.50, 0.47)];
            fill(&mouth, soft);
            thin_line(&[mouth[0], mouth[1], mouth[2], mouth[3], mouth[0]]);
        }
        Icon::LoftedSheet => {
            let side = [(0.08, 0.78), (0.46, 0.92), (0.50, 0.34), (0.34, 0.24)];
            fill(&side, soft);
            closed(&[(0.08, 0.78), (0.52, 0.64), (0.92, 0.76), (0.46, 0.92)]);
            closed(&[
                (0.34, 0.20),
                (0.42, 0.14),
                (0.56, 0.13),
                (0.68, 0.18),
                (0.68, 0.26),
                (0.58, 0.32),
                (0.44, 0.32),
                (0.34, 0.27),
            ]);
            line(&[(0.08, 0.78), (0.34, 0.24)]);
            line(&[(0.46, 0.92), (0.50, 0.32)]);
            line(&[(0.92, 0.76), (0.68, 0.22)]);
        }
        Icon::Harness => {
            // a trunk of wires with a branch, a connector at each end
            let box_at =
                |x: f32, y: f32| [(x, y), (x + 0.20, y), (x + 0.20, y + 0.24), (x, y + 0.24)];
            closed(&box_at(0.06, 0.52));
            closed(&box_at(0.74, 0.52));
            closed(&box_at(0.56, 0.10));
            line(&[(0.26, 0.60), (0.74, 0.60)]);
            line(&[(0.26, 0.68), (0.74, 0.68)]);
            line(&[(0.44, 0.60), (0.52, 0.48), (0.66, 0.44), (0.66, 0.34)]);
        }
        Icon::Hose => {
            // a hose from nut to nut, hanging between them
            let bow = |r: f32| -> Vec<(f32, f32)> {
                (0..=14)
                    .map(|i| {
                        let a = PI * i as f32 / 14.0;
                        (0.50 - r * a.cos(), 0.48 + 1.15 * r * a.sin())
                    })
                    .collect()
            };
            let (out, inner) = (bow(0.36), bow(0.20));
            let mut body = vec![(0.14, 0.34)];
            body.extend(&out);
            body.extend([(0.86, 0.34), (0.70, 0.34)]);
            body.extend(inner.iter().rev());
            body.push((0.30, 0.34));
            fill(&body, soft);
            line(&out);
            line(&inner);
            for x in [0.14, 0.86] {
                line(&[(x, 0.34), (x, 0.48)]);
            }
            for x in [0.30, 0.70] {
                line(&[(x, 0.34), (x, 0.48)]);
            }
            closed(&[(0.10, 0.12), (0.34, 0.12), (0.34, 0.34), (0.10, 0.34)]);
            closed(&[(0.66, 0.12), (0.90, 0.12), (0.90, 0.34), (0.66, 0.34)]);
        }
        Icon::Pipes => {
            // a flange, a pipe and its elbow
            let bow = |r: f32| -> Vec<(f32, f32)> {
                (0..=6)
                    .map(|i| {
                        let a = PI * 0.5 * i as f32 / 6.0;
                        (0.34 + r * a.sin(), 0.66 - r * a.cos())
                    })
                    .collect()
            };
            let (out, inner) = (bow(0.44), bow(0.20));
            let mut body = vec![(0.20, 0.22)];
            body.extend(&out);
            body.push((0.78, 0.80));
            body.push((0.54, 0.80));
            body.extend(inner.iter().rev());
            body.push((0.20, 0.46));
            fill(&body, soft);
            line(&[(0.20, 0.22), (0.34, 0.22)]);
            line(&[(0.20, 0.46), (0.34, 0.46)]);
            line(&out);
            line(&inner);
            line(&[(0.78, 0.66), (0.78, 0.80)]);
            line(&[(0.54, 0.66), (0.54, 0.80)]);
            closed(&[(0.10, 0.12), (0.20, 0.12), (0.20, 0.56), (0.10, 0.56)]);
            closed(&[(0.44, 0.80), (0.88, 0.80), (0.88, 0.90), (0.44, 0.90)]);
        }
        Icon::Skeleton | Icon::Frame => {
            let low = [(0.10, 0.70), (0.42, 0.88), (0.90, 0.72), (0.58, 0.56)];
            let up = |p: (f32, f32)| (p.0, p.1 - 0.42);
            let draw = |a: (f32, f32), b: (f32, f32)| match icon {
                Icon::Frame => {
                    // (a bar as two lines)
                    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
                    let l = dx.hypot(dy);
                    let (nx, ny) = (-0.035 * dy / l, 0.035 * dx / l);
                    fill(
                        &[
                            (a.0 + nx, a.1 + ny),
                            (b.0 + nx, b.1 + ny),
                            (b.0 - nx, b.1 - ny),
                            (a.0 - nx, a.1 - ny),
                        ],
                        soft,
                    );
                    thin_line(&[(a.0 + nx, a.1 + ny), (b.0 + nx, b.1 + ny)]);
                    thin_line(&[(a.0 - nx, a.1 - ny), (b.0 - nx, b.1 - ny)]);
                }
                _ => line(&[a, b]),
            };
            for i in 0..4 {
                let j = (i + 1) % 4;
                draw(up(low[i]), up(low[j]));
                draw(low[i], up(low[i]));
                if i < 2 || icon == Icon::Skeleton {
                    draw(low[i], low[j]);
                }
            }
        }
        Icon::Gusset => {
            // a plate between a post and a rail
            line(&[(0.16, 0.08), (0.16, 0.92)]);
            line(&[(0.36, 0.08), (0.36, 0.30)]);
            line(&[(0.36, 0.50), (0.36, 0.92)]);
            line(&[(0.92, 0.30), (0.36, 0.30)]);
            line(&[(0.36, 0.50), (0.92, 0.50)]);
            let plate = [
                (0.36, 0.50),
                (0.78, 0.50),
                (0.78, 0.58),
                (0.44, 0.90),
                (0.36, 0.90),
            ];
            fill(&plate, soft);
            closed(&plate);
        }
        Icon::EndPlate => {
            // a post on its foot
            line(&[(0.38, 0.08), (0.38, 0.62)]);
            line(&[(0.62, 0.08), (0.62, 0.62)]);
            let foot = [(0.30, 0.62), (0.94, 0.62), (0.70, 0.84), (0.06, 0.84)];
            fill(&foot, soft);
            closed(&foot);
            closed(&[(0.22, 0.74), (0.28, 0.71), (0.32, 0.74), (0.26, 0.77)]);
            closed(&[(0.68, 0.74), (0.74, 0.71), (0.78, 0.74), (0.72, 0.77)]);
        }
        Icon::Weld => {
            // two plates, and the bead in their corner
            closed(&[(0.06, 0.72), (0.94, 0.72), (0.94, 0.88), (0.06, 0.88)]);
            closed(&[(0.24, 0.12), (0.42, 0.12), (0.42, 0.72), (0.24, 0.72)]);
            let bead = [
                (0.42, 0.42),
                (0.58, 0.50),
                (0.68, 0.60),
                (0.72, 0.72),
                (0.42, 0.72),
            ];
            fill(&bead, soft);
            closed(&bead);
        }
        Icon::CutPlan => {
            // a bar parted into pieces, its rest hatched
            closed(&[(0.06, 0.34), (0.94, 0.34), (0.94, 0.66), (0.06, 0.66)]);
            for x in [0.32, 0.54, 0.72] {
                line(&[(x, 0.22), (x, 0.78)]);
            }
            fill(
                &[(0.06, 0.34), (0.32, 0.34), (0.32, 0.66), (0.06, 0.66)],
                soft,
            );
            thin_line(&[(0.76, 0.66), (0.90, 0.34)]);
            thin_line(&[(0.86, 0.66), (0.94, 0.48)]);
        }
        Icon::EdgeWall => {
            closed(&[(0.06, 0.80), (0.28, 0.62), (0.68, 0.62), (0.46, 0.80)]);
            let wall = [(0.46, 0.80), (0.68, 0.62), (0.68, 0.24), (0.46, 0.42)];
            fill(&wall, soft);
            closed(&wall);
            line(&[(0.88, 0.62), (0.88, 0.22)]);
            line(&[(0.79, 0.33), (0.88, 0.22), (0.97, 0.33)]);
        }
        Icon::BendLine => {
            closed(&[(0.06, 0.74), (0.24, 0.56), (0.56, 0.56), (0.38, 0.74)]);
            let up = [(0.38, 0.74), (0.56, 0.56), (0.92, 0.26), (0.74, 0.44)];
            fill(&up, soft);
            closed(&up);
            line(&[(0.30, 0.40), (0.36, 0.26), (0.52, 0.20)]);
            line(&[(0.42, 0.14), (0.54, 0.19), (0.47, 0.30)]);
        }
        Icon::SheetTabs => {
            let tabs = [
                (0.12, 0.10),
                (0.88, 0.10),
                (0.88, 0.44),
                (0.74, 0.44),
                (0.74, 0.62),
                (0.58, 0.62),
                (0.58, 0.44),
                (0.42, 0.44),
                (0.42, 0.62),
                (0.26, 0.62),
                (0.26, 0.44),
                (0.12, 0.44),
            ];
            closed(&tabs);
            closed(&[(0.06, 0.74), (0.94, 0.74), (0.94, 0.90), (0.06, 0.90)]);
            for x in [0.26, 0.58] {
                fill(
                    &[(x, 0.74), (x + 0.16, 0.74), (x + 0.16, 0.90), (x, 0.90)],
                    soft,
                );
                thin_line(&[(x, 0.74), (x, 0.90)]);
                thin_line(&[(x + 0.16, 0.74), (x + 0.16, 0.90)]);
            }
        }
        Icon::PunchForm => {
            closed(&[(0.05, 0.86), (0.30, 0.52), (0.95, 0.52), (0.70, 0.86)]);
            for (x, y) in [(0.24, 0.75), (0.35, 0.60)] {
                let hood = [
                    (x, y),
                    (x + 0.04, y - 0.07),
                    (x + 0.36, y - 0.07),
                    (x + 0.42, y),
                ];
                fill(&hood, soft);
                thin_line(&[hood[0], hood[1], hood[2], hood[3], hood[0]]);
            }
            line(&[(0.52, 0.08), (0.52, 0.36)]);
            line(&[(0.43, 0.26), (0.52, 0.37), (0.61, 0.26)]);
        }
        Icon::Unfold => {
            let square = [(0.34, 0.34), (0.66, 0.34), (0.66, 0.66), (0.34, 0.66)];
            fill(&square, soft);
            closed(&[
                (0.34, 0.08),
                (0.66, 0.08),
                (0.66, 0.34),
                (0.92, 0.34),
                (0.92, 0.66),
                (0.66, 0.66),
                (0.66, 0.92),
                (0.34, 0.92),
                (0.34, 0.66),
                (0.08, 0.66),
                (0.08, 0.34),
                (0.34, 0.34),
            ]);
            thin_line(&[square[0], square[1], square[2], square[3], square[0]]);
        }
        Icon::Move => {
            line(&[(0.5, 0.08), (0.5, 0.92)]);
            line(&[(0.08, 0.5), (0.92, 0.5)]);
            line(&[(0.38, 0.20), (0.5, 0.08), (0.62, 0.20)]);
            line(&[(0.38, 0.80), (0.5, 0.92), (0.62, 0.80)]);
            line(&[(0.20, 0.38), (0.08, 0.5), (0.20, 0.62)]);
            line(&[(0.80, 0.38), (0.92, 0.5), (0.80, 0.62)]);
        }
        // a wave between its axes
        Icon::Equation => {
            line(&[(0.12, 0.08), (0.12, 0.92)]);
            line(&[(0.04, 0.50), (0.94, 0.50)]);
            let wave: Vec<(f32, f32)> = (0..=24)
                .map(|k| {
                    let s = k as f32 / 24.0;
                    let up = (s * std::f32::consts::TAU).sin();
                    (0.12 + 0.76 * s, 0.50 - 0.34 * up)
                })
                .collect();
            line(&wave);
        }
        // a small square grown into a large one
        Icon::Scale => {
            line(&[
                (0.10, 0.56),
                (0.44, 0.56),
                (0.44, 0.90),
                (0.10, 0.90),
                (0.10, 0.56),
            ]);
            line(&[
                (0.10, 0.40),
                (0.10, 0.10),
                (0.90, 0.10),
                (0.90, 0.90),
                (0.60, 0.90),
            ]);
            line(&[(0.52, 0.48), (0.74, 0.26)]);
            line(&[(0.56, 0.26), (0.74, 0.26), (0.74, 0.44)]);
        }
        // a bar bent to one side
        Icon::Flex => {
            let arc = |r: f32| -> Vec<(f32, f32)> {
                (0..=12)
                    .map(|k| {
                        let a = k as f32 / 12.0 * std::f32::consts::FRAC_PI_2;
                        (0.90 - r * a.cos(), 0.56 - r * a.sin())
                    })
                    .collect()
            };
            let (outer, inner) = (arc(0.74), arc(0.40));
            line(&outer);
            line(&inner);
            line(&[(0.16, 0.56), (0.16, 0.92), (0.50, 0.92), (0.50, 0.56)]);
            line(&[outer[12], inner[12]]);
            line(&[outer[0], inner[0]]);
        }
        Icon::MoveFace => {
            cube(0.42, 0.50, 0.9);
            line(&[(0.42, 0.38), (0.42, 0.06)]);
            line(&[(0.32, 0.16), (0.42, 0.06), (0.52, 0.16)]);
        }
        Icon::Axes => {
            let c = (0.36, 0.62);
            for (p, q, r) in [
                ((0.36, 0.10), (0.28, 0.20), (0.44, 0.20)),
                ((0.90, 0.74), (0.78, 0.64), (0.75, 0.80)),
                ((0.10, 0.88), (0.12, 0.74), (0.25, 0.85)),
            ] {
                line(&[c, p]);
                line(&[q, p, r]);
            }
            fill(
                &[(0.44, 0.24), (0.82, 0.32), (0.82, 0.60), (0.44, 0.54)],
                soft,
            );
        }
        Icon::Mate => {
            fill(
                &[(0.10, 0.52), (0.90, 0.52), (0.90, 0.86), (0.10, 0.86)],
                soft,
            );
            closed(&[(0.10, 0.52), (0.90, 0.52), (0.90, 0.86), (0.10, 0.86)]);
            closed(&[(0.28, 0.12), (0.72, 0.12), (0.72, 0.36), (0.28, 0.36)]);
            thin_line(&[(0.5, 0.36), (0.5, 0.50)]);
            thin_line(&[(0.43, 0.44), (0.5, 0.51), (0.57, 0.44)]);
        }
        Icon::Copy => {
            closed(&[(0.14, 0.14), (0.64, 0.14), (0.64, 0.64), (0.14, 0.64)]);
            fill(
                &[(0.36, 0.36), (0.86, 0.36), (0.86, 0.86), (0.36, 0.86)],
                soft,
            );
            closed(&[(0.36, 0.36), (0.86, 0.36), (0.86, 0.86), (0.36, 0.86)]);
        }
        Icon::Explode => {
            fill(
                &[(0.38, 0.38), (0.62, 0.38), (0.62, 0.62), (0.38, 0.62)],
                soft,
            );
            closed(&[(0.38, 0.38), (0.62, 0.38), (0.62, 0.62), (0.38, 0.62)]);
            for (sx, sy) in [(-1.0f32, -1.0f32), (1.0, -1.0), (-1.0, 1.0), (1.0, 1.0)] {
                let p = |k: f32| (0.5 + sx * k, 0.5 + sy * k);
                line(&[p(0.20), p(0.40)]);
                line(&[
                    (0.5 + sx * 0.24, 0.5 + sy * 0.40),
                    p(0.40),
                    (0.5 + sx * 0.40, 0.5 + sy * 0.24),
                ]);
            }
        }
        Icon::Thicken => {
            line(&[(0.10, 0.34), (0.36, 0.22), (0.62, 0.34), (0.90, 0.22)]);
            line(&[(0.10, 0.78), (0.36, 0.66), (0.62, 0.78), (0.90, 0.66)]);
            line(&[(0.36, 0.32), (0.36, 0.56)]);
            line(&[(0.28, 0.48), (0.36, 0.56), (0.44, 0.48)]);
        }
        Icon::Trash => {
            line(&[(0.16, 0.26), (0.84, 0.26)]);
            line(&[(0.38, 0.26), (0.38, 0.14), (0.62, 0.14), (0.62, 0.26)]);
            line(&[(0.24, 0.26), (0.30, 0.88), (0.70, 0.88), (0.76, 0.26)]);
            thin_line(&[(0.43, 0.40), (0.44, 0.74)]);
            thin_line(&[(0.57, 0.40), (0.56, 0.74)]);
        }
        Icon::Up => line(&[(0.24, 0.62), (0.5, 0.36), (0.76, 0.62)]),
        Icon::Pencil => {
            closed(&[
                (0.14, 0.86),
                (0.20, 0.64),
                (0.68, 0.14),
                (0.86, 0.32),
                (0.36, 0.80),
            ]);
            line(&[(0.58, 0.24), (0.76, 0.42)]);
        }
        // the sketcher's icons are drawn above
        _ => {}
    }
}

/// A tool button: the icon (with its label under it when `label` is given) on a rounded
/// ground lit when hovered or `on`; greyed and inert when not `enabled`. `size` is the icon's.
pub fn button(
    ui: &mut egui::Ui,
    icon: Icon,
    label: Option<&str>,
    size: f32,
    on: bool,
    enabled: bool,
) -> Response {
    let pal = crate::ui::palette(ui.ctx());
    let font = egui::FontId::proportional(11.0);
    let galley = label.map(|t| {
        ui.painter()
            .layout(t.to_string(), font.clone(), pal.text, size * 3.2)
    });
    let w = galley
        .as_ref()
        .map_or(size + 12.0, |g| (g.size().x + 10.0).max(size + 14.0));
    let h = size + 10.0 + galley.as_ref().map_or(0.0, |g| g.size().y + 2.0);
    let sense = if enabled {
        Sense::click()
    } else {
        Sense::hover()
    };
    let (rect, resp) = ui.allocate_exact_size(Vec2::new(w, h), sense);
    if ui.is_rect_visible(rect) {
        let hovered = enabled && resp.hovered();
        let fill = if on {
            pal.accent_soft
        } else if hovered && resp.is_pointer_button_down_on() {
            pal.surface_active
        } else if hovered {
            pal.surface_hover
        } else {
            Color32::TRANSPARENT
        };
        ui.painter().rect_filled(rect, 7.0, fill);
        if on {
            ui.painter().rect_stroke(
                rect,
                7.0,
                Stroke::new(1.0, pal.accent),
                egui::StrokeKind::Inside,
            );
        }
        let color = if !enabled {
            pal.text_faint.gamma_multiply(0.6)
        } else if on {
            pal.accent
        } else {
            pal.text
        };
        let icon_rect = Rect::from_center_size(
            pos2(rect.center().x, rect.top() + 5.0 + size * 0.5),
            Vec2::splat(size),
        );
        paint(ui.painter(), icon_rect, icon, color);
        if let Some(g) = galley {
            let text_color = if enabled {
                pal.text_dim
            } else {
                pal.text_faint.gamma_multiply(0.6)
            };
            let at = pos2(rect.center().x - g.size().x * 0.5, icon_rect.bottom() + 3.0);
            ui.painter()
                .galley_with_override_text_color(at, g, text_color);
        }
    }
    resp
}

/// A row as wide as its place: the icon, then the name; lit when `on`.
pub fn row(ui: &mut egui::Ui, icon: Icon, name: &str, on: bool) -> Response {
    let enabled = ui.is_enabled();
    let pal = crate::ui::palette(ui.ctx());
    let text = if !enabled {
        pal.text_faint
    } else if on {
        pal.accent
    } else {
        pal.text
    };
    let galley =
        ui.painter()
            .layout_no_wrap(name.to_string(), egui::FontId::proportional(13.5), text);
    let w = ui.available_width().max(galley.size().x + 44.0);
    let (rect, resp) = ui.allocate_exact_size(Vec2::new(w, 28.0), Sense::click());
    let fill = if on {
        pal.accent_soft
    } else if resp.hovered() && enabled {
        pal.surface_hover
    } else {
        Color32::TRANSPARENT
    };
    ui.painter().rect_filled(rect, 6.0, fill);
    let at = Rect::from_center_size(pos2(rect.left() + 17.0, rect.center().y), Vec2::splat(18.0));
    paint(ui.painter(), at, icon, text);
    let y = rect.center().y - galley.size().y * 0.5;
    ui.painter()
        .galley(pos2(rect.left() + 34.0, y), galley, text);
    resp.widget_info(|| egui::WidgetInfo::labeled(egui::Role::Button, enabled, name));
    resp
}

/// Every icon, for the tests.
#[cfg(test)]
pub const ALL: [Icon; 176] = [
    Icon::Comment,
    Icon::People,
    Icon::Pen,
    Icon::ArrowMark,
    Icon::New,
    Icon::Open,
    Icon::Save,
    Icon::Import,
    Icon::Export,
    Icon::Undo,
    Icon::Redo,
    Icon::Box,
    Icon::Cylinder,
    Icon::Sphere,
    Icon::Cone,
    Icon::Torus,
    Icon::Freeform,
    Icon::Sketch,
    Icon::Plane,
    Icon::Fillet,
    Icon::Chamfer,
    Icon::Shell,
    Icon::Hole,
    Icon::Pattern,
    Icon::Mirror,
    Icon::Boolean,
    Icon::Split,
    Icon::SplitFace,
    Icon::FullRound,
    Icon::Thread,
    Icon::MeshSolid,
    Icon::Scan,
    Icon::ScanFaces,
    Icon::MeshRepair,
    Icon::Mold,
    Icon::Measure,
    Icon::Tolerance,
    Icon::Section,
    Icon::Interference,
    Icon::Motion,
    Icon::Zebra,
    Icon::Curvature,
    Icon::Draft,
    Icon::Fea,
    Icon::Deviation,
    Icon::Roughing,
    Icon::Turning,
    Icon::WireCut,
    Icon::Finishing,
    Icon::Drilling,
    Icon::Cut2d,
    Icon::Nesting,
    Icon::Simulate,
    Icon::Gcode,
    Icon::Tools,
    Icon::Drawing,
    Icon::Bom,
    Icon::Fit,
    Icon::Iso,
    Icon::Front,
    Icon::Top,
    Icon::Right,
    Icon::Ortho,
    Icon::Shaded,
    Icon::Edges,
    Icon::Grid,
    Icon::Render,
    Icon::Film,
    Icon::Brush,
    Icon::Settings,
    Icon::Search,
    Icon::Plugins,
    Icon::Record,
    Icon::Macro,
    Icon::ManyFiles,
    Icon::Help,
    Icon::Eye,
    Icon::EyeOff,
    Icon::Sun,
    Icon::Moon,
    Icon::Faces,
    Icon::EdgePick,
    Icon::Relief,
    Icon::Minkowski,
    Icon::Lattice,
    Icon::Parameters,
    Icon::Unify,
    Icon::Knit,
    Icon::NetPoints,
    Icon::Loft,
    Icon::Sweep,
    Icon::Component,
    Icon::StandardPart,
    Icon::Gear,
    Icon::Bearing,
    Icon::Chain,
    Icon::Changes,
    Icon::PanelLeft,
    Icon::PanelRight,
    Icon::Cursor,
    Icon::SkLine,
    Icon::SkRect,
    Icon::SkCircle,
    Icon::SkCircle3,
    Icon::SkArc,
    Icon::SkArc3,
    Icon::SkTangentArc,
    Icon::SkPolygon,
    Icon::SkSlot,
    Icon::SkSpline,
    Icon::SkEllipse,
    Icon::SkText,
    Icon::SkTrim,
    Icon::SkExtend,
    Icon::SkBreak,
    Icon::SkOffset,
    Icon::SkCloseGaps,
    Icon::SkTangentCircle,
    Icon::SkProject,
    Icon::SkPicture,
    Icon::SkConstruction,
    Icon::SkHorizontal,
    Icon::SkVertical,
    Icon::SkCoincident,
    Icon::SkFixed,
    Icon::SkParallel,
    Icon::SkPerpendicular,
    Icon::SkEqual,
    Icon::SkTangent,
    Icon::SkSmooth,
    Icon::SkFreeEnd,
    Icon::SkOnLine,
    Icon::SkMidpoint,
    Icon::SkConcentric,
    Icon::SkCollinear,
    Icon::SkDimension,
    Icon::SkArcLength,
    Icon::SkCombs,
    Icon::Check,
    Icon::Cross,
    Icon::Down,
    Icon::More,
    Icon::SketchXy,
    Icon::SketchXz,
    Icon::SketchYz,
    Icon::Pocket,
    Icon::Sheet,
    Icon::ToSheet,
    Icon::LoftedSheet,
    Icon::Pipes,
    Icon::Hose,
    Icon::Harness,
    Icon::Skeleton,
    Icon::Frame,
    Icon::Gusset,
    Icon::EndPlate,
    Icon::Weld,
    Icon::CutPlan,
    Icon::EdgeWall,
    Icon::BendLine,
    Icon::SheetTabs,
    Icon::PunchForm,
    Icon::Unfold,
    Icon::MoveFace,
    Icon::Move,
    Icon::Axes,
    Icon::Mate,
    Icon::Copy,
    Icon::Explode,
    Icon::Thicken,
    Icon::Scale,
    Icon::Flex,
    Icon::Equation,
    Icon::Trash,
    Icon::Pencil,
    Icon::Up,
];

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_icon_draws_something_of_its_own() {
        let ctx = egui::Context::default();
        for icon in ALL {
            let mut out = ctx.run_pass(Default::default(), |ctx| {
                let painter = ctx.layer_painter(egui::LayerId::background());
                let rect = Rect::from_min_size(Pos2::ZERO, Vec2::splat(24.0));
                paint(&painter, rect, icon, Color32::WHITE);
            });
            // (no renderer takes the font texture here; epaint asserts, in debug builds,
            // that a frame's texture changes are not dropped unseen)
            out.textures_delta.clear();
            assert!(!out.shapes.is_empty(), "{icon:?} draws nothing");
        }
        let names: std::collections::HashSet<String> =
            ALL.iter().map(|i| format!("{i:?}")).collect();
        assert_eq!(names.len(), ALL.len(), "an icon listed twice");
    }
}
