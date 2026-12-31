//! The bends of a flat pattern on its drawing: their lines as centre lines, on each what is
//! bent there (`UP 90° R2`), or a tag and a table of them.

use super::annotate::{begin_item, end_item, line, text, text_width, TEXT};
use super::tables::{crosses, Col, REVISIONS};
use super::{fmt_num, Annotations, CircArc, Kind, Line, Sheet, View};
use nurbix_nurbs::Vec3;

/// A bend of a flat sheet as it is drawn.
#[derive(Clone, Debug, PartialEq)]
pub struct BendNote {
    /// Its middle line, in as many stretches as what is cut out leaves.
    pub lines: Vec<[Vec3; 2]>,
    /// The side it is told of from, and the thickness of the sheet.
    pub up: Vec3,
    pub thickness: f64,
    /// In degrees; positive towards `up`.
    pub angle: f64,
    /// The inside radius, and the flat length it takes.
    pub radius: f64,
    pub allowance: f64,
}

impl BendNote {
    fn long(&self) -> f64 {
        self.lines.iter().map(|l| (l[1] - l[0]).length()).sum()
    }

    /// Up or down as seen in a view along `dir`, and how far.
    fn way(&self, dir: Vec3) -> &'static str {
        if (self.angle > 0.0) == (self.up.dot(dir) < 0.0) {
            "UP"
        } else {
            "DOWN"
        }
    }
}

fn plain(x: f64) -> String {
    fmt_num((x * 100.0).round() / 100.0)
}

/// Whether a line of the view lies on the middle of a bend: the faces of a flat pattern are
/// parted there.
pub(super) fn on_bend(l: &Line, v: &View, ann: &Annotations) -> bool {
    let near = 1e-4 * (v.max[0] - v.min[0]).hypot(v.max[1] - v.min[1]);
    // (the lines on both faces of the sheet)
    let all = ann.bends.iter().flat_map(|b| {
        let through = [Vec3::ZERO, b.up * -b.thickness];
        let on = |l: &[Vec3; 2], d: Vec3| l.map(|p| p + d);
        (b.lines.iter()).flat_map(move |l| through.map(|d| on(l, d)))
    });
    all.into_iter().any(|b| {
        let [a, c] = b.map(|p| [p.dot(v.right), p.dot(v.up)]);
        let d = [c[0] - a[0], c[1] - a[1]];
        let len = d[0].hypot(d[1]);
        len > near
            && [l.a, l.b].iter().all(|p| {
                let q = [p[0] - a[0], p[1] - a[1]];
                let along = (q[0] * d[0] + q[1] * d[1]) / len;
                let off = (q[0] * d[1] - q[1] * d[0]) / len;
                off.abs() <= near && along >= -near && along <= len + near
            })
    })
}

/// The tag of bend `i`, or what is bent there.
fn said(ann: &Annotations, i: usize, dir: Vec3) -> String {
    if ann.bend_table {
        return format!("B{}", i + 1);
    }
    let b = &ann.bends[i];
    format!(
        "{} {}° R{}",
        b.way(dir),
        plain(b.angle.abs()),
        plain(b.radius)
    )
}

/// The notes of the bends seen square on in the view `v`, along their lines where the least is
/// in the way.
pub(super) fn notes(sh: &mut Sheet, v: &View, ann: &Annotations, map: &dyn Fn(Vec3) -> [f64; 2]) {
    let seen = |b: &BendNote| b.up.dot(v.dir).abs() > 1.0 - 1e-6;
    if !ann.bends.iter().any(seen) {
        return;
    }
    let mut lines: Vec<[[f64; 2]; 2]> = (sh.lines.iter())
        .filter(|l| l.kind == Kind::Visible)
        .map(|l| [l.a, l.b])
        .collect();
    let bow = |a: &CircArc| -> Vec<[[f64; 2]; 2]> {
        let at = |i: usize| {
            let u = a.a0 + (a.a1 - a.a0) * i as f64 / 16.0;
            [a.c[0] + a.r * u.cos(), a.c[1] + a.r * u.sin()]
        };
        (0..16).map(|i| [at(i), at(i + 1)]).collect()
    };
    lines.extend(sh.arcs.iter().flat_map(bow));
    for (i, b) in ann.bends.iter().enumerate().filter(|(_, b)| seen(b)) {
        for l in &b.lines {
            line(sh, map(l[0]), map(l[1]), Kind::Center);
        }
        let longest = (b.lines.iter()).max_by(|a, b| {
            let long = |l: &[Vec3; 2]| (l[1] - l[0]).length();
            long(a).total_cmp(&long(b))
        });
        let Some([p, q]) = longest.map(|l| l.map(map)) else {
            continue;
        };
        let said = said(ann, i, v.dir);
        let (dx, dy) = (q[0] - p[0], q[1] - p[1]);
        // (read from below, or from the right when it runs up the sheet)
        let mut turn = dy.atan2(dx).to_degrees();
        if turn > 90.0 + 1e-6 {
            turn -= 180.0;
        } else if turn <= -90.0 + 1e-6 {
            turn += 180.0;
        }
        let (sin, cos) = turn.to_radians().sin_cos();
        let half = 0.5 * text_width(&said, TEXT);
        let box_at = |c: [f64; 2]| {
            let ends = [
                [-half, -0.3 * TEXT],
                [half, TEXT],
                [-half, TEXT],
                [half, -0.3 * TEXT],
            ];
            ends.map(|e| {
                [
                    c[0] + e[0] * cos - e[1] * sin,
                    c[1] + e[0] * sin + e[1] * cos,
                ]
            })
            .into_iter()
            .fold([f64::MAX, f64::MAX, f64::MIN, f64::MIN], |b, p| {
                [
                    b[0].min(p[0]),
                    b[1].min(p[1]),
                    b[2].max(p[0]),
                    b[3].max(p[1]),
                ]
            })
        };
        let place = |t: f64| [p[0] + dx * t - 0.9 * sin, p[1] + dy * t + 0.9 * cos];
        let best = [0.5, 0.35, 0.65, 0.2, 0.8]
            .into_iter()
            .enumerate()
            .map(|(rank, t)| {
                let r = box_at(place(t));
                let hit = lines.iter().filter(|l| crosses(l, &r)).count();
                let over = (sh.clear.iter()).filter(|c| super::annotate::overlaps(c, &r));
                (10 * (hit + over.count()) + rank, place(t))
            })
            .min_by_key(|(bad, _)| *bad);
        let Some((_, at)) = best else { continue };
        if begin_item(sh, &format!("B{said}"), false, false).is_none() {
            continue;
        }
        text(sh, at, &said, true, turn);
        end_item(sh);
        sh.clear.push(box_at(at));
    }
}

/// The columns of the table, as wide together as the title block.
const COLS: [Col; 6] = [
    Col("BEND", 16.0, true),
    Col("WAY", 18.0, true),
    Col("ANGLE", 20.0, true),
    Col("RADIUS", 20.0, true),
    Col("LENGTH", 22.0, true),
    Col("TAKES", REVISIONS - 96.0, true),
];

/// The table of bends when it is asked for: seen as the flat pattern is, from its upper side.
pub(super) fn table(ann: &Annotations) -> Option<([Col; 6], Vec<Vec<String>>)> {
    if !ann.bend_table || ann.bends.is_empty() {
        return None;
    }
    let rows = ann.bends.iter().enumerate().map(|(i, b)| {
        vec![
            format!("B{}", i + 1),
            b.way(-b.up).to_string(),
            format!("{}°", plain(b.angle.abs())),
            plain(b.radius),
            plain(b.long()),
            plain(b.allowance),
        ]
    });
    Some((COLS, rows.collect()))
}
