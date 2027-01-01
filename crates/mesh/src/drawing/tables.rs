//! The tables of a sheet: how one is drawn, the holes of a view and the revisions.

use super::annotate::{
    begin_item, end_item, hole_axis, hole_ends, label, line, overlaps, rect, text, text_width, Ctx,
    TEXT,
};
use super::{fmt_num, Annotations, Feature, Kind, Sheet, Text, View};
use nurbix_nurbs::Vec3;

/// The height of a row and of what is written in it; the least it is made to fit.
pub(super) const ROW: f64 = 6.0;
const HIGH: f64 = 3.0;
const LEAST: f64 = 2.0;

/// The width of the table of revisions: the title block's.
pub(super) const REVISIONS: f64 = 120.0;

/// A column of a table: what stands over it, its width, and whether its cells are centred.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Col(pub &'static str, pub f64, pub bool);

/// A table with its right edge at `x1`, its header along `y` and the rows upwards from there,
/// or downwards. What is too long for its cell is written smaller, then cut.
pub(super) fn draw(
    sheet: &mut Sheet,
    cols: &[Col],
    rows: &[Vec<String>],
    [x1, y]: [f64; 2],
    up: bool,
) {
    let way = if up { 1.0 } else { -1.0 };
    let x0 = x1 - cols.iter().map(|c| c.1).sum::<f64>();
    let end = y + way * ROW * (rows.len() + 1) as f64;
    rect(sheet, [x0, y.min(end)], [x1, y.max(end)]);
    sheet.rooms.push([x0, y.min(end), x1, y.max(end)]);
    for k in 1..=rows.len() {
        let at = y + way * ROW * k as f64;
        line(sheet, [x0, at], [x1, at], Kind::Thin);
    }
    let mut x = x0;
    for (i, Col(head, wide, centred)) in cols.iter().enumerate() {
        if i > 0 {
            line(sheet, [x, y], [x, end], Kind::Thin);
        }
        let cells = std::iter::once(*head).chain(rows.iter().map(|r| r[i].as_str()));
        for (k, cell) in cells.enumerate() {
            let low = y + way * ROW * k as f64 - if up { 0.0 } else { ROW };
            let room = wide - 2.0;
            let height = (room / text_width(cell, 1.0).max(1e-9)).clamp(LEAST, HIGH);
            let most = (room / text_width("0", height) + 1e-9).floor() as usize;
            let said = if cell.chars().count() <= most {
                cell.to_string()
            } else {
                let cut: String = cell.chars().take(most.saturating_sub(1)).collect();
                format!("{cut}…")
            };
            sheet.texts.push(Text {
                at: [
                    if *centred { x + 0.5 * wide } else { x + 1.5 },
                    low + 0.5 * (ROW - height) + 0.4,
                ],
                height,
                text: said,
                centred: *centred,
                angle: 0.0,
            });
        }
        x += wide;
    }
}

/// A row of the table of holes: the hole's tag on the view, how far it is from the origin and
/// what it is.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct HoleRow {
    pub tag: String,
    pub at: [f64; 2],
    pub size: String,
    /// Its position tolerance.
    pub position: String,
    /// The hole among the features.
    pub feature: usize,
    /// Where it is, its radius, and that of the widest circle about it.
    centre: Vec3,
    radius: f64,
    wide: f64,
}

/// The holes of one view in a table.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Holes {
    pub view: usize,
    /// What the places are measured from, in the view.
    pub origin: [f64; 2],
    pub rows: Vec<HoleRow>,
}

/// The letters of a kind of hole: A, B … Z, AA, AB … (without I, O and Q).
fn letters(mut k: usize) -> String {
    const ALL: &[u8] = b"ABCDEFGHJKLMNPRSTUVWXYZ";
    let mut out = String::new();
    loop {
        out.insert(0, ALL[k % ALL.len()] as char);
        if k < ALL.len() {
            return out;
        }
        k = k / ALL.len() - 1;
    }
}

/// Take the holes of the view the annotations ask for out of the callouts, into a table.
pub(super) fn list_holes(ctx: &mut Ctx, views: &[View]) {
    let Some(want) = ctx.ann.hole_table.as_deref() else {
        return;
    };
    let feats = &ctx.ann.features;
    let notes = &ctx.ann.holes;
    // the round holes seen end-on in the view `i`, from this side or the other
    let of = |i: usize| -> Vec<(usize, String)> {
        let along = |j: &usize| views[*j].dir.dot(views[i].dir).abs() > 1.0 - 1e-6;
        (0..views.len())
            .filter(along)
            .flat_map(|j| &ctx.callouts[j])
            .filter(|fi| hole_axis(&feats[**fi]).is_some())
            .map(|fi| (*fi, label(&feats[*fi], feats, notes)))
            .filter(|(_, said)| !said.is_empty())
            .collect()
    };
    let able = |i: &usize| ctx.principal[*i].is_some() && !ctx.cut[*i];
    let found = (0..views.len())
        .filter(able)
        .filter(|i| want.is_empty() || views[*i].name == want)
        .map(|i| (i, of(i)))
        .filter(|(_, l)| !l.is_empty())
        // (the first of those with as many)
        .reduce(|a, b| if b.1.len() > a.1.len() { b } else { a });
    let Some((vi, listed)) = found else { return };
    let v = &views[vi];
    let origin = [ctx.base(vi, 0, v.right), ctx.base(vi, 1, v.up)];
    let mut rows: Vec<HoleRow> = (listed.into_iter())
        .filter_map(|(fi, size)| {
            let (a, _, radius, ..) = hole_axis(&feats[fi])?;
            let (sink, bore) = hole_ends(&feats[fi], feats);
            Some(HoleRow {
                feature: fi,
                tag: String::new(),
                at: [a.dot(v.right) - origin[0], a.dot(v.up) - origin[1]],
                size,
                position: ctx.position[fi].as_ref().map_or(String::new(), |f| {
                    let datums: String = f.datums.iter().map(|d| format!(" {}", d.0)).collect();
                    let round = if f.round { "Ø" } else { "" };
                    format!("{round}{}{datums}", fmt_num(f.zone))
                }),
                centre: a,
                radius,
                wide: [sink, bore]
                    .iter()
                    .flatten()
                    .map(|e| e.0)
                    .fold(radius, f64::max),
            })
        })
        .collect();
    // kind by kind, the smallest first; those of a kind from left to right, then upwards
    let near = |x: f64| (x * 1e4).round();
    rows.sort_by(|a, b| {
        (near(a.radius).total_cmp(&near(b.radius)))
            .then_with(|| a.size.cmp(&b.size))
            .then(near(a.at[0]).total_cmp(&near(b.at[0])))
            .then(near(a.at[1]).total_cmp(&near(b.at[1])))
    });
    let (mut kind, mut n) = (0, 0);
    for i in 0..rows.len() {
        if i > 0 && rows[i].size != rows[i - 1].size {
            (kind, n) = (kind + 1, 0);
        }
        n += 1;
        rows[i].tag = format!("{}{n}", letters(kind));
    }
    let hole = |f: &Feature| match f {
        Feature::Cone { hole, .. } => *hole,
        f => hole_axis(f).is_some(),
    };
    let (feats, notes) = (feats.clone(), notes.clone());
    for (j, of) in ctx.callouts.iter_mut().enumerate() {
        if views[j].dir.dot(v.dir).abs() > 1.0 - 1e-6 {
            // (with what belongs to them: a counterbore, a countersink)
            of.retain(|fi| {
                let f = &feats[*fi];
                !hole(f) || (hole_axis(f).is_none() && !label(f, &feats, &notes).is_empty())
            });
        }
    }
    ctx.holes = Some(Holes {
        view: vi,
        origin,
        rows,
    });
}

/// The tags of the holes in the table on their view of `size` (sheet mm), and its origin.
pub(super) fn tags(
    sh: &mut Sheet,
    holes: &Holes,
    s: f64,
    size: [f64; 2],
    v: &View,
    map: &dyn Fn(Vec3) -> [f64; 2],
) {
    let circles: Vec<([f64; 2], f64)> = (holes.rows.iter())
        .map(|r| (map(r.centre), r.wide * s))
        .collect();
    let mut taken: Vec<[f64; 4]> = Vec::new();
    let segments: Vec<[[f64; 2]; 2]> = sh.lines.iter().map(|l| [l.a, l.b]).collect();
    for (r, (c, radius)) in holes.rows.iter().zip(&circles) {
        let half = [0.5 * text_width(&r.tag, TEXT), 0.5 * TEXT];
        // beside the hole where the least is in the way, the nearer the better
        let places = [0.0, 2.5, 5.0].into_iter().flat_map(|out| {
            [[1.0, 1.0], [-1.0, 1.0], [1.0, -1.0], [-1.0, -1.0]].map(|q: [f64; 2]| {
                let from = (radius + 0.6 + out) * std::f64::consts::FRAC_1_SQRT_2;
                [0, 1].map(|k| c[k] + q[k] * (from + half[k]))
            })
        });
        let best = places
            .enumerate()
            .map(|(rank, p)| {
                let b = [
                    p[0] - half[0],
                    p[1] - half[1],
                    p[0] + half[0],
                    p[1] + half[1],
                ];
                let tags = taken.iter().filter(|t| overlaps(t, &b)).count();
                let others = circles.iter().filter(|(c, r)| round_in(*c, *r, &b)).count();
                let lines = segments.iter().filter(|l| crosses(l, &b)).count();
                let bad = 100.0 * tags as f64 + 10.0 * others as f64 + 4.0 * lines as f64;
                (bad + rank as f64, p, b)
            })
            .min_by(|a, b| a.0.total_cmp(&b.0));
        let Some((_, p, b)) = best else { continue };
        if begin_item(sh, &format!("T{}", r.tag), false, false).is_none() {
            continue;
        }
        text(sh, [p[0], b[1]], &r.tag, true, 0.0);
        end_item(sh);
        taken.push(b);
    }
    // where they are measured from, written off the corner
    if begin_item(sh, "T0", false, false).is_none() {
        return;
    }
    let o = [0, 1].map(|k| (holes.origin[k] - v.min[k]) * s);
    for i in 0..12 {
        let at = |i: usize| {
            let t = std::f64::consts::TAU * i as f64 / 12.0;
            [o[0] + 0.9 * t.cos(), o[1] + 0.9 * t.sin()]
        };
        line(sh, at(i), at(i + 1), Kind::Thin);
    }
    let away = [0, 1].map(|k| if o[k] > 0.5 * size[k] { 1.0 } else { -1.0 });
    let knee = [o[0] + 3.5 * away[0], o[1] + 3.5 * away[1]];
    let from = [0, 1].map(|k| o[k] + 0.9 * std::f64::consts::FRAC_1_SQRT_2 * away[k]);
    line(sh, from, knee, Kind::Thin);
    let said = "X0 Y0";
    let c = knee[0] + away[0] * (0.8 + 0.5 * text_width(said, TEXT));
    text(sh, [c, knee[1] - 0.5 * TEXT], said, true, 0.0);
    end_item(sh);
}

/// Whether the circle about `c` runs through the box `b`, or lies in it.
fn round_in(c: [f64; 2], r: f64, b: &[f64; 4]) -> bool {
    let near = [c[0].clamp(b[0], b[2]) - c[0], c[1].clamp(b[1], b[3]) - c[1]];
    near[0].hypot(near[1]) < r + 0.3
}

/// Whether the segment `l` runs through the box `b`.
pub(super) fn crosses(l: &[[f64; 2]; 2], b: &[f64; 4]) -> bool {
    let (mut t0, mut t1) = (0.0f64, 1.0f64);
    for k in 0..2 {
        let (p, d) = (l[0][k], l[1][k] - l[0][k]);
        if d.abs() < 1e-12 {
            if p < b[k] || p > b[k + 2] {
                return false;
            }
            continue;
        }
        let (u, w) = ((b[k] - p) / d, (b[k + 2] - p) / d);
        t0 = t0.max(u.min(w));
        t1 = t1.min(u.max(w));
    }
    t0 < t1
}

impl Holes {
    /// The table's columns as wide as what is in them, at least `least` together and at most
    /// `most`.
    pub(super) fn cols(&self, least: f64, most: f64) -> Vec<Col> {
        let wide = |f: &dyn Fn(&HoleRow) -> &str| {
            let long = self.rows.iter().map(|r| text_width(f(r), HIGH));
            long.fold(0.0, f64::max) + 3.5
        };
        let mut cols = vec![
            Col("HOLE", 14.0, true),
            Col("X", 20.0, true),
            Col("Y", 20.0, true),
            Col("SIZE", wide(&|r| &r.size).max(30.0), false),
        ];
        if self.rows.iter().any(|r| !r.position.is_empty()) {
            cols.push(Col("POSITION", wide(&|r| &r.position).max(24.0), false));
        }
        let all: f64 = cols.iter().map(|c| c.1).sum();
        cols[3].1 += (least - all).max(0.0);
        let k = (most / all.max(least)).min(1.0);
        cols.iter_mut().for_each(|c| c.1 *= k);
        cols
    }

    pub(super) fn cells(&self) -> Vec<Vec<String>> {
        let position = self.rows.iter().any(|r| !r.position.is_empty());
        (self.rows.iter())
            .map(|r| {
                let mut row = vec![
                    r.tag.clone(),
                    fmt_num(r.at[0]),
                    fmt_num(r.at[1]),
                    r.size.clone(),
                ];
                row.extend(position.then(|| r.position.clone()));
                row
            })
            .collect()
    }
}

/// How high the tables in the upper right corner are, with a little room under each: the
/// revisions, under them the bends, under these the pieces of frames.
fn corner_stack(ann: &Annotations) -> [f64; 3] {
    let high = |n: usize| match n {
        0 => 0.0,
        n => ROW * (n + 1) as f64 + 5.0,
    };
    [
        high(ann.revisions.len()),
        high(if ann.bend_table { ann.bends.len() } else { 0 }),
        high(super::cuts::listed(ann).len()),
    ]
}

/// How high they are together; nothing without any.
pub(super) fn corner_high(ann: &Annotations) -> f64 {
    corner_stack(ann).iter().sum()
}

/// The table of bends, under that of the revisions.
pub(super) fn bends(sheet: &mut Sheet, ann: &Annotations) {
    if let Some((cols, rows)) = super::bends::table(ann) {
        let corner = [
            sheet.width - 10.0,
            sheet.height - 10.0 - corner_stack(ann)[0],
        ];
        draw(sheet, &cols, &rows, corner, false);
    }
}

/// The table of what members are cut from, under both.
pub(super) fn cuts(sheet: &mut Sheet, ann: &Annotations) {
    if let Some((cols, rows)) = super::cuts::table(ann) {
        let [a, b, _] = corner_stack(ann);
        let corner = [sheet.width - 10.0, sheet.height - 10.0 - a - b];
        draw(sheet, &cols, &rows, corner, false);
    }
}

/// The table of revisions, in the sheet's upper right corner.
pub(super) fn revisions(sheet: &mut Sheet, ann: &Annotations) {
    if ann.revisions.is_empty() {
        return;
    }
    let cols = [
        Col("REV", 12.0, true),
        Col("DESCRIPTION", REVISIONS - 62.0, false),
        Col("DATE", 24.0, true),
        Col("BY", 26.0, false),
    ];
    let rows: Vec<Vec<String>> = (ann.revisions.iter())
        .map(|r| {
            [&r.mark, &r.what, &r.date, &r.by]
                .map(|t| t.trim().to_string())
                .into()
        })
        .collect();
    let corner = [sheet.width - 10.0, sheet.height - 10.0];
    draw(sheet, &cols, &rows, corner, false);
}
