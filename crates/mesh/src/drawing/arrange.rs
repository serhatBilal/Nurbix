//! Where the views of a sheet go: their scale and places, with room for what is written on
//! them.

use super::annotate::{annotate_view, bbox, Ctx};
use super::tables::{self, Col, ROW};
use super::{given, scale_label, Annotations, Scaled, Side, View};

/// Where the views go: the scale of the sheet and of the isometric view, and the place of
/// each view's lower left corner.
pub(super) struct Placement {
    pub scale: f64,
    pub iso_scale: f64,
    pub origins: Vec<[f64; 2]>,
}

/// The standard scales, largest first.
pub(super) const SCALES: [f64; 15] = [
    50.0, 20.0, 10.0, 5.0, 2.0, 1.0, 0.5, 0.2, 0.1, 0.05, 0.02, 0.01, 0.005, 0.002, 0.001,
];

/// Room between views with what is written on them (mm).
const GAP: f64 = 12.0;

/// Height of the title block, and of the block of fields filled in by hand.
pub(super) const FIELDS: f64 = 32.0;

/// Whether any field of the title block is filled in.
pub(super) fn has_fields(ann: &Annotations) -> bool {
    let t = &ann.title;
    let all = [
        &t.drawn_by,
        &t.date,
        &t.material,
        &t.number,
        &t.approved,
        revision(ann),
    ];
    all.iter().any(|v| !v.trim().is_empty())
}

/// The revision written in the title block: the last of the table where none is given.
pub(super) fn revision(ann: &Annotations) -> &String {
    let own = &ann.title.revision;
    match ann.revisions.last().filter(|_| own.trim().is_empty()) {
        Some(r) => &r.mark,
        None => own,
    }
}

/// How high the block of fields stands on the title block: nothing when there is room for it
/// beside.
pub(super) fn fields_above(ann: &Annotations) -> f64 {
    if has_fields(ann) && ann.format.size()[0] < 20.0 + 120.0 + 84.0 {
        FIELDS
    } else {
        0.0
    }
}

/// How high the notes given to the whole part stand on the title block.
pub(super) fn notes_high(ann: &Annotations) -> f64 {
    match given::notes(ann).len() {
        0 => 0.0,
        n => given::NOTE_STEP * n as f64 + 2.0,
    }
}

/// The rows of the list over the title block: the parts of an assembly, or the holes of a part.
fn listed(ctx: &Ctx) -> usize {
    match &ctx.holes {
        Some(t) => t.rows.len(),
        None => ctx.ann.parts.len(),
    }
}

/// The drawing area for `ctx`: inside the border, above the title block and the list and the
/// notes when there are any.
fn area_for(ctx: &Ctx) -> [f64; 4] {
    let ann = ctx.ann;
    let [w, h] = ann.format.size();
    let (y0, y1) = (10.0 + FIELDS + 5.0 + fields_above(ann), h - 15.0);
    let mut list = notes_high(ann);
    if listed(ctx) > 0 {
        list += ROW * (list_columns(ctx)[0] + 1) as f64;
    }
    [15.0, (y0 + list).min((y1 - 60.0).max(y0)), w - 15.0, y1]
}

/// How wide the list is at least (as the title block).
const LIST_WIDE: f64 = 120.0;

/// The columns of the parts list.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Column {
    Item,
    Qty,
    Number,
    Part,
    Description,
    Material,
}

/// The columns of the parts list with their widths: a column for the part numbers and one for
/// the descriptions where there are any, to the left of the title block where the paper has
/// room, else the others made narrower.
pub(super) fn parts_wide(ctx: &Ctx) -> Vec<(Column, Col)> {
    let ann = ctx.ann;
    let any =
        |f: &dyn Fn(&super::PartRow) -> &str| ann.parts.iter().any(|p| !f(p).trim().is_empty());
    let mut columns = vec![
        (Column::Item, Col("ITEM", 12.0, true)),
        (Column::Qty, Col("QTY", 12.0, true)),
    ];
    if any(&|p| &p.number) {
        columns.push((Column::Number, Col("PART NO.", 28.0, false)));
    }
    columns.push((Column::Part, Col("PART", 66.0, false)));
    if any(&|p| &p.description) {
        columns.push((Column::Description, Col("DESCRIPTION", 42.0, false)));
    }
    columns.push((Column::Material, Col("MATERIAL", 30.0, false)));
    let all: f64 = columns.iter().map(|c| c.1 .1).sum();
    let room = ann.format.size()[0] - 20.0;
    let wide = match all * list_columns(ctx).len() as f64 <= room {
        true => all,
        false => LIST_WIDE,
    };
    // (the numbers of the items stay as wide as they are)
    let k = (wide - 24.0) / (all - 24.0);
    columns[2..].iter_mut().for_each(|c| c.1 .1 *= k);
    columns
}

/// The columns of the table of holes with their widths.
pub(super) fn holes_wide(ctx: &Ctx) -> Vec<Col> {
    let room = ctx.ann.format.size()[0] - 20.0;
    let most = room / list_columns(ctx).len() as f64;
    let holes = ctx.holes.as_ref();
    holes.map_or(Vec::new(), |t| t.cols(LIST_WIDE, most))
}

/// The rows of the list in each of its columns, from the title block: more than one where the
/// paper is not high enough for all of them.
pub(super) fn list_columns(ctx: &Ctx) -> Vec<usize> {
    let ann = ctx.ann;
    let foot = 10.0 + FIELDS + fields_above(ann) + notes_high(ann);
    let high = ann.format.size()[1] - 10.0 - tables::corner_high(ann) - foot;
    let most = ((high / ROW).floor() as usize).saturating_sub(1).max(1);
    let n = listed(ctx);
    (0..n.div_ceil(most).max(1))
        .map(|k| n.saturating_sub(k * most).min(most))
        .collect()
}

/// Where the views may go: over the title block and the list, or, where there is one, beside
/// it; under the table of revisions or beside that.
fn areas(ctx: &Ctx) -> Vec<[f64; 4]> {
    let ann = ctx.ann;
    let over = area_for(ctx);
    let [w, h] = ann.format.size();
    let all = if listed(ctx) == 0 {
        vec![over]
    } else {
        let fields = has_fields(ann) && fields_above(ann) == 0.0;
        let y0 = if fields { 10.0 + FIELDS + 5.0 } else { 15.0 };
        let columns = list_columns(ctx);
        let wide: f64 = match ctx.holes {
            Some(_) => holes_wide(ctx).iter().map(|c| c.1).sum(),
            None => parts_wide(ctx).iter().map(|c| c.1 .1).sum(),
        };
        let x1 = w - 10.0 - wide * columns.len() as f64 - 8.0;
        let beside = [15.0, y0, x1, h - 15.0];
        let top = 10.0 + FIELDS + fields_above(ann) + notes_high(ann);
        let clear = over[1] >= top + ROW * (columns[0] + 1) as f64;
        match (clear, x1 - 15.0 >= 60.0) {
            (true, true) => vec![over, beside],
            (false, true) => vec![beside],
            _ => vec![over],
        }
    };
    let high = tables::corner_high(ann);
    if high == 0.0 {
        return all;
    }
    let (top, side) = (h - 10.0 - high, w - 10.0 - tables::REVISIONS - 8.0);
    let mut out = Vec::new();
    for a in &all {
        if a[2] <= side {
            out.push(*a);
            continue;
        }
        if top - a[1] >= 60.0 {
            out.push([a[0], a[1], a[2], a[3].min(top)]);
        }
        if side - a[0] >= 60.0 {
            out.push([a[0], a[1], side, a[3]]);
        }
    }
    if out.is_empty() {
        out.push(all[0]);
    }
    out
}

/// The scale and the label of the view `v`.
pub(super) fn view_scale(v: &View, scale: f64, iso_scale: f64) -> (f64, String) {
    let name = v.name.to_uppercase();
    let (s, said) = match v.scaled {
        Scaled::Times(f) => (scale * f, true),
        Scaled::Fixed(s) => (s, s != scale),
        Scaled::Sheet if v.name == Side::Isometric.name() => (iso_scale, iso_scale != scale),
        Scaled::Sheet => (scale, false),
    };
    if said {
        (s, format!("{name} ({})", scale_label(s)))
    } else {
        (s, name)
    }
}

/// The scales the isometric view may have beside others at `scale`: the same or one or two
/// steps smaller.
fn iso_scales(scale: f64) -> impl Iterator<Item = f64> {
    let smaller = SCALES.into_iter().filter(move |s| *s < scale).take(2);
    std::iter::once(scale).chain(smaller)
}

/// The places of the usual sheet: front, top, left, isometric, section, detail, auxiliary,
/// broken.
const SLOTS: usize = 8;

/// The views in the places of the usual sheet, when it has a place for each (one of a kind,
/// in first-angle projection).
fn slots(views: &[View], ann: &Annotations) -> Option<[Option<usize>; SLOTS]> {
    let find = |name: &str| views.iter().position(|v| v.name.starts_with(name));
    let slots = [
        "Front",
        "Top",
        "Left",
        "Isometric",
        "Section",
        "Detail",
        "Auxiliary",
        "Broken",
    ]
    .map(find);
    let all = slots.iter().flatten().count() == views.len();
    (all && !ann.format.third_angle).then_some(slots)
}

/// Where the views go with the most written on them there is room for (`levels`, fullest
/// first), and whether they run over the paper all the same. `roomy`: with more on them still,
/// for where that makes them no smaller.
pub(super) fn arranged<'c, 'a>(
    views: &[View],
    levels: &'c [Ctx<'a>],
    roomy: Option<&'c Ctx<'a>>,
) -> (&'c Ctx<'a>, Placement, bool) {
    let ann = levels[0].ann;
    let fixed = ann
        .format
        .scale
        .filter(|s| s.is_finite() && *s > 0.0)
        .map(|s| [s]);
    let scales: &[f64] = fixed.as_ref().map_or(&SCALES, |s| s);
    let slots = slots(views, ann);
    let areas = areas(&levels[0]);
    let place = |c: &Ctx| {
        let mut best: Option<Placement> = None;
        for area in &areas {
            // (only what is larger than what another place gives)
            let left = scales
                .iter()
                .take_while(|s| best.as_ref().is_none_or(|b| **s > b.scale));
            let scales = &scales[..left.count()];
            let p = match &slots {
                Some(s) => place(views, s, c, scales, *area),
                None => arrange(views, c, scales, *area, false),
            };
            best = p.or(best);
        }
        best
    };
    let last = &levels[levels.len() - 1];
    let bare = place(last);
    let best = levels.iter().find_map(|c| {
        let p = place(c)?;
        bare.as_ref()
            .is_none_or(|b| p.scale >= b.scale / 2.6)
            .then_some((c, p, false))
    });
    let best = best.map(|(c, p, over)| {
        let more = roomy.filter(|_| std::ptr::eq(c, &levels[0]));
        let better = more.and_then(|r| Some((r, place(r)?)));
        match better.filter(|(_, q)| q.scale >= p.scale) {
            Some((r, q)) => (r, q, false),
            None => (c, p, over),
        }
    });
    best.or_else(|| bare.map(|b| (last, b, false)))
        .unwrap_or_else(|| {
            // too large even bare: at the scale asked for, or the smallest there is
            let c = if fixed.is_some() { &levels[0] } else { last };
            let least = &scales[scales.len() - 1..];
            let p = arrange(views, c, least, areas[0], true).unwrap_or(Placement {
                scale: scales[scales.len() - 1],
                iso_scale: scales[scales.len() - 1],
                origins: vec![[20.0, 60.0]; views.len()],
            });
            (c, p, true)
        })
}

/// The column and row of a view in projection about the front one (columns to the right,
/// rows upwards).
fn cell(name: &str, third: bool) -> Option<(i32, i32)> {
    let away = if third { -1 } else { 1 };
    Some(match Side::of_name(name)? {
        Side::Front => (0, 0),
        Side::Left => (away, 0),
        Side::Right => (-away, 0),
        Side::Top => (0, -away),
        Side::Bottom => (0, away),
        Side::Back => (2, 0),
        Side::Isometric => return None,
    })
}

/// Any number of views, at the largest of `scales` at which they fit the `area` (or
/// `over` it, at the first): those in projection in line with each other, the others one by
/// one where they make the whole grow least, beside the view they line up with if they can.
fn arrange(
    views: &[View],
    ctx: &Ctx,
    scales: &[f64],
    area: [f64; 4],
    over: bool,
) -> Option<Placement> {
    let third = ctx.ann.format.third_angle;
    let iso = views.iter().position(|v| v.name == Side::Isometric.name());
    for &scale in scales {
        let measured = |i: usize, iso_scale: f64| {
            let (s, label) = view_scale(&views[i], scale, iso_scale);
            (s, bbox(&annotate_view(&views[i], i, ctx, s, false, &label)))
        };
        let mut boxes: Vec<(f64, [f64; 4])> =
            (0..views.len()).map(|i| measured(i, scale)).collect();
        for iso_scale in iso_scales(scale) {
            if let Some(i) = iso {
                boxes[i] = measured(i, iso_scale);
            }
            if let Some(origins) = pack(views, &boxes, area, third, over) {
                return Some(Placement {
                    scale,
                    iso_scale,
                    origins,
                });
            }
            if iso.is_none() {
                break;
            }
        }
    }
    None
}

/// `a` with `b`.
fn both(a: [f64; 4], b: [f64; 4]) -> [f64; 4] {
    [
        a[0].min(b[0]),
        a[1].min(b[1]),
        a[2].max(b[2]),
        a[3].max(b[3]),
    ]
}

/// The place of each view's corner, the views' scales and boxes given (the boxes about the
/// corner), together in the middle of `area`; `None` when there is no room (unless `over`).
fn pack(
    views: &[View],
    boxes: &[(f64, [f64; 4])],
    area: [f64; 4],
    third: bool,
    over: bool,
) -> Option<Vec<[f64; 2]>> {
    let (aw, ah) = (area[2] - area[0], area[3] - area[1]);
    let mut at: Vec<Option<[f64; 2]>> = vec![None; views.len()];
    let moved = |i: usize, o: [f64; 2]| {
        let b = boxes[i].1;
        [b[0] + o[0], b[1] + o[1], b[2] + o[0], b[3] + o[1]]
    };
    // the views in projection: the front view's column and row share their origin
    let cells: Vec<(usize, (i32, i32))> = views
        .iter()
        .enumerate()
        .filter_map(|(i, v)| Some((i, cell(&v.name, third)?)))
        .collect();
    let base = |k: usize| {
        cells
            .iter()
            .find(|(_, c)| [c.0, c.1][k] == 0)
            .map_or(0.0, |(i, _)| views[*i].min[k])
    };
    let base = [base(0), base(1)];
    let shift = |i: usize, c: (i32, i32)| {
        let s = boxes[i].0;
        let of = |k: usize, c: i32| {
            if c == 0 {
                (views[i].min[k] - base[k]) * s
            } else {
                0.0
            }
        };
        [of(0, c.0), of(1, c.1)]
    };
    let span = |k: usize, n: i32| {
        cells
            .iter()
            .filter(|(_, c)| [c.0, c.1][k] == n)
            .map(|&(i, c)| {
                let b = moved(i, shift(i, c));
                [b[k], b[k + 2]]
            })
            .reduce(|a, b| [a[0].min(b[0]), a[1].max(b[1])])
    };
    let line_up = |k: usize| {
        let mut cursor = 0.0;
        (-2..=2)
            .map(|n| {
                span(k, n).map_or(0.0, |[lo, hi]| {
                    let o = cursor - lo;
                    cursor += hi - lo + GAP;
                    o
                })
            })
            .collect::<Vec<f64>>()
    };
    let (cols, rows) = (line_up(0), line_up(1));
    for &(i, c) in &cells {
        let s = shift(i, c);
        at[i] = Some([
            cols[(c.0 + 2) as usize] + s[0],
            rows[(c.1 + 2) as usize] + s[1],
        ]);
    }
    let fits = |u: [f64; 4]| over || (u[2] - u[0] <= aw + 1e-9 && u[3] - u[1] <= ah + 1e-9);
    let mut whole = cells
        .iter()
        .filter_map(|&(i, _)| Some(moved(i, at[i]?)))
        .reduce(both);
    if whole.is_some_and(|u| !fits(u)) {
        return None;
    }
    // the others: the isometric view first, then in their order
    let mut free: Vec<usize> = (0..views.len()).filter(|&i| at[i].is_none()).collect();
    free.sort_by_key(|&i| (views[i].name != Side::Isometric.name(), i));
    for i in free {
        let (s, b) = boxes[i];
        let (w, h) = (b[2] - b[0], b[3] - b[1]);
        let Some(u) = whole else {
            at[i] = Some([-b[0], -b[1]]);
            whole = Some([0.0, 0.0, w, h]);
            if !fits([0.0, 0.0, w, h]) {
                return None;
            }
            continue;
        };
        // places for its box's lower left corner: against the sides of those placed, and in
        // line with the ones sharing its right or its up
        let (mut xs, mut ys) = (Vec::new(), Vec::new());
        for (j, o) in at.iter().enumerate() {
            let Some(o) = *o else { continue };
            let p = moved(j, o);
            xs.extend([p[2] + GAP, p[0] - GAP - w, p[0], p[2] - w].map(|x| (x, false)));
            ys.extend([p[3] + GAP, p[1] - GAP - h, p[1], p[3] - h].map(|y| (y, false)));
            let (v, q) = (&views[i], &views[j]);
            if (boxes[j].0 - s).abs() < 1e-12 {
                if v.right.dot(q.right) > 1.0 - 1e-9 {
                    xs.push((o[0] + (v.min[0] - q.min[0]) * s + b[0], true));
                }
                if v.up.dot(q.up) > 1.0 - 1e-9 {
                    ys.push((o[1] + (v.min[1] - q.min[1]) * s + b[1], true));
                }
            }
        }
        let clear = |p: [f64; 4]| {
            at.iter().enumerate().all(|(j, o)| {
                let Some(o) = *o else { return true };
                let q = moved(j, o);
                let g = GAP - 1e-6;
                p[2] + g <= q[0] || q[2] + g <= p[0] || p[3] + g <= q[1] || q[3] + g <= p[1]
            })
        };
        let mut best: Option<(f64, [f64; 4])> = None;
        for &(x, in_col) in &xs {
            for &(y, in_row) in &ys {
                let p = [x, y, x + w, y + h];
                let all = both(u, p);
                let (rw, rh) = ((all[2] - all[0]) / aw, (all[3] - all[1]) / ah);
                let score = rw.max(rh)
                    + 0.1 * (rw + rh)
                    + if in_col || in_row { 0.0 } else { 0.02 }
                    // else from the top, then from the left
                    + 1e-3 * ((all[3] - p[3]) / ah + 0.5 * (p[0] - all[0]) / aw);
                if best.is_none_or(|b| score < b.0 - 1e-12) && fits(all) && clear(p) {
                    best = Some((score, p));
                }
            }
        }
        let (_, p) = best?;
        at[i] = Some([p[0] - b[0], p[1] - b[1]]);
        whole = Some(both(u, p));
    }
    let u = whole.unwrap_or_default();
    let mid = [
        0.5 * (area[0] + area[2] - u[0] - u[2]),
        0.5 * (area[1] + area[3] - u[1] - u[3]),
    ];
    Some(
        at.into_iter()
            .map(|o| o.map_or([0.0; 2], |o| [o[0] + mid[0], o[1] + mid[1]]))
            .collect(),
    )
}

/// The largest scale (and the isometric view's, at most two steps smaller) at which the views
/// with `ctx`'s annotations fit the `area`.
fn place(
    views: &[View],
    slots: &[Option<usize>; SLOTS],
    ctx: &Ctx,
    scales: &[f64],
    area: [f64; 4],
) -> Option<Placement> {
    let gap = GAP;
    for &scale in scales {
        for iso_scale in iso_scales(scale) {
            let parts: Vec<Option<[f64; 4]>> = slots
                .iter()
                .map(|o| {
                    o.map(|i| {
                        let (s, label) = view_scale(&views[i], scale, iso_scale);
                        bbox(&annotate_view(&views[i], i, ctx, s, false, &label))
                    })
                })
                .collect();
            let v = |k: usize| slots[k].map(|i| &views[i]);
            // projection alignment: top under front (same x), left beside front (same y)
            let dx_top = match (v(0), v(1)) {
                (Some(f), Some(t)) => (t.min[0] - f.min[0]) * scale,
                _ => 0.0,
            };
            let dy_left = match (v(0), v(2)) {
                (Some(f), Some(l)) => (l.min[1] - f.min[1]) * scale,
                _ => 0.0,
            };
            let dy_iso = match (v(1), v(3)) {
                (Some(t), Some(i)) => {
                    0.5 * ((t.max[1] - t.min[1]) * scale - (i.max[1] - i.min[1]) * iso_scale)
                }
                _ => 0.0,
            };
            let shift = [
                [0.0, 0.0],
                [dx_top, 0.0],
                [0.0, dy_left],
                [0.0, dy_iso],
                [0.0; 2],
                [0.0; 2],
                [0.0; 2],
                [0.0; 2],
            ];
            let union = |ks: &[usize]| {
                let mut u: Option<[f64; 4]> = None;
                for &k in ks {
                    if let Some(b) = parts[k] {
                        let b = [
                            b[0] + shift[k][0],
                            b[1] + shift[k][1],
                            b[2] + shift[k][0],
                            b[3] + shift[k][1],
                        ];
                        u = Some(u.map_or(b, |u| {
                            [
                                u[0].min(b[0]),
                                u[1].min(b[1]),
                                u[2].max(b[2]),
                                u[3].max(b[3]),
                            ]
                        }));
                    }
                }
                u
            };
            // the columns: front over top, left over isometric, then section over detail and
            // auxiliary over broken
            let cols = [
                union(&[0, 1]),
                union(&[2, 3]),
                union(&[4, 5]),
                union(&[6, 7]),
            ];
            let (row1, row2) = (union(&[0, 2, 4, 6]), union(&[1, 3, 5, 7]));
            let size = |b: Option<[f64; 4]>, k: usize| b.map_or(0.0, |b| b[k + 2] - b[k]);
            let present = cols.iter().filter(|c| c.is_some()).count();
            let need_w = cols.iter().map(|c| size(*c, 0)).sum::<f64>()
                + gap * present.saturating_sub(1) as f64;
            let need_h = size(row1, 1)
                + size(row2, 1)
                + if row1.is_some() && row2.is_some() {
                    gap
                } else {
                    0.0
                };
            let [ax0, ay0, ax1, ay1] = area;
            if need_w > ax1 - ax0 || need_h > ay1 - ay0 {
                continue;
            }
            // centred in the drawing area, the columns from the left
            let mut cursor = ax0 + 0.5 * ((ax1 - ax0) - need_w);
            let mut xs = [0.0; 4];
            for (x, c) in xs.iter_mut().zip(cols) {
                *x = match c {
                    Some(c) => {
                        let x = cursor - c[0];
                        cursor = x + c[2] + gap;
                        x
                    }
                    None => cursor,
                };
            }
            let top = ay1 - 0.5 * ((ay1 - ay0) - need_h);
            let y1 = row1.map_or(top, |r| top - r[3]);
            let y2 = match (row1, row2) {
                (Some(r1), Some(r2)) => y1 + r1[1] - gap - r2[3],
                (None, Some(r2)) => top - r2[3],
                _ => y1,
            };
            let mut origins = vec![[0.0; 2]; views.len()];
            for (k, slot) in slots.iter().enumerate() {
                let (x, y) = (xs[k / 2], if k % 2 == 0 { y1 } else { y2 });
                if let Some(i) = *slot {
                    origins[i] = [x + shift[k][0], y + shift[k][1]];
                }
            }
            return Some(Placement {
                scale,
                iso_scale,
                origins,
            });
        }
    }
    None
}
