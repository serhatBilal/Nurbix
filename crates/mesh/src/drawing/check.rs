//! What a drawing lacks, says twice or shows badly: sizes and places of the part's faces that
//! no sheet gives, dimensions given more than once, texts over one another, views off the paper
//! and fields left empty. What a sheet gives is noted down while it is laid out ([`Gives`]).

use super::annotate::{hole_axis, label, text_box};
use super::given::coord;
use super::placed::{Held, Measured, Placed};
use super::{Annotations, Feature, Kind, Setup, Sheet, Side, View};
use nurbix_nurbs::Vec3;
use std::f64::consts::TAU;

/// What a sheet says of the part it draws.
#[derive(Clone, Debug, Default)]
pub(crate) struct Gives {
    /// The sizes written: the feature's place among [`Annotations::features`], and the item that
    /// says it (none: a table).
    pub sizes: Vec<(usize, Option<usize>)>,
    pub spans: Vec<Span>,
    /// The features something placed by hand holds to, together with something else.
    pub tied: Vec<usize>,
    /// The rows of the parts list with a balloon.
    pub balloons: Vec<usize>,
}

/// A distance written: along a direction of the model, from where to where and what is there.
#[derive(Clone, Debug)]
pub(crate) struct Span {
    pub along: Vec3,
    pub ends: [f64; 2],
    pub of: [End; 2],
    pub item: Option<usize>,
}

/// What a distance ends at: a face or an edge of one, an axis along one of the model's (0 to 2)
/// or another way, or the middle of a sphere. Two that end at the same places are the same only
/// when these are.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum End {
    Face,
    Axis(Option<usize>),
    Middle,
}

impl End {
    pub fn of_axis(d: Vec3) -> End {
        End::Axis(axis_of(d))
    }

    fn of(h: &Held) -> End {
        match h {
            Held::Point(_) | Held::Line(..) | Held::Plane { .. } => End::Face,
            Held::Circle { axis, .. } => End::of_axis(*axis),
            Held::Cylinder { a, b, .. } | Held::Axis(a, b) => End::of_axis(*b - *a),
            Held::Sphere { .. } => End::Middle,
        }
    }
}

impl Gives {
    /// Take in what the piece of a sheet gives whose items go after `before` others.
    pub fn take(&mut self, part: Gives, before: usize) {
        let on = |i: Option<usize>| i.map(|i| i + before);
        let sizes = part.sizes.into_iter().map(|(f, i)| (f, on(i)));
        self.sizes.extend(sizes);
        self.spans.extend(part.spans.into_iter().map(|s| Span {
            item: on(s.item),
            ..s
        }));
        self.tied.extend(part.tied);
        self.balloons.extend(part.balloons);
    }
}

/// Whether something of the item is there: it is not hidden.
fn drawn(i: &super::Item) -> bool {
    i.lines[1] > i.lines[0] || i.texts[1] > i.texts[0]
}

/// The item made last, unless it is hidden.
fn last(sh: &Sheet) -> Option<usize> {
    let i = sh.items.last()?;
    drawn(i).then(|| sh.items.len() - 1)
}

/// The item made last gives the distance along `along` between `ends`, which are `of` what.
pub(super) fn gives_span(sh: &mut Sheet, along: Vec3, ends: [f64; 2], of: [End; 2]) {
    if let Some(i) = last(sh) {
        sh.gives.spans.push(Span {
            along,
            ends,
            of,
            item: Some(i),
        });
    }
}

/// The item made last gives the sizes of `features`.
pub(super) fn gives_size(sh: &mut Sheet, features: &[usize]) {
    if let Some(i) = last(sh) {
        let all = features.iter().map(|f| (*f, Some(i)));
        sh.gives.sizes.extend(all);
    }
}

/// The item made last is `d`, placed by hand, which holds to `held` on the view `v`.
pub(super) fn gives_placed(sh: &mut Sheet, v: &View, d: &Placed, held: &[Held], all: &[Feature]) {
    if last(sh).is_none() {
        return;
    }
    let of = |h: &Held| (0..all.len()).filter(|i| holds(&all[*i], h)).collect();
    if let [one] = held {
        let its: Vec<usize> = of(one);
        gives_size(sh, &its);
    } else {
        for h in held {
            let its: Vec<usize> = of(h);
            sh.gives.tied.extend(its);
        }
    }
    if let Ok(Measured::Distance {
        along,
        ends,
        diameter: false,
        ..
    }) = super::placed::measure(v, held, d.way)
    {
        let along = v.right * along[0] + v.up * along[1];
        // (one edge's length ends at its ends)
        let of = match held {
            [a, b] => [End::of(a), End::of(b)],
            _ => [End::Face; 2],
        };
        gives_span(sh, along, [ends[0].0, ends[1].0], of);
    }
}

/// The item `i` is given to the model's faces `held`, seen on the view `v`.
pub(super) fn gives_given(sh: &mut Sheet, i: usize, v: &View, held: &[Held], sized: &[usize]) {
    if !drawn(&sh.items[i]) {
        return;
    }
    let [a, b] = held else {
        sh.gives.sizes.extend(sized.iter().map(|f| (*f, Some(i))));
        return;
    };
    for along in [v.right, v.up] {
        if let (Some(p), Some(q)) = (coord(a, along), coord(b, along)) {
            if (p - q).abs() > 0.0 {
                sh.gives.spans.push(Span {
                    along,
                    ends: [p, q],
                    of: [End::of(a), End::of(b)],
                    item: Some(i),
                });
            }
        }
    }
}

/// Whether the size of the feature `f` is what a dimension on `h` alone says.
fn holds(f: &Feature, h: &Held) -> bool {
    // on the line through `a` along `d`, between its ends
    let on = |a: Vec3, b: Vec3, r: f64, p: Vec3| {
        let l = (b - a).length();
        let tol = 1e-5 * (l + r);
        let d = (b - a) * (1.0 / l.max(1e-300));
        let t = (p - a).dot(d);
        (p - a).cross(d).length() < tol && t > -tol && t < l + tol
    };
    let near = |a: f64, b: f64| (a - b).abs() < 1e-5 * (a + b);
    match (f, h) {
        (
            Feature::Cylinder { a, b, radius, .. },
            Held::Circle {
                centre, radius: r, ..
            },
        ) => near(*radius, *r) && on(*a, *b, *radius, *centre),
        (
            Feature::Cylinder { a, b, radius, .. },
            Held::Cylinder {
                a: p,
                b: q,
                radius: r,
                ..
            },
        ) => near(*radius, *r) && (on(*a, *b, *radius, *p) || on(*a, *b, *radius, *q)),
        (
            Feature::Cone { a, b, r0, r1, .. },
            Held::Circle {
                centre, radius: r, ..
            },
        ) => (near(*r0, *r) || near(*r1, *r)) && on(*a, *b, *r1, *centre),
        (Feature::Cone { a, b, r1, .. }, Held::Axis(p, q)) => {
            on(*a, *b, *r1, *p) || on(*a, *b, *r1, *q)
        }
        (Feature::Torus { minor, .. }, Held::Circle { radius: r, .. }) => near(*minor, *r),
        (
            Feature::Sphere { centre, radius, .. },
            Held::Sphere {
                centre: c,
                radius: r,
            },
        ) => near(*radius, *r) && (*centre - *c).length() < 1e-5 * radius,
        _ => false,
    }
}

/// A sheet to be looked over, as it was laid out.
#[derive(Clone, Copy)]
pub struct Checked<'a> {
    /// The part it draws, the same for all sheets of that part; none for several.
    pub part: Option<u64>,
    pub setup: &'a Setup,
    pub views: &'a [View],
    /// All the sheet was laid out with.
    pub ann: &'a Annotations,
    pub sheet: &'a Sheet,
}

/// A field of the title block.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Field {
    DrawnBy,
    Date,
    Material,
    Number,
}

/// What is wrong with a drawing.
#[derive(Clone, Debug, PartialEq)]
pub enum What {
    /// Nothing is drawn on the sheet.
    Nothing,
    /// The views do not fit the paper at the scale asked for.
    Overfull,
    /// There is no room for all dimensions, and the program left some out: those of steps
    /// (1), the places of holes too (2) or all but the overall sizes (3).
    Crowded(usize),
    /// A view runs over the sheet's border.
    Outside { view: String },
    /// A view lies over the title block or a table.
    OnBlock { view: String },
    /// Two views lie over each other.
    Views { a: String, b: String },
    /// Two texts lie over each other.
    Texts { a: String, b: String },
    /// An edge of the part runs through a dimension's text.
    Crossed { text: String },
    /// The size of faces is nowhere: a callout that would say it, and how many.
    Unsized { what: String, count: usize },
    /// It is nowhere said where holes are.
    Unplaced { what: String, count: usize },
    /// It is nowhere said how far apart flat faces are.
    Levels { count: usize },
    /// A size that is given already on the same sheet.
    Twice { what: String },
    /// Sizes another sheet gives already.
    TwiceOn { other: usize, count: usize },
    /// Fields of the title block left empty.
    Fields(Vec<Field>),
    /// A view that shows nothing.
    Empty { view: String },
    /// A broken-out section that could not be made.
    Shut { view: String },
    /// Another position (its number, from 1) that cannot be reached.
    Stuck(usize),
    /// Dimensions placed by hand whose edges or views are gone.
    Lost { count: usize },
    /// Parts of the parts list without a balloon.
    Unmarked { items: Vec<usize> },
    /// Given to the model's faces, and on no view.
    Unshown { text: String },
}

impl What {
    /// Something to be put right rather than looked at.
    pub fn grave(&self) -> bool {
        !matches!(
            self,
            What::Crossed { .. }
                | What::Twice { .. }
                | What::TwiceOn { .. }
                | What::Fields(_)
                | What::Unmarked { .. }
        )
    }
}

/// Something wrong: on which sheet, what, and where on it (boxes, `[x0, y0, x1, y1]`).
#[derive(Clone, Debug, PartialEq)]
pub struct Finding {
    pub sheet: usize,
    pub what: What,
    pub at: Vec<[f64; 4]>,
}

/// What is wrong with the drawing `sheets` make, sheet by sheet, the gravest first; `None`
/// where nothing is drawn.
pub fn check(sheets: &[Option<Checked>]) -> Vec<Finding> {
    let mut out = Vec::new();
    for (k, s) in sheets.iter().enumerate() {
        match s {
            Some(s) => looks(k, s, &mut out),
            None => out.push(Finding {
                sheet: k,
                what: What::Nothing,
                at: Vec::new(),
            }),
        }
    }
    let there = || (sheets.iter().enumerate()).filter_map(|(k, s)| Some((k, s.as_ref()?)));
    let mut done: Vec<u64> = Vec::new();
    for (k, s) in there() {
        match s.part {
            Some(p) if !done.contains(&p) => {
                done.push(p);
                let its: Vec<_> = there().filter(|(_, o)| o.part == s.part).collect();
                lacks(&its, &mut out);
                twice(&its, &mut out);
            }
            Some(_) => {}
            None => twice(&[(k, s)], &mut out),
        }
    }
    out.sort_by_key(|f| (f.sheet, !f.what.grave()));
    out
}

fn overlap(a: &[f64; 4], b: &[f64; 4], by: f64) -> bool {
    a[2].min(b[2]) - a[0].max(b[0]) > by && a[3].min(b[3]) - a[1].max(b[1]) > by
}

/// The boxes of what an item draws.
fn boxes(sheet: &Sheet, i: usize) -> Vec<[f64; 4]> {
    let it = &sheet.items[i];
    let lines = sheet.lines[it.lines[0]..it.lines[1]].iter().map(|l| {
        [
            l.a[0].min(l.b[0]),
            l.a[1].min(l.b[1]),
            l.a[0].max(l.b[0]),
            l.a[1].max(l.b[1]),
        ]
    });
    let texts = sheet.texts[it.texts[0]..it.texts[1]].iter().map(text_box);
    lines.chain(texts).collect()
}

/// The box of what an item writes, all it draws when it writes nothing.
fn written(sheet: &Sheet, i: usize) -> Option<[f64; 4]> {
    let it = &sheet.items[i];
    let texts = sheet.texts[it.texts[0]..it.texts[1]].iter().map(text_box);
    let about = |a: [f64; 4], b: [f64; 4]| {
        [
            a[0].min(b[0]),
            a[1].min(b[1]),
            a[2].max(b[2]),
            a[3].max(b[3]),
        ]
    };
    texts
        .reduce(about)
        .or_else(|| boxes(sheet, i).into_iter().reduce(about))
}

fn says(sheet: &Sheet, i: usize) -> String {
    let texts = &sheet.texts[sheet.items[i].texts[0]..sheet.items[i].texts[1]];
    let all: Vec<&str> = texts.iter().map(|t| t.text.as_str()).collect();
    all.join(" ")
}

/// What can be seen of the sheet `k` by itself.
fn looks(k: usize, s: &Checked, out: &mut Vec<Finding>) {
    let sheet = s.sheet;
    let mut add = |what: What, at: Vec<[f64; 4]>| out.push(Finding { sheet: k, what, at });
    for v in &s.setup.views {
        let view = v.name();
        match s.views.iter().find(|o| o.name == view) {
            None => add(What::Empty { view }, Vec::new()),
            Some(o) if o.refused => add(What::Shut { view }, Vec::new()),
            Some(_) => {}
        }
    }
    for i in &s.ann.stuck {
        add(What::Stuck(i + 1), Vec::new());
    }
    let drawn = |k: usize| sheet.items.iter().any(|i| i.placed == Some(k));
    let lost = (0..s.setup.placed.len()).filter(|k| !drawn(*k)).count();
    if lost > 0 {
        add(What::Lost { count: lost }, Vec::new());
    }
    // the views on the paper: each with what is written about it
    let frame = |f: &super::ViewBox| [f.min[0], f.min[1], f.max[0], f.max[1]];
    if sheet.overfull {
        add(What::Overfull, Vec::new());
    } else {
        let inside = [10.0, 10.0, sheet.width - 10.0, sheet.height - 10.0];
        for f in &sheet.frames {
            let its = (0..sheet.items.len()).filter(|i| sheet.items[*i].view == f.name);
            let mut all: Vec<[f64; 4]> = its.flat_map(|i| boxes(sheet, i)).collect();
            all.push(frame(f));
            let view = f.name.clone();
            let out = |b: &&[f64; 4]| {
                let tol = 0.5;
                b[0] < inside[0] - tol
                    || b[1] < inside[1] - tol
                    || b[2] > inside[2] + tol
                    || b[3] > inside[3] + tol
            };
            let over: Vec<[f64; 4]> = all.iter().filter(out).copied().collect();
            if !over.is_empty() {
                add(What::Outside { view: view.clone() }, over);
            }
            let on = |b: &&[f64; 4]| sheet.rooms.iter().any(|r| overlap(b, r, 0.5));
            let over: Vec<[f64; 4]> = all.iter().filter(on).copied().collect();
            if !over.is_empty() {
                add(What::OnBlock { view }, over);
            }
        }
        for (i, f) in sheet.frames.iter().enumerate() {
            for g in &sheet.frames[i + 1..] {
                if overlap(&frame(f), &frame(g), 1.0) {
                    let (a, b) = (f.name.clone(), g.name.clone());
                    add(What::Views { a, b }, vec![frame(f), frame(g)]);
                }
            }
        }
    }
    let any = |f: &Feature| !label(f, &s.ann.features, &s.ann.holes).is_empty();
    if sheet.left_out > 0 && !s.ann.bare && s.ann.features.iter().any(any) {
        add(What::Crowded(sheet.left_out), Vec::new());
    }
    texts(s, &mut add);
    let t = &s.ann.title;
    let fields = [
        (Field::DrawnBy, &t.drawn_by),
        (Field::Date, &t.date),
        (Field::Material, &t.material),
        (Field::Number, &t.number),
    ];
    // (an assembly's materials are in its parts list)
    let wanted = |f: Field| f != Field::Material || s.part.is_some();
    let empty: Vec<Field> = (fields.iter())
        .filter(|(f, said)| wanted(*f) && said.trim().is_empty())
        .map(|f| f.0)
        .collect();
    if !empty.is_empty() {
        let (w, x) = (sheet.width, 130.0);
        add(What::Fields(empty), vec![[w - x, 10.0, w - 10.0, 42.0]]);
    }
    let items: Vec<usize> = (s.ann.parts.iter())
        .map(|r| r.item)
        .filter(|i| !sheet.gives.balloons.contains(i))
        .collect();
    if !items.is_empty() {
        add(What::Unmarked { items }, Vec::new());
    }
}

/// Texts over one another, and edges of the part through them.
fn texts(s: &Checked, add: &mut dyn FnMut(What, Vec<[f64; 4]>)) {
    let sheet = s.sheet;
    let owner = |t: usize| {
        let has = |i: &super::Item| t >= i.texts[0] && t < i.texts[1];
        sheet.items.iter().position(has)
    };
    // (a text's room is on the generous side: a little less counts)
    let all: Vec<(Option<usize>, [f64; 4])> = (sheet.texts.iter().enumerate())
        .map(|(i, t)| {
            let b = text_box(t);
            let (dx, dy) = (0.06 * (b[2] - b[0]), 0.06 * (b[3] - b[1]));
            (owner(i), [b[0] + dx, b[1] + dy, b[2] - dx, b[3] - dy])
        })
        .collect();
    let mut told: Vec<(Option<usize>, Option<usize>)> = Vec::new();
    for (i, (o, a)) in all.iter().enumerate() {
        for (j, (p, b)) in all.iter().enumerate().skip(i + 1) {
            // (two texts nobody can move belong to a table or the title block)
            if o == p || !overlap(a, b, 0.3) || told.contains(&(*o, *p)) {
                continue;
            }
            told.push((*o, *p));
            let said = |o: Option<usize>, t: usize| match o {
                Some(i) => says(sheet, i),
                None => sheet.texts[t].text.clone(),
            };
            let (a, b) = (said(*o, i), said(*p, j));
            let at = vec![text_box(&sheet.texts[i]), text_box(&sheet.texts[j])];
            add(What::Texts { a, b }, at);
        }
    }
    let through = |b: &[f64; 4]| {
        let edge = |l: &&super::Line| l.kind == Kind::Visible;
        let line = |l: &super::Line| super::tables::crosses(&[l.a, l.b], b);
        let arc = |a: &super::CircArc| {
            let pts = a.polyline(0.1);
            let hit = |w: &[[f64; 2]]| super::tables::crosses(&[w[0], w[1]], b);
            a.kind == Kind::Visible && pts.windows(2).any(hit)
        };
        sheet.lines.iter().filter(edge).any(line) || sheet.arcs.iter().any(arc)
    };
    let mut done: Vec<usize> = Vec::new();
    for (o, b) in &all {
        let Some(i) = o.filter(|i| !done.contains(i)) else {
            continue;
        };
        if through(b) {
            done.push(i);
            let text = says(sheet, i);
            add(
                What::Crossed { text },
                written(sheet, i).into_iter().collect(),
            );
        }
    }
}

fn axis_of(v: Vec3) -> Option<usize> {
    let l = v.length();
    [v.x, v.y, v.z]
        .iter()
        .position(|c| c.abs() > (1.0 - 1e-6) * l)
}

fn comp(v: Vec3, k: usize) -> f64 {
    [v.x, v.y, v.z][k]
}

fn full(sweep: f64) -> bool {
    sweep >= TAU - 1e-6
}

/// Where points of the model lie on a sheet, on the first of its views in projection `fits`.
fn lie(s: &Checked, pts: &[Vec3], fits: &dyn Fn(&View) -> bool, more: f64) -> Option<[f64; 4]> {
    let v = s.views.iter().find(|v| {
        Side::of_name(&v.name).is_some() && v.name != Side::Isometric.name() && fits(v)
    })?;
    let f = s.sheet.frames.iter().find(|f| f.name == v.name)?;
    let size = [v.max[0] - v.min[0], v.max[1] - v.min[1]];
    let k = usize::from(size[1] > size[0]);
    let scale = (f.max[k] - f.min[k]) / size[k].max(1e-300);
    let mut b = [f64::MAX, f64::MAX, f64::MIN, f64::MIN];
    for p in pts {
        let q = [p.dot(v.right), p.dot(v.up)];
        for k in 0..2 {
            let x = f.min[k] + (q[k] - v.min[k]) * scale;
            b[k] = b[k].min(x - more * scale);
            b[k + 2] = b[k + 2].max(x + more * scale);
        }
    }
    // (large enough to be seen)
    for k in 0..2 {
        let short = (3.0 - (b[k + 2] - b[k])).max(0.0);
        b[k] -= 0.5 * short;
        b[k + 2] += 0.5 * short;
    }
    Some(b)
}

/// Where the feature `f` is on the first of the sheets that shows it, best end-on.
fn shown(sheets: &[(usize, &Checked)], f: &Feature) -> Option<(usize, [f64; 4])> {
    let (axis, ends, r) = match f {
        Feature::Cylinder { a, b, radius, .. } => (*b - *a, vec![*a, *b], *radius),
        Feature::Cone { a, b, r1, .. } => (*b - *a, vec![*a, *b], *r1),
        Feature::Torus {
            centre,
            axis,
            major,
            minor,
            ..
        } => (*axis, vec![*centre], major + minor),
        Feature::Sphere { centre, radius, .. } => (Vec3::ZERO, vec![*centre], *radius),
        Feature::Plane { rim, .. } => (Vec3::ZERO, rim.clone(), 0.0),
    };
    let on = |v: &View| axis.dot(v.dir).abs() > (1.0 - 1e-6) * axis.length();
    let find = |fits: &dyn Fn(&View) -> bool| {
        let mut all = sheets.iter();
        all.find_map(|(k, s)| Some((*k, lie(s, &ends, fits, r)?)))
    };
    find(&on).or_else(|| find(&|_| true))
}

/// What none of the sheets of one part gives.
fn lacks(sheets: &[(usize, &Checked)], out: &mut Vec<Finding>) {
    let Some((first, s)) = sheets.first() else {
        return;
    };
    let (feats, notes) = (&s.ann.features, &s.ann.holes);
    let Some((lo, hi)) = s.ann.bounds else { return };
    let size = (hi - lo).length();
    let tol = 1e-5 * size;
    let gives = || sheets.iter().map(|(_, s)| &s.sheet.gives);
    let sized = |fi: usize| gives().any(|g| g.sizes.iter().any(|x| x.0 == fi));
    let said: Vec<String> = feats.iter().map(|f| label(f, feats, notes)).collect();
    // the same finding once for all it is true of
    let mut groups: Vec<(bool, String, Vec<usize>)> = Vec::new();
    let mut put = |place: bool, what: &str, fi: usize| {
        let same = |g: &&mut (bool, String, Vec<usize>)| g.0 == place && g.1 == what;
        match groups.iter_mut().find(same) {
            Some(g) => g.2.push(fi),
            None => groups.push((place, what.to_string(), vec![fi])),
        }
    };
    for (fi, f) in feats.iter().enumerate() {
        if said[fi].is_empty() || sized(fi) {
            continue;
        }
        // rounds and chamfers of one size: said once is said of all
        let whole = matches!(f, Feature::Cylinder { sweep, .. } if full(*sweep));
        if !whole && (0..feats.len()).any(|j| said[j] == said[fi] && sized(j)) {
            continue;
        }
        put(false, &said[fi], fi);
    }
    let known = |k: usize, c: f64| {
        let near = |s: &Span| {
            let l = s.along.length();
            let one = axis_of(s.along) == Some(k);
            let sign = comp(s.along, k).signum();
            one && s.ends.iter().any(|e| (e * sign / l - c).abs() < tol)
        };
        gives().any(|g| g.spans.iter().any(near))
    };
    let middle = |k: usize, c: f64| (c - 0.5 * (comp(lo, k) + comp(hi, k))).abs() < tol;
    for (fi, f) in feats.iter().enumerate() {
        let Some((a, _, _, d, _)) = hole_axis(f).filter(|_| !said[fi].is_empty()) else {
            continue;
        };
        let Some(k) = axis_of(d) else { continue };
        // (about the axis of a round part it is where that is)
        let about = feats.iter().any(|g| {
            matches!(g, Feature::Cylinder { a: p, b: q, hole: false, sweep, .. }
                if full(*sweep) && axis_of(*q - *p) == Some(k) && (a - *p).cross(d).length() < tol)
        });
        let tied = gives().any(|g| g.tied.contains(&fi));
        let there = |j: usize| known(j, comp(a, j)) || middle(j, comp(a, j));
        if !about && !tied && !(0..3).filter(|j| *j != k).all(there) {
            put(true, &said[fi], fi);
        }
    }
    for (place, what, its) in groups {
        let count = its.len();
        let mut at: Vec<(usize, [f64; 4])> = its
            .iter()
            .filter_map(|f| shown(sheets, &feats[*f]))
            .collect();
        let sheet = at.first().map_or(*first, |a| a.0);
        at.retain(|a| a.0 == sheet);
        out.push(Finding {
            sheet,
            what: match place {
                true => What::Unplaced { what, count },
                false => What::Unsized { what, count },
            },
            at: at.into_iter().map(|a| a.1).collect(),
        });
    }
    // flat faces, but for the bottoms of holes: their depth says where they are
    let mut levels: Vec<(usize, f64, usize)> = Vec::new();
    for (fi, f) in feats.iter().enumerate() {
        let Feature::Plane {
            normal, point, rim, ..
        } = f
        else {
            continue;
        };
        let Some(k) = axis_of(*normal).filter(|_| !rim.is_empty()) else {
            continue;
        };
        let c = comp(*point, k);
        let bottom = feats.iter().any(|g| match g {
            Feature::Cylinder {
                a,
                b,
                radius,
                hole: true,
                sweep,
                ..
            } if full(*sweep) && axis_of(*b - *a) == Some(k) => {
                let end = [a, b].iter().any(|e| (comp(**e, k) - c).abs() < tol);
                let d = (*b - *a) * (1.0 / (*b - *a).length());
                let within = |p: &Vec3| (*p - *a).cross(d).length() < radius + 1e-3 * radius + tol;
                end && rim.iter().all(within)
            }
            _ => false,
        });
        let one = levels.iter().any(|l| l.0 == k && (l.1 - c).abs() < tol);
        if !bottom && !one && !known(k, c) {
            levels.push((k, c, fi));
        }
    }
    if !levels.is_empty() {
        let mut at: Vec<(usize, [f64; 4])> = Vec::new();
        for (k, _, fi) in &levels {
            let Feature::Plane { rim, .. } = &feats[*fi] else {
                continue;
            };
            let edge_on = |v: &View| comp(v.dir, *k).abs() < 1e-6;
            let mut all = sheets.iter();
            at.extend(all.find_map(|(n, s)| Some((*n, lie(s, rim, &edge_on, 0.0)?))));
        }
        let sheet = at.first().map_or(*first, |a| a.0);
        out.push(Finding {
            sheet,
            what: What::Levels {
                count: levels.len(),
            },
            at: at
                .into_iter()
                .filter(|a| a.0 == sheet)
                .map(|a| a.1)
                .collect(),
        });
    }
}

/// What the sheets of one part give more than once.
fn twice(sheets: &[(usize, &Checked)], out: &mut Vec<Finding>) {
    // the items in order, with what they say of sizes and distances
    let mut sizes: Vec<(usize, usize, usize)> = Vec::new();
    let mut spans: Vec<(&Span, usize, usize)> = Vec::new();
    let mut across: Vec<(usize, usize, Vec<usize>)> = Vec::new();
    for (k, s) in sheets {
        let gives = &s.sheet.gives;
        let tol = 1e-6 * s.ann.bounds.map_or(1.0, |(lo, hi)| (hi - lo).length());
        let said = |a: &Span, b: &Span| {
            let turn = a.along.dot(b.along);
            if turn.abs() < (1.0 - 1e-9) * a.along.length() * b.along.length() {
                return false;
            }
            let near = |i: usize, j: usize| {
                (a.ends[i] - turn.signum() * b.ends[j]).abs() < tol && a.of[i] == b.of[j]
            };
            near(0, 0) && near(1, 1) || near(0, 1) && near(1, 0)
        };
        for i in 0..s.sheet.items.len() {
            let own: Vec<usize> = (gives.sizes.iter())
                .filter(|x| x.1 == Some(i))
                .map(|x| x.0)
                .collect();
            // (the diameter of a shaft stands on each of its lengths, on one view)
            let apart = |n: usize, j: usize| {
                let [a, b] = [i, j].map(|i| &s.sheet.items[i.min(s.sheet.items.len() - 1)]);
                n == *k && a.view == b.view && [a, b].iter().all(|i| i.key.starts_with('D'))
            };
            let before = |f: &usize| {
                let mut all = sizes.iter().filter(|x| x.0 == *f);
                all.find(|x| !apart(x.1, x.2)).map(|x| x.1)
            };
            let by_size = match own.first().and_then(before) {
                Some(n) if own.iter().all(|f| before(f).is_some()) => Some(n),
                _ => None,
            };
            let measured = gives.spans.iter().find(|x| x.item == Some(i));
            let by_span =
                measured.and_then(|m| spans.iter().find(|x| said(x.0, m)).map(|x| (x.1, x.2)));
            if let Some(n) = by_size.or(by_span.map(|x| x.0)) {
                if n == *k {
                    let at = written(s.sheet, i).into_iter();
                    let first = by_span.and_then(|x| written(s.sheet, x.1));
                    out.push(Finding {
                        sheet: *k,
                        what: What::Twice {
                            what: says(s.sheet, i),
                        },
                        at: at.chain(first).collect(),
                    });
                } else {
                    match across.iter_mut().find(|a| a.0 == *k && a.1 == n) {
                        Some(a) => a.2.push(i),
                        None => across.push((*k, n, vec![i])),
                    }
                }
            }
            sizes.extend(own.into_iter().map(|f| (f, *k, i)));
            spans.extend(measured.map(|m| (m, *k, i)));
        }
        for (sheet, other, items) in across.drain(..) {
            out.push(Finding {
                sheet,
                what: What::TwiceOn {
                    other,
                    count: items.len(),
                },
                at: items.iter().filter_map(|i| written(s.sheet, *i)).collect(),
            });
        }
    }
}
