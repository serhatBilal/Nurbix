//! What was given to the faces of a part in the model (datums, sizes, tolerance frames, surface
//! texture and notes) on its drawing: which view each stands on, a clear place beside it, and
//! what of the program's own dimensions it stands in for.

use super::annotate::{begin_item, end_item, marks_of, text_width, Annotations, Feature};
use super::gdt::{self, Block, Characteristic, Frame, Room};
use super::placed::Held;
use super::{Sheet, View};
use nurbix_nurbs::Vec3;

/// What is said of one feature of the part, as it lies in the views' coordinates.
#[derive(Clone, Debug, PartialEq)]
pub struct Given {
    /// Names it among those of its part, the same from one layout to the next.
    pub key: String,
    /// The view it stands on.
    pub view: String,
    pub block: Block,
    /// What its leader goes to (two for a distance), and every feature it is said of.
    pub held: Vec<Held>,
    pub all: Vec<Held>,
    /// A point on its face, and the way out of the material there.
    pub spot: Vec3,
    pub out: Vec3,
    /// The direction it is read in, and its upward one.
    pub dir: Vec3,
    pub up: Vec3,
    /// Where it stands (see [`Block::place`]) when it was moved by hand.
    pub place: Option<[f64; 3]>,
}

impl Given {
    /// How well it is read on a view along `dir`: 0 best, `None` not at all.
    pub fn suits(&self, dir: Vec3, up: Vec3) -> Option<u8> {
        let v = gdt::plane(dir, up, 1.0);
        let mut b = self.block.clone();
        let at = gdt::first_place(&v, 1.0, self.held.first(), self.spot, self.spot, 10.0);
        b.place = at;
        if let Some(d) = &mut b.size {
            d.place = at;
        }
        let (_, dot) = gdt::draw(&mut Sheet::default(), &v, 1.0, &b, &self.held, self.spot).ok()?;
        let same = v.dir.dot(self.dir) / self.dir.length().max(1e-300);
        if same > 1.0 - 1e-6 {
            Some(0)
        } else if !dot {
            Some(1)
        } else if self.out.dot(v.dir) < -0.1 {
            Some(2)
        } else {
            None
        }
    }
}

/// `h` as a coordinate along the unit direction `along`, when it stands square to it.
pub(super) fn coord(h: &Held, along: Vec3) -> Option<f64> {
    match h {
        Held::Plane { normal, rim } if normal.dot(along).abs() > 1.0 - 1e-6 => {
            Some(rim.first()?.dot(along))
        }
        Held::Cylinder { a, b, .. } | Held::Axis(a, b)
            if (*b - *a).dot(along).abs() < 1e-6 * (*b - *a).length() =>
        {
            Some(a.dot(along))
        }
        Held::Sphere { centre, .. } => Some(centre.dot(along)),
        _ => None,
    }
}

/// Whether the drawing's feature `f` is the one held.
fn same(f: &Feature, h: &Held) -> bool {
    match (f, h) {
        (
            Feature::Cylinder { a, b, radius, .. },
            Held::Cylinder {
                a: p,
                b: q,
                radius: r,
                ..
            },
        ) => {
            let l = (*b - *a).length();
            let tol = 1e-6 * (l + radius);
            if l <= 0.0 || (radius - r).abs() > tol {
                return false;
            }
            let d = (*b - *a) / l;
            let off = |x: Vec3| (x - *a).cross(d).length() < 10.0 * tol;
            let (s, t) = ((*p - *a).dot(d), (*q - *a).dot(d));
            off(*p) && off(*q) && s.max(t) > tol && s.min(t) < l - tol
        }
        (
            Feature::Sphere { centre, radius, .. },
            Held::Sphere {
                centre: c,
                radius: r,
                ..
            },
        ) => (radius - r).abs() < 1e-6 * r && (*centre - *c).length() < 1e-6 * r,
        _ => false,
    }
}

/// What the ones given say of the program's own dimensions, callouts and tolerances.
#[derive(Clone, Debug, Default)]
pub(super) struct Told {
    /// Datums or tolerance frames are given: the program makes none up.
    pub gdt: bool,
    /// Per feature: the number of the one that gives its size.
    pub sized: Vec<Option<usize>>,
    /// Per feature: its position tolerance.
    pub posed: Vec<Option<Frame>>,
    /// The datums given: their letters and features.
    pub datums: Vec<(String, Held)>,
}

impl Told {
    pub fn new(ann: &Annotations) -> Told {
        let of = |f: &Feature, want: &dyn Fn(&Given) -> bool| {
            ann.given
                .iter()
                .position(|g| want(g) && g.all.iter().any(|h| same(f, h)))
        };
        let position = |g: &Given| -> Option<Frame> {
            let mut frames = g.block.frames.iter();
            frames
                .find(|f| f.what == Characteristic::Position && !f.datums.is_empty())
                .cloned()
        };
        let sizes = |g: &Given| g.block.size.is_some() && g.held.len() == 1;
        Told {
            gdt: ann
                .given
                .iter()
                .any(|g| g.block.datum.is_some() || !g.block.frames.is_empty()),
            sized: ann.features.iter().map(|f| of(f, &sizes)).collect(),
            posed: ann
                .features
                .iter()
                .map(|f| position(&ann.given[of(f, &|g| position(g).is_some())?]))
                .collect(),
            datums: ann
                .given
                .iter()
                .filter_map(|g| Some((g.block.datum.clone()?, g.held.first()?.clone())))
                .collect(),
        }
    }

    /// What the position of feature `fi` is measured from along `along` on a view along `dir`:
    /// the first datum of its frame that stands square to it, as a coordinate along `along`,
    /// and where across it (along `other`) an extension line from it starts.
    pub fn from(&self, fi: usize, along: Vec3, other: Vec3, dir: Vec3) -> Option<(f64, f64)> {
        let frame = self.posed.get(fi)?.as_ref()?;
        frame.datums.iter().find_map(|(l, _)| {
            let (_, h) = self.datums.iter().find(|d| d.0 == *l)?;
            let begin = match h {
                Held::Plane { rim, .. } => {
                    rim.iter().map(|p| p.dot(other)).fold(f64::MAX, f64::min)
                }
                Held::Cylinder { a, b, radius, .. }
                    if (*b - *a).cross(dir).length() < 1e-6 * (*b - *a).length() =>
                {
                    a.dot(other) - radius
                }
                _ => return None,
            };
            Some((coord(h, along)?, begin))
        })
    }
}

/// Whether one of the distances given goes from `a` to `b` along `along`.
pub(super) fn told(ann: &Annotations, along: Vec3, a: f64, b: f64) -> bool {
    let tol = 1e-5 * (b - a).abs().max(1e-9);
    ann.given.iter().any(|g| {
        let [h, k] = &g.held[..] else { return false };
        let (Some(p), Some(q)) = (coord(h, along), coord(k, along)) else {
            return false;
        };
        g.block.size.is_some()
            && ((p - a).abs() < tol && (q - b).abs() < tol
                || (p - b).abs() < tol && (q - a).abs() < tol)
    })
}

/// Put the ones given on the view `v` on `sh`, clear of what stands about the view already;
/// the sheet's lines before `from` are the view's own. `more`: what the program's callout of a
/// feature says beside its size, for a given one. Unless `drawn`
/// they stand where they would by themselves, for measuring the room they take.
#[allow(clippy::too_many_arguments)]
pub(super) fn put_on(
    sh: &mut Sheet,
    v: &View,
    s: f64,
    from: usize,
    ann: &Annotations,
    more: &dyn Fn(usize) -> Option<String>,
    drawn: bool,
) {
    let (w, h) = ((v.max[0] - v.min[0]) * s, (v.max[1] - v.min[1]) * s);
    let mut boxes = marks_of(sh);
    boxes.extend(sh.clear.iter().copied());
    let mut lines: Vec<([f64; 2], [f64; 2])> =
        sh.lines[from..].iter().map(|l| (l.a, l.b)).collect();
    let centre = v.right * (0.5 * (v.min[0] + v.max[0])) + v.up * (0.5 * (v.min[1] + v.max[1]));
    let mut here: Vec<usize> = (0..ann.given.len())
        .filter(|&i| ann.given[i].view == v.name && !ann.given[i].block.loose)
        .collect();
    // distances first: they have the fewest places to go
    here.sort_by_key(|&i| ann.given[i].held.len() < 2);
    for i in here {
        let g = &ann.given[i];
        let mut block = g.block.clone();
        block.more = more(i);
        let stand = |b: &mut Block, p: [f64; 3]| {
            b.place = p;
            if let Some(d) = &mut b.size {
                d.place = p;
            }
        };
        let room = Room {
            body: [0.0, 0.0, w, h],
            boxes: &boxes,
            lines: &lines,
            centre,
        };
        let own = gdt::clear_place(v, s, &block, &g.held, g.spot, &room);
        // the others keep clear of where it stands by itself, so that moving or hiding it by
        // hand moves nothing else
        stand(&mut block, own);
        let mut alone = Sheet::default();
        let Ok((area, _)) = gdt::draw(&mut alone, v, s, &block, &g.held, g.spot) else {
            continue;
        };
        boxes.push(area);
        boxes.extend(marks_of(&alone));
        lines.extend(alone.lines.iter().map(|l| (l.a, l.b)));
        let (mut at, mut area) = (own, area);
        if let Some(p) = g.place.filter(|_| drawn) {
            stand(&mut block, p);
            let mut moved = Sheet::default();
            if let Ok((a, _)) = gdt::draw(&mut moved, v, s, &block, &g.held, g.spot) {
                (alone, at, area) = (moved, p, a);
            }
        }
        if begin_item(sh, &format!("G{}", g.key), false, false).is_some() {
            sh.lines.append(&mut alone.lines);
            sh.arcs.append(&mut alone.arcs);
            sh.texts.append(&mut alone.texts);
            sh.solids.append(&mut alone.solids);
        }
        end_item(sh);
        if let Some(it) = sh.items.last_mut() {
            it.given = Some(super::GivenItem {
                key: g.key.clone(),
                place: at,
                area,
            });
        }
    }
}

/// The notes given to the whole part, in lines as wide as the title block.
pub(super) fn notes(ann: &Annotations) -> Vec<String> {
    let mut out = Vec::new();
    for note in ann
        .given
        .iter()
        .filter(|g| g.block.loose)
        .flat_map(|g| &g.block.notes)
    {
        let mut line = String::new();
        for word in note.split_whitespace() {
            let longer = format!("{line} {word}");
            if !line.is_empty() && text_width(&longer, NOTE) > 118.0 {
                out.push(std::mem::replace(&mut line, word.to_string()));
            } else {
                line = longer.trim_start().to_string();
            }
        }
        out.push(line);
    }
    out
}

/// Height of the letters of the notes, and from one line to the next.
pub(super) const NOTE: f64 = 3.0;
pub(super) const NOTE_STEP: f64 = 5.0;
