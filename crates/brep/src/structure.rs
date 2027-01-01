//! Frames of members in space: along each line or arc a member of a given section, turned and
//! set beside its line as wanted, and cut where members meet. Two alike are mitred or butted;
//! where more come together the heavier run through, or those that go on straight, and the
//! others are cut to them: flat against a flat side, else to the shape of what they meet (a tube
//! notched for another, a beam coped into another's web).

use crate::boolean::boolean;
use crate::geom::{Curve, Frame};
use crate::primitives::box_part;
use crate::profile::{extrude, revolve_local, Loop2, Profile, ProfileAxis, Seg2};
use crate::profiles::Shape;
use crate::recognize::form::EdgeForm;
use crate::sew::components;
use crate::topo::{Edge, Part};
use crate::xform::Xform;
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;
use std::f64::consts::PI;
use std::sync::Arc;

/// What members have in common.
#[derive(Clone, Debug, PartialEq)]
pub struct Group {
    pub shape: Shape,
    /// Degrees about the line. At 0 the section stands up along Z, of an upright member along X,
    /// of one that is bent, or goes on into a bend, square to the plane of the bend.
    pub turned: f64,
    /// Which place of the box round the section lies on the line: -1 to 1 across and up.
    pub anchor: [f64; 2],
    /// The section as a mirror shows it (left and right).
    pub mirrored: bool,
}

impl Group {
    pub fn of(shape: Shape) -> Group {
        Group {
            shape,
            turned: 0.0,
            anchor: [0.0; 2],
            mirrored: false,
        }
    }
}

/// A member asked for: along a line or an arc, and of which group.
#[derive(Clone, Debug)]
pub struct Bar {
    pub path: Arc<Edge>,
    pub group: usize,
}

/// How two members alike meet at a corner.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Corner {
    #[default]
    Mitre,
    /// One runs through, the other ends at its side.
    Butt,
}

/// What is wanted at one place where members meet: the one a bar has at its end (0: where its
/// path begins).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Choice {
    pub at: (usize, usize),
    pub corner: Corner,
    /// The member that runs through there.
    pub first: Option<usize>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct How {
    pub corner: Corner,
    /// Members that end on one that is not flat there are cut to its shape; else flat, as far as
    /// it reaches.
    pub fitted: bool,
    /// Left open between a member and what it is cut to.
    pub gap: f64,
    /// How much shorter a member is where its end meets no other: room for the plate it stands
    /// on.
    pub back: f64,
    pub choices: Vec<Choice>,
}

impl Default for How {
    fn default() -> Self {
        How {
            corner: Corner::Mitre,
            fitted: true,
            gap: 0.0,
            back: 0.0,
            choices: Vec::new(),
        }
    }
}

/// What becomes of the members that meet at a place.
#[derive(Clone, Debug, PartialEq)]
pub struct Meeting {
    pub at: Vec3,
    /// The members that end there, as (which, which end); the first goes before the others.
    pub ends: Vec<(usize, usize)>,
    /// Those that run on through it.
    pub through: Vec<usize>,
    /// The first two are mitred.
    pub mitred: bool,
}

#[derive(Clone, Debug)]
pub struct Member {
    pub part: Part,
    pub bar: usize,
    /// From end to end (along its middle, of a bent one).
    pub length: f64,
    /// How its ends are cut, in degrees from square; none: cut to the shape of another.
    pub angles: [Option<f64>; 2],
    /// Of two ends cut slanted, each in one plane: how far the lean of the second is turned
    /// from that of the first about the member, in degrees from -180 to 180. At 0 its long
    /// side is the same at both ends.
    pub turn: Option<f64>,
    /// Halfway between its ends in the middle of its section, the section's x and y there and
    /// the way along it.
    pub mid: Frame,
    rim: Option<Rim>,
}

/// How the two ends of a round member run round it: its edges may begin anywhere there, so that
/// their corners tell nothing.
#[derive(Clone, Debug)]
struct Rim {
    /// The ways it is cut at its ends, as angles round it.
    leans: Vec<f64>,
    /// The edges as short pieces, each from (angle, height) to (angle, height), those outside
    /// and those within.
    lines: [Vec<[[f64; 2]; 2]>; 2],
}

impl Rim {
    /// How high the edges lie at the angle `t`, from below.
    fn at(&self, t: f64) -> [Vec<f64>; 2] {
        self.lines.each_ref().map(|lines| {
            let hit = |[a, b]: &[[f64; 2]; 2]| {
                let (u, w) = (wrapped(t - a[0]), wrapped(b[0] - a[0]));
                let (u, w) = if w < 0.0 { (-u, -w) } else { (u, w) };
                (w > 0.0 && (0.0..w).contains(&u)).then(|| a[1] + (b[1] - a[1]) * u / w)
            };
            let mut z: Vec<f64> = lines.iter().filter_map(hit).collect();
            z.sort_by(f64::total_cmp);
            z
        })
    }

    /// Whether the two are the same piece, turned about or end for end.
    fn fits(&self, o: &Rim, tol: f64) -> bool {
        const N: usize = 120;
        // (off the ways it is cut, where its edges have their corners)
        let angles: Vec<f64> = (0..N)
            .map(|k| 2.0 * PI * (k as f64 + 0.37) / N as f64)
            .collect();
        let own: Vec<_> = angles.iter().map(|t| self.at(*t)).collect();
        let first = self.leans.first().copied().unwrap_or(0.0);
        let all = if o.leans.is_empty() {
            &[0.0][..]
        } else {
            &o.leans
        };
        let mut tried: Vec<(bool, f64)> = Vec::new();
        [false, true].into_iter().any(|flip| {
            let way = if flip { -1.0 } else { 1.0 };
            all.iter().any(|l| {
                let by = l - way * first;
                if (tried.iter()).any(|t| t.0 == flip && wrapped(t.1 - by).abs() < 1e-9) {
                    return false;
                }
                tried.push((flip, by));
                let same = |(t, z): (&f64, &[Vec<f64>; 2])| {
                    let there = o.at(way * t + by);
                    z.iter().zip(&there).all(|(a, b)| {
                        let n = b.len();
                        a.len() == n
                            && (0..n).all(|k| {
                                let z = if flip { -a[n - 1 - k] } else { a[k] };
                                (z - b[k]).abs() < tol
                            })
                    })
                };
                // (beside a step in an edge a hair decides which side is met)
                angles.iter().zip(&own).filter(|x| !same(*x)).count() <= 2
            })
        })
    }
}

/// An angle from -pi to pi.
fn wrapped(a: f64) -> f64 {
    PI - (PI - a).rem_euclid(2.0 * PI)
}

impl Member {
    /// Points on it as they lie in its own frame.
    fn points(&self) -> Vec<Vec3> {
        let f = &self.mid;
        let own = |p: Vec3| {
            let d = p - f.o;
            Vec3::new(d.dot(f.x), d.dot(f.y), d.dot(f.z))
        };
        (self.part.edges().iter())
            .flat_map(|e| {
                let (a, b) = e.range();
                [e.start, e.curve.point(0.5 * (a + b)), e.end].map(own)
            })
            .collect()
    }
}

/// The members sorted into kinds, `like` telling which are of one section: those of a kind can
/// take each other's place, turned about or end for end where that is needed.
pub fn kinds(members: &[Member], like: impl Fn(usize, usize) -> bool) -> Vec<Vec<usize>> {
    let points: Vec<Vec<Vec3>> = members.iter().map(Member::points).collect();
    let mut out: Vec<Vec<usize>> = Vec::new();
    for (i, m) in members.iter().enumerate() {
        let tol = 1e-5 * (1.0 + m.length);
        let same = |j: usize| {
            like(i, j)
                && (members[j].length - m.length).abs() < tol
                && members[j].part.faces.len() == m.part.faces.len()
                && match (&members[j].rim, &m.rim) {
                    (Some(a), Some(b)) => a.fits(b, 0.02 + tol),
                    (None, None) => fits(&points[j], &points[i], tol),
                    _ => false,
                }
        };
        match out.iter_mut().find(|k| same(k[0])) {
            Some(k) => k.push(i),
            None => out.push(vec![i]),
        }
    }
    out
}

/// Whether the points `a`, turned about z, and end for end or not, are the points `b`.
fn fits(a: &[Vec3], b: &[Vec3], tol: f64) -> bool {
    if a.len() != b.len() {
        return false;
    }
    let key = |p: &Vec3| (p.z / tol / 8.0).round() as i64;
    let mut by: std::collections::HashMap<i64, Vec<Vec3>> = Default::default();
    for p in b {
        by.entry(key(p)).or_default().push(*p);
    }
    let on = |p: Vec3| {
        let k = key(&p);
        (k - 1..=k + 1).any(|k| {
            let near = by.get(&k);
            near.is_some_and(|l| l.iter().any(|q| (*q - p).length() < 4.0 * tol))
        })
    };
    let turned = |p: Vec3, t: f64, flip: bool| {
        let p = if flip { Vec3::new(p.x, -p.y, -p.z) } else { p };
        let (s, c) = t.sin_cos();
        Vec3::new(p.x * c - p.y * s, p.x * s + p.y * c, p.z)
    };
    // (one farthest from the line has to come onto one as far)
    let far = |l: &[Vec3]| {
        let most = l.iter().map(|p| p.x.hypot(p.y)).fold(0.0, f64::max);
        (l.iter().filter(|p| p.x.hypot(p.y) > most - tol))
            .copied()
            .collect::<Vec<_>>()
    };
    let (fa, fb) = (far(a), far(b));
    let Some(&p) = fa.first() else { return true };
    [false, true].into_iter().any(|flip| {
        let q = turned(p, 0.0, flip);
        let mut tried: Vec<f64> = Vec::new();
        fb.iter().filter(|r| (r.z - q.z).abs() < tol).any(|r| {
            let t = r.y.atan2(r.x) - q.y.atan2(q.x);
            if tried.iter().any(|u| (u - t).abs() < 1e-9) {
                return false;
            }
            tried.push(t);
            a.iter().all(|p| on(turned(*p, t, flip)))
        })
    })
}

/// The bars with those cut in two that cross a heavier one between its ends (of two alike the
/// later), and which of the given each is of.
pub fn uncrossed(bars: &[Bar], groups: &[Group]) -> Vec<(Bar, usize)> {
    let ways: Vec<Option<Way>> = bars.iter().map(|b| Way::of(&b.path, false)).collect();
    let area: Vec<f64> = groups.iter().map(|g| g.shape.area()).collect();
    let of = |b: &Bar| area.get(b.group).copied().unwrap_or(0.0);
    let mut out = Vec::with_capacity(bars.len());
    for (i, b) in bars.iter().enumerate() {
        let Some(Way::Line { a, dir, long }) = ways[i] else {
            out.push((b.clone(), i));
            continue;
        };
        let tol = 1e-6 * (1.0 + long + a.length());
        let mut at: Vec<f64> = Vec::new();
        for (j, c) in bars.iter().enumerate() {
            let heavier = of(c) > of(b) || of(c) == of(b) && j < i;
            let Some(Way::Line {
                a: o,
                dir: d,
                long: l,
            }) = ways[j].filter(|_| i != j && heavier)
            else {
                continue;
            };
            let n = dir.cross(d);
            let k = n.dot(n);
            if k < 1e-8 {
                continue;
            }
            let (s, t) = ((o - a).cross(d).dot(n) / k, (o - a).cross(dir).dot(n) / k);
            let meet = ((a + dir * s) - (o + d * t)).length() < tol;
            let inside = |s: f64, l: f64| s > tol && s < l - tol;
            if meet && inside(s, long) && inside(t, l) {
                at.push(s);
            }
        }
        at.sort_by(f64::total_cmp);
        at.dedup_by(|a, b| (*a - *b).abs() < tol);
        if at.is_empty() {
            out.push((b.clone(), i));
            continue;
        }
        let ends = std::iter::once(0.0).chain(at).chain([long]);
        let ends: Vec<Vec3> = ends.map(|s| a + dir * s).collect();
        for w in ends.windows(2) {
            let (o, to) = (w[0], w[1]);
            let line = Curve::Line { o, dir: to - o };
            let path = Arc::new(Edge::new(line, o, to, true));
            out.push((
                Bar {
                    path,
                    group: b.group,
                },
                i,
            ));
        }
    }
    out
}

/// The frame drawn in a few lines, without a solid being made: the members' ends and edges, and
/// where they meet.
pub struct Ghost {
    pub lines: Vec<Vec<Vec3>>,
    pub meetings: Vec<Meeting>,
}

pub fn ghost(bars: &[Bar], groups: &[Group], how: &How) -> R<Ghost> {
    let plan = plan(bars, groups, how)?;
    let mut lines = Vec::new();
    for b in &plan.bars {
        let sec = &plan.sections[b.group];
        // the points farthest out along the slants
        let mut out: Vec<[f64; 2]> = Vec::new();
        for (x, y) in [(1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)] {
            let far = |p: &&[f64; 2]| p[0] * x + p[1] * y;
            let p = (sec.points.iter()).max_by(|a, b| far(a).total_cmp(&far(b)));
            out.extend(p.filter(|p| !out.contains(p)));
        }
        let long = b.way.long();
        let mid = b.way.at(0.5 * long);
        // where the line of the point `p` of the section ends
        let end = |p: [f64; 2], k: usize| {
            let s = if k == 0 { 0.0 } else { long };
            let f = b.frame(s);
            let d = f.z * if k == 0 { -1.0 } else { 1.0 };
            let o = f.at(p[0], p[1], 0.0);
            let c = &b.cuts[k];
            let flat = c.planes.iter().filter(|_| c.round.is_empty()).copied();
            let to = (flat.chain(c.round.iter().map(|r| (r.1, r.2))))
                .filter(|(_, n)| d.dot(*n) > 1e-3)
                .map(|(at, n)| (at - o).dot(n) / d.dot(n))
                .fold(f64::MAX, f64::min);
            let to = if to == f64::MAX { 0.0 } else { to };
            o + d * to.max((mid - o).dot(d))
        };
        for p in out {
            let mut line = vec![end(p, 0)];
            if let Way::Arc { by, .. } = b.way {
                let n = (by / 0.1).ceil() as usize;
                line.extend((1..n).map(|i| {
                    let f = b.frame(long * i as f64 / n as f64);
                    f.at(p[0], p[1], 0.0)
                }));
            }
            line.push(end(p, 1));
            lines.push(line);
        }
        for k in 0..2 {
            let mut ring: Vec<Vec3> = sec.points.iter().map(|p| end(*p, k)).collect();
            ring.extend(ring.first().copied());
            lines.push(ring);
        }
    }
    Ok(Ghost {
        lines,
        meetings: plan.meetings,
    })
}

#[derive(Clone, Debug, PartialEq)]
pub enum FrameError {
    /// There is nothing to put members on.
    Empty,
    /// A member runs along a line or an arc: this one is neither.
    Path(usize),
    /// Its section's measures do not go together.
    Shape,
    /// The member is shorter than what it runs between.
    Short(usize),
    /// Two members lie on each other.
    Double(usize, usize),
    /// An arc bent more sharply than its section is wide.
    Sharp(usize),
    Values,
    Broken(usize),
}

impl std::fmt::Display for FrameError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            FrameError::Empty => f.write_str("choose the lines members run along"),
            FrameError::Path(i) => write!(
                f,
                "member {}: its line is neither straight nor an arc",
                i + 1
            ),
            FrameError::Shape => f.write_str("the measures of a section do not go together"),
            FrameError::Short(i) => {
                write!(
                    f,
                    "member {} is shorter than the members it runs between",
                    i + 1
                )
            }
            FrameError::Double(i, j) => {
                write!(f, "members {} and {} lie on each other", i + 1, j + 1)
            }
            FrameError::Sharp(i) => {
                write!(
                    f,
                    "member {} is bent more sharply than its section is wide",
                    i + 1
                )
            }
            FrameError::Values => f.write_str("the gap must not be below 0"),
            FrameError::Broken(i) => write!(f, "member {} could not be cut", i + 1),
        }
    }
}

type R<T> = Result<T, FrameError>;

fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.length().max(1e-300))
}

/// The way a member goes, from its beginning.
#[derive(Clone, Copy, Debug)]
enum Way {
    Line {
        a: Vec3,
        dir: Vec3,
        long: f64,
    },
    /// About `axis` through `o`, from `a` on by `by` radians.
    Arc {
        o: Vec3,
        axis: Vec3,
        a: Vec3,
        by: f64,
    },
}

impl Way {
    fn of(e: &Edge, turned: bool) -> Option<Way> {
        let way = match &e.curve {
            Curve::Line { .. } => {
                let d = e.end - e.start;
                let long = d.length();
                (long > 1e-9).then(|| Way::Line {
                    a: e.start,
                    dir: d * (1.0 / long),
                    long,
                })?
            }
            Curve::Circle { frame, .. } => {
                let (from, to) = e.range();
                let by = to - from;
                if by.abs() < 1e-9 {
                    return None;
                }
                Way::Arc {
                    o: frame.o,
                    axis: frame.z * by.signum(),
                    a: e.curve.point(from),
                    by: by.abs(),
                }
            }
            _ => {
                // (a line or an arc given as a spline)
                let EdgeForm::Arc { centre, axis, .. } = e.form()? else {
                    let (o, dir) = (e.start, e.end - e.start);
                    let line = Edge::new(Curve::Line { o, dir }, e.start, e.end, true);
                    return Way::of(&line, turned);
                };
                let (from, to) = e.range();
                let mid = e.curve.point(0.5 * (from + to));
                let turn = |p: Vec3| {
                    let (x, q) = (e.start - centre, p - centre);
                    x.cross(q).dot(axis).atan2(x.dot(q)).rem_euclid(2.0 * PI)
                };
                let whole = (e.end - e.start).length() < 1e-9;
                let end = if whole { 2.0 * PI } else { turn(e.end) };
                let (axis, by) = match turn(mid) < end {
                    true => (axis, end),
                    false => (axis * -1.0, 2.0 * PI - end),
                };
                Way::Arc {
                    o: centre,
                    axis,
                    a: e.start,
                    by,
                }
            }
        };
        Some(if turned { way.back() } else { way })
    }

    fn back(self) -> Way {
        match self {
            Way::Line { a, dir, long } => Way::Line {
                a: a + dir * long,
                dir: dir * -1.0,
                long,
            },
            Way::Arc { o, axis, by, .. } => Way::Arc {
                o,
                axis: axis * -1.0,
                a: self.at(self.long()),
                by,
            },
        }
    }

    fn radius(&self) -> f64 {
        match self {
            Way::Line { .. } => 0.0,
            Way::Arc { o, a, .. } => (*a - *o).length(),
        }
    }

    fn long(&self) -> f64 {
        match self {
            Way::Line { long, .. } => *long,
            Way::Arc { by, .. } => by * self.radius(),
        }
    }

    /// The point `s` mm along it (before its beginning and past its end too).
    fn at(&self, s: f64) -> Vec3 {
        match *self {
            Way::Line { a, dir, .. } => a + dir * s,
            Way::Arc { o, axis, a, .. } => {
                let x = a - o;
                let t = s / x.length();
                o + x * t.cos() + axis.cross(x) * t.sin()
            }
        }
    }

    fn dir(&self, s: f64) -> Vec3 {
        match *self {
            Way::Line { dir, .. } => dir,
            Way::Arc { o, axis, .. } => unit(axis.cross(self.at(s) - o)),
        }
    }

    /// How far along it the point `p` lies, when it lies on it.
    fn along(&self, p: Vec3, tol: f64) -> Option<f64> {
        let s = match *self {
            Way::Line { a, dir, .. } => (p - a).dot(dir),
            Way::Arc { o, axis, a, by } => {
                let (x, q) = (a - o, p - o);
                let t = x.cross(q).dot(axis).atan2(x.dot(q));
                // (measured from its middle, so that both its ends are near)
                let t = (t - 0.5 * by + PI).rem_euclid(2.0 * PI) - PI + 0.5 * by;
                t * x.length()
            }
        };
        let on = (self.at(s) - p).length() < tol && s > -tol && s < self.long() + tol;
        on.then_some(s)
    }
}

/// How an end is cut.
#[derive(Clone, Debug)]
struct Cut {
    /// How far the member is drawn past its line's end before that.
    past: f64,
    /// Planes: where, and the way that is taken away.
    planes: Vec<(Vec3, Vec3)>,
    /// Members whose shape is taken away; and where a plane would do it, and which way.
    round: Vec<(usize, Vec3, Vec3)>,
}

struct Placed {
    way: Way,
    turned: bool,
    group: usize,
    /// The way the section's y points at the beginning.
    up: Vec3,
    cuts: [Cut; 2],
}

impl Placed {
    /// The section's place `s` along the member, z along it.
    fn frame(&self, s: f64) -> Frame {
        let z = self.way.dir(s);
        let y = match self.way {
            Way::Line { .. } => self.up,
            Way::Arc { axis, .. } => {
                // carried along the bend
                let t = s / self.way.radius();
                let (c, n) = (t.cos(), t.sin());
                let u = self.up;
                u * c + axis.cross(u) * n + axis * (axis.dot(u) * (1.0 - c))
            }
        };
        Frame {
            o: self.way.at(s),
            x: y.cross(z),
            y,
            z,
        }
    }
}

/// A section as it stands on its line: its outlines and points round it.
struct Section {
    whole: Profile,
    /// Its outside as others meet it.
    side: Loop2,
    hull: Profile,
    points: Vec<[f64; 2]>,
    /// The middle of its box, and whether it is round.
    middle: [f64; 2],
    round: bool,
}

fn mapped(l: &Loop2, by: [f64; 2], mirrored: bool) -> Loop2 {
    let m = |p: [f64; 2]| [if mirrored { -p[0] } else { p[0] } + by[0], p[1] + by[1]];
    let segs = l.segs.iter().map(|s| match *s {
        Seg2::Line { a, b } => Seg2::Line { a: m(a), b: m(b) },
        Seg2::Arc { center, r, a0, a1 } => {
            let (a0, a1) = match mirrored {
                true => (PI - a0, PI - a1),
                false => (a0, a1),
            };
            Seg2::Arc {
                center: m(center),
                r,
                a0,
                a1,
            }
        }
    });
    let out = Loop2 {
        segs: segs.collect(),
    };
    if mirrored {
        out.reversed()
    } else {
        out
    }
}

impl Section {
    fn of(g: &Group, gap: f64) -> Option<Section> {
        let own = g.shape.profile()?;
        let [w, h] = g.shape.size();
        let by = [-0.5 * w * g.anchor[0], -0.5 * h * g.anchor[1]];
        let whole = Profile {
            outer: mapped(&own.outer, by, g.mirrored),
            holes: own
                .holes
                .iter()
                .map(|l| mapped(l, by, g.mirrored))
                .collect(),
        };
        let filled = Profile {
            outer: mapped(&g.shape.hull()?.outer, by, g.mirrored),
            holes: Vec::new(),
        };
        let side = filled.outer.clone();
        let hull = match gap > 0.0 {
            true => filled.offset_inward(-gap).ok()?,
            false => filled,
        };
        Some(Section {
            points: side.fine_points(),
            middle: by,
            round: matches!(g.shape, Shape::Round { .. }),
            side,
            whole,
            hull,
        })
    }

    /// How far it reaches from the line along the direction `d` of its frame.
    fn reach(&self, f: &Frame, d: Vec3) -> f64 {
        let (x, y) = (f.x.dot(d), f.y.dot(d));
        (self.points.iter())
            .map(|p| p[0] * x + p[1] * y)
            .fold(f64::MIN, f64::max)
    }

    fn radius(&self) -> f64 {
        self.points
            .iter()
            .map(|p| p[0].hypot(p[1]))
            .fold(0.0, f64::max)
    }

    /// The stretch of its outline that is straight and square to `d` at its farthest there, as
    /// (from, to) along `m`.
    fn flat(&self, f: &Frame, d: Vec3, m: Vec3) -> Option<(f64, f64)> {
        let far = self.reach(f, d);
        let of = |p: [f64; 2], v: Vec3| p[0] * f.x.dot(v) + p[1] * f.y.dot(v);
        let tol = 1e-6 * (1.0 + self.radius());
        self.side.segs.iter().find_map(|s| {
            let Seg2::Line { a, b } = s else { return None };
            let on = (of(*a, d) - far).abs() < tol && (of(*b, d) - far).abs() < tol;
            let (p, q) = (of(*a, m), of(*b, m));
            (on && (p - q).abs() > tol).then_some((p.min(q), p.max(q)))
        })
    }
}

/// The frame planned: what is cut where. No solids are made for it.
struct Plan {
    bars: Vec<Placed>,
    sections: Vec<Section>,
    meetings: Vec<Meeting>,
    size: f64,
}

/// Where the members meet and what becomes of them there.
pub fn meetings(bars: &[Bar], groups: &[Group], how: &How) -> R<Vec<Meeting>> {
    Ok(plan(bars, groups, how)?.meetings)
}

/// A frame as lines between joints, for its beams to be worked out: every member from joint to
/// joint, parted where another ends on it and every few degrees of a bend.
#[derive(Clone, Debug, Default)]
pub struct Beams {
    pub joints: Vec<Vec3>,
    /// So many of them, the first, are at the ends of members; the others are steps of a bend.
    pub meets: usize,
    pub beams: Vec<BeamOf>,
}

#[derive(Clone, Copy, Debug)]
pub struct BeamOf {
    pub ends: [usize; 2],
    pub bar: usize,
    pub group: usize,
    /// The way the section's second axis points.
    pub up: Vec3,
}

pub fn beams(bars: &[Bar], groups: &[Group], how: &How) -> R<Beams> {
    let plan = plan(bars, groups, how)?;
    let tol = 1e-6 * plan.size;
    let mut out = Beams::default();
    let ends: Vec<Vec3> = (plan.bars.iter())
        .flat_map(|b| [b.way.at(0.0), b.way.at(b.way.long())])
        .collect();
    let mut joints: Vec<(Vec3, bool)> = Vec::new();
    let mut joint = |p: Vec3, met: bool| {
        let near = |q: &(Vec3, bool)| (q.0 - p).length() < 2.0 * tol;
        let k = joints.iter().position(near).unwrap_or_else(|| {
            joints.push((p, false));
            joints.len() - 1
        });
        joints[k].1 |= met;
        k
    };
    for (i, b) in plan.bars.iter().enumerate() {
        let long = b.way.long();
        let mut at = vec![(0.0, true), (long, true)];
        at.extend((ends.iter()).filter_map(|p| Some((b.way.along(*p, tol)?, true))));
        if let Way::Arc { by, .. } = b.way {
            let n = (by / 0.15).ceil() as usize;
            at.extend((1..n).map(|k| (long * k as f64 / n as f64, false)));
        }
        // (a step next to an end is left out)
        at.sort_by(|a, b| a.0.total_cmp(&b.0).then(b.1.cmp(&a.1)));
        let mut kept: Vec<(f64, bool)> = Vec::new();
        for (s, met) in at {
            let room = |k: &(f64, bool)| if met && k.1 { 2.0 * tol } else { 0.02 * long };
            match kept.last() {
                Some(k) if s - k.0 < room(k) => {
                    if met && !k.1 {
                        kept.pop();
                        kept.push((s, met));
                    }
                }
                _ => kept.push((s, met)),
            }
        }
        for w in kept.windows(2) {
            let ends = [
                joint(b.way.at(w[0].0), w[0].1),
                joint(b.way.at(w[1].0), w[1].1),
            ];
            out.beams.push(BeamOf {
                ends,
                bar: i,
                group: b.group,
                up: b.frame(0.5 * (w[0].0 + w[1].0)).y,
            });
        }
    }
    // the joints first
    let mut order: Vec<usize> = (0..joints.len()).collect();
    order.sort_by_key(|k| !joints[*k].1);
    let mut at = vec![0; order.len()];
    order.iter().enumerate().for_each(|(k, o)| at[*o] = k);
    for b in &mut out.beams {
        b.ends = b.ends.map(|e| at[e]);
    }
    out.meets = joints.iter().filter(|j| j.1).count();
    out.joints = order.iter().map(|k| joints[*k].0).collect();
    Ok(out)
}

/// The section of a group as it stands on its lines, the line through 0, 0.
pub fn outline(g: &Group) -> Option<Profile> {
    Some(Section::of(g, 0.0)?.whole)
}

fn plan(bars: &[Bar], groups: &[Group], how: &How) -> R<Plan> {
    if bars.is_empty() {
        return Err(FrameError::Empty);
    }
    if [how.gap, how.back]
        .iter()
        .any(|v| !v.is_finite() || *v < 0.0)
    {
        return Err(FrameError::Values);
    }
    let sections: Option<Vec<Section>> = groups.iter().map(|g| Section::of(g, how.gap)).collect();
    let sections = sections.ok_or(FrameError::Shape)?;
    if bars.iter().any(|b| b.group >= groups.len()) {
        return Err(FrameError::Shape);
    }
    let mut ways: Vec<Way> = (bars.iter().enumerate())
        .map(|(i, b)| Way::of(&b.path, false).ok_or(FrameError::Path(i)))
        .collect::<R<_>>()?;
    let size = (ways.iter())
        .flat_map(|w| [w.at(0.0), w.at(w.long())])
        .map(|p| p.length())
        .fold(1.0, f64::max);
    let tol = 1e-6 * size;
    let end = |w: &Way, k: usize| w.at(if k == 0 { 0.0 } else { w.long() });
    // the places members end at
    let mut spots: Vec<(Vec3, Vec<(usize, usize)>)> = Vec::new();
    for (i, w) in ways.iter().enumerate() {
        for k in 0..2 {
            let p = end(w, k);
            match spots.iter_mut().find(|s| (s.0 - p).length() < tol) {
                Some(s) => s.1.push((i, k)),
                None => spots.push((p, vec![(i, k)])),
            }
        }
    }
    let n = ways.len();
    let into = |ways: &[Way], (i, k): (usize, usize)| match k {
        0 => ways[i].dir(0.0) * -1.0,
        _ => ways[i].dir(ways[i].long()),
    };
    // members of a group that follow each other run the same way
    let mut turned = vec![false; n];
    let mut seen = vec![false; n];
    let next = |spots: &[(Vec3, Vec<(usize, usize)>)], (i, k): (usize, usize)| {
        let s = spots.iter().find(|s| s.1.contains(&(i, k)))?;
        let mut own = s.1.iter().filter(|(j, _)| bars[*j].group == bars[i].group);
        let (Some(a), Some(b), None) = (own.next(), own.next(), own.next()) else {
            return None;
        };
        Some(if *a == (i, k) { *b } else { *a })
    };
    for i in 0..n {
        for from in [0, 1] {
            // (out of the end `from` of member i, as long as they are new)
            seen[i] = true;
            let (mut at, mut goes_out) = ((i, from), from == 1);
            if turned[i] {
                goes_out = !goes_out;
            }
            while let Some((j, k)) = next(&spots, at) {
                if seen[j] {
                    break;
                }
                seen[j] = true;
                // it is entered at its beginning when the one before is left at its end
                turned[j] = (k == 0) != goes_out;
                at = (j, 1 - k);
            }
        }
    }
    for i in 0..n {
        if turned[i] {
            ways[i] = ways[i].back();
        }
    }
    for s in &mut spots {
        for (i, k) in &mut s.1 {
            if turned[*i] {
                *k = 1 - *k;
            }
        }
    }
    let ways = ways;
    // the way up: as an arc has it, also for what goes on straight from one
    let mut plane: Vec<Option<Vec3>> = (ways.iter())
        .map(|w| match w {
            Way::Arc { axis, .. } => Some(*axis),
            Way::Line { .. } => None,
        })
        .collect();
    for _ in 0..n {
        let mut more = false;
        for (_, ends) in &spots {
            for &a in ends {
                for &b in ends {
                    let straight = a != b && into(&ways, a).dot(into(&ways, b)) < -1.0 + 1e-8;
                    let alike = bars[a.0].group == bars[b.0].group;
                    if let (true, true, Some(p), None) = (straight, alike, plane[a.0], plane[b.0]) {
                        plane[b.0] = Some(p);
                        more = true;
                    }
                }
            }
        }
        if !more {
            break;
        }
    }
    let ups: Vec<Vec3> = (0..n)
        .map(|i| {
            let dir = ways[i].dir(0.0);
            let across = |v: Vec3| v - dir * v.dot(dir);
            let (x, y, z) = (
                Vec3::new(1.0, 0.0, 0.0),
                Vec3::new(0.0, 1.0, 0.0),
                Vec3::new(0.0, 0.0, 1.0),
            );
            // (which way an axis points is no matter of the section: always up)
            let level = |v: Vec3| {
                let most = [v.z, v.x, v.y].into_iter().find(|c| c.abs() > 1e-6);
                v * most.map_or(1.0, f64::signum)
            };
            let up = match plane[i] {
                Some(p) => level(p),
                None => [z, x, y]
                    .into_iter()
                    .find(|v| across(*v).length() > 1e-3)
                    .unwrap_or(z),
            };
            let up = unit(across(up));
            let t = groups[bars[i].group].turned.to_radians();
            up * t.cos() + dir.cross(up) * t.sin()
        })
        .collect();
    let mut placed: Vec<Placed> = (0..n)
        .map(|i| Placed {
            way: ways[i],
            turned: turned[i],
            group: bars[i].group,
            up: ups[i],
            cuts: std::array::from_fn(|_| Cut {
                past: 0.0,
                planes: Vec::new(),
                round: Vec::new(),
            }),
        })
        .collect();
    for (i, p) in placed.iter().enumerate() {
        if let Way::Arc { o, .. } = p.way {
            let f = p.frame(0.0);
            let inner = sections[p.group].reach(&f, unit(o - f.o));
            if inner > p.way.radius() - tol {
                return Err(FrameError::Sharp(i));
            }
        }
    }
    let area: Vec<f64> = groups.iter().map(|g| g.shape.area()).collect();
    let mut meetings = Vec::new();
    for (p, ends) in &spots {
        let through: Vec<(usize, f64)> = (0..n)
            .filter(|i| !ends.iter().any(|e| e.0 == *i))
            .filter_map(|i| {
                let s = ways[i].along(*p, tol)?;
                Some((i, s))
            })
            .collect();
        for (a, &(i, k)) in ends.iter().enumerate() {
            for &(j, l) in &ends[a + 1..] {
                if i != j && into(&ways, (i, k)).dot(into(&ways, (j, l))) > 1.0 - 1e-9 {
                    return Err(FrameError::Double(i.min(j), i.max(j)));
                }
            }
        }
        if ends.len() + through.len() < 2 {
            for (i, k) in ends {
                placed[*i].cuts[*k].past = -how.back;
            }
            continue;
        }
        let asked = how.choices.iter().find(|c| {
            let (i, k) = c.at;
            let k = if i < n && turned[i] { 1 - k } else { k };
            ends.contains(&(i, k))
        });
        let corner = asked.map_or(how.corner, |c| c.corner);
        let first = asked.and_then(|c| c.first);
        // the heavier first, of those alike the level ones, then as they were drawn
        let mut order = ends.clone();
        let rank = |e: &(usize, usize)| {
            let steep = (into(&ways, *e).z.abs() * 1e3).round();
            (Some(e.0) != first, -area[bars[e.0].group], steep, e.0)
        };
        order.sort_by(|a, b| {
            let (a, b) = (rank(a), rank(b));
            (a.0.cmp(&b.0))
                .then(a.1.total_cmp(&b.1))
                .then(a.2.total_cmp(&b.2))
                .then(a.3.cmp(&b.3))
        });
        let mut before: Vec<usize> = through.iter().map(|t| t.0).collect();
        let mut mitred = false;
        let mut rest = order.clone();
        if through.is_empty() {
            // of those alike the two that go on into each other the straightest are mitred, of
            // several such the most level
            type Pair = (f64, f64, (usize, usize), (usize, usize));
            let mut best: Option<Pair> = None;
            let shape = |e: (usize, usize)| &groups[bars[e.0].group].shape;
            let led = |e: (usize, usize)| first.is_none_or(|f| f == e.0);
            for (k, &a) in order.iter().enumerate() {
                for &b in &order[k + 1..] {
                    if shape(a) != shape(order[0]) || shape(a) != shape(b) || !(led(a) || led(b)) {
                        continue;
                    }
                    let (u, v) = (into(&ways, a), into(&ways, b));
                    let turn = (u.dot(v) * 20.0).round();
                    let steep = ((u.z.abs() + v.z.abs()) * 1e3).round();
                    if best.is_none_or(|q| (turn, steep) < (q.0, q.1)) {
                        best = Some((turn, steep, a, b));
                    }
                }
            }
            if let (Some((_, _, a, _)), Corner::Mitre) = (best, corner) {
                order.retain(|e| *e != a);
                order.insert(0, a);
            }
            let lead = order[0];
            // one that goes on straight; also of the others, where the first has none
            let goes_on = |a: (usize, usize), b: (usize, usize)| {
                into(&ways, a).dot(into(&ways, b)) < -1.0 + 1e-8
            };
            let straight = order[1..].iter().copied().find(|e| goes_on(lead, *e));
            let pair = match straight {
                Some(e) => Some((lead, e)),
                None if first.is_none() => {
                    let same = |e: &(usize, usize)| {
                        groups[bars[e.0].group].shape == groups[bars[lead.0].group].shape
                    };
                    let all: Vec<_> = order.iter().copied().filter(same).collect();
                    (all.iter().enumerate())
                        .flat_map(|(i, a)| all[i + 1..].iter().map(move |b| (*a, *b)))
                        .find(|(a, b)| goes_on(*a, *b))
                }
                None => None,
            };
            if let Some((a, b)) = pair {
                // both end square, face to face
                order.retain(|e| *e != a && *e != b);
                order.splice(0..0, [a, b]);
                before = vec![a.0, b.0];
                rest.retain(|e| *e != a && *e != b);
            } else if let (Corner::Mitre, Some((_, _, _, b))) = (corner, best) {
                let (u, v) = (into(&ways, lead), into(&ways, b));
                // between them: what comes in one way goes out the other
                let m = unit(u - v);
                for (e, m) in [(lead, m), (b, m * -1.0)] {
                    let q = &mut placed[e.0];
                    let dir = into(&ways, e);
                    let lean = dir.dot(m).clamp(0.02, 1.0);
                    let r = sections[q.group].radius();
                    let c = &mut q.cuts[e.1];
                    c.past = r * (1.0 - lean * lean).sqrt() / lean + 1e-3 * r;
                    c.planes.push((*p - m * (0.5 * how.gap), m));
                }
                mitred = true;
                order.retain(|e| *e != b);
                order.insert(1, b);
                before = vec![lead.0, b.0];
                rest.retain(|e| *e != lead && *e != b);
            } else {
                // it runs on to the far side of those that end at it
                let u = into(&ways, lead);
                let mut far: Option<(Vec3, Vec3, f64)> = None;
                for e in &order[1..] {
                    let q = &placed[e.0];
                    let s = if e.1 == 0 { 0.0 } else { q.way.long() };
                    let d = q.way.dir(s);
                    let m = u - d * u.dot(d);
                    if m.length() < 0.2 {
                        continue;
                    }
                    let m = unit(m);
                    let r = sections[q.group].reach(&q.frame(s), m);
                    let on = r / u.dot(m);
                    if far.is_none_or(|f| on > f.2) {
                        far = Some((*p + m * r, m, on));
                    }
                }
                if let Some((at, m, on)) = far {
                    let q = &mut placed[lead.0];
                    let r = sections[q.group].radius();
                    let lean = u.dot(m);
                    let c = &mut q.cuts[lead.1];
                    c.past =
                        on.max(0.0) + r * (1.0 - lean * lean).max(0.0).sqrt() / lean + 1e-3 * r;
                    c.planes.push((at, m));
                }
                before = vec![lead.0];
                rest.retain(|e| *e != lead);
            }
        }
        for &e in &rest {
            let u = into(&ways, e);
            let own = {
                let q = &placed[e.0];
                let s = if e.1 == 0 { 0.0 } else { q.way.long() };
                q.frame(s)
            };
            let mut cut = Cut {
                past: 0.0,
                planes: Vec::new(),
                round: Vec::new(),
            };
            for &i in &before {
                let q = &placed[i];
                let s = match through.iter().find(|t| t.0 == i) {
                    Some(t) => t.1,
                    None => {
                        let k = ends.iter().find(|x| x.0 == i).map_or(0, |x| x.1);
                        if k == 0 {
                            0.0
                        } else {
                            q.way.long()
                        }
                    }
                };
                let d = q.way.dir(s);
                let m = u - d * u.dot(d);
                if m.length() < 1e-3 {
                    // (they go on straight, on the two sides of what is between them)
                    continue;
                }
                let lean = m.length();
                let m = unit(m);
                let at = q.frame(s);
                let sec = &sections[q.group];
                let near = sec.reach(&at, m * -1.0);
                let side = unit(d.cross(m));
                let mine = &sections[bars[e.0].group];
                let wide = [-mine.reach(&own, side * -1.0), mine.reach(&own, side)];
                // a side that is flat over the most of what comes to it: a tube's rounded
                // corners are not cut round
                let whole = [-sec.reach(&at, side * -1.0), sec.reach(&at, side)];
                let flat = sec.flat(&at, m * -1.0, side).is_some_and(|(a, b)| {
                    let over = b.min(wide[1]) - a.max(wide[0]);
                    let narrow = (wide[1] - wide[0]).min(whole[1] - whole[0]);
                    over > 0.6 * narrow && matches!(q.way, Way::Line { .. })
                });
                let r = mine.radius();
                let slant = r * (1.0 - lean * lean).max(0.0).sqrt() / lean + 1e-3 * r;
                if flat || !how.fitted {
                    let at = *p - m * (near + how.gap);
                    // (two that go on straight have one side: the nearer of two alike is enough)
                    match (cut.planes.iter_mut()).find(|q| q.1.dot(m) > 1.0 - 1e-12) {
                        Some(q) if q.0.dot(m) > at.dot(m) => q.0 = at,
                        Some(_) => {}
                        None => cut.planes.push((at, m)),
                    }
                    // (it may begin past the line: the section can stand beside it)
                    cut.past = cut.past.max(slant + (-near / lean).max(0.0));
                } else {
                    cut.planes.push((*p, m));
                    cut.round.push((i, *p - m * (near + how.gap), m));
                    cut.past = cut.past.max(slant);
                }
            }
            placed[e.0].cuts[e.1] = cut;
            before.push(e.0);
        }
        // (told by the lines as they were given)
        let given = |(i, k): (usize, usize)| (i, if turned[i] { 1 - k } else { k });
        meetings.push(Meeting {
            at: *p,
            ends: order.into_iter().map(given).collect(),
            through: through.into_iter().map(|t| t.0).collect(),
            mitred,
        });
    }
    Ok(Plan {
        bars: placed,
        sections,
        meetings,
        size,
    })
}

/// The half of the space on the side of `at` that `n` points to, `size` big.
fn beyond(at: Vec3, n: Vec3, size: f64) -> Part {
    let x = match n.x.abs() < 0.9 {
        true => Vec3::new(1.0, 0.0, 0.0),
        false => Vec3::new(0.0, 1.0, 0.0),
    };
    let frame = Frame::new(at, n, x);
    let corner = Frame {
        o: frame.at(-0.5 * size, -0.5 * size, 0.0),
        ..frame
    };
    box_part(size, size, size).transformed(&Xform::from_frames(&Frame::world(), &corner))
}

impl Plan {
    /// The outline `p` along member `i`, cut by its planes.
    fn solid(&self, i: usize, p: &Profile) -> Option<Part> {
        let b = &self.bars[i];
        let long = b.way.long();
        let (mut from, mut to) = (-b.cuts[0].past, long + b.cuts[1].past);
        // a plane square to the member only makes it shorter
        let mut planes = Vec::new();
        for (k, c) in b.cuts.iter().enumerate() {
            for &(at, n) in &c.planes {
                let s = if k == 0 { 0.0 } else { long };
                let d = b.way.dir(s);
                let square = matches!(b.way, Way::Line { .. }) && d.dot(n).abs() > 1.0 - 1e-12;
                match square {
                    true if k == 0 => from = from.max((at - b.way.at(0.0)).dot(d)),
                    true => to = to.min((at - b.way.at(0.0)).dot(d)),
                    false => planes.push((at, n)),
                }
            }
        }
        if to - from < 1e-6 * self.size {
            return None;
        }
        let f = b.frame(from);
        let mut part = match b.way {
            Way::Line { .. } => extrude(p, &f, to - from).ok()?,
            Way::Arc { o, axis, .. } => {
                let turn = (to - from) / b.way.radius();
                bent(p, &f, o, axis, turn)?
            }
        };
        let size = 4.0 * (to - from) + 8.0 * self.sections[b.group].radius();
        for (at, n) in planes {
            // (one whose plane it does not reach stays as it is)
            let fine = 1e-3 * self.sections[b.group].radius();
            let reaches = (part.edges().iter())
                .flat_map(|e| e.polyline(fine))
                .any(|p| (p - at).dot(n) > 1e-9 * self.size);
            if reaches {
                // (where that cannot be cut, for a face just touches, moved aside by a hair)
                let hair = 1e-5 * self.sections[b.group].radius();
                part = [0.0, hair, -hair]
                    .iter()
                    .find_map(|by| self.less(&part, i, &beyond(at + n * *by, n, size)))?;
            }
        }
        Some(part)
    }

    /// `part` of member `i` without `off`.
    fn less(&self, part: &Part, i: usize, off: &Part) -> Option<Part> {
        let cut = boolean(part, off, BoolOp::Subtract).ok()?;
        Some(self.main(cut, i)).filter(closes)
    }

    /// The lump of what is left of member `i` that is the member.
    fn main(&self, part: Part, i: usize) -> Part {
        let lumps = components(&part.faces);
        if lumps.len() < 2 {
            return part;
        }
        // the one that goes on longest along it
        let b = &self.bars[i];
        let d = b.way.dir(0.5 * b.way.long());
        let long = |l: &Vec<usize>| {
            let along = (l.iter())
                .flat_map(|f| &part.faces[*f].loops)
                .flat_map(|l| &l.coedges)
                .map(|c| c.edge.start.dot(d));
            let (lo, hi) = along.fold((f64::MAX, f64::MIN), |(lo, hi), s| (lo.min(s), hi.max(s)));
            hi - lo
        };
        let best = lumps.iter().max_by(|a, b| long(a).total_cmp(&long(b)));
        let best = best.map_or(Vec::new(), |b| b.clone());
        Part {
            faces: best.into_iter().map(|f| part.faces[f].clone()).collect(),
            ..Default::default()
        }
    }

    /// Member `i` as its cuts leave it, and which of its ends came out flat; with `aside` what
    /// it is cut to moved aside so far, with `back` the last first, with `plain` cut flat where
    /// what it is cut to begins.
    fn cut(
        &self,
        i: usize,
        hulls: &[Option<Part>],
        (aside, back, plain): (f64, bool, bool),
    ) -> R<Option<(Part, [bool; 2])>> {
        let b = &self.bars[i];
        let r = self.sections[b.group].radius();
        let whole = self.solid(i, &self.sections[b.group].whole);
        let mut part = whole.ok_or(FrameError::Short(i))?;
        let mut flat = [false; 2];
        for (c, flat) in b.cuts.iter().zip(&mut flat) {
            let mut round = c.round.clone();
            if back {
                round.reverse();
            }
            for (j, at, n) in round {
                let hull = hulls[j].as_ref().ok_or(FrameError::Short(j))?;
                let by = n * (aside * r);
                let cut = match plain {
                    true => None,
                    false if aside == 0.0 => self.less(&part, i, hull),
                    false => {
                        let mut x = Xform::IDENTITY;
                        x.t = by;
                        self.less(&part, i, &hull.transformed(&x))
                    }
                };
                let cut = cut.or_else(|| {
                    // (its shape cannot be followed: flat, where that begins)
                    *flat = true;
                    let size = 4.0 * b.way.long() + 8.0 * r;
                    self.less(&part, i, &beyond(at + by, n, size))
                });
                let Some(cut) = cut else { return Ok(None) };
                part = cut;
            }
        }
        if part.faces.is_empty() {
            return Err(FrameError::Short(i));
        }
        Ok(sound(&part).then_some((part, flat)))
    }

    fn member(&self, i: usize, hulls: &[Option<Part>]) -> R<Member> {
        let b = &self.bars[i];
        let ways = [
            (0.0, false, false),
            (0.0, true, false),
            (1e-4, false, false),
            (0.0, false, true),
            (1e-4, false, true),
        ];
        let mut made = None;
        for how in ways {
            made = self.cut(i, hulls, how)?;
            if made.is_some() || b.cuts.iter().all(|c| c.round.is_empty()) {
                break;
            }
        }
        let (part, flat) = made.ok_or(FrameError::Broken(i))?;
        let mut angles = [0, 1].map(|k| {
            let c = &b.cuts[k];
            let s = if k == 0 { 0.0 } else { b.way.long() };
            let d = b.way.dir(s);
            match (&c.planes[..], c.round.is_empty()) {
                ([], true) => Some(0.0),
                ([(_, n)], alone) if alone || flat[k] => {
                    Some(d.dot(*n).abs().min(1.0).acos().to_degrees())
                }
                _ => None,
            }
        });
        let mut turn = None;
        if let [Some(a), Some(z)] = angles {
            if a.min(z) > 1e-6 {
                let lean = [0, 1].map(|k| {
                    let s = if k == 0 { 0.0 } else { b.way.long() };
                    let (f, n) = (b.frame(s), b.cuts[k].planes[0].1);
                    f.y.dot(n).atan2(f.x.dot(n))
                });
                let t = (lean[1] - lean[0]).to_degrees();
                turn = Some(180.0 - (180.0 - t).rem_euclid(360.0));
            }
        }
        // from end to end, as it is
        let edges = part.edges();
        let reach = |f: &dyn Fn(Vec3) -> f64| {
            edges.iter().fold((f64::MAX, f64::MIN), |(lo, hi), e| {
                let least = |s: f64| least(e, &|p| s * f(p));
                (lo.min(least(1.0)), hi.max(-least(-1.0)))
            })
        };
        let (length, mid) = match b.way {
            Way::Line { a, dir, .. } => {
                let (lo, hi) = reach(&|p| (p - a).dot(dir));
                (hi - lo, 0.5 * (lo + hi))
            }
            Way::Arc { o, axis, .. } => {
                let mid = b.way.at(0.5 * b.way.long()) - o;
                let (lo, hi) = reach(&|p| {
                    let q = p - o;
                    mid.cross(q).dot(axis).atan2(mid.dot(q))
                });
                let r = b.way.radius();
                ((hi - lo) * r, 0.5 * (lo + hi) * r + 0.5 * b.way.long())
            }
        };
        let sec = &self.sections[b.group];
        let mut mid = b.frame(mid);
        mid.o = mid.at(sec.middle[0], sec.middle[1], 0.0);
        let straight = matches!(b.way, Way::Line { .. });
        let rim = (sec.round && straight).then(|| {
            let round = |n: Vec3| mid.y.dot(n).atan2(mid.x.dot(n));
            let planes = |c: &Cut| -> Vec<Vec3> {
                let round = c.round.iter().map(|r| r.2);
                c.planes.iter().map(|p| p.1).chain(round).collect()
            };
            let slanted = |n: &Vec3| (*n - mid.z * n.dot(mid.z)).length() > 1e-6;
            let leans = b.cuts.iter().flat_map(planes).filter(slanted);
            Rim {
                leans: leans.map(round).collect(),
                lines: rims(&part, &mid),
            }
        });
        if b.turned {
            angles.swap(0, 1);
        }
        Ok(Member {
            part,
            bar: i,
            length,
            angles,
            turn,
            mid,
            rim,
        })
    }
}

/// The edges at the ends of a straight round member as they run round it, seen from its middle
/// `mid`: those outside, those within.
fn rims(part: &Part, mid: &Frame) -> [Vec<[[f64; 2]; 2]>; 2] {
    let mut seen: Vec<&Arc<Edge>> = Vec::new();
    let mut out = [Vec::new(), Vec::new()];
    let at = |p: Vec3| {
        let d = p - mid.o;
        let (x, y) = (d.dot(mid.x), d.dot(mid.y));
        ([y.atan2(x), d.dot(mid.z)], x.hypot(y))
    };
    let edges = || {
        part.faces
            .iter()
            .flat_map(|f| &f.loops)
            .flat_map(|l| &l.coedges)
    };
    let far = edges().map(|c| at(c.edge.start).1).fold(0.0, f64::max);
    for c in edges() {
        if seen.iter().any(|e| Arc::ptr_eq(e, &c.edge)) {
            continue;
        }
        seen.push(&c.edge);
        const N: usize = 240;
        let (a, b) = c.edge.range();
        let points: Vec<_> = (0..=N)
            .map(|k| at(c.edge.curve.point(a + (b - a) * k as f64 / N as f64)))
            .collect();
        let r = points[N / 2].1;
        // (one that runs along it, or across its wall, is no rim)
        let round = points.iter().all(|p| (p.1 - r).abs() < 1e-3 * far);
        let turns = (points.windows(2)).any(|w| wrapped(w[1].0[0] - w[0].0[0]).abs() > 1e-9);
        if round && turns {
            let within = usize::from(r < far - 1e-3 * far);
            out[within].extend(points.windows(2).map(|w| [w[0].0, w[1].0]));
        }
    }
    out
}

/// The least `f` is on the edge `e`.
fn least(e: &Edge, f: &dyn Fn(Vec3) -> f64) -> f64 {
    let ends = f(e.start).min(f(e.end));
    if matches!(e.curve, Curve::Line { .. }) {
        return ends;
    }
    let (a, b) = e.range();
    let at = |t: f64| f(e.curve.point(t));
    const N: usize = 24;
    let step = (b - a) / N as f64;
    let all = (0..=N).map(|k| (k, at(a + step * k as f64)));
    let Some((k, _)) = all.min_by(|x, y| x.1.total_cmp(&y.1)) else {
        return ends;
    };
    let mut lo = a + step * k.saturating_sub(1) as f64;
    let mut hi = a + step * (k + 1).min(N) as f64;
    for _ in 0..40 {
        let (p, q) = (lo + 0.382 * (hi - lo), lo + 0.618 * (hi - lo));
        match at(p) < at(q) {
            true => hi = q,
            false => lo = p,
        }
    }
    ends.min(at(0.5 * (lo + hi)))
}

/// Whether its faces close it when they are meshed.
pub(crate) fn sound(part: &Part) -> bool {
    let size = part.bounds().map_or(1.0, |(a, b)| (b - a).length());
    let (mut m, rep) = crate::tessellate_part(part, &crate::TessParams::for_part(part));
    m.weld(1e-7 * size);
    let mut on = std::collections::HashMap::<(u32, u32), i32>::new();
    for t in &m.triangles {
        for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
            *on.entry((a.min(b), a.max(b))).or_default() += if a < b { 1 } else { -1 };
        }
    }
    rep.failed_faces == 0 && on.values().all(|n| *n == 0)
}

/// Whether every edge of it is on two faces.
fn closes(part: &Part) -> bool {
    let mut on = std::collections::HashMap::<*const Edge, usize>::new();
    let all = part
        .faces
        .iter()
        .flat_map(|f| &f.loops)
        .flat_map(|l| &l.coedges);
    for c in all.filter(|c| !c.edge.is_degenerate()) {
        *on.entry(Arc::as_ptr(&c.edge)).or_default() += 1;
    }
    on.values().all(|n| *n == 2)
}

/// The outline `p`, drawn in `f`, taken round the axis through `o` by `turn` radians.
fn bent(p: &Profile, f: &Frame, o: Vec3, axis: Vec3, turn: f64) -> Option<Part> {
    // the outline as it is seen in the plane through the axis: x away from it, y along it
    let out = unit(f.o - o - axis * (f.o - o).dot(axis));
    let far = (f.o - o).dot(out);
    let high = (f.o - o).dot(axis);
    let to = |v: Vec3| [v.dot(out), v.dot(axis)];
    let (x, y) = (to(f.x), to(f.y));
    let m = |p: [f64; 2]| {
        [
            far + x[0] * p[0] + y[0] * p[1],
            high + x[1] * p[0] + y[1] * p[1],
        ]
    };
    let flips = x[0] * y[1] - x[1] * y[0] < 0.0;
    let lean = x[1].atan2(x[0]);
    let ring = |l: &Loop2| {
        let segs = l.segs.iter().map(|s| match *s {
            Seg2::Line { a, b } => Seg2::Line { a: m(a), b: m(b) },
            Seg2::Arc { center, r, a0, a1 } => {
                let at = |a: f64| if flips { lean - a } else { lean + a };
                Seg2::Arc {
                    center: m(center),
                    r,
                    a0: at(a0),
                    a1: at(a1),
                }
            }
        });
        let l = Loop2 {
            segs: segs.collect(),
        };
        if flips {
            l.reversed()
        } else {
            l
        }
    };
    let flat = Profile {
        outer: ring(&p.outer),
        holes: p.holes.iter().map(ring).collect(),
    };
    let place = Frame {
        o,
        x: out,
        y: axis,
        z: out.cross(axis),
    };
    let part = revolve_local(&flat, ProfileAxis::Y, turn).ok()?;
    Some(part.transformed(&Xform::from_frames(&Frame::world(), &place)))
}

/// The members of the frame, each a solid of its own.
pub fn frame(bars: &[Bar], groups: &[Group], how: &How) -> R<Vec<Member>> {
    use rayon::prelude::*;
    let plan = plan(bars, groups, how)?;
    // what others are cut to first: nothing waits for anything then, however many frames are
    // made at once
    let mut needed = vec![false; bars.len()];
    for (j, ..) in plan
        .bars
        .iter()
        .flat_map(|b| &b.cuts)
        .flat_map(|c| &c.round)
    {
        needed[*j] = true;
    }
    let hull = |j: usize| {
        let p = &plan.sections[plan.bars[j].group].hull;
        needed[j].then(|| plan.solid(j, p)).flatten()
    };
    let hulls: Vec<Option<Part>> = (0..bars.len()).into_par_iter().map(hull).collect();
    (0..bars.len())
        .into_par_iter()
        .map(|i| plan.member(i, &hulls))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::profiles::find;

    fn v(x: f64, y: f64, z: f64) -> Vec3 {
        Vec3::new(x, y, z)
    }

    fn line(a: Vec3, b: Vec3, group: usize) -> Bar {
        let e = Edge::new(Curve::Line { o: a, dir: b - a }, a, b, true);
        Bar {
            path: Arc::new(e),
            group,
        }
    }

    fn arc(o: Vec3, z: Vec3, a: Vec3, b: Vec3, group: usize) -> Bar {
        let radius = (a - o).length();
        let frame = Frame::new(o, z, a - o);
        let e = Edge::new(Curve::Circle { frame, radius }, a, b, true);
        Bar {
            path: Arc::new(e),
            group,
        }
    }

    fn of(name: &str) -> Group {
        Group::of(find(name).unwrap().shape.clone())
    }

    fn volume(p: &Part) -> f64 {
        let mut params = crate::TessParams::for_part(p);
        (params.deflection, params.max_angle) = (0.01, 0.05);
        let (mut m, rep) = crate::tessellate_part(p, &params);
        m.weld(1e-7 * p.bounds().map_or(1.0, |(a, b)| (b - a).length()));
        assert!(
            rep.failed_faces == 0 && m.is_watertight(),
            "{} faces",
            p.faces.len()
        );
        m.signed_volume()
    }

    /// The members closed, and none of them in another.
    fn checked(m: &[Member]) -> f64 {
        let all: f64 = m.iter().map(|m| volume(&m.part)).sum();
        for (i, a) in m.iter().enumerate() {
            for b in &m[i + 1..] {
                let (Some(p), Some(q)) = (a.part.bounds(), b.part.bounds()) else {
                    panic!()
                };
                let apart = |a: f64, b: f64, c: f64, d: f64| b <= c + 1e-6 || d <= a + 1e-6;
                if apart(p.0.x, p.1.x, q.0.x, q.1.x)
                    || apart(p.0.y, p.1.y, q.0.y, q.1.y)
                    || apart(p.0.z, p.1.z, q.0.z, q.1.z)
                {
                    continue;
                }
                let Ok(both) = boolean(&a.part, &b.part, BoolOp::Intersect) else {
                    continue;
                };
                if both.faces.is_empty() {
                    continue;
                }
                let shared = volume(&both);
                assert!(shared.abs() < 1e-3, "{} in {}: {shared}", a.bar, b.bar);
            }
        }
        all
    }

    /// The edges of a box.
    fn cage(x: f64, y: f64, z: f64) -> Vec<Bar> {
        let c = |i: usize| {
            v(
                [0.0, x, x, 0.0][i % 4],
                [0.0, 0.0, y, y][i % 4],
                if i < 4 { 0.0 } else { z },
            )
        };
        let mut out = Vec::new();
        for i in 0..4 {
            out.push(line(c(i), c((i + 1) % 4), 0));
            out.push(line(c(i + 4), c((i + 1) % 4 + 4), 0));
            out.push(line(c(i), c(i + 4), 0));
        }
        out
    }

    /// A cage of square tube: its level members mitred, its posts cut between them.
    #[test]
    fn a_cage_of_square_tube() {
        let bars = cage(600.0, 400.0, 800.0);
        let m = frame(&bars, &[of("SHS 40x40x3")], &How::default()).unwrap();
        let has = checked(&m);
        let area = find("SHS 40x40x3").unwrap().shape.area();
        // (the mitred ones are as long as their lines; the posts stop at the level ones' sides)
        let want = area * (4.0 * 600.0 + 4.0 * 400.0 + 4.0 * 760.0);
        assert!((has - want).abs() < 2e-4 * want, "{has} {want}");
        for x in &m {
            let post =
                matches!(&bars[x.bar].path.curve, Curve::Line { dir, .. } if dir.z.abs() > 1.0);
            match post {
                true => assert!(x.angles == [Some(0.0); 2] && (x.length - 760.0).abs() < 1e-6),
                false => assert!(x.angles.iter().all(|a| (a.unwrap() - 45.0).abs() < 1e-9)),
            }
        }
        let all = meetings(&bars, &[of("SHS 40x40x3")], &How::default()).unwrap();
        assert!(all.len() == 8 && all.iter().all(|m| m.mitred && m.ends.len() == 3));
        // the posts running through instead
        let choices = (0..8).map(|k| Choice {
            at: (3 * (k % 4) + 2, k / 4),
            corner: Corner::Butt,
            first: Some(3 * (k % 4) + 2),
        });
        let how = How {
            choices: choices.collect(),
            ..How::default()
        };
        let m = frame(&bars, &[of("SHS 40x40x3")], &how).unwrap();
        checked(&m);
        assert!(m.iter().filter(|m| (m.length - 840.0).abs() < 1e-6).count() == 4);
    }

    /// Room for plates is left only where an end meets no other member.
    #[test]
    fn free_ends_are_cut_back() {
        let bars = [
            line(v(0.0, 0.0, 0.0), v(0.0, 0.0, 500.0), 0),
            line(v(0.0, 0.0, 500.0), v(400.0, 0.0, 500.0), 0),
        ];
        let long = |back: f64| {
            let how = How {
                back,
                ..How::default()
            };
            let m = frame(&bars, &[of("SHS 40x40x3")], &how).unwrap();
            checked(&m);
            let ends = |k: usize| m[k].part.bounds().unwrap();
            (ends(0).0.z, ends(0).1.z, ends(1).0.x, ends(1).1.x)
        };
        let (a, b) = (long(0.0), long(6.0));
        assert!((b.0 - a.0 - 6.0).abs() < 1e-6 && (a.3 - b.3 - 6.0).abs() < 1e-6);
        assert!((a.1 - b.1).abs() < 1e-6 && (a.2 - b.2).abs() < 1e-6);
    }

    /// Tubes notched for each other: thinner on thicker, and two alike.
    #[test]
    fn round_tubes_are_notched() {
        for (post, brace) in [
            ("CHS 60.3x3.2", "CHS 42.4x2.6"),
            ("CHS 48.3x3.2", "CHS 48.3x3.2"),
        ] {
            for lean in [0.0, 200.0] {
                let bars = [
                    line(v(0.0, 0.0, -300.0), v(0.0, 0.0, 300.0), 0),
                    line(v(0.0, 0.0, 0.0), v(400.0, 0.0, lean), 1),
                ];
                let m = frame(&bars, &[of(post), of(brace)], &How::default());
                let m = m.unwrap_or_else(|e| panic!("{post} {brace} {lean}: {e}"));
                checked(&m);
                assert_eq!(m[1].angles[0], None);
                assert!(m[1].part.faces.len() >= 4);
            }
        }
    }

    /// A beam coped into the web of another; a rail between two channels; an angle's corner.
    #[test]
    fn beams_are_coped() {
        let bars = [
            line(v(0.0, -500.0, 0.0), v(0.0, 500.0, 0.0), 0),
            line(v(0.0, 0.0, 0.0), v(800.0, 0.0, 0.0), 1),
        ];
        let groups = [of("IPE 200"), of("IPE 160")];
        let m = frame(&bars, &groups, &How::default()).unwrap();
        checked(&m);
        // it reaches the web between the flanges
        assert!(
            (m[1].length - (800.0 - 2.8)).abs() < 1e-6,
            "{}",
            m[1].length
        );
        let how = How {
            fitted: false,
            ..How::default()
        };
        let m = frame(&bars, &groups, &how).unwrap();
        assert!((m[1].length - 750.0).abs() < 1e-6 && m[1].angles[0] == Some(0.0));
        let angle = Group {
            anchor: [-1.0, -1.0],
            ..of("L 50x50x5")
        };
        let ring = [
            line(v(0.0, 0.0, 0.0), v(300.0, 0.0, 0.0), 0),
            line(v(300.0, 200.0, 0.0), v(300.0, 0.0, 0.0), 0),
            line(v(300.0, 200.0, 0.0), v(0.0, 200.0, 0.0), 0),
            line(v(0.0, 200.0, 0.0), v(0.0, 0.0, 0.0), 0),
        ];
        let m = frame(&ring, &[angle], &How::default()).unwrap();
        checked(&m);
        assert!(m.iter().all(|m| m.angles == [Some(45.0); 2]
            || m.angles.iter().all(|a| (a.unwrap() - 45.0).abs() < 1e-6)));
    }

    /// A bent handrail: straight, round a bend, straight; and a member along a closed ring of
    /// four quarter bends.
    #[test]
    fn members_go_round_bends() {
        let y = v(0.0, 1.0, 0.0);
        let bars = [
            line(v(0.0, 0.0, 0.0), v(300.0, 0.0, 0.0), 0),
            arc(
                v(300.0, 0.0, 100.0),
                y * -1.0,
                v(300.0, 0.0, 0.0),
                v(400.0, 0.0, 100.0),
                0,
            ),
            line(v(400.0, 0.0, 100.0), v(400.0, 0.0, 500.0), 0),
        ];
        for name in ["CHS 33.7x2.6", "SHS 30x30x2", "UPE 80"] {
            let g = of(name);
            let area = g.shape.area();
            let c = g.shape.centroid();
            let m = frame(&bars, &[g], &How::default()).unwrap();
            let has = checked(&m);
            assert!((m[1].length - 50.0 * PI).abs() < 1e-6, "{}", m[1].length);
            if c == [0.0; 2] {
                let want = area * (700.0 + 50.0 * PI);
                assert!((has - want).abs() < 1e-3 * want, "{name} {has} {want}");
            }
        }
        let sharp = [arc(
            v(0.0, 0.0, 0.0),
            y,
            v(20.0, 0.0, 0.0),
            v(-20.0, 0.0, 0.0),
            0,
        )];
        let err = frame(&sharp, &[of("SHS 50x50x4")], &How::default()).unwrap_err();
        assert_eq!(err, FrameError::Sharp(0));
    }

    #[test]
    fn many_frames_at_once_do_not_wait_for_each_other() {
        use rayon::prelude::*;
        let bars = [
            line(v(0.0, 0.0, 0.0), v(0.0, 0.0, 400.0), 0),
            line(v(0.0, 0.0, 200.0), v(300.0, 0.0, 200.0), 0),
            line(v(0.0, 0.0, 200.0), v(0.0, 300.0, 350.0), 0),
        ];
        let g = [of("CHS 33.7x2.6")];
        let made = |_| frame(&bars, &g, &How::default()).unwrap().len();
        let all: Vec<usize> = (0..64).into_par_iter().map(made).collect();
        assert_eq!(all, vec![3; 64]);
    }

    #[test]
    fn what_cannot_be_made_is_refused() {
        let g = [of("SHS 40x40x3")];
        let err = |bars: &[Bar]| frame(bars, &g, &How::default()).map(|_| ()).unwrap_err();
        assert_eq!(err(&[]), FrameError::Empty);
        let twice = [
            line(v(0.0, 0.0, 0.0), v(100.0, 0.0, 0.0), 0),
            line(v(0.0, 0.0, 0.0), v(200.0, 0.0, 0.0), 0),
        ];
        assert_eq!(err(&twice), FrameError::Double(0, 1));
        let short = [
            line(v(0.0, -100.0, 0.0), v(0.0, 100.0, 0.0), 0),
            line(v(30.0, -100.0, 0.0), v(30.0, 100.0, 0.0), 0),
            line(v(0.0, 0.0, 0.0), v(30.0, 0.0, 0.0), 0),
        ];
        assert_eq!(err(&short), FrameError::Short(2));
    }

    /// Members that can take each other's place are of one kind.
    #[test]
    fn members_are_sorted_into_kinds() {
        let bars = cage(600.0, 400.0, 800.0);
        let m = frame(&bars, &[of("SHS 40x40x3")], &How::default()).unwrap();
        let k = kinds(&m, |_, _| true);
        let mut n: Vec<usize> = k.iter().map(Vec::len).collect();
        n.sort();
        assert_eq!(n, [4, 4, 4]);
        for x in m.iter().filter(|m| m.turn.is_some()) {
            assert!(x.turn.unwrap().abs() < 1e-6, "{:?}", x.turn);
        }
        // a zigzag: cut the same way at both ends
        let bars = [
            line(v(0.0, 0.0, 0.0), v(300.0, 0.0, 0.0), 0),
            line(v(300.0, 0.0, 0.0), v(300.0, 300.0, 0.0), 0),
            line(v(300.0, 300.0, 0.0), v(600.0, 300.0, 0.0), 0),
            line(v(600.0, 300.0, 0.0), v(600.0, 300.0, 300.0), 0),
        ];
        let m = frame(&bars, &[of("CHS 33.7x2.6")], &How::default()).unwrap();
        assert!((m[1].turn.unwrap().abs() - 180.0).abs() < 1e-6);
        assert!((m[2].turn.unwrap().abs() - 90.0).abs() < 1e-6);
        // the two ends are one piece, turned about; those between are not
        let k = kinds(&m, |_, _| true);
        assert_eq!(k.iter().map(Vec::len).collect::<Vec<_>>(), [2, 1, 1]);
        // an angle's two hands are two kinds
        let two = |turned: f64| {
            let bars = [
                line(v(0.0, 0.0, 0.0), v(300.0, 0.0, 0.0), 0),
                line(v(300.0, 0.0, 0.0), v(300.0, 300.0, 0.0), 0),
            ];
            let g = Group {
                turned,
                ..of("L 60x40x5")
            };
            frame(&bars, &[g], &How::default()).unwrap().remove(0)
        };
        let hands = [two(0.0), two(180.0), two(0.0)];
        let k = kinds(&hands, |_, _| true);
        assert_eq!(k, [vec![0, 2], vec![1]]);
    }

    /// Braces notched to square posts and rails are one kind with their mirror images.
    #[test]
    fn notched_braces_are_told_apart_by_their_cuts() {
        let v3 = |x: f64, z: f64| v(x, 0.0, z);
        let bars = |x: f64| {
            [
                line(v(0.0, 0.0, 0.0), v(0.0, 0.0, 600.0), 0),
                line(v(x, 0.0, 0.0), v(x, 0.0, 600.0), 0),
                line(v(0.0, 0.0, 300.0), v(x, 0.0, 300.0), 0),
                line(v(0.0, 0.0, 300.0), v(x, 0.0, 600.0), 1),
                line(v(x, 0.0, 300.0), v(0.0, 0.0, 0.0), 1),
            ]
        };
        let g = [of("SHS 50x50x3"), of("CHS 33.7x2.6")];
        let one = frame(&bars(600.0), &g, &How::default()).unwrap();
        let two = frame(&bars(-600.0), &g, &How::default()).unwrap();
        let all: Vec<Member> = one.into_iter().chain(two).collect();
        let k = kinds(&all, |a, b| (a % 5 < 3) == (b % 5 < 3));
        // the posts, the rails, and the braces: one runs up to a post from a rail, one down
        assert_eq!(k.iter().map(Vec::len).collect::<Vec<_>>(), [4, 2, 4]);
        let v: Vec<f64> = k[2].iter().map(|i| volume(&all[*i].part)).collect();
        assert!(v.iter().all(|x| (x - v[0]).abs() < 1e-3 * v[0]), "{v:?}");
        // one that ends at the middle of a post besides is another
        let mut other = bars(600.0);
        other[4] = line(v3(600.0, 300.0), v3(0.0, 100.0), 1);
        let three = frame(&other, &g, &How::default()).unwrap();
        let both = [all[3].clone(), three[4].clone()];
        assert_eq!(kinds(&both, |_, _| true).len(), 2);
    }

    /// Two braces that cross: the lighter in two pieces.
    #[test]
    fn crossing_members_are_cut() {
        let bars = [
            line(v(0.0, 0.0, 0.0), v(600.0, 0.0, 400.0), 0),
            line(v(600.0, 0.0, 0.0), v(0.0, 0.0, 400.0), 0),
            line(v(0.0, 50.0, 0.0), v(600.0, 50.0, 0.0), 0),
        ];
        let g = [of("SHS 30x30x2")];
        let all = uncrossed(&bars, &g);
        assert_eq!(all.iter().map(|b| b.1).collect::<Vec<_>>(), [0, 1, 1, 2]);
        let bars: Vec<Bar> = all.into_iter().map(|b| b.0).collect();
        let m = frame(&bars[..3], &g, &How::default()).unwrap();
        checked(&m);
        assert!((m[1].length - m[2].length).abs() < 1e-6 && m[1].length < 351.0);
        assert_eq!(kinds(&m, |_, _| true).len(), 2);
        let ghost = ghost(&bars, &g, &How::default()).unwrap();
        assert!(ghost.lines.len() == 4 * 6 && ghost.meetings.len() == 1);
    }
}
