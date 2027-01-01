//! Pipes laid along lines in space: where the lines turn, branch, change size or end, the
//! elbows, tees, reducers, flanges and caps that belong there are put in, and the pipes between
//! them cut to what is left; tube that is bent instead runs through in one piece.

mod path;
pub mod route;
pub mod sizes;
mod solid;

pub use path::{tube, Bit};
pub use solid::solid;

#[cfg(test)]
mod tests;

use crate::geom::Frame;
use nurbix_nurbs::Vec3;
use sizes::{Flange, Size};

/// How a pipe goes round a corner.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Corner {
    /// By an elbow of its own, this far from its ends to the corner for a right angle.
    Elbow(f64),
    /// Bent, its middle line at this radius.
    Bend(f64),
}

/// A pipe and what it is laid with.
#[derive(Clone, Debug, PartialEq)]
pub struct Spec {
    pub od: f64,
    pub wall: f64,
    /// Its size in the tables; a pipe of its own measures has no fittings but elbows.
    pub size: Option<Size>,
    pub corner: Corner,
    pub flange: Option<Flange>,
}

/// What a line ends with.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum End {
    #[default]
    Plain,
    /// A flange, its face where the line ends; `gasket`: one lies there before it.
    Flange {
        gasket: bool,
    },
    /// A flange with a blind one bolted to it.
    Blind,
    Cap,
}

/// A line pipes run along.
#[derive(Clone, Debug, PartialEq)]
pub struct Leg {
    pub path: Vec<Vec3>,
    pub spec: usize,
    pub ends: [End; 2],
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct How {
    /// What is left open at a weld for its root.
    pub gap: f64,
    /// How thick a gasket is.
    pub gasket: f64,
    /// Branches by tees where there is one of the sizes; else they are welded onto the pipe.
    pub tees: bool,
}

impl Default for How {
    fn default() -> How {
        How {
            gap: 0.0,
            gasket: 2.0,
            tees: true,
        }
    }
}

/// A branch welded onto a pipe: where its axis starts, which way it goes, how wide it is inside.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Branch {
    pub at: Vec3,
    pub way: Vec3,
    pub bore: f64,
}

/// The pipe a branch sits on: a point of its axis, its direction, its outer radius with the gap.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Saddle {
    pub at: Vec3,
    pub way: Vec3,
    pub radius: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub enum Kind {
    /// A straight pipe, or one bent at its corners.
    Pipe {
        holes: Vec<Branch>,
        /// What its ends are cut to.
        cut: [Option<Saddle>; 2],
    },
    /// Cut from a right-angled one where it turns by less.
    Elbow,
    /// Its run along the frame's x and its outlet along z, as far as `c` and `m`.
    Tee {
        to: usize,
        c: f64,
        m: f64,
    },
    /// From the wide end at the frame's origin along z to the narrow one, of the spec `to`.
    Reducer {
        to: usize,
        long: f64,
    },
    /// Its face at the frame's origin, the pipe along z.
    Flange(Flange),
    BlindFlange(Flange),
    Gasket {
        inner: f64,
        outer: f64,
        thick: f64,
    },
    /// From its open end along z.
    Cap {
        long: f64,
    },
}

/// A piece of a laid pipe.
#[derive(Clone, Debug)]
pub struct Piece {
    pub kind: Kind,
    pub spec: usize,
    /// The line it lies on.
    pub leg: usize,
    pub at: Frame,
    /// The middle line of a pipe or an elbow.
    pub path: Vec<Bit>,
}

impl Piece {
    /// How long its middle line is.
    pub fn middle(&self) -> f64 {
        self.path.iter().map(Bit::length).sum()
    }

    /// How far an elbow turns, in degrees.
    pub fn turn(&self) -> f64 {
        self.path.iter().map(Bit::turn).sum::<f64>().to_degrees()
    }

    /// How long a pipe is cut: along its middle line, or to the farthest point of an end cut to
    /// the pipe it sits on.
    pub fn cut_length(&self, od: f64) -> f64 {
        let mut long = self.middle();
        let Kind::Pipe { cut, .. } = &self.kind else {
            return long;
        };
        let (Some(first), Some(last)) = (self.path.first(), self.path.last()) else {
            return long;
        };
        let ends = [
            (first.start(), first.way(false)),
            (last.end(), last.way(true) * -1.0),
        ];
        for (c, (o, into)) in cut.iter().zip(ends) {
            let Some(c) = c else { continue };
            let f = Frame::new(o, into, c.way);
            // where each line of its wall comes out of the other pipe
            let out = (0..360).filter_map(|k| {
                let (s, co) = (f64::from(k).to_radians()).sin_cos();
                let p = o + (f.x * co + f.y * s) * (0.5 * od);
                c.leaves(p, into)
            });
            long -= out.fold(f64::MAX, f64::min).min(long);
        }
        long
    }
}

impl Saddle {
    /// How far along `way` from `p` the line leaves it.
    fn leaves(&self, p: Vec3, way: Vec3) -> Option<f64> {
        let flat = |v: Vec3| v - self.way * v.dot(self.way);
        let (d, q) = (flat(way), flat(p - self.at));
        let (a, b) = (d.dot(d), q.dot(d));
        let under = b * b - a * (q.dot(q) - self.radius * self.radius);
        (a > 1e-12 && under >= 0.0).then(|| (under.sqrt() - b) / a)
    }
}

/// What does not go, and where.
#[derive(Clone, Debug, PartialEq)]
pub struct Wrong {
    pub what: String,
    pub at: Vec3,
}

fn wrong<T>(at: Vec3, what: impl Into<String>) -> Result<T, Wrong> {
    Err(Wrong {
        what: what.into(),
        at,
    })
}

/// Pipes laid: their pieces, and the welds by the outside diameter they go round.
#[derive(Clone, Debug, Default)]
pub struct Laid {
    pub pieces: Vec<Piece>,
    pub welds: Vec<(f64, usize)>,
    /// Where two pipes that do not meet run through each other.
    pub clashes: Vec<Vec3>,
}

/// Points nearer than this are one (mm).
const NEAR: f64 = 1e-4;
/// Ways that differ by less than this (rad) are one.
const STRAIGHT: f64 = 1e-4;

/// A straight stretch between two nodes.
#[derive(Clone, Copy, Debug)]
struct Seg {
    ends: [usize; 2],
    leg: usize,
    spec: usize,
}

/// What is at a node, seen from a stretch that ends there.
#[derive(Clone, Copy, Debug)]
enum Meets {
    /// The pipe ends this far from it, and is welded to a fitting there or not.
    Ends { off: f64, weld: bool },
    /// It goes on into another stretch: straight, or round a corner.
    On { seg: usize, bend: f64 },
    /// It ends cut to the pipe that runs through there.
    Sits { on: usize },
}

struct Net<'a> {
    nodes: Vec<Vec3>,
    segs: Vec<Seg>,
    specs: &'a [Spec],
    how: &'a How,
    /// What each stretch meets at its two ends.
    meets: Vec<[Option<Meets>; 2]>,
    /// The branches that sit on a stretch, by the node.
    sits: Vec<(usize, Branch)>,
    out: Laid,
}

/// The pieces along `legs`; where they meet they are joined.
pub fn lay(legs: &[Leg], specs: &[Spec], how: &How) -> Result<Laid, Wrong> {
    let mut net = Net::of(legs, specs, how)?;
    for n in 0..net.nodes.len() {
        net.node(n, legs)?;
    }
    net.pipes()?;
    net.clashes();
    Ok(net.out)
}

fn apart(a: [Vec3; 2], b: [Vec3; 2]) -> (f64, Vec3) {
    // the nearest points of two stretches, by going to and fro between them
    let on = |[p, q]: [Vec3; 2], x: Vec3| {
        let d = q - p;
        p + d * ((x - p).dot(d) / d.dot(d)).clamp(0.0, 1.0)
    };
    let (d, e) = (a[1] - a[0], b[1] - b[0]);
    let w = a[0] - b[0];
    let (dd, de, ee) = (d.dot(d), d.dot(e), e.dot(e));
    let det = dd * ee - de * de;
    let s = if det > 1e-12 * dd * ee {
        ((de * e.dot(w) - ee * d.dot(w)) / det).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let mut p = a[0] + d * s;
    let mut q = on(b, p);
    for _ in 0..3 {
        p = on(a, q);
        q = on(b, p);
    }
    ((p - q).length(), (p + q) * 0.5)
}

impl<'a> Net<'a> {
    fn of(legs: &[Leg], specs: &'a [Spec], how: &'a How) -> Result<Net<'a>, Wrong> {
        let mut nodes: Vec<Vec3> = Vec::new();
        let mut segs: Vec<Seg> = Vec::new();
        for (l, leg) in legs.iter().enumerate() {
            if leg.path.iter().any(|p| !(p.x + p.y + p.z).is_finite()) {
                return wrong(Vec3::ZERO, "a point is not a number");
            }
            let s = specs.get(leg.spec);
            let Some(s) = s.filter(|s| s.wall > 0.0 && 2.0 * s.wall < s.od) else {
                let at = leg.path.first().copied().unwrap_or(Vec3::ZERO);
                return wrong(
                    at,
                    "a pipe's wall must be more than nothing and less than half its width",
                );
            };
            let (Corner::Elbow(r) | Corner::Bend(r)) = s.corner;
            if r <= 0.5 * s.od * (1.0 + 1e-9) || !r.is_finite() {
                let at = leg.path.first().copied().unwrap_or(Vec3::ZERO);
                return wrong(
                    at,
                    "a corner's radius must be more than half the pipe's width",
                );
            }
            let mut last = None;
            for p in &leg.path {
                let n = nodes.iter().position(|q| (*q - *p).length() < NEAR);
                let n = n.unwrap_or_else(|| {
                    nodes.push(*p);
                    nodes.len() - 1
                });
                if let Some(m) = last.filter(|m| *m != n) {
                    segs.push(Seg {
                        ends: [m, n],
                        leg: l,
                        spec: leg.spec,
                    });
                }
                last = Some(n);
            }
        }
        if segs.is_empty() {
            return wrong(Vec3::ZERO, "two points are needed");
        }
        // a stretch a point of another lies on is two
        let mut k = 0;
        while k < segs.len() {
            let [a, b] = segs[k].ends;
            let (p, d) = (nodes[a], nodes[b] - nodes[a]);
            let l = d.length();
            let on = |n: &usize| {
                let t = (nodes[*n] - p).dot(d) / l;
                t > NEAR && t < l - NEAR && (nodes[*n] - p - d * (t / l)).length() < NEAR
            };
            match (0..nodes.len()).find(on) {
                Some(n) => {
                    let rest = Seg {
                        ends: [n, b],
                        ..segs[k]
                    };
                    segs[k].ends = [a, n];
                    segs.insert(k + 1, rest);
                }
                None => k += 1,
            }
        }
        for (i, s) in segs.iter().enumerate() {
            let same = |t: &Seg| s.ends == t.ends || s.ends == [t.ends[1], t.ends[0]];
            if segs[..i].iter().any(same) {
                let mid = (nodes[s.ends[0]] + nodes[s.ends[1]]) * 0.5;
                return wrong(mid, "two pipes run along one line");
            }
        }
        Ok(Net {
            meets: vec![[None; 2]; segs.len()],
            nodes,
            segs,
            specs,
            how,
            sits: Vec::new(),
            out: Laid::default(),
        })
    }

    /// The way from the node `n` along the stretch.
    fn way(&self, seg: usize, n: usize) -> Vec3 {
        let [a, b] = self.segs[seg].ends;
        let d = self.nodes[if a == n { b } else { a }] - self.nodes[n];
        d * (1.0 / d.length())
    }

    fn set(&mut self, seg: usize, n: usize, m: Meets) {
        let k = usize::from(self.segs[seg].ends[1] == n);
        self.meets[seg][k] = Some(m);
    }

    fn put(&mut self, kind: Kind, of: usize, at: Frame, path: Vec<Bit>) {
        let Seg { leg, spec, .. } = self.segs[of];
        self.out.pieces.push(Piece {
            kind,
            spec,
            leg,
            at,
            path,
        });
    }

    fn weld(&mut self, spec: usize) {
        let od = self.specs[spec].od;
        match self.out.welds.iter_mut().find(|w| (w.0 - od).abs() < 1e-9) {
            Some(w) => w.1 += 1,
            None => self.out.welds.push((od, 1)),
        }
    }

    fn node(&mut self, n: usize, legs: &[Leg]) -> Result<(), Wrong> {
        let p = self.nodes[n];
        let mut arms: Vec<usize> = (0..self.segs.len())
            .filter(|s| self.segs[*s].ends.contains(&n))
            .collect();
        let od = |net: &Self, s: usize| net.specs[net.segs[s].spec].od;
        match arms[..] {
            [] => Ok(()),
            [s] => self.end(n, s, legs),
            [a, b] => {
                let turn = self.way(a, n).dot(self.way(b, n) * -1.0);
                let turn = turn.clamp(-1.0, 1.0).acos();
                if turn < STRAIGHT {
                    return self.straight(n, a, b);
                }
                self.corner(n, a, b, turn)
            }
            _ => {
                // the widest that runs straight through, and what sits on it
                arms.sort_by(|a, b| od(self, *b).total_cmp(&od(self, *a)));
                let pair = (0..arms.len())
                    .flat_map(|i| (i + 1..arms.len()).map(move |j| (i, j)))
                    .find(|(i, j)| {
                        let d = self.way(arms[*i], n) + self.way(arms[*j], n);
                        d.length() < STRAIGHT
                    });
                let Some((i, j)) = pair else {
                    return wrong(p, "three pipes meet where none runs straight through");
                };
                let (b, a) = (arms.remove(j), arms.remove(i));
                if arms.iter().any(|c| od(self, *c) > od(self, a) + 1e-9) {
                    return wrong(p, "a branch is wider than the pipe it leaves");
                }
                if let [c] = arms[..] {
                    if self.tee(n, [a, b], c)? {
                        return Ok(());
                    }
                }
                if self.segs[a].spec != self.segs[b].spec {
                    return wrong(
                        p,
                        "a pipe changes its size where a branch is welded onto it: part the two",
                    );
                }
                self.straight(n, a, b)?;
                let d = self.way(a, n);
                for c in arms {
                    let way = self.way(c, n);
                    if way.cross(d).length() < 0.25 {
                        return wrong(p, "a branch must leave its pipe at 15° or more");
                    }
                    let s = &self.specs[self.segs[c].spec];
                    let bore = s.od - 2.0 * s.wall;
                    self.sits.push((a, Branch { at: p, way, bore }));
                    self.set(c, n, Meets::Sits { on: a });
                    self.weld(self.segs[c].spec);
                }
                Ok(())
            }
        }
    }

    /// A line's free end.
    fn end(&mut self, n: usize, s: usize, legs: &[Leg]) -> Result<(), Wrong> {
        let p = self.nodes[n];
        let leg = &legs[self.segs[s].leg];
        let own = |q: Option<&Vec3>| q.is_some_and(|q| (*q - p).length() < NEAR);
        let end = match (own(leg.path.first()), own(leg.path.last())) {
            (true, _) => leg.ends[0],
            (_, true) => leg.ends[1],
            _ => End::Plain,
        };
        let way = self.way(s, n);
        let spec = self.segs[s].spec;
        let up = if way.z.abs() > 0.9 {
            Vec3::new(1.0, 0.0, 0.0)
        } else {
            Vec3::new(0.0, 0.0, 1.0)
        };
        let at = |off: f64| Frame::new(p + way * off, way, up);
        let off = match end {
            End::Plain => 0.0,
            End::Cap => {
                let long = match self.specs[spec].size.and_then(|s| s.cap()) {
                    Some(l) => l,
                    None => return wrong(p, "there is no cap of this size"),
                };
                let f = Frame::new(p + way * long, way * -1.0, up);
                self.put(Kind::Cap { long }, s, f, Vec::new());
                long
            }
            End::Flange { .. } | End::Blind => {
                let Some(f) = self.specs[spec].flange else {
                    return wrong(p, "there is no flange of this size");
                };
                let mut off = 0.0;
                if end == End::Blind {
                    let back = Frame::new(p + way * f.thick, way * -1.0, up);
                    self.put(Kind::BlindFlange(f), s, back, Vec::new());
                    off = f.thick;
                }
                let thick = self.how.gasket;
                if end != (End::Flange { gasket: false }) && thick > 0.0 {
                    let gasket = Kind::Gasket {
                        inner: self.specs[spec].od,
                        outer: f.circle - f.hole,
                        thick,
                    };
                    self.put(gasket, s, at(off), Vec::new());
                    off += thick;
                }
                self.put(Kind::Flange(f), s, at(off), Vec::new());
                off + f.height
            }
        };
        let weld = end != End::Plain;
        if weld {
            self.weld(spec);
        }
        self.set(s, n, Meets::Ends { off, weld });
        Ok(())
    }

    /// Two stretches in one line: one pipe, or a reducer between them.
    fn straight(&mut self, n: usize, a: usize, b: usize) -> Result<(), Wrong> {
        if self.segs[a].spec == self.segs[b].spec {
            self.set(a, n, Meets::On { seg: b, bend: 0.0 });
            self.set(b, n, Meets::On { seg: a, bend: 0.0 });
            return Ok(());
        }
        self.reduce(n, [a, b])
    }

    /// Two stretches of two sizes in one line: the wider ends at the node, a reducer goes before
    /// the narrower.
    fn reduce(&mut self, n: usize, ab: [usize; 2]) -> Result<(), Wrong> {
        let od = |s: usize| self.specs[self.segs[s].spec].od;
        let wide = usize::from(od(ab[1]) > od(ab[0]));
        let (w, t) = (ab[wide], ab[1 - wide]);
        let spec = self.segs[w].spec;
        self.brought_down(n, spec, t, 0.0)?;
        self.set(
            w,
            n,
            Meets::Ends {
                off: 0.0,
                weld: true,
            },
        );
        self.weld(spec);
        Ok(())
    }

    /// The stretch `s` ends `off` from the node at a fitting of the spec `wide`: with a reducer
    /// before it where it is of another size.
    fn brought_down(&mut self, n: usize, wide: usize, s: usize, off: f64) -> Result<(), Wrong> {
        let p = self.nodes[n];
        let spec = self.segs[s].spec;
        let (big, small) = (&self.specs[wide], &self.specs[spec]);
        let same = (big.od - small.od).abs() < 1e-9 && (big.wall - small.wall).abs() < 1e-9;
        if same {
            self.set(s, n, Meets::Ends { off, weld: true });
            return Ok(());
        }
        let long = match (big.size, small.size) {
            (Some(b), Some(t)) => b.reducer(&t),
            _ => None,
        };
        let Some(long) = long else {
            return wrong(
                p,
                "there is no reducer between these sizes: put one between them",
            );
        };
        let way = self.way(s, n);
        let at = Frame::new(p + way * off, way, Vec3::new(0.0, 0.0, 1.0));
        let Seg { leg, .. } = self.segs[s];
        self.out.pieces.push(Piece {
            kind: Kind::Reducer { to: spec, long },
            spec: wide,
            leg,
            at,
            path: Vec::new(),
        });
        self.weld(spec);
        let off = off + long;
        self.set(s, n, Meets::Ends { off, weld: true });
        Ok(())
    }

    fn corner(&mut self, n: usize, a: usize, b: usize, turn: f64) -> Result<(), Wrong> {
        let p = self.nodes[n];
        let od = |s: usize| self.specs[self.segs[s].spec].od;
        let w = if od(b) > od(a) { b } else { a };
        let wide = self.segs[w].spec;
        let (r, bent) = match self.specs[wide].corner {
            Corner::Elbow(r) => (r, false),
            Corner::Bend(r) => (r, true),
        };
        if turn > std::f64::consts::PI - 0.02 {
            return wrong(p, "a pipe turns back on itself");
        }
        let off = r * (0.5 * turn).tan();
        if bent {
            if self.segs[a].spec != self.segs[b].spec {
                return wrong(
                    p,
                    "a bent tube changes its size on a straight, not in a bend",
                );
            }
            self.set(a, n, Meets::On { seg: b, bend: off });
            self.set(b, n, Meets::On { seg: a, bend: off });
            return Ok(());
        }
        if turn > std::f64::consts::FRAC_PI_2 + 1e-4 {
            return wrong(p, "an elbow can turn by 90° at the most");
        }
        let (into, out) = (self.way(a, n) * -1.0, self.way(b, n));
        let bit = Bit::round(p, into, out, r);
        let at = Frame::new(p, into, out);
        self.out.pieces.push(Piece {
            kind: Kind::Elbow,
            spec: wide,
            leg: self.segs[w].leg,
            at,
            path: vec![bit],
        });
        for s in [a, b] {
            self.weld(wide);
            self.brought_down(n, wide, s, off)?;
        }
        Ok(())
    }

    /// Puts a tee where `c` leaves the line of `run`; false where there is none for it.
    fn tee(&mut self, n: usize, run: [usize; 2], c: usize) -> Result<bool, Wrong> {
        let p = self.nodes[n];
        let wide = self.segs[run[0]].spec;
        let (d, way) = (self.way(run[0], n), self.way(c, n));
        let to = self.segs[c].spec;
        let sizes = (self.specs[wide].size, self.specs[to].size);
        let (Some(b), Some(t), true) = (sizes.0, sizes.1, self.how.tees) else {
            return Ok(false);
        };
        let (Some(run_c), Some(m)) = (b.tee(), b.outlet(&t)) else {
            return Ok(false);
        };
        if d.dot(way).abs() > 2e-3 {
            return Ok(false);
        }
        let at = Frame::new(p, way, d);
        let kind = Kind::Tee { to, c: run_c, m };
        self.put(kind, run[0], at, Vec::new());
        for s in run {
            self.weld(wide);
            self.brought_down(n, wide, s, run_c)?;
        }
        self.weld(to);
        self.set(c, n, Meets::Ends { off: m, weld: true });
        Ok(true)
    }

    /// The pipes between all that was put in.
    fn pipes(&mut self) -> Result<(), Wrong> {
        let mut done = vec![false; self.segs.len()];
        for s in 0..self.segs.len() {
            if done[s] {
                continue;
            }
            // back to where it starts, then all along it
            let (mut at, mut from) = (s, 0);
            let mut ring = false;
            while let Some(Meets::On { seg, .. }) = self.meets[at][from] {
                let n = self.segs[at].ends[from];
                from = usize::from(self.segs[seg].ends[0] == n);
                at = seg;
                if at == s {
                    ring = true;
                    break;
                }
            }
            if ring {
                return wrong(self.nodes[self.segs[s].ends[0]], "a pipe closes on itself");
            }
            self.pipe(at, from, &mut done)?;
        }
        Ok(())
    }

    /// The pipe that starts at the end `from` of the stretch `at`.
    fn pipe(&mut self, at: usize, from: usize, done: &mut [bool]) -> Result<(), Wrong> {
        let gap = |weld: bool| if weld { self.how.gap } else { 0.0 };
        let (mut path, mut holes) = (Vec::new(), Vec::new());
        let mut cut = [None; 2];
        let (first, spec) = (at, self.segs[at].spec);
        let saddle = |n: usize, on: usize| Saddle {
            at: self.nodes[n],
            way: self.way(on, n),
            radius: 0.5 * self.specs[self.segs[on].spec].od + self.how.gap,
        };
        let (mut at, mut from) = (at, from);
        let mut off = match self.meets[at][from] {
            Some(Meets::Ends { off, weld }) => off + gap(weld),
            Some(Meets::Sits { on }) => {
                cut[0] = Some(saddle(self.segs[at].ends[from], on));
                0.0
            }
            _ => 0.0,
        };
        let mut start: Option<Vec3> = None;
        loop {
            done[at] = true;
            let (a, b) = (self.segs[at].ends[from], self.segs[at].ends[1 - from]);
            let (p, q) = (self.nodes[a], self.nodes[b]);
            let way = self.way(at, a);
            let p = *start.get_or_insert(p + way * off);
            holes.extend(self.sits.iter().filter(|h| h.0 == at).map(|h| h.1));
            let (stop, next) = match self.meets[at][1 - from] {
                Some(Meets::Ends { off, weld }) => (off + gap(weld), None),
                Some(Meets::Sits { on }) => {
                    cut[1] = Some(saddle(b, on));
                    (0.0, None)
                }
                Some(Meets::On { seg, bend }) => (bend, Some(seg)),
                None => (0.0, None),
            };
            let end = q - way * stop;
            let bends = next.is_some() && stop > 0.0;
            let left = (end - p).dot(way);
            if left < -NEAR {
                let what = format!(
                    "there is no room between two corners or fittings: {:.1} mm more is needed",
                    -left
                );
                return wrong((p + end) * 0.5, what);
            }
            if (next.is_none() || bends) && left > NEAR {
                path.push(Bit::Line { a: p, b: end });
            }
            let Some(next) = next else { break };
            if bends {
                let out = self.way(next, b);
                let Corner::Bend(r) = self.specs[spec].corner else {
                    return wrong(q, "a pipe turns back on itself");
                };
                let bit = Bit::round(q, way, out, r);
                start = Some(bit.end());
                path.push(bit);
            }
            off = 0.0;
            from = usize::from(self.segs[next].ends[0] != b);
            at = next;
        }
        if path.is_empty() {
            return Ok(());
        }
        // (a hole's edge lies clear of the bends and of the ends)
        let straight = |h: &Branch| {
            path.iter().any(|b| match b {
                Bit::Line { a, b } => {
                    let d = (*b - *a) * (1.0 / (*b - *a).length());
                    let (t, l) = ((h.at - *a).dot(d), (*b - *a).length());
                    let off = h.at - *a - d * t;
                    let lean = h.way.dot(d).abs();
                    let side = (1.0 - lean * lean).sqrt();
                    let od = self.specs[spec].od;
                    let reach = (0.5 * h.bore + lean * 0.5 * od) / side;
                    let out = h.way.dot(d) / side * 0.5 * od;
                    let t = t + out;
                    off.length() < NEAR && t > 0.5 * reach && t < l - 0.5 * reach
                }
                Bit::Arc { .. } => false,
            })
        };
        if let Some(h) = holes.iter().find(|h| !straight(h)) {
            return wrong(h.at, "a branch has no room on the pipe it leaves");
        }
        let way = path[0].way(false);
        let f = Frame::new(path[0].start(), way, Vec3::new(0.0, 0.0, 1.0));
        self.put(Kind::Pipe { holes, cut }, first, f, path);
        Ok(())
    }

    /// Where stretches that share no end come nearer than they are wide.
    fn clashes(&mut self) {
        let line = |s: &Seg| s.ends.map(|n| self.nodes[n]);
        let mut found = Vec::new();
        for (i, s) in self.segs.iter().enumerate() {
            for t in &self.segs[..i] {
                if s.ends.iter().any(|n| t.ends.contains(n)) {
                    continue;
                }
                let (gap, at) = apart(line(s), line(t));
                let wide = 0.5 * (self.specs[s.spec].od + self.specs[t.spec].od);
                if gap < wide - 1e-6 {
                    found.push(at);
                }
            }
        }
        self.out.clashes = found;
    }
}
