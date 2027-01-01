//! Turning: the outline a part shows a lathe, the bar's material as it comes off, and the
//! toolpaths for facing, roughing, finishing, grooving, threading, drilling and parting off.
//!
//! The work lies along Z, the spindle's axis, its front end towards +Z and the chuck behind it.
//! Everything happens in the plane through the axis: a place is `[z, r]`, `r` the distance from
//! the axis. What stands outside is one height over every `z` ([`Outline::outer`]); so is a bore
//! seen the other way up, with heights `-r`: the same paths are worked out for both.
//!
//! A turning insert is a round nose with two straight edges, the leading one at the entering
//! angle and the trailing one behind it. Where its nose centre may go is the part's outline
//! grown by the nose's radius, and by the edges: behind a shoulder the tool goes down no steeper
//! than its trailing edge. This is worked out exactly at the outline's corners and in fine steps
//! between them. The material is known in thin slices along the axis, each with its outer and
//! inner radius; every move is made on it.

use crate::turn_live::Live;
use crate::TriMesh;
use nurbix_nurbs::Vec3;

/// A place in the plane through the axis: `[z, r]`.
pub type P = [f64; 2];

/// A slice of the outline between two places of the axis, straight in between.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Slab {
    pub z: [f64; 2],
    pub r: [f64; 2],
}

/// What a lathe sees of a part: the farthest and, in a hole along the axis, the nearest its
/// material comes to the axis all the way round.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Outline {
    /// Along the whole part, `z` rising.
    pub outer: Vec<Slab>,
    /// The hole open at the front, from its far end to the front (`z` rising).
    pub bore: Vec<Slab>,
    /// One open at the back that does not come through, from there to its end.
    pub rear: Vec<Slab>,
    /// Whether the bore goes all the way through.
    pub through: bool,
    /// Whether everything of the part lies round the axis.
    pub round: bool,
}

impl Outline {
    pub fn length(&self) -> [f64; 2] {
        match (self.outer.first(), self.outer.last()) {
            (Some(a), Some(b)) => [a.z[0], b.z[1]],
            _ => [0.0; 2],
        }
    }

    /// The largest radius.
    pub fn radius(&self) -> f64 {
        (self.outer.iter().flat_map(|s| s.r)).fold(0.0, f64::max)
    }

    /// The widest drill the bore was made for, as a radius: one that goes all the way through,
    /// or down to where only its point is still ahead of it.
    pub fn drilled(&self) -> f64 {
        let Some(end) = self.bore.first().map(|s| s.z[0]) else {
            return 0.0;
        };
        if self.through {
            return self.narrowest();
        }
        let mut all: Vec<f64> = self.bore.iter().flat_map(|s| s.r).collect();
        all.sort_by(|a, b| b.total_cmp(a));
        let front = self.length()[1];
        let fits = |r: &f64| end + r < front && self.within(end + r, front) >= r - 1e-9;
        all.into_iter().find(fits).unwrap_or(0.0)
    }

    /// The narrowest the bore is, as a radius.
    pub fn narrowest(&self) -> f64 {
        // (a blind one closes at its end: that does not count)
        let ends = |s: &Slab| s.r[0].min(s.r[1]) > 1e-6;
        let r = self.bore.iter().filter(|s| ends(s)).flat_map(|s| s.r);
        let r = r.fold(f64::MAX, f64::min);
        if r < f64::MAX {
            r
        } else {
            0.0
        }
    }

    /// The largest radius between two places.
    pub fn over(&self, a: f64, b: f64) -> f64 {
        Ground {
            slabs: self.outer.clone(),
        }
        .over(a, b)
    }

    /// The narrowest the bore is between two places, as a radius.
    pub fn within(&self, a: f64, b: f64) -> f64 {
        let slabs = (self.bore.iter())
            .map(|s| Slab {
                z: s.z,
                r: s.r.map(|r| -r),
            })
            .collect();
        -Ground { slabs }.over(a, b)
    }

    /// How deep a drill's tip may go in the bore without cutting into the part.
    pub fn tip(&self, diameter: f64, point: f64) -> Option<f64> {
        let r = 0.5 * diameter;
        let slope = (0.5 * point.clamp(10.0, 180.0)).to_radians().tan();
        // (where the hole narrows farther in, it goes as far as there)
        if self.bore.last()?.r[1] < r - 1e-6 {
            return None;
        }
        if self.through && self.narrowest() >= r - 1e-6 {
            return Some(self.length()[0] - r / slope - 1.0);
        }
        let end = self.bore.first()?.z[0];
        let mut tip = end;
        for s in &self.bore {
            for (e, z) in s.z.iter().enumerate() {
                if s.r[e] < r - 1e-6 {
                    tip = tip.max(z - s.r[e] / slope);
                }
            }
            if (s.r[0] < r - 1e-6) != (s.r[1] < r - 1e-6) {
                let t = ((r - s.r[0]) / (s.r[1] - s.r[0])).clamp(0.0, 1.0);
                tip = tip.max(s.z[0] + (s.z[1] - s.z[0]) * t - r / slope);
            }
        }
        (tip < self.length()[1]).then_some(tip)
    }
}

/// The outline of `mesh`, which lies along Z with its front at +Z. `face` says which face of
/// the part each triangle belongs to: the vertices lie on the faces, and on a face that goes
/// round the axis the outline runs straight from one to the next.
pub fn outline(mesh: &TriMesh, face: &[u32]) -> Result<Outline, String> {
    let (lo, hi) = mesh.bounds().ok_or("nothing to machine")?;
    let size = (hi - lo).length();
    let eps = 1e-7 * size.max(1e-3);
    let far = |p: Vec3| p.x.hypot(p.y);
    let faces = face.iter().copied().max().map_or(0, |m| m as usize + 1);
    // the faces round the axis: nowhere turned to one side of it
    let mut turned = vec![mesh.normals.len() == mesh.vertices.len(); faces];
    for (t, &f) in mesh.triangles.iter().zip(face) {
        if !turned[f as usize] {
            continue;
        }
        turned[f as usize] = t.iter().all(|&k| {
            let (p, n) = (mesh.vertices[k as usize], mesh.normals[k as usize]);
            let r = far(p);
            r < 1e-6 * size || ((p.x * n.y - p.y * n.x) / r).abs() < 2e-4 * n.length()
        });
    }
    // the places where anything begins or ends
    let mut at: Vec<f64> = mesh.vertices.iter().map(|p| p.z).collect();
    at.sort_by(f64::total_cmp);
    at.dedup_by(|a, b| *a - *b < eps);
    if at.len() < 2 {
        return Err("nothing to machine".into());
    }
    let n = at.len() - 1;
    let knot = |z: f64| {
        let k = at.partition_point(|a| *a < z);
        if k > 0 && (k > n || (z - at[k - 1]).abs() < (at[k] - z).abs()) {
            k - 1
        } else {
            k
        }
    };
    let mut outer = vec![[f64::NEG_INFINITY; 2]; n];
    let mut inner = vec![[f64::INFINITY; 2]; n];
    // (the side the nearest surface shows the axis in each slice: whether material is behind it)
    let mut nearest = vec![(f64::INFINITY, false); n];
    for (t, tri) in mesh.triangles.iter().enumerate() {
        let v = tri.map(|k| mesh.vertices[k as usize]);
        let round = face.get(t).is_some_and(|f| turned[*f as usize]);
        let ends = [0, 1, 2].map(|i| knot(v[i].z));
        let (first, last) = (
            ends[0].min(ends[1]).min(ends[2]),
            ends[0].max(ends[1]).max(ends[2]),
        );
        if first == last {
            continue;
        }
        let normal = (v[1] - v[0]).cross(v[2] - v[0]);
        for i in 0..3 {
            let j = (i + 1) % 3;
            let (a, b) = if ends[i] <= ends[j] { (i, j) } else { (j, i) };
            for k in ends[a]..ends[b] {
                for (e, z) in [at[k], at[k + 1]].into_iter().enumerate() {
                    let s = ((z - v[a].z) / (v[b].z - v[a].z)).clamp(0.0, 1.0);
                    let r = if round {
                        far(v[a]) + (far(v[b]) - far(v[a])) * s
                    } else {
                        far(v[a] + (v[b] - v[a]) * s)
                    };
                    outer[k][e] = outer[k][e].max(r);
                    inner[k][e] = inner[k][e].min(r);
                }
            }
        }
        for k in first..last {
            let mid = 0.5 * (at[k] + at[k + 1]);
            if let Some((p, r)) = nearest_at(&v, mid) {
                if r < nearest[k].0 {
                    let out = p.x * normal.x + p.y * normal.y;
                    nearest[k] = (r, out < 0.0 && r > 1e-6 * size);
                }
            }
            if !round {
                for (e, z) in [at[k], at[k + 1]].into_iter().enumerate() {
                    if let Some((_, r)) = nearest_at(&v, z) {
                        inner[k][e] = inner[k][e].min(r);
                    }
                }
            }
        }
    }
    let slab = |k: usize, r: [f64; 2]| Slab {
        z: [at[k], at[k + 1]],
        r,
    };
    let all: Vec<Slab> = (0..n)
        .filter(|&k| outer[k][0] > 0.0 || outer[k][1] > 0.0)
        .map(|k| slab(k, outer[k].map(|r| r.max(0.0))))
        .collect();
    let mut bore: Vec<Slab> = Vec::new();
    for k in (0..n).rev() {
        if !nearest[k].1 {
            break;
        }
        bore.push(slab(k, inner[k]));
    }
    let through = bore.len() == n;
    bore.reverse();
    let behind = (0..n).take_while(|&k| !through && nearest[k].1);
    let rear: Vec<Slab> = behind.map(|k| slab(k, inner[k])).collect();
    Ok(Outline {
        outer: merged(all, eps),
        bore: merged(bore, eps),
        rear: merged(rear, eps),
        through,
        round: turned.iter().all(|t| *t),
    })
}

/// The point of a triangle at height `z` nearest to the axis, and how far it is.
fn nearest_at(v: &[Vec3; 3], z: f64) -> Option<(Vec3, f64)> {
    let mut ends: Vec<Vec3> = Vec::with_capacity(3);
    for i in 0..3 {
        let (a, b) = (v[i], v[(i + 1) % 3]);
        if (a.z <= z && b.z >= z || a.z >= z && b.z <= z) && a.z != b.z {
            ends.push(a + (b - a) * ((z - a.z) / (b.z - a.z)));
        }
    }
    let a = *ends.first()?;
    let mut best = (a, a.x.hypot(a.y));
    for b in &ends[1..] {
        let d = *b - a;
        let l2 = d.x * d.x + d.y * d.y;
        let t = if l2 > 0.0 {
            (-(a.x * d.x + a.y * d.y) / l2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let p = a + d * t;
        if p.x.hypot(p.y) < best.1 {
            best = (p, p.x.hypot(p.y));
        }
    }
    Some(best)
}

/// Slices that go on straight made one.
fn merged(slabs: Vec<Slab>, eps: f64) -> Vec<Slab> {
    let mut out: Vec<Slab> = Vec::new();
    for s in slabs {
        if let Some(l) = out.last_mut() {
            let slope = |s: &Slab| (s.r[1] - s.r[0]) / (s.z[1] - s.z[0]);
            let whole = Slab {
                z: [l.z[0], s.z[1]],
                r: [l.r[0], s.r[1]],
            };
            let on = l.r[0] + slope(&whole) * (l.z[1] - l.z[0]);
            if (l.r[1] - s.r[0]).abs() < eps && (on - l.r[1]).abs() < eps {
                *l = whole;
                continue;
            }
        }
        out.push(s);
    }
    out
}

/// A tool as the plane through the axis shows it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Shape {
    /// A turning insert: its nose radius, the entering angle and the angle of its point
    /// (degrees). A right-hand one: it feeds towards the chuck.
    Insert { nose: f64, lead: f64, point: f64 },
    /// A grooving or parting blade, `width` wide with rounded corners.
    Blade { width: f64, corner: f64 },
    /// A drill on the axis and the angle of its point.
    Drill { diameter: f64, point: f64 },
}

impl Shape {
    /// How high the tool's edge stands `d` in front of (+Z) the place it is told by, over that
    /// place: an insert's nose centre, a blade's corner towards the chuck.
    fn rise(&self, d: f64) -> Option<f64> {
        match *self {
            Shape::Insert { nose, lead, point } => {
                if d < -nose - 1e-12 {
                    // (an insert that leans over leads with its edge)
                    let lean = (90.0 - lead).to_radians();
                    if lean <= 0.0 {
                        return None;
                    }
                    return Some(line(nose, -d, 0.5 * std::f64::consts::PI - lean));
                }
                let trail = (180.0 - lead - point).to_radians();
                let round = |d: f64| -(nose * nose - d * d).max(0.0).sqrt();
                let lead = (90.0 - lead).to_radians();
                if d < 0.0 && lead > 0.0 && -d > nose * lead.cos() {
                    return Some(line(nose, -d, 0.5 * std::f64::consts::PI - lead));
                }
                if trail >= 0.5 * std::f64::consts::PI {
                    return (d <= nose).then(|| round(d));
                }
                if d <= nose * trail.sin() {
                    Some(round(d))
                } else {
                    Some(line(nose, d, trail))
                }
            }
            Shape::Blade { width, corner } => {
                if !(0.0..=width).contains(&d) {
                    return None;
                }
                let c = corner.clamp(0.0, 0.5 * width);
                let into = (c - d).max(c - (width - d)).max(0.0);
                Some(c - (c * c - into * into).max(0.0).sqrt())
            }
            Shape::Drill { .. } => None,
        }
    }
}

/// The height of a line rising at `angle`, touching the nose from below, `d` off its centre.
fn line(nose: f64, d: f64, angle: f64) -> f64 {
    d * angle.tan() - nose / angle.cos()
}

/// The side a tool works on: outside, or in a bore. Heights are `r` outside and `-r` inside.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Where {
    Outside,
    Inside,
}

impl Where {
    fn sign(self) -> f64 {
        match self {
            Where::Outside => 1.0,
            Where::Inside => -1.0,
        }
    }
}

/// An outline as heights a tool works down to, with what lies behind it.
struct Ground {
    /// Straight pieces, `z` rising.
    slabs: Vec<Slab>,
}

impl Ground {
    /// The part's outline on one side, `leave` higher: beyond the part's back it goes on level
    /// to `back`, or up as a wall where `wall` (a blind hole's bottom).
    fn of(outline: &Outline, side: Where, back: f64) -> Result<Ground, String> {
        let from = match side {
            Where::Outside => &outline.outer,
            Where::Inside => &outline.bore,
        };
        let sign = side.sign();
        let mut slabs: Vec<Slab> = (from.iter())
            .map(|s| Slab {
                z: s.z,
                r: s.r.map(|r| sign * r),
            })
            .collect();
        let Some(first) = slabs.first().copied() else {
            return Err(match side {
                Where::Outside => "nothing to machine".into(),
                Where::Inside => "the part has no hole on its axis open at the front".into(),
            });
        };
        if back < first.z[0] - 1e-9 {
            let h = match side {
                // (a hole's bottom: the axis itself stands there)
                Where::Inside if !outline.through => 0.0,
                _ => first.r[0],
            };
            slabs.insert(
                0,
                Slab {
                    z: [back, first.z[0]],
                    r: [h, h],
                },
            );
        }
        Ok(Ground { slabs }.trimmed(back))
    }

    /// Nothing behind `back`.
    fn trimmed(mut self, back: f64) -> Ground {
        self.slabs.retain(|s| s.z[1] > back + 1e-9);
        self
    }

    /// The lowest a disc of radius `r` may have its centre at `z`.
    fn disc(&self, z: f64, r: f64) -> f64 {
        let mut h = f64::NEG_INFINITY;
        for s in &self.slabs {
            if z < s.z[0] - r || z > s.z[1] + r {
                continue;
            }
            for (a, b) in s.z.iter().zip(&s.r) {
                let d = z - a;
                if d.abs() <= r {
                    h = h.max(b + (r * r - d * d).max(0.0).sqrt());
                }
            }
            let (dz, dr) = (s.z[1] - s.z[0], s.r[1] - s.r[0]);
            let l = dz.hypot(dr);
            // the piece moved out square to itself
            let (nz, nr) = (-dr / l, dz / l);
            let t = (z - nz * r - s.z[0]) / dz;
            if (0.0..=1.0).contains(&t) {
                h = h.max(s.r[0] + dr * t + nr * r);
            }
        }
        h
    }

    /// The highest between two places.
    fn over(&self, a: f64, b: f64) -> f64 {
        let mut h = f64::NEG_INFINITY;
        for s in &self.slabs {
            let (lo, hi) = (a.max(s.z[0]), b.min(s.z[1]));
            if lo > hi + 1e-12 {
                continue;
            }
            for z in [lo, hi] {
                let t = ((z - s.z[0]) / (s.z[1] - s.z[0])).clamp(0.0, 1.0);
                h = h.max(s.r[0] + (s.r[1] - s.r[0]) * t);
            }
        }
        h
    }

    fn corners(&self) -> impl Iterator<Item = f64> + '_ {
        self.slabs.iter().flat_map(|s| s.z)
    }
}

/// How low a tool's place may go over every `z`: points from the front to the back, two at the
/// same `z` where it steps. `leave` is kept all round.
fn floor(ground: &Ground, shape: &Shape, leave: f64, [back, front]: [f64; 2]) -> Vec<P> {
    let step = 0.02_f64.max((front - back) / 40_000.0);
    // the places where the way steps or bends: seen just before and just behind them
    let mut at: Vec<f64> = Vec::new();
    let n = ((front - back) / step).ceil() as usize;
    at.extend((0..=n).map(|k| front - (front - back) * k as f64 / n.max(1) as f64));
    let radius = match *shape {
        Shape::Insert { nose, .. } => nose + leave,
        Shape::Blade { corner, .. } => corner.max(0.0) + leave,
        Shape::Drill { .. } => 0.0,
    };
    let offs: Vec<f64> = match *shape {
        Shape::Insert { .. } => vec![-radius, 0.0, radius],
        // (of the corner towards the chuck: each corner's round against each step)
        Shape::Blade { width, corner } => {
            let c = corner.max(0.0);
            vec![
                -c - radius,
                -c + radius,
                c - width - radius,
                c - width + radius,
            ]
        }
        Shape::Drill { .. } => vec![0.0],
    };
    for z in ground.corners() {
        at.extend(offs.iter().map(|o| z + o));
        // (more of them where the nose goes round a corner)
        for k in 0..=24 {
            let a = std::f64::consts::PI * k as f64 / 24.0;
            at.push(z + radius * a.cos());
        }
    }
    at.retain(|z| *z >= back && *z <= front);
    at.sort_by(|a, b| b.total_cmp(a));
    at.dedup_by(|a, b| (*a - *b).abs() < 1e-7);
    let e = 1e-6;
    let height = |z: f64| match *shape {
        Shape::Blade { width, corner } => {
            let c = corner.max(0.0);
            let ends = ground
                .disc(z + c, radius)
                .max(ground.disc(z + width - c, radius));
            ends.max(ground.over(z + c, z + width - c) + radius) - c
        }
        _ => ground.disc(z, radius),
    };
    let mut out: Vec<P> = Vec::with_capacity(at.len() + 32);
    for z in at {
        let (a, b) = (height(z + e), height(z - e));
        out.push([z, a]);
        if (a - b).abs() > 1e-3 || a.is_finite() != b.is_finite() {
            out.push([z, b]);
        }
    }
    // behind (or before) a height no steeper than the tool's edges let it
    if let Shape::Insert { lead, point, .. } = *shape {
        let trail = (180.0 - lead - point).to_radians();
        if trail < 0.5 * std::f64::consts::PI - 1e-6 {
            slope_limited(&mut out, trail.max(0.0).tan());
        }
        if lead < 90.0 - 1e-6 {
            out.reverse();
            slope_limited(&mut out, lead.to_radians().tan());
            out.reverse();
        }
    }
    out
}

/// Raised so that going on in order it never falls steeper than `slope`.
fn slope_limited(way: &mut [P], slope: f64) {
    let mut last: Option<P> = None;
    for p in way.iter_mut() {
        if let Some(l) = last {
            let least = l[1] - (p[0] - l[0]).abs() * slope;
            if least > p[1] {
                p[1] = least;
            }
        }
        last = Some(*p);
    }
}

/// A move of a lathe. Places are the tool's own: the corner a turning insert's nose would have
/// were it sharp, a blade's corner towards the chuck, a drill's tip; `x` is a radius.
#[derive(Clone, Debug, PartialEq)]
pub enum Move {
    Note(String),
    Rapid {
        z: Option<f64>,
        x: Option<f64>,
    },
    /// Straight at `feed` (mm a turn).
    Cut {
        z: f64,
        x: f64,
        feed: f64,
    },
    /// Round (`cz`, `cx`), the way from +Z to +X when `ccw`.
    Arc {
        z: f64,
        x: f64,
        cz: f64,
        cx: f64,
        ccw: bool,
        feed: f64,
    },
    /// One pass of a thread to (`z`, `x`), `pitch` a turn, in step with the spindle.
    Thread {
        z: f64,
        x: f64,
        pitch: f64,
    },
    Dwell(f64),
    /// The next tool, in the turret's place `number`.
    Tool {
        number: u32,
        note: String,
    },
    /// The work clamped anew (turned end for end): the tool goes home, the machine stops, and
    /// what follows counts from work offset number `offset` (0 is `G54`).
    Setup {
        offset: u32,
        note: String,
    },
    /// The spindle: a cutting speed (m/min) kept up as the radius changes, no faster than
    /// `most` turns a minute, or a number of turns.
    Speed {
        surface: Option<f64>,
        turns: f64,
        most: f64,
    },
    /// What a driven tool does while the spindle stands or turns as an axis.
    Live(std::sync::Arc<Live>),
}

/// Settings all operations share.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Setting {
    /// How near the tool comes at rapid.
    pub clear: f64,
    /// Behind this no tool goes (the chuck, or the end of what is turned in this setup).
    pub back: f64,
    /// In a hole, no nearer to the axis than this: the tool's body takes the room beside it.
    pub inner: f64,
    /// Feed (mm a turn), and down into the material.
    pub feed: f64,
    pub plunge: f64,
}

/// The material on the lathe, in thin slices along the axis.
#[derive(Clone, Debug, PartialEq)]
pub struct Bar {
    pub lo: f64,
    pub step: f64,
    pub outer: Vec<f64>,
    pub inner: Vec<f64>,
}

impl Bar {
    /// A round bar (or tube) from `back` to `front`.
    pub fn new(back: f64, front: f64, radius: f64, hole: f64) -> Bar {
        let n = (((front - back) / 0.02).ceil() as usize).clamp(16, 16_000);
        Bar {
            lo: back,
            step: (front - back) / n as f64,
            outer: vec![radius; n],
            inner: vec![hole; n],
        }
    }

    pub fn hi(&self) -> f64 {
        self.lo + self.step * self.outer.len() as f64
    }

    pub fn at(&self, k: usize) -> f64 {
        self.lo + (k as f64 + 0.5) * self.step
    }

    /// The slices between two places.
    pub fn slices(&self, a: f64, b: f64) -> std::ops::Range<usize> {
        let n = self.outer.len() as f64;
        let first = ((a - self.lo) / self.step - 0.5 - 1e-9)
            .ceil()
            .clamp(0.0, n);
        let last = ((b - self.lo) / self.step - 0.5 + 1e-9)
            .floor()
            .clamp(-1.0, n - 1.0);
        first as usize..(last + 1.0) as usize
    }

    /// Whether anything stands in a slice.
    pub fn stands(&self, k: usize) -> bool {
        self.outer[k] > self.inner[k] + 1e-6
    }

    pub fn volume(&self) -> f64 {
        (0..self.outer.len())
            .map(|k| (self.outer[k].powi(2) - self.inner[k].powi(2)).max(0.0))
            .sum::<f64>()
            * std::f64::consts::PI
            * self.step
    }

    /// The heights a side shows (what is not there: nothing).
    fn height(&self, side: Where, k: usize) -> f64 {
        match (self.stands(k), side) {
            (false, _) => f64::NEG_INFINITY,
            (_, Where::Outside) => self.outer[k],
            (_, Where::Inside) => -self.inner[k],
        }
    }

    /// The highest between two places.
    pub fn highest(&self, side: Where, a: f64, b: f64) -> f64 {
        (self.slices(a, b).map(|k| self.height(side, k))).fold(f64::NEG_INFINITY, f64::max)
    }

    /// Where the material begins at the front.
    pub fn front(&self) -> f64 {
        (0..self.outer.len())
            .rev()
            .find(|&k| self.stands(k))
            .map_or(self.lo, |k| self.at(k) + 0.5 * self.step)
    }

    pub fn radius(&self) -> f64 {
        (0..self.outer.len())
            .filter(|&k| self.stands(k))
            .map(|k| self.outer[k])
            .fold(0.0, f64::max)
    }

    /// Turned end for end about `z = 0`.
    pub fn turned(&self) -> Bar {
        let back = |v: &Vec<f64>| v.iter().rev().copied().collect();
        Bar {
            lo: -self.hi(),
            step: self.step,
            outer: back(&self.outer),
            inner: back(&self.inner),
        }
    }

    /// Moved along the axis.
    pub fn moved(mut self, d: f64) -> Bar {
        self.lo += d;
        self
    }

    /// What stands before `z`: the rest is cut off.
    pub fn parted(mut self, z: f64) -> Bar {
        for k in self.slices(self.lo, z) {
            (self.outer[k], self.inner[k]) = (0.0, 0.0);
        }
        self
    }

    /// The narrowest its hole is between two places, as a radius.
    pub fn hole(&self, a: f64, b: f64) -> f64 {
        (self
            .slices(a, b)
            .filter(|&k| self.stands(k))
            .map(|k| self.inner[k]))
        .fold(f64::INFINITY, f64::min)
    }

    /// Its outline, straight pieces within `tol`: `z` rising, the outer and the inner side.
    pub fn sides(&self, tol: f64) -> Vec<(Vec<P>, Vec<P>)> {
        let mut out = Vec::new();
        let n = self.outer.len();
        let mut k = 0;
        while k < n {
            if !self.stands(k) {
                k += 1;
                continue;
            }
            let from = k;
            while k < n && self.stands(k) {
                k += 1;
            }
            let side = |v: &[f64]| {
                let mut pts: Vec<P> = Vec::new();
                for i in from..k {
                    let z = self.lo + i as f64 * self.step;
                    let steps = i > from && (v[i] - v[i - 1]).abs() > 3.0 * self.step;
                    if i == from || steps {
                        if steps {
                            pts.push([z, v[i - 1]]);
                        }
                        pts.push([z, v[i]]);
                    }
                    pts.push([z + 0.5 * self.step, v[i]]);
                    if i + 1 == k {
                        pts.push([z + self.step, v[i]]);
                    }
                }
                simplified(&pts, tol)
            };
            out.push((side(&self.outer), side(&self.inner)));
        }
        out
    }
}

/// An open line of points thinned within `tol` (Douglas–Peucker).
fn simplified(p: &[P], tol: f64) -> Vec<P> {
    if p.len() < 3 {
        return p.to_vec();
    }
    let mut keep = vec![false; p.len()];
    let last = p.len() - 1;
    (keep[0], keep[last]) = (true, true);
    let mut todo = vec![(0, last)];
    while let Some((a, b)) = todo.pop() {
        let d = [p[b][0] - p[a][0], p[b][1] - p[a][1]];
        let l2 = d[0] * d[0] + d[1] * d[1];
        let mut worst = (tol, a);
        for (k, q) in p.iter().enumerate().take(b).skip(a + 1) {
            let v = [q[0] - p[a][0], q[1] - p[a][1]];
            let t = if l2 > 0.0 {
                ((v[0] * d[0] + v[1] * d[1]) / l2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let off = (v[0] - d[0] * t).hypot(v[1] - d[1] * t);
            if off > worst.0 {
                worst = (off, k);
            }
        }
        if worst.1 != a {
            keep[worst.1] = true;
            todo.push((a, worst.1));
            todo.push((worst.1, b));
        }
    }
    (0..p.len()).filter(|&k| keep[k]).map(|k| p[k]).collect()
}

/// A tool on its way: what stands meanwhile, where it is and the moves made.
struct Trip {
    side: Where,
    shape: Shape,
    clear: f64,
    /// The feed down into material where a rapid move would run into it.
    plunge: f64,
    now: Sim,
    out: Vec<Move>,
    /// Where the tool is: `z` and its height.
    at: Option<P>,
}

impl Trip {
    fn new(bar: &Bar, side: Where, shape: Shape, set: &Setting) -> Trip {
        Trip {
            side,
            shape,
            clear: set.clear,
            plunge: set.plunge,
            now: Sim::new(bar.clone(), &Outline::default(), None),
            out: Vec::new(),
            at: None,
        }
    }

    fn make(&mut self, m: Move) {
        self.now.make(&m, &self.shape, self.side);
        self.out.push(m);
    }

    fn rapid(&mut self, z: Option<f64>, h: Option<f64>) {
        let sign = self.side.sign();
        self.make(Move::Rapid {
            z,
            x: h.map(|h| sign * h),
        });
        let at = self.at.unwrap_or([f64::NAN; 2]);
        self.at = Some([z.unwrap_or(at[0]), h.unwrap_or(at[1])]);
    }

    fn cut(&mut self, to: P, feed: f64) {
        self.make(Move::Cut {
            z: to[0],
            x: self.side.sign() * to[1],
            feed,
        });
        self.at = Some(to);
    }

    /// The highest anything stands under a tool going from `a` to `b` along the axis.
    fn top(&self, a: f64, b: f64) -> f64 {
        let wide = match self.shape {
            Shape::Insert { nose, .. } => 2.0 * nose + 2.0,
            Shape::Blade { width, .. } => width,
            Shape::Drill { .. } => 0.0,
        };
        self.now
            .bar
            .highest(self.side, a.min(b) - 0.5, a.max(b) + wide + 0.5)
    }

    /// Over everything on the way, along, and down at rapid to `to`.
    fn go(&mut self, to: P) {
        let front = self.now.bar.front() + self.clear;
        match self.at {
            None => {
                // (from the turret's home: beside or before the work first)
                let high = self.top(to[0], front) + self.clear;
                match self.side {
                    Where::Outside => {
                        self.rapid(Some(to[0]), Some(high.max(to[1])));
                    }
                    Where::Inside => {
                        self.rapid(Some(front.max(to[0])), Some(high.max(to[1])));
                        if to[0] < front {
                            self.rapid(Some(to[0]), None);
                        }
                    }
                }
            }
            Some(at) => {
                let high = (self.top(at[0], to[0]) + self.clear).max(to[1]);
                if high > at[1] + 1e-9 {
                    self.rapid(None, Some(high));
                }
                self.rapid(Some(to[0]), None);
            }
        }
        if self.at.is_some_and(|a| (a[1] - to[1]).abs() > 1e-9) {
            let free = self.touch(to[0]) + 0.2;
            if free <= to[1] + 1e-9 {
                self.rapid(None, Some(to[1]));
            } else {
                // (something stands there: the rest at the feed)
                if self.at.is_some_and(|a| a[1] > free + 1e-9) {
                    self.rapid(None, Some(free));
                }
                self.cut(to, self.plunge);
            }
        }
    }

    /// How low the tool may come at `z` before it touches anything.
    fn touch(&self, z: f64) -> f64 {
        let d = told(&self.shape);
        let bar = &self.now.bar;
        (bar.slices(z + d - 12.0, z + d + 12.0))
            .filter_map(|k| {
                let rise = self.shape.rise(bar.at(k) - z - d)?;
                Some(bar.height(self.side, k) - rise - d)
            })
            .fold(f64::NEG_INFINITY, f64::max)
    }

    /// Clear of the work, ready for the turret to turn.
    fn away(&mut self) {
        let Some(at) = self.at else { return };
        let front = self.now.bar.front() + self.clear;
        let high = self.top(at[0], front) + self.clear;
        if high > at[1] {
            self.rapid(None, Some(high));
        }
        if self.side == Where::Inside || at[0] < front {
            self.rapid(Some(front.max(at[0])), None);
        }
    }
}

/// How far a tool's told place lies from the one its way is worked out for (`z` and height).
fn told(shape: &Shape) -> f64 {
    match *shape {
        Shape::Insert { nose, .. } => nose,
        _ => 0.0,
    }
}

/// Facing: passes across the front down to `to`, `depth` at a time, `leave` left on.
pub fn face(
    bar: &Bar,
    shape: &Shape,
    to: f64,
    depth: f64,
    set: &Setting,
) -> Result<Vec<Move>, String> {
    let Shape::Insert { nose, .. } = *shape else {
        return Err("only a turning insert faces".into());
    };
    let front = bar.front();
    if front <= to + 1e-6 {
        return Err("nothing stands before the part's face".into());
    }
    if depth.is_nan() || depth <= 0.0 {
        return Err("the depth of cut must be positive".into());
    }
    let mut trip = Trip::new(bar, Where::Outside, *shape, set);
    let n = ((front - to) / depth).ceil().max(1.0) as usize;
    for k in 1..=n {
        let z = front - (front - to) * k as f64 / n as f64;
        let near = |z: f64| trip.now.bar.slices(z, front + 1.0);
        let out = near(z).map(|k| trip.now.bar.outer[k]).fold(0.0, f64::max);
        let hole = (near(z).filter(|&k| trip.now.bar.stands(k)))
            .map(|k| trip.now.bar.inner[k])
            .fold(f64::MAX, f64::min);
        trip.go([z, out + set.clear]);
        // past the axis by the nose, or into the hole
        let end = if hole > 1e-6 && hole < f64::MAX {
            (hole - nose - set.clear).max(-nose)
        } else {
            -nose
        };
        trip.cut([z, end], set.feed);
        trip.rapid(Some(z + set.clear), None);
        trip.rapid(None, Some(out + set.clear));
    }
    trip.away();
    Ok(trip.out)
}

/// The way of a tool's told place along the part, from the front to the back (heights).
fn way(
    outline: &Outline,
    side: Where,
    shape: &Shape,
    leave: f64,
    ([back, front], inner): ([f64; 2], f64),
) -> Result<Vec<P>, String> {
    let ground = Ground::of(outline, side, back - 50.0)?;
    let d = told(shape);
    let mut pts = floor(&ground, shape, leave, [back + d, front + d]);
    for p in &mut pts {
        *p = [p[0] - d, p[1] - d];
    }
    // (a blind hole's bottom is cut to the axis, or as near to it as the tool can be)
    if side == Where::Inside && !outline.through {
        let inner = inner.max(0.0);
        if let Some(k) = pts.iter().position(|p| p[1] >= -inner - 1e-6) {
            pts.truncate(k + 1);
            pts[k][1] = pts[k][1].min(-inner);
        }
    }
    Ok(pts)
}

/// Roughing along the axis, `depth` at a time, `leave` left all round, only where something
/// stands.
pub fn rough(
    outline: &Outline,
    bar: &Bar,
    (side, shape): (Where, &Shape),
    (depth, leave): (f64, f64),
    set: &Setting,
) -> Result<Vec<Move>, String> {
    if !matches!(shape, Shape::Insert { .. }) {
        return Err("only a turning insert roughs".into());
    }
    if depth.is_nan() || depth <= 0.0 {
        return Err("the depth of cut must be positive".into());
    }
    let front = bar.front();
    let pts = way(
        outline,
        side,
        shape,
        leave.max(0.0),
        ([set.back, front + set.clear], set.inner),
    )?;
    let top = match side {
        Where::Outside => bar.highest(side, set.back, front),
        Where::Inside => bar.highest(side, set.back, front).min(-set.inner.max(0.0)),
    };
    // (over the part's front nothing holds the tool up: it need not go lower than there)
    let low = (pts.iter().filter(|p| p[1].is_finite()))
        .map(|p| p[1])
        .fold(f64::MAX, f64::min);
    if top <= low + 0.02 {
        return Err("nothing is left to cut here".into());
    }
    let n = ((top - low) / depth).ceil().max(1.0) as usize;
    let step = (top - low) / n as f64;
    let mut trip = Trip::new(bar, side, *shape, set);
    let mut made = false;
    for k in 1..=n {
        nurbix_nurbs::work::checkpoint();
        let h = top - step * k as f64;
        for run in runs_under(&pts, h + 1e-9) {
            let (first, last) = (run.0, run.1);
            // what stands over this level there
            let b = &trip.now.bar;
            let over: Vec<usize> = (b.slices(last[0], first[0]))
                .filter(|&k| b.height(side, k) > h + 0.02)
                .collect();
            let (Some(&k0), Some(&k1)) = (over.first(), over.last()) else {
                continue;
            };
            if (k1 - k0 + 1) as f64 * b.step < 0.05 {
                continue;
            }
            let (zb, zf) = (b.at(k0) - b.step, b.at(k1) + b.step);
            let start = zf + set.clear;
            if start < first[0] || run.2.is_none() {
                trip.go([start.min(first[0]), h]);
            } else {
                // down along the part from the level above
                let i = run.2.unwrap_or(0);
                // (or from the top of what stands before it)
                let mut from = i.saturating_sub(1);
                while from > 0 && pts[from][1] < h + step && pts[from - 1][1] >= pts[from][1] {
                    from -= 1;
                }
                let mut down: Vec<P> = pts[from..i].to_vec();
                if let Some(p) = down.first_mut() {
                    if p[1] > h + step {
                        let q = pts[from + 1];
                        let t = (p[1] - h - step) / (p[1] - q[1]).max(1e-12);
                        *p = [p[0] + (q[0] - p[0]) * t.min(1.0), h + step];
                    }
                }
                down.push(first);
                let down = simplified(&down, 1e-3);
                trip.go([down[0][0], down[0][1] + set.clear.min(0.5)]);
                for p in down {
                    trip.cut(p, set.plunge);
                }
            }
            let end = last[0].max(zb - 0.2);
            trip.cut([end, h], set.feed);
            made = true;
            if end <= last[0] + 1e-9 {
                // up along the part to the level above
                let mut up: Vec<P> = vec![[end, h]];
                for p in pts.iter().skip(run.3) {
                    if p[1] >= h + step {
                        let l = up[up.len() - 1];
                        let t = ((h + step - l[1]) / (p[1] - l[1]).max(1e-12)).min(1.0);
                        up.push([l[0] + (p[0] - l[0]) * t, h + step]);
                        break;
                    }
                    if p[1] < h {
                        break;
                    }
                    up.push(*p);
                }
                let up = simplified(&up, 5e-4);
                for m in fitted(&side, up[0], &up[1..], set.feed) {
                    trip.make(m);
                }
                trip.at = up.last().copied();
            }
            let [z, h] = trip.at.unwrap_or([end, h]);
            let off = 0.5 * set.clear;
            trip.rapid(Some((z + off).min(front + set.clear)), Some(h + off));
        }
    }
    if !made {
        return Err("nothing is left to cut here".into());
    }
    trip.away();
    Ok(trip.out)
}

/// The stretches of a way that lie under `h`: the first and the last place of each (at `h`
/// where it crosses), the index the way goes under at (`None`: it begins there) and the index
/// it comes out at.
fn runs_under(pts: &[P], h: f64) -> Vec<(P, P, Option<usize>, usize)> {
    let mut out = Vec::new();
    let mut open: Option<(P, Option<usize>)> = None;
    let cross = |a: P, b: P| {
        if !a[1].is_finite() || !b[1].is_finite() {
            return if a[1].is_finite() {
                [b[0], h]
            } else {
                [a[0], h]
            };
        }
        let t = ((h - a[1]) / (b[1] - a[1])).clamp(0.0, 1.0);
        [a[0] + (b[0] - a[0]) * t, h]
    };
    for (i, p) in pts.iter().enumerate() {
        let under = p[1] <= h;
        match (&open, under) {
            (None, true) => {
                open = Some(if i == 0 {
                    ([p[0], h], None)
                } else {
                    (cross(pts[i - 1], *p), Some(i))
                });
            }
            (Some((first, entry)), false) => {
                out.push((*first, cross(pts[i - 1], *p), *entry, i));
                open = None;
            }
            _ => {}
        }
    }
    if let (Some((first, entry)), Some(p)) = (open, pts.last()) {
        out.push((first, [p[0], h], entry, pts.len()));
    }
    out
}

/// Finishing: once along the part, from its front to `set.back` (a blind hole to its axis).
pub fn finish(
    outline: &Outline,
    bar: &Bar,
    (side, shape): (Where, &Shape),
    leave: f64,
    set: &Setting,
) -> Result<Vec<Move>, String> {
    if !matches!(shape, Shape::Insert { .. }) {
        return Err("only a turning insert finishes".into());
    }
    let front = bar.front().max(outline.length()[1]);
    let ground = Ground::of(outline, side, set.back - 50.0)?;
    let over = |k: usize| {
        let z = bar.at(k);
        bar.height(side, k) - ground.over(z - bar.step, z + bar.step) - leave.max(0.0)
    };
    if !bar.slices(set.back, front).any(|k| over(k) > 0.01) {
        return Err("nothing is left to cut here".into());
    }
    let pts = way(
        outline,
        side,
        shape,
        leave.max(0.0),
        ([set.back, front + set.clear], set.inner),
    )?;
    let pts: Vec<P> = pts.into_iter().filter(|p| p[1].is_finite()).collect();
    let Some(&first) = pts.first() else {
        return Err("nothing to machine".into());
    };
    let mut trip = Trip::new(bar, side, *shape, set);
    // up past the edge of the front face, from a little inside it
    let nose = told(shape);
    let inside = match side {
        Where::Outside => (first[1] - 1.0).max(-nose),
        Where::Inside => first[1] - 1.0,
    };
    let high = trip.top(first[0], front + set.clear).max(first[1]) + set.clear;
    trip.go([front + set.clear, high.min(inside)]);
    if trip.at.is_some_and(|a| a[1] != inside) {
        trip.rapid(None, Some(inside));
    }
    trip.cut([first[0], inside], set.feed);
    for m in fitted(
        &trip.side,
        [first[0], inside],
        &simplified(&pts, 5e-4),
        set.feed,
    ) {
        trip.make(m);
    }
    trip.at = pts.last().copied();
    if let (Where::Outside, Some(p)) = (side, pts.last()) {
        let over = trip.now.bar.radius().max(p[1]) + set.clear;
        trip.rapid(None, Some(over));
    }
    trip.away();
    Ok(trip.out)
}

/// Cuts along `pts` (heights) from `from`, with arcs where they lie on one.
fn fitted(side: &Where, from: P, pts: &[P], feed: f64) -> Vec<Move> {
    use crate::post;
    let sign = side.sign();
    let cut = |p: &P| post::Move::Cut {
        x: Some(p[0]),
        y: Some(sign * p[1]),
        z: Some(0.0),
        feed: 1.0,
        restate: false,
    };
    let mut moves = vec![post::Move::Rapid {
        x: Some(from[0]),
        y: Some(sign * from[1]),
        z: Some(0.0),
    }];
    moves.extend(pts.iter().map(cut));
    let prog = post::Program {
        moves,
        ..post::Program::default()
    };
    (crate::arcfit::fit(&prog, 1e-3).moves.iter())
        .filter_map(|m| match *m {
            post::Move::Cut {
                x: Some(z),
                y: Some(x),
                ..
            } => Some(Move::Cut { z, x, feed }),
            post::Move::Arc {
                x, y, cx, cy, ccw, ..
            } => Some(Move::Arc {
                z: x,
                x: y,
                cz: cx,
                cx: cy,
                ccw,
                feed,
            }),
            _ => None,
        })
        .collect()
}

/// Grooving: what earlier tools left over the part, plunged out with a blade side by side and
/// then gone over once along its bottom. `peck` breaks the chip every so deep (0: not); what
/// is neither wider nor higher than `over` stays, like the round a nose leaves in a corner.
pub fn groove(
    outline: &Outline,
    bar: &Bar,
    (side, shape): (Where, &Shape),
    (peck, over): (f64, f64),
    set: &Setting,
) -> Result<Vec<Move>, String> {
    let Shape::Blade { width, .. } = *shape else {
        return Err("only a grooving blade grooves".into());
    };
    let front = outline.length()[1];
    let ground = Ground::of(outline, side, set.back - 50.0)?;
    let pts = way(outline, side, shape, 0.0, ([set.back, front], set.inner))?;
    let least = 0.05;
    // the stretches where more than a skin stands
    let mut zones: Vec<[f64; 2]> = Vec::new();
    for k in bar.slices(set.back, front) {
        let z = bar.at(k);
        if bar.height(side, k) <= ground.over(z - bar.step, z + bar.step) + least {
            continue;
        }
        match zones.last_mut() {
            Some(l) if z - l[1] < 2.5 * bar.step => l[1] = z,
            _ => zones.push([z, z]),
        }
    }
    zones.retain(|z| {
        let high = |k: usize| {
            let at = bar.at(k);
            bar.height(side, k) - ground.over(at - bar.step, at + bar.step)
        };
        z[1] - z[0] > over && bar.slices(z[0], z[1]).any(|k| high(k) > over)
    });
    let height_at = |z: f64| {
        let k = pts.partition_point(|p| p[0] > z + 1e-9);
        let near = |k: usize| pts.get(k).filter(|p| (p[0] - z).abs() < 1e-6).map(|p| p[1]);
        // (the higher of the two at a step)
        let here = (k..(k + 3).min(pts.len()))
            .filter_map(near)
            .fold(f64::NEG_INFINITY, f64::max);
        if here.is_finite() {
            return here;
        }
        match (k.checked_sub(1).and_then(|k| pts.get(k)), pts.get(k)) {
            (Some(a), Some(b)) => a[1].max(b[1]),
            _ => f64::INFINITY,
        }
    };
    let mut trip = Trip::new(bar, side, *shape, set);
    let mut made = false;
    for zone in zones.iter().rev() {
        let (a, b) = (zone[0] - 0.5 * bar.step, zone[1] + 0.5 * bar.step);
        // the blade's places from which it reaches the zone, those of its walls among them
        let places: Vec<P> = (pts.iter())
            .filter(|p| p[0] > a - width && p[0] < b)
            .copied()
            .collect();
        let removes = |trip: &Trip, z: f64, h: f64| {
            let bar = &trip.now.bar;
            bar.slices(z, z + width)
                .map(|k| (bar.height(side, k) - h).max(0.0))
                .filter(|d| d.is_finite())
                .sum::<f64>()
                * bar.step
        };
        let mut plunges: Vec<P> = Vec::new();
        if b - a > 1.05 * width {
            // from wall to wall
            let deep = |z: f64| height_at(z);
            let walls = |from: f64, to: f64| {
                // (the place next to a wall: the first from there that goes down to its foot)
                let inner = deep(0.5 * (a + b - width));
                (places.iter().map(|p| p[0]))
                    .filter(|z| (from.min(to) - 0.2..=from.max(to) + 0.2).contains(z))
                    .filter(|z| deep(*z) <= inner + 0.5 * width)
                    .min_by(|p, q| (p - from).abs().total_cmp(&(q - from).abs()))
            };
            let mid = 0.5 * (a + b - width);
            let right = walls(b - width, mid).unwrap_or(b - width);
            let left = walls(a, mid).unwrap_or(a);
            let n = ((right - left) / (0.75 * width)).ceil().max(1.0) as usize;
            for k in 0..=n {
                let z = right + (left - right) * k as f64 / n as f64;
                plunges.push([z, deep(z)]);
            }
        } else {
            // where it takes the most
            let best = (places.iter())
                .map(|p| [p[0], height_at(p[0])])
                .max_by(|p, q| removes(&trip, p[0], p[1]).total_cmp(&removes(&trip, q[0], q[1])));
            plunges.extend(best);
        }
        plunges.retain(|p| p[1].is_finite() && removes(&trip, p[0], p[1]) > 1e-3);
        for p in &plunges {
            let top = trip.top(p[0], p[0]);
            if top <= p[1] + 1e-3 {
                continue;
            }
            trip.go([p[0], top + 0.5 * set.clear]);
            let depth = top - p[1];
            let n = if peck > 0.0 {
                (depth / peck).ceil().max(1.0) as usize
            } else {
                1
            };
            for k in 1..=n {
                let h = top - depth * k as f64 / n as f64;
                trip.cut([p[0], h], set.plunge);
                if k < n {
                    trip.rapid(None, Some(h + 0.3));
                }
            }
            trip.rapid(None, Some(top + 0.5 * set.clear));
            made = true;
        }
        if plunges.len() > 1 {
            // once along the bottom
            let (from, to) = (plunges[0][0], plunges[plunges.len() - 1][0]);
            let along: Vec<P> = (pts.iter())
                .filter(|p| p[0] <= from + 1e-9 && p[0] >= to - 1e-9)
                .copied()
                .collect();
            let along = simplified(&along, 5e-4);
            if let Some(first) = along.first() {
                trip.go([first[0], first[1] + 0.5 * set.clear]);
                trip.cut(*first, set.plunge);
                for m in fitted(&side, *first, &along[1..], set.feed) {
                    trip.make(m);
                }
                trip.at = along.last().copied();
            }
        }
    }
    if !made {
        return Err("nothing is left that the blade reaches".into());
    }
    trip.away();
    Ok(trip.out)
}

/// Parting off just behind `back`, down to the axis or the hole.
pub fn part_off(
    bar: &Bar,
    shape: &Shape,
    back: f64,
    peck: f64,
    set: &Setting,
) -> Result<Vec<Move>, String> {
    let Shape::Blade { width, corner } = *shape else {
        return Err("only a blade parts off".into());
    };
    let z = back - width;
    let there = bar.slices(z, back);
    if there.is_empty() || !there.clone().any(|k| bar.stands(k)) {
        return Err("no bar stands behind the part to be parted from".into());
    }
    let hole = there.clone().map(|k| bar.inner[k]).fold(f64::MAX, f64::min);
    let end = if hole > 0.05 {
        hole - corner - 0.2
    } else {
        -corner - 0.1
    };
    let mut trip = Trip::new(bar, Where::Outside, *shape, set);
    let top = trip.top(z, z);
    trip.go([z, top + set.clear]);
    let n = if peck > 0.0 {
        ((top - end) / peck).ceil().max(1.0) as usize
    } else {
        1
    };
    for k in 1..=n {
        let h = top + (end - top) * k as f64 / n as f64;
        trip.cut([z, h], set.plunge);
        if k < n {
            trip.rapid(None, Some(h + 0.5));
        }
    }
    trip.rapid(None, Some(top + set.clear));
    trip.away();
    Ok(trip.out)
}

/// A drill on the axis down to its tip at `tip`, `peck` at a time (0: at once).
pub fn drill(
    bar: &Bar,
    shape: &Shape,
    tip: f64,
    peck: f64,
    set: &Setting,
) -> Result<Vec<Move>, String> {
    let Shape::Drill { .. } = *shape else {
        return Err("only a drill drills".into());
    };
    let front = bar.front();
    if tip >= front - 1e-6 {
        return Err("nothing to drill".into());
    }
    let mut out = vec![Move::Rapid {
        z: Some(front + set.clear),
        x: Some(0.0),
    }];
    let n = if peck > 0.0 {
        ((front - tip) / peck).ceil().max(1.0) as usize
    } else {
        1
    };
    for k in 1..=n {
        let z = front + (tip - front) * k as f64 / n as f64;
        if k > 1 {
            let last = front + (tip - front) * (k - 1) as f64 / n as f64;
            out.push(Move::Rapid {
                z: Some(last + 0.5),
                x: None,
            });
        }
        out.push(Move::Cut {
            z,
            x: 0.0,
            feed: set.feed,
        });
        out.push(Move::Rapid {
            z: Some(front + set.clear),
            x: None,
        });
    }
    Ok(out)
}

/// A metric thread to cut: from its front end `from` to `to` (behind it).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Thread {
    pub side: Where,
    /// The nominal diameter.
    pub major: f64,
    pub pitch: f64,
    pub from: f64,
    pub to: f64,
    /// How many passes, and how many more at the full depth.
    pub passes: usize,
    pub spring: usize,
}

impl Thread {
    /// How deep the thread is on its side (ISO 68-1: 17/24 of its triangle's height outside,
    /// 5/8 inside).
    pub fn depth(&self) -> f64 {
        let h = 0.75_f64.sqrt() * self.pitch;
        match self.side {
            Where::Outside => 17.0 / 24.0 * h,
            Where::Inside => 0.625 * h,
        }
    }

    /// The usual number of passes for a pitch.
    pub fn usual(pitch: f64) -> usize {
        (3.0 + 3.0 * pitch).round().clamp(4.0, 24.0) as usize
    }
}

/// A thread in passes that take off alike (their depths go by the square root), each a little
/// farther towards the chuck so that the leading flank cuts.
pub fn thread(bar: &Bar, t: &Thread, set: &Setting) -> Result<Vec<Move>, String> {
    if !(t.pitch > 0.0 && t.major > t.pitch && t.from > t.to) {
        return Err("the thread needs a diameter, a pitch and a length".into());
    }
    let sign = t.side.sign();
    let depth = t.depth();
    // the height the thread starts at: its crest
    let crest = match t.side {
        Where::Outside => 0.5 * t.major,
        Where::Inside => -(0.5 * t.major - depth),
    };
    let clear = set.clear.max(0.5);
    let top = bar.highest(t.side, t.to, t.from + 3.0 * t.pitch).max(crest) + clear;
    let lead = (3.0 * t.pitch).max(set.clear);
    let mut out = vec![Move::Rapid {
        z: Some(t.from + lead),
        x: Some(sign * top),
    }];
    let n = t.passes.max(1);
    for k in 1..=n + t.spring {
        let d = depth * (k.min(n) as f64 / n as f64).sqrt();
        let along = d * 29.0_f64.to_radians().tan();
        out.push(Move::Rapid {
            z: Some(t.from + lead - along),
            x: None,
        });
        out.push(Move::Rapid {
            z: None,
            x: Some(sign * (crest - d)),
        });
        out.push(Move::Thread {
            z: t.to,
            x: sign * (crest - d),
            pitch: t.pitch,
        });
        out.push(Move::Rapid {
            z: None,
            x: Some(sign * top),
        });
        out.push(Move::Rapid {
            z: Some(t.from + lead),
            x: None,
        });
    }
    Ok(out)
}

/// What came of moves made on the material.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Report {
    /// Volume cut off (mm³).
    pub removed: f64,
    /// How deep the part was cut into at the worst, and where.
    pub gouge: f64,
    pub gouge_at: P,
    /// Rapid moves through material, and where the first was.
    pub rapid_hits: usize,
    pub rapid_at: P,
    /// Moves into the chuck, and where the first was.
    pub chuck_hits: usize,
    pub chuck_at: P,
    /// Volume left on the part and how thick it is at most.
    pub left: f64,
    pub thickest: f64,
    pub thickest_at: P,
}

/// Moves made on the bar.
#[derive(Clone, Debug)]
pub struct Sim {
    pub bar: Bar,
    /// The least and the most the part stands about each slice, outside and in its bore.
    outer: Vec<[f64; 2]>,
    bore: Vec<[f64; 2]>,
    /// The chuck's front and its radius.
    chuck: Option<P>,
    at: P,
    /// A thread was just cut: the way out of it is part of it.
    threading: bool,
    report: Report,
}

/// How far off the simulation may be.
const TOL: f64 = 0.02;

impl Sim {
    pub fn new(bar: Bar, part: &Outline, chuck: Option<P>) -> Sim {
        let n = bar.outer.len();
        let mut outer = vec![[f64::INFINITY, f64::NEG_INFINITY]; n];
        let mut bore = outer.clone();
        for (slabs, inside) in [(&part.outer, false), (&part.bore, true), (&part.rear, true)] {
            let out = if inside { &mut bore } else { &mut outer };
            for s in slabs {
                // (a slice's neighbours count: a step lies in one or the other)
                for k in bar.slices(s.z[0] - 1.6 * bar.step, s.z[1] + 1.6 * bar.step) {
                    let z = bar.at(k);
                    for z in [z - 1.5 * bar.step, z + 1.5 * bar.step] {
                        let z = z.clamp(s.z[0], s.z[1]);
                        let t = (z - s.z[0]) / (s.z[1] - s.z[0]);
                        let r = s.r[0] + (s.r[1] - s.r[0]) * t;
                        out[k] = [out[k][0].min(r), out[k][1].max(r)];
                    }
                }
            }
        }
        // the slices at the part's two ends: beyond them nothing of it stands
        let [a, b] = part.length();
        for (k, r) in outer.iter_mut().enumerate() {
            let z = bar.at(k);
            if z < a + 1.5 * bar.step || z > b - 1.5 * bar.step {
                r[0] = f64::NEG_INFINITY;
                if bore[k][1] > f64::NEG_INFINITY {
                    bore[k][1] = f64::INFINITY;
                }
            }
        }
        // (a blind hole's bottom)
        let bottom = (part.bore.first().filter(|_| !part.through)).map(|s| s.z[0]);
        for end in bottom.into_iter().chain(part.rear.last().map(|s| s.z[1])) {
            for k in bar.slices(end - 1.5 * bar.step, end + 1.5 * bar.step) {
                bore[k][0] = 0.0;
            }
        }
        Sim {
            bar,
            outer,
            bore,
            chuck,
            at: [f64::NAN; 2],
            threading: false,
            report: Report::default(),
        }
    }

    pub fn at(&self) -> P {
        self.at
    }

    pub fn run(&mut self, moves: &[Move], shape: &Shape, side: Where) {
        self.at = [f64::NAN; 2];
        for m in moves {
            self.make(m, shape, side);
        }
    }

    pub fn make(&mut self, m: &Move, shape: &Shape, side: Where) {
        let [z0, x0] = self.at;
        match *m {
            Move::Rapid { z: None, x } if self.threading => {
                self.at[1] = x.unwrap_or(x0);
                self.threading = false;
            }
            Move::Rapid { z, x } => {
                self.go([z.unwrap_or(z0), x.unwrap_or(x0)], shape, side, false);
            }
            Move::Cut { z, x, .. } => self.go([z, x], shape, side, true),
            Move::Arc {
                z, x, cz, cx, ccw, ..
            } => {
                for p in along_arc([z0, x0], [z, x], [cz, cx], ccw, 0.25 * self.bar.step) {
                    self.go(p, shape, side, true);
                }
            }
            // (its groove is not drawn on the material)
            Move::Thread { z, x, .. } => (self.at, self.threading) = ([z, x], true),
            Move::Tool { .. } | Move::Setup { .. } => self.at = [f64::NAN; 2],
            // (what a driven tool cuts is not round)
            Move::Note(_) | Move::Dwell(_) | Move::Speed { .. } | Move::Live(_) => {}
        }
    }

    fn go(&mut self, to: P, shape: &Shape, side: Where, cut: bool) {
        let from = self.at;
        self.at = to;
        if !from.iter().chain(&to).all(|v| v.is_finite()) {
            return;
        }
        if let Shape::Drill { diameter, point } = *shape {
            self.bored(from[0].min(to[0]), 0.5 * diameter, point, cut);
            return;
        }
        let d = told(shape);
        let sign = side.sign();
        let place = |p: P| [p[0] + d, sign * p[1] + d];
        let (a, b) = (place(from), place(to));
        self.sweep([a, b], shape, side, cut);
    }

    /// A tool taken straight from `a` to `b` (its place and height), all of the way at once.
    fn sweep(&mut self, [a, b]: [P; 2], shape: &Shape, side: Where, cut: bool) {
        let (before, behind) = match *shape {
            Shape::Insert { nose, lead, .. } => (if lead < 90.0 { 12.0 } else { nose }, 12.0),
            Shape::Blade { width, .. } => (0.0, width),
            Shape::Drill { .. } => return,
        };
        let (dz, dh) = (b[0] - a[0], b[1] - a[1]);
        if let (Some([front, r]), Where::Outside) = (self.chuck, side) {
            // the stretch of the way behind the chuck's front, and the one lower than its jaws
            let least = shape.rise(0.0).unwrap_or(0.0);
            let under = |from: f64, d: f64, most: f64| -> [f64; 2] {
                match (d.abs() < 1e-12, from < most) {
                    (true, true) => [0.0, 1.0],
                    (true, false) => [1.0, 0.0],
                    _ if d > 0.0 => [0.0, (most - from) / d],
                    _ => [(most - from) / d, 1.0],
                }
            };
            let s = under(a[0] - before.min(1.0), dz, front - 1e-6);
            let t = under(a[1] + least, dh, r - 1e-6);
            let first = s[0].max(t[0]).max(0.0);
            if first < s[1].min(t[1]).min(1.0) {
                if self.report.chuck_hits == 0 {
                    self.report.chuck_at = [a[0] + dz * first, (a[1] + dh * first).abs()];
                }
                self.report.chuck_hits += 1;
            }
        }
        let level = dz.abs() < 1e-9;
        let m = if level { 0.0 } else { dh / dz };
        // where on its edge the tool lies against the surface it leaves on this way
        let on = |r: f64| r * m / (1.0 + m * m).sqrt();
        let (touch, ends) = match *shape {
            Shape::Insert { nose, .. } => (on(nose), [-before, behind]),
            Shape::Blade { width, corner } => {
                let c = corner.clamp(0.0, 0.5 * width);
                let at = match m {
                    m if m > 1e-12 => width - c + on(c),
                    m if m < -1e-12 => c + on(c),
                    _ => 0.5 * width,
                };
                (at, [0.0, width])
            }
            Shape::Drill { .. } => return,
        };
        let (z0, z1) = (a[0].min(b[0]), a[0].max(b[0]));
        let mut hit = None;
        for k in self.bar.slices(z0 - before, z1 + behind) {
            if !self.bar.stands(k) {
                continue;
            }
            let at = self.bar.at(k);
            // (heights over the way are convex along the edge: the nearest it can be to `touch`)
            let (lo, hi) = ((at - z1).max(ends[0]), (at - z0).min(ends[1]));
            if lo > hi {
                continue;
            }
            let d = touch.clamp(lo, hi);
            let Some(rise) = shape.rise(d) else {
                continue;
            };
            let h = if level {
                a[1].min(b[1])
            } else {
                a[1] + m * (at - d - a[0])
            };
            let low = h + rise;
            let (o, i) = (self.bar.outer[k], self.bar.inner[k]);
            let area = |a: f64, b: f64| std::f64::consts::PI * (a * a - b * b) * self.bar.step;
            let deep = 2.0 * TOL;
            match side {
                Where::Outside if low < o => {
                    if !cut && o > low + deep {
                        hit = hit.or(Some([at, o]));
                    }
                    let new = low.max(i);
                    self.report.removed += area(o, new);
                    self.bar.outer[k] = new;
                }
                Where::Inside if -low > i => {
                    if !cut && -low > i + deep {
                        hit = hit.or(Some([at, i]));
                    }
                    let new = (-low).min(o);
                    self.report.removed += area(new, i);
                    self.bar.inner[k] = new;
                }
                _ => {}
            }
        }
        if let Some(at) = hit {
            if self.report.rapid_hits == 0 {
                self.report.rapid_at = at;
            }
            self.report.rapid_hits += 1;
        }
    }

    /// A drill of radius `r` with its tip at `tip`.
    fn bored(&mut self, tip: f64, r: f64, point: f64, cut: bool) {
        let slope = (0.5 * point.clamp(10.0, 180.0)).to_radians().tan();
        let mut hit = false;
        for k in self.bar.slices(tip, self.bar.hi()) {
            if !self.bar.stands(k) {
                continue;
            }
            let at = self.bar.at(k);
            let new = r.min((at - tip) * slope).min(self.bar.outer[k]);
            let i = self.bar.inner[k];
            if new > i {
                hit |= !cut && new > i + 2.0 * TOL;
                self.report.removed += std::f64::consts::PI * (new * new - i * i) * self.bar.step;
                self.bar.inner[k] = new;
                if hit && self.report.rapid_hits == 0 {
                    self.report.rapid_at = [at, 0.0];
                }
            }
        }
        self.report.rapid_hits += usize::from(hit);
    }

    /// What was cut, and how the material stands against the part between `back` and its front.
    pub fn report(&self, back: f64) -> Report {
        let mut r = self.report;
        let b = &self.bar;
        for k in 0..b.outer.len() {
            let z = b.at(k);
            if z < back {
                continue;
            }
            let ([lo, hi], [least, most]) = (self.outer[k], self.bore[k]);
            // (nothing stands: cut off altogether)
            let (o, i) = if b.stands(k) {
                (b.outer[k], b.inner[k])
            } else {
                (0.0, f64::MAX)
            };
            let mut deep = |d: f64, at: P| {
                if d > r.gouge {
                    (r.gouge, r.gouge_at) = (d, at);
                }
            };
            if lo.is_finite() && o < lo - TOL {
                deep(lo - o, [z, o]);
            }
            if b.stands(k) {
                // (inside: past the bore, or into solid)
                let wall = if most > f64::NEG_INFINITY { most } else { 0.0 };
                let solid = lo.is_finite() && most == f64::NEG_INFINITY;
                if (most > f64::NEG_INFINITY || solid) && i > wall + TOL {
                    deep(i - wall, [z, i]);
                }
                let ring = |a: f64, b: f64| std::f64::consts::PI * (a * a - b * b).max(0.0);
                let mut left = |thick: f64, area: f64, at: P| {
                    if thick > TOL {
                        r.left += area * b.step;
                        if thick > r.thickest {
                            (r.thickest, r.thickest_at) = (thick, at);
                        }
                    }
                };
                if hi > f64::NEG_INFINITY {
                    left(o - hi, ring(o, hi), [z, o]);
                }
                if least < f64::INFINITY {
                    left(least - i, ring(least, i), [z, i]);
                }
            }
        }
        r
    }
}

/// Points along an arc from `a` to `b` round `c`, `b` last, no chord more than `sag` off it.
pub fn along_arc(a: P, b: P, c: P, ccw: bool, sag: f64) -> Vec<P> {
    let r = (a[0] - c[0]).hypot(a[1] - c[1]);
    let a0 = (a[1] - c[1]).atan2(a[0] - c[0]);
    let tau = std::f64::consts::TAU;
    let mut sweep = (b[1] - c[1]).atan2(b[0] - c[0]) - a0;
    if ccw && sweep <= 0.0 {
        sweep += tau;
    } else if !ccw && sweep >= 0.0 {
        sweep -= tau;
    }
    let turn = 2.0 * (1.0 - (sag / r.max(1e-9)).min(1.0)).acos();
    let n = ((sweep.abs() / turn.max(1e-3)).ceil() as usize).max(1);
    (1..=n)
        .map(|k| {
            if k == n {
                return b;
            }
            let t = a0 + sweep * k as f64 / n as f64;
            [c[0] + r * t.cos(), c[1] + r * t.sin()]
        })
        .collect()
}

/// How long moves take (seconds): `rapid` is the machine's speed at rapid (mm/min).
pub fn time(moves: &[Move], rapid: f64) -> f64 {
    let mut at = [f64::NAN; 2];
    let mut speed = (None, 1000.0, 1000.0);
    // turns a minute with the tool at radius `x`
    let turns = |speed: (Option<f64>, f64, f64), x: f64| match speed {
        (Some(v), _, most) => (1000.0 * v / (std::f64::consts::TAU * x.abs().max(1e-3))).min(most),
        (None, n, most) => n.min(most),
    };
    let mut t = 0.0;
    for m in moves {
        let (to, feed) = match *m {
            Move::Rapid { z, x } => ([z.unwrap_or(at[0]), x.unwrap_or(at[1])], None),
            Move::Cut { z, x, feed } => ([z, x], Some(feed)),
            Move::Arc { z, x, feed, .. } => ([z, x], Some(feed)),
            Move::Thread { z, x, pitch } => ([z, x], Some(pitch)),
            Move::Dwell(s) => {
                t += s;
                continue;
            }
            Move::Speed {
                surface,
                turns,
                most,
            } => {
                speed = (surface, turns, most);
                continue;
            }
            Move::Tool { .. } | Move::Setup { .. } => {
                at = [f64::NAN; 2];
                continue;
            }
            Move::Note(_) | Move::Live(_) => continue,
        };
        let d = match *m {
            Move::Arc { cz, cx, ccw, .. } if at[0].is_finite() => {
                let mut l = 0.0;
                let mut p = at;
                for q in along_arc(at, to, [cz, cx], ccw, 0.01) {
                    l += (q[0] - p[0]).hypot(q[1] - p[1]);
                    p = q;
                }
                l
            }
            _ => (to[0] - at[0]).hypot(to[1] - at[1]),
        };
        if d.is_finite() {
            t += 60.0
                * match feed {
                    None => d / rapid.max(1.0),
                    // (the speed changes with the radius: in a few pieces)
                    Some(f) => (0..8)
                        .map(|k| {
                            let x = at[1] + (to[1] - at[1]) * (k as f64 + 0.5) / 8.0;
                            d / 8.0 / (f.max(1e-6) * turns(speed, x).max(1e-3))
                        })
                        .sum(),
                };
        }
        at = to;
    }
    t
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A body of revolution about Z with this half outline (`[z, r]`, going round it), `n`
    /// pieces round, a face for every side.
    fn spun(half: &[P], n: u32) -> (TriMesh, Vec<u32>) {
        let mut m = TriMesh::default();
        let mut face = Vec::new();
        for (f, a) in half.iter().enumerate() {
            let b = half[(f + 1) % half.len()];
            if a[1].max(b[1]) < 1e-9 {
                continue;
            }
            let d = [b[0] - a[0], b[1] - a[1]];
            let l = d[0].hypot(d[1]);
            // (outwards of a half outline that goes round with the material on its left)
            let (nz, nr) = (d[1] / l, -d[0] / l);
            let first = m.vertices.len() as u32;
            for k in 0..n {
                let (s, c) = (std::f64::consts::TAU * k as f64 / n as f64).sin_cos();
                for p in [a, &b] {
                    m.vertices.push(Vec3::new(p[1] * c, p[1] * s, p[0]));
                    m.normals.push(Vec3::new(nr * c, nr * s, nz));
                }
            }
            for k in 0..n {
                let (i, j) = (first + 2 * k, first + 2 * ((k + 1) % n));
                for t in [[i, i + 1, j + 1], [i, j + 1, j]] {
                    let v = t.map(|k| m.vertices[k as usize]);
                    let c = (v[1] - v[0]).cross(v[2] - v[0]);
                    if c.length() < 1e-12 {
                        continue;
                    }
                    let out = m.normals[t[0] as usize];
                    m.triangles.push(if c.dot(out) > 0.0 {
                        t
                    } else {
                        [t[0], t[2], t[1]]
                    });
                    face.push(f as u32);
                }
            }
        }
        (m, face)
    }

    /// A stepped shaft 60 long: 20 across at the front with a 1 × 45° chamfer, a fillet of 2
    /// up to 30, an undercut groove 4 wide and 2 deep, a shoulder up to 40.
    fn shaft() -> Outline {
        let mut p: Vec<P> = vec![
            [-60.0, 0.0],
            [-60.0, 0.0],
            [0.0, 0.0],
            [0.0, 9.0],
            [-1.0, 10.0],
            [-18.0, 10.0],
        ];
        p.remove(0);
        // (a quarter round, its centre at z = -18, r = 12)
        for k in 1..=16 {
            let a = 0.5 * std::f64::consts::PI * k as f64 / 16.0;
            p.push([-18.0 - 2.0 * a.sin(), 12.0 - 2.0 * a.cos()]);
        }
        p.extend([
            [-20.0, 15.0],
            [-30.0, 15.0],
            [-30.0, 13.0],
            [-34.0, 13.0],
            [-34.0, 15.0],
            [-45.0, 15.0],
            [-45.0, 20.0],
            [-60.0, 20.0],
        ]);
        let (m, f) = spun(&p, 48);
        outline(&m, &f).unwrap()
    }

    const CNMG: Shape = Shape::Insert {
        nose: 0.8,
        lead: 95.0,
        point: 80.0,
    };
    const VNMG: Shape = Shape::Insert {
        nose: 0.4,
        lead: 93.0,
        point: 35.0,
    };

    fn set(back: f64) -> Setting {
        Setting {
            clear: 1.0,
            back,
            inner: 0.0,
            feed: 0.2,
            plunge: 0.1,
        }
    }

    #[test]
    fn the_outline_of_a_shaft_is_exact() {
        let o = shaft();
        assert!(o.round && o.bore.is_empty());
        assert_eq!(o.length(), [-60.0, 0.0]);
        assert!((o.radius() - 20.0).abs() < 1e-12);
        let g = Ground::of(&o, Where::Outside, -70.0).unwrap();
        for (z, r) in [
            (-0.5, 9.5),
            (-10.0, 10.0),
            (-25.0, 15.0),
            (-32.0, 13.0),
            (-50.0, 20.0),
            (-65.0, 20.0),
        ] {
            assert!((g.over(z, z) - r).abs() < 1e-9, "{z}: {}", g.over(z, z));
        }
    }

    #[test]
    fn a_shaft_is_faced_roughed_finished_grooved_and_parted_off() {
        let o = shaft();
        let mut bar = Bar::new(-100.0, 2.0, 21.0, 0.0);
        let mut total = 0.0;
        let chuck = Some([-80.0, 45.0]);
        let blade = Shape::Blade {
            width: 3.0,
            corner: 0.2,
        };
        let run = |bar: &mut Bar, shape: &Shape, moves: Result<Vec<Move>, String>, name: &str| {
            let moves = moves.unwrap_or_else(|e| panic!("{name}: {e}"));
            let mut sim = Sim::new(bar.clone(), &o, chuck);
            sim.run(&moves, shape, Where::Outside);
            let r = sim.report(-60.0);
            println!(
                "{name}: {} moves, {:.0} s, {r:?}",
                moves.len(),
                time(&moves, 10_000.0)
            );
            assert!(r.gouge < 0.03, "{name}: {r:?}");
            assert_eq!((r.rapid_hits, r.chuck_hits), (0, 0), "{name}: {r:?}");
            *bar = sim.bar;
            (r, moves)
        };
        let m = face(&bar, &CNMG, 0.0, 1.5, &set(-64.0));
        total += run(&mut bar, &CNMG, m, "face").0.removed;
        assert!((bar.front() - 0.0).abs() < 0.01);
        let m = rough(&o, &bar, (Where::Outside, &CNMG), (2.0, 0.3), &set(-64.0));
        total += run(&mut bar, &CNMG, m, "rough").0.removed;
        let m = finish(&o, &bar, (Where::Outside, &VNMG), 0.0, &set(-64.0));
        let (r, moves) = run(&mut bar, &VNMG, m, "finish");
        total += r.removed;
        // the fillet comes out as an arc
        assert!(
            moves.iter().any(|m| matches!(m, Move::Arc { .. })),
            "{moves:?}"
        );
        // the insert's trailing edge does not reach the groove's front wall
        assert!(r.left > 1.0 && r.thickest > 1.0, "{r:?}");
        let m = groove(&o, &bar, (Where::Outside, &blade), (0.0, 0.0), &set(-64.0));
        let (r, _) = run(&mut bar, &blade, m, "groove");
        total += r.removed;
        // (the blade's rounded corners in the groove's)
        assert!(r.left < 1.5 && r.thickest < 0.1, "{r:?}");
        let m = part_off(&bar, &blade, -60.0, 0.0, &set(-64.0));
        total += run(&mut bar, &blade, m, "part off").0.removed;
        let whole = Bar::new(-100.0, 2.0, 21.0, 0.0).volume();
        assert!((whole - bar.volume() - total).abs() < 1e-3 * whole);
    }

    #[test]
    fn a_sleeve_is_drilled_bored_and_grooved_inside() {
        for through in [true, false] {
            // 40 long, 60 across; a bore of 30 with a counterbore of 36, 12 deep, a groove 3 wide
            // and 1.5 deep in it, chamfers at its mouth; 25 deep where it is blind
            let end = if through { -40.0 } else { -25.0 };
            let mut p: Vec<P> = vec![[0.0, 30.0], [-40.0, 30.0]];
            if through {
                p.extend([[-40.0, 15.0]]);
            } else {
                p.extend([[-40.0, 0.0], [-25.0, 0.0], [-25.0, 15.0]]);
            }
            p.extend([
                [-12.0, 15.0],
                [-12.0, 18.0],
                [-8.0, 18.0],
                [-8.0, 19.5],
                [-5.0, 19.5],
                [-5.0, 18.0],
                [-1.0, 18.0],
                [0.0, 19.0],
            ]);
            let (m, f) = spun(&p, 48);
            let o = outline(&m, &f).unwrap();
            assert_eq!((o.through, o.round), (through, true));
            assert!((o.bore[0].z[0] - end).abs() < 1e-9, "{:?}", o.bore);
            let mut bar = Bar::new(-60.0, 0.5, 30.0, 0.0);
            let boring = Shape::Insert {
                nose: 0.4,
                lead: 95.0,
                point: 55.0,
            };
            let blade = Shape::Blade {
                width: 2.0,
                corner: 0.1,
            };
            let drilled = Shape::Drill {
                diameter: 25.0,
                point: 118.0,
            };
            let back = if through { -41.0 } else { -25.0 };
            let run =
                |bar: &mut Bar, shape: &Shape, moves: Result<Vec<Move>, String>, name: &str| {
                    let moves = moves.unwrap_or_else(|e| panic!("{name}: {e}"));
                    let mut sim = Sim::new(bar.clone(), &o, None);
                    sim.run(&moves, shape, Where::Inside);
                    let r = sim.report(-40.0);
                    println!(
                        "{through} {name}: {} moves, {:.0} s, {r:?}",
                        moves.len(),
                        time(&moves, 10_000.0)
                    );
                    assert!(r.gouge < 0.03, "{name}: {r:?}");
                    assert_eq!(r.rapid_hits, 0, "{name}: {r:?}");
                    *bar = sim.bar;
                    r
                };
            let tip = if through { -49.0 } else { -25.0 };
            let m = drill(&bar, &drilled, tip, 10.0, &set(back));
            run(&mut bar, &drilled, m, "drill");
            let m = rough(&o, &bar, (Where::Inside, &boring), (1.5, 0.3), &set(back));
            run(&mut bar, &boring, m, "rough");
            let m = finish(&o, &bar, (Where::Inside, &boring), 0.0, &set(back));
            run(&mut bar, &boring, m, "finish");
            let m = groove(&o, &bar, (Where::Inside, &blade), (0.0, 0.0), &set(back));
            let r = run(&mut bar, &blade, m, "groove");
            // (what is left: the blank's length over the front, the nose's round in the corners)
            let over = std::f64::consts::PI * (30.0 * 30.0 - 18.0 * 18.0) * 0.5;
            assert!(r.left < over * 1.2 + 20.0, "{r:?} {over}");
        }
    }

    #[test]
    fn a_thread_goes_down_in_passes_that_take_off_alike() {
        let bar = Bar::new(-40.0, 0.0, 10.0, 0.0);
        let t = Thread {
            side: Where::Outside,
            major: 20.0,
            pitch: 2.5,
            from: 0.0,
            to: -20.0,
            passes: 10,
            spring: 1,
        };
        assert!((t.depth() - 1.5336).abs() < 1e-3);
        let moves = thread(&bar, &t, &set(-40.0)).unwrap();
        let cuts: Vec<(f64, f64)> = (moves.iter())
            .filter_map(|m| match m {
                Move::Thread { z, x, .. } => Some((*z, *x)),
                _ => None,
            })
            .collect();
        assert_eq!(cuts.len(), 11);
        assert!((cuts[10].1 - (10.0 - t.depth())).abs() < 1e-9 && cuts[10] == cuts[9]);
        let off = |k: usize| (10.0 - cuts[k].1).powi(2);
        for k in 1..9 {
            assert!((off(k + 1) - off(k) - off(0)).abs() < 1e-9);
        }
        // an inner one goes outwards from its core
        let inner = Thread {
            side: Where::Inside,
            ..t
        };
        let moves = thread(&Bar::new(-40.0, 0.0, 20.0, 8.65), &inner, &set(-40.0)).unwrap();
        let deepest = (moves.iter())
            .filter_map(|m| match m {
                Move::Thread { x, .. } => Some(*x),
                _ => None,
            })
            .fold(0.0, f64::max);
        assert!((deepest - 10.0).abs() < 1e-9, "{deepest}");
    }

    #[test]
    fn a_hole_open_at_the_back_is_known_from_there() {
        // 30 long, 40 across: a hole of 10 from the front 12 deep with a drill's 118 degree cone,
        // one of 20 from the back 10 deep
        let cone = 5.0 / 59.0_f64.to_radians().tan();
        let p = [
            [0.0, 20.0],
            [-30.0, 20.0],
            [-30.0, 10.0],
            [-20.0, 10.0],
            [-20.0, 0.0],
            [-12.0 - cone, 0.0],
            [-12.0, 5.0],
            [0.0, 5.0],
        ];
        let (m, f) = spun(&p, 48);
        let o = outline(&m, &f).unwrap();
        assert!(
            !o.through && o.bore.len() == 2 && o.rear.len() == 1,
            "{o:?}"
        );
        assert!((o.narrowest() - 5.0).abs() < 1e-9);
        let tip = o.tip(10.0, 118.0).unwrap();
        assert!((tip + 12.0 + cone).abs() < 1e-6, "{tip}");
        // a flatter point stops where its corner meets the cone; a wider drill does not go in
        assert!(
            (o.tip(10.0, 140.0).unwrap() + 12.0 + 5.0 / 70.0_f64.to_radians().tan()).abs() < 1e-6
        );
        assert!(o.tip(10.5, 118.0).is_none());
        // drilled from the back already, nothing of it counts as cut into the part
        let mut bar = Bar::new(-30.0, 0.0, 20.0, 0.0);
        for k in bar.slices(-30.0, -20.0) {
            bar.inner[k] = 10.0;
        }
        let r = Sim::new(bar, &o, None).report(-30.0);
        assert!(r.gouge < 1e-9 && r.left > 900.0, "{r:?}");
    }
}
