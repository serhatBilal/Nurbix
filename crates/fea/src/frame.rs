//! Frames of beams: straight members with a cross-section, joined stiffly or by pins, under
//! forces, moments, loads spread along them and their own weight. Deflections, the forces
//! inside every member and the stress they make, the reactions, the loads the frame buckles
//! at and how it swings. Beams of Timoshenko's kind (they also give by shear), small
//! movements.

use nurbix_nurbs::Vec3;
use rayon::prelude::*;

/// A cross-section, by its main axes `y` and `z` through its centroid.
#[derive(Clone, Debug, PartialEq)]
pub struct Section {
    pub area: f64,
    /// The second moments of area about its main axes `y` and `z`.
    pub bend: [f64; 2],
    /// The area that carries shear along `y` and `z`.
    pub shear: [f64; 2],
    /// The torsion constant, and the shear stress a torque of 1 makes.
    pub twist: [f64; 2],
    /// Its outlines by its main axes.
    pub rings: Vec<Vec<[f64; 2]>>,
    /// Where the centroid is in the axes the section is drawn in, and the angle from those to
    /// the main axes.
    pub centre: [f64; 2],
    pub lean: f64,
}

impl Section {
    /// Of a section drawn by closed outlines, those of holes the other way round than the
    /// outside. `twist` as the section's kind has it; `shear` the areas along the drawn axes.
    pub fn of(outlines: &[Vec<[f64; 2]>], twist: [f64; 2], shear: [f64; 2]) -> Option<Section> {
        // area, first and second moments by the corners
        let (mut a, mut sx, mut sy) = (0.0, 0.0, 0.0);
        let (mut xx, mut yy, mut xy) = (0.0, 0.0, 0.0);
        for o in outlines {
            for (k, p) in o.iter().enumerate() {
                let q = o[(k + 1) % o.len()];
                let c = p[0] * q[1] - q[0] * p[1];
                a += c / 2.0;
                sx += c * (p[0] + q[0]) / 6.0;
                sy += c * (p[1] + q[1]) / 6.0;
                xx += c * (p[0] * p[0] + p[0] * q[0] + q[0] * q[0]) / 12.0;
                yy += c * (p[1] * p[1] + p[1] * q[1] + q[1] * q[1]) / 12.0;
                xy +=
                    c * (p[0] * q[1] + 2.0 * p[0] * p[1] + 2.0 * q[0] * q[1] + q[0] * p[1]) / 24.0;
            }
        }
        if a <= 0.0 {
            return None;
        }
        let c = [sx / a, sy / a];
        // (∫ x² dA and so on about the centroid)
        let (xx, yy, xy) = (
            xx - a * c[0] * c[0],
            yy - a * c[1] * c[1],
            xy - a * c[0] * c[1],
        );
        let lean = if xy.abs() <= 1e-9 * (xx + yy) {
            0.0
        } else {
            0.5 * (2.0 * xy).atan2(xx - yy)
        };
        let (s, k) = lean.sin_cos();
        let along = xx * k * k + yy * s * s + 2.0 * xy * s * k;
        let across = xx * s * s + yy * k * k - 2.0 * xy * s * k;
        let own = |p: &[f64; 2]| {
            let (x, y) = (p[0] - c[0], p[1] - c[1]);
            [x * k + y * s, y * k - x * s]
        };
        let rings = outlines
            .iter()
            .map(|o| o.iter().map(own).collect())
            .collect();
        Some(Section {
            area: a,
            // (bending about y moves along z)
            bend: [across, along],
            shear,
            twist,
            rings,
            centre: c,
            lean,
        })
    }

    /// The pull along the member at a point of the section (by its main axes) with these
    /// forces inside, and the von Mises stress there, the shear taken at its largest.
    pub fn stress_at(&self, inside: &[f64; 6], p: [f64; 2]) -> [f64; 2] {
        let [n, vy, vz, t, my, mz] = *inside;
        let part = |v: f64, a: f64| if a > 0.0 { v / a } else { 0.0 };
        let slip =
            part(vy, self.shear[0]).hypot(part(vz, self.shear[1])) + (t * self.twist[1]).abs();
        let pull = n / self.area + my * p[1] / self.bend[0] - mz * p[0] / self.bend[1];
        [pull, (pull * pull + 3.0 * slip * slip).sqrt()]
    }

    /// Where the line a member is drawn on goes through, by the main axes.
    pub fn line(&self) -> [f64; 2] {
        let ((s, c), [x, y]) = (self.lean.sin_cos(), self.centre);
        [-(x * c + y * s), -(y * c - x * s)]
    }
}

/// A straight member from one node to another.
#[derive(Clone, Debug)]
pub struct Beam {
    pub ends: [usize; 2],
    pub section: usize,
    /// The way the section's drawn second axis points, as near as it can.
    pub up: Vec3,
    /// Ends that carry no bending: a pin, a single bolt.
    pub pins: [bool; 2],
}

/// A frame, what holds it and what acts on it (mm, N, MPa, t).
#[derive(Clone, Debug, Default)]
pub struct Frame {
    pub nodes: Vec<Vec3>,
    pub beams: Vec<Beam>,
    pub sections: Vec<Section>,
    pub young: f64,
    pub poisson: f64,
    pub density: f64,
    /// Nodes held: against moving along X, Y, Z and turning about them.
    pub held: Vec<(usize, [bool; 6])>,
    /// Forces and moments at nodes.
    pub loads: Vec<(usize, Vec3, Vec3)>,
    /// Loads spread along beams (N for each mm).
    pub spread: Vec<(usize, Vec3)>,
    /// mm/s².
    pub gravity: Vec3,
}

/// What is inside a beam at a place along it.
#[derive(Clone, Copy, Debug, Default)]
pub struct Station {
    /// How far along the beam, where that is, and how far it moved.
    pub along: f64,
    pub at: Vec3,
    pub moved: Vec3,
    pub turned: Vec3,
    /// Pull along it, shear along its main axes y and z, torque, bending about y and z.
    pub inside: [f64; 6],
    /// The largest von Mises stress in the section.
    pub stress: f64,
}

#[derive(Clone, Debug, Default)]
pub struct FrameSolution {
    /// For every beam, from its first end to its last.
    pub beams: Vec<Vec<Station>>,
    /// The force and the moment of every support on the frame.
    pub reactions: Vec<(usize, Vec3, Vec3)>,
    pub max_displacement: f64,
    pub max_stress: f64,
    /// All of the load, the weight with it.
    pub applied: Vec3,
}

/// A way the frame buckles (the share of the loads it does so at) or swings (Hz).
#[derive(Clone, Debug)]
pub struct FrameMode {
    pub value: f64,
    /// The movement and the turn of every beam's stations, the largest movement 1.
    pub shape: Vec<Vec<[Vec3; 2]>>,
}

/// How many pieces a beam is taken in.
const PIECES: usize = 12;

type K12 = [[f64; 12]; 12];

/// The matrix of a system, each row from its first entry to the diagonal, and its factor.
pub(crate) struct Skyline {
    first: Vec<usize>,
    rows: Vec<Vec<f64>>,
}

impl Skyline {
    pub(crate) fn new(first: Vec<usize>) -> Skyline {
        let rows = first
            .iter()
            .enumerate()
            .map(|(k, f)| vec![0.0; k + 1 - f])
            .collect();
        Skyline { first, rows }
    }

    pub(crate) fn add(&mut self, a: usize, b: usize, v: f64) {
        let (r, c) = (a.max(b), a.min(b));
        self.rows[r][c - self.first[r]] += v;
    }

    /// Itself as `L Lᵀ`; `None` when something can move without a force.
    pub(crate) fn factor(mut self) -> Option<Skyline> {
        for k in 0..self.rows.len() {
            let (done, rest) = self.rows.split_at_mut(k);
            let (row, from) = (&mut rest[0], self.first[k]);
            let size = row[k - from];
            for j in from..k {
                let low = from.max(self.first[j]);
                let (a, b) = (
                    &row[low - from..j - from],
                    &done[j][low - self.first[j]..j - self.first[j]],
                );
                let sum: f64 = a.iter().zip(b).map(|(a, b)| a * b).sum();
                row[j - from] = (row[j - from] - sum) / done[j][j - self.first[j]];
            }
            let v = size - row[..k - from].iter().map(|v| v * v).sum::<f64>();
            if v.is_nan() || v <= 1e-11 * size {
                return None;
            }
            row[k - from] = v.sqrt();
        }
        Some(self)
    }

    pub(crate) fn solve(&self, b: &[f64]) -> Vec<f64> {
        let mut x = b.to_vec();
        for (k, row) in self.rows.iter().enumerate() {
            let from = self.first[k];
            let sum: f64 = row[..k - from]
                .iter()
                .zip(&x[from..k])
                .map(|(a, b)| a * b)
                .sum();
            x[k] = (x[k] - sum) / row[k - from];
        }
        for (k, row) in self.rows.iter().enumerate().rev() {
            let from = self.first[k];
            x[k] /= row[k - from];
            let v = x[k];
            row[..k - from]
                .iter()
                .zip(&mut x[from..k])
                .for_each(|(a, x)| *x -= a * v);
        }
        x
    }
}

/// A piece of a beam: its nodes in the finer frame, its axes, and its beam.
struct Piece {
    ends: [usize; 2],
    axes: [Vec3; 3],
    long: f64,
    beam: usize,
    pins: [bool; 2],
}

/// The frame with every beam cut into pieces.
struct Fine<'a> {
    f: &'a Frame,
    nodes: Vec<Vec3>,
    pieces: Vec<Piece>,
    /// The number each movement of each node has among those that are free.
    free: Vec<[Option<usize>; 6]>,
    count: usize,
}

/// A member's axes: along it and its section's main ones; and its length.
pub fn axes(f: &Frame, b: &Beam) -> Result<([Vec3; 3], f64), String> {
    let (p, q) = (f.nodes[b.ends[0]], f.nodes[b.ends[1]]);
    let long = (q - p).length();
    if long < 1e-9 {
        return Err("a member has no length".into());
    }
    let x = (q - p) / long;
    let mut v = b.up - x * x.dot(b.up);
    if v.length() < 1e-6 * b.up.length().max(1e-300) {
        let other = if x.x.abs() < 0.9 {
            Vec3::new(1.0, 0.0, 0.0)
        } else {
            Vec3::new(0.0, 1.0, 0.0)
        };
        v = other - x * x.dot(other);
    }
    // as drawn: the second axis up, the first across; then turned to the main axes
    let up = v / v.length();
    let across = up.cross(x);
    let (s, c) = f.sections[b.section].lean.sin_cos();
    Ok(([x, across * c + up * s, up * c - across * s], long))
}

impl<'a> Fine<'a> {
    fn new(f: &'a Frame) -> Result<Fine<'a>, String> {
        if f.beams.is_empty() {
            return Err("there are no members".into());
        }
        for b in &f.beams {
            if b.ends.iter().any(|e| *e >= f.nodes.len()) || b.section >= f.sections.len() {
                return Err("a member's node or section is not there".into());
            }
        }
        let mut nodes = f.nodes.clone();
        let mut pieces = Vec::with_capacity(f.beams.len() * PIECES);
        for (k, b) in f.beams.iter().enumerate() {
            let (axes, long) = axes(f, b)?;
            let mut last = b.ends[0];
            for i in 1..=PIECES {
                let next = if i == PIECES {
                    b.ends[1]
                } else {
                    nodes.push(f.nodes[b.ends[0]] + axes[0] * (long * i as f64 / PIECES as f64));
                    nodes.len() - 1
                };
                pieces.push(Piece {
                    ends: [last, next],
                    axes,
                    long: long / PIECES as f64,
                    beam: k,
                    pins: [i == 1 && b.pins[0], i == PIECES && b.pins[1]],
                });
                last = next;
            }
        }
        // numbered outwards from an end, so that rows stay short
        let mut on: Vec<Vec<usize>> = vec![Vec::new(); nodes.len()];
        for p in &pieces {
            on[p.ends[0]].push(p.ends[1]);
            on[p.ends[1]].push(p.ends[0]);
        }
        let mut order: Vec<usize> = Vec::with_capacity(nodes.len());
        let mut seen = vec![false; nodes.len()];
        let mut starts: Vec<usize> = (0..nodes.len()).filter(|&k| !on[k].is_empty()).collect();
        starts.sort_by_key(|&k| on[k].len());
        for s in starts {
            if seen[s] {
                continue;
            }
            seen[s] = true;
            let mut at = order.len();
            order.push(s);
            while at < order.len() {
                let mut next: Vec<usize> = on[order[at]]
                    .iter()
                    .copied()
                    .filter(|n| !seen[*n])
                    .collect();
                next.sort_by_key(|&n| on[n].len());
                for n in next {
                    if !seen[n] {
                        seen[n] = true;
                        order.push(n);
                    }
                }
                at += 1;
            }
        }
        let mut held = vec![[false; 6]; nodes.len()];
        for (n, h) in &f.held {
            let n = held.get_mut(*n).ok_or("a support is not on the frame")?;
            (0..6).for_each(|k| n[k] |= h[k]);
        }
        // (nothing turns a joint where every member is pinned: it stays as it is)
        let mut stiff = vec![false; nodes.len()];
        for p in &pieces {
            (0..2).for_each(|e| stiff[p.ends[e]] |= !p.pins[e]);
        }
        for (h, _) in held.iter_mut().zip(&stiff).filter(|s| !s.1) {
            h[3..].fill(true);
        }
        let (mut free, mut count) = (vec![[None; 6]; nodes.len()], 0);
        for n in order {
            for k in 0..6 {
                if !held[n][k] {
                    free[n][k] = Some(count);
                    count += 1;
                }
            }
        }
        Ok(Fine {
            f,
            nodes,
            pieces,
            free,
            count,
        })
    }

    /// A piece's stiffness in its own axes, before its pins.
    fn stiff(&self, p: &Piece) -> K12 {
        let s = &self.f.sections[self.f.beams[p.beam].section];
        let (e, l) = (self.f.young, p.long);
        let g = e / (2.0 * (1.0 + self.f.poisson));
        let mut k = [[0.0; 12]; 12];
        let mut put = |a: usize, b: usize, v: f64| {
            k[a][b] = v;
            k[b][a] = v;
        };
        for (d, v) in [(0, e * s.area / l), (3, g * s.twist[0] / l)] {
            put(d, d, v);
            put(d + 6, d + 6, v);
            put(d, d + 6, -v);
        }
        // moving along y goes with turning about z, along z with turning about −y
        for (along, turn, sign, i, area) in [
            (1, 5, 1.0, s.bend[1], s.shear[0]),
            (2, 4, -1.0, s.bend[0], s.shear[1]),
        ] {
            let soft = if area > 0.0 {
                12.0 * e * i / (g * area * l * l)
            } else {
                0.0
            };
            let c = e * i / (l * l * l * (1.0 + soft));
            put(along, along, 12.0 * c);
            put(along + 6, along + 6, 12.0 * c);
            put(along, along + 6, -12.0 * c);
            put(along, turn, sign * 6.0 * l * c);
            put(along, turn + 6, sign * 6.0 * l * c);
            put(along + 6, turn, -sign * 6.0 * l * c);
            put(along + 6, turn + 6, -sign * 6.0 * l * c);
            put(turn, turn, (4.0 + soft) * l * l * c);
            put(turn + 6, turn + 6, (4.0 + soft) * l * l * c);
            put(turn, turn + 6, (2.0 - soft) * l * l * c);
        }
        k
    }

    /// The forces that hold a piece's ends still under the load spread on it, taken off.
    fn spread(&self, p: &Piece, q: Vec3) -> [f64; 12] {
        let q = p.axes.map(|a| a.dot(q) * p.long / 2.0);
        let m = p.long / 6.0;
        [
            q[0],
            q[1],
            q[2],
            0.0,
            -q[2] * m,
            q[1] * m, //
            q[0],
            q[1],
            q[2],
            0.0,
            q[2] * m,
            -q[1] * m,
        ]
    }

    /// The mass of a piece in its own axes.
    fn mass(&self, p: &Piece) -> K12 {
        let s = &self.f.sections[self.f.beams[p.beam].section];
        let l = p.long;
        let m = self.f.density * s.area * l;
        let round = self.f.density * (s.bend[0] + s.bend[1]) * l;
        let mut k = [[0.0; 12]; 12];
        let mut put = |a: usize, b: usize, v: f64| {
            k[a][b] = v;
            k[b][a] = v;
        };
        for (d, v) in [(0, m), (3, round)] {
            put(d, d, v / 3.0);
            put(d + 6, d + 6, v / 3.0);
            put(d, d + 6, v / 6.0);
        }
        for (along, turn, sign) in [(1, 5, 1.0), (2, 4, -1.0)] {
            let c = m / 420.0;
            put(along, along, 156.0 * c);
            put(along + 6, along + 6, 156.0 * c);
            put(along, along + 6, 54.0 * c);
            put(along, turn, sign * 22.0 * l * c);
            put(along, turn + 6, -sign * 13.0 * l * c);
            put(along + 6, turn, sign * 13.0 * l * c);
            put(along + 6, turn + 6, -sign * 22.0 * l * c);
            put(turn, turn, 4.0 * l * l * c);
            put(turn + 6, turn + 6, 4.0 * l * l * c);
            put(turn, turn + 6, -3.0 * l * l * c);
        }
        k
    }

    /// What a pull of `n` along a piece adds to its stiffness across.
    fn drawn(&self, p: &Piece, n: f64) -> K12 {
        let l = p.long;
        let s = &self.f.sections[self.f.beams[p.beam].section];
        let mut k = [[0.0; 12]; 12];
        let mut put = |a: usize, b: usize, v: f64| {
            k[a][b] = v;
            k[b][a] = v;
        };
        let c = n / (30.0 * l);
        for (along, turn, sign) in [(1, 5, 1.0), (2, 4, -1.0)] {
            put(along, along, 36.0 * c);
            put(along + 6, along + 6, 36.0 * c);
            put(along, along + 6, -36.0 * c);
            put(along, turn, sign * 3.0 * l * c);
            put(along, turn + 6, sign * 3.0 * l * c);
            put(along + 6, turn, -sign * 3.0 * l * c);
            put(along + 6, turn + 6, -sign * 3.0 * l * c);
            put(turn, turn, 4.0 * l * l * c);
            put(turn + 6, turn + 6, 4.0 * l * l * c);
            put(turn, turn + 6, -l * l * c);
        }
        let round = n * (s.bend[0] + s.bend[1]) / (s.area * l);
        put(3, 3, round);
        put(9, 9, round);
        put(3, 9, -round);
        k
    }

    /// How a piece's ends move, in its axes and at the centroid, for the movements of its
    /// nodes: the way there for each of the twelve.
    fn seen(&self, p: &Piece) -> [[(usize, f64); 6]; 12] {
        let b = &self.f.beams[p.beam];
        let s = &self.f.sections[b.section];
        // from the line the member is drawn on to its centroid
        let (sin, cos) = s.lean.sin_cos();
        let c = [
            s.centre[0] * cos + s.centre[1] * sin,
            s.centre[1] * cos - s.centre[0] * sin,
        ];
        let off = p.axes[1] * c[0] + p.axes[2] * c[1];
        std::array::from_fn(|i| {
            let (end, i) = (6 * (i / 6), i % 6);
            let a = p.axes[i % 3];
            let mut out = [(0, 0.0); 6];
            if i < 3 {
                // a · (u + r × off) = a · u + r · (off × a)
                let t = off.cross(a);
                for (k, v) in [a.x, a.y, a.z, t.x, t.y, t.z].into_iter().enumerate() {
                    out[k] = (end + k, v);
                }
            } else {
                for (k, v) in [a.x, a.y, a.z].into_iter().enumerate() {
                    out[k] = (end + 3 + k, v);
                }
            }
            out
        })
    }

    /// The pinned ends' turns taken out of a piece's stiffness and forces, one after another;
    /// what each turn is by the others, to get it back.
    #[allow(clippy::type_complexity)]
    fn pinned(p: &Piece, k: &mut K12, f: &mut [f64; 12]) -> Vec<(usize, [f64; 12], f64)> {
        let mut out = Vec::new();
        for end in 0..2 {
            if !p.pins[end] {
                continue;
            }
            for turn in [4, 5] {
                let r = 6 * end + turn;
                let d = k[r][r];
                if d <= 0.0 {
                    continue;
                }
                let row = k[r];
                let own = f[r];
                for i in 0..12 {
                    let by = k[i][r] / d;
                    for j in 0..12 {
                        if i != r {
                            k[i][j] -= by * row[j];
                        }
                    }
                    if i != r {
                        f[i] -= by * own;
                    }
                }
                k[r] = [0.0; 12];
                k.iter_mut().for_each(|v| v[r] = 0.0);
                f[r] = 0.0;
                out.push((r, row.map(|v| -v / d), own / d));
            }
        }
        out
    }

    /// The numbers of a piece's twelve movements in the whole.
    fn places(&self, p: &Piece) -> [Option<usize>; 12] {
        std::array::from_fn(|i| self.free[p.ends[i / 6]][i % 6])
    }

    /// The matrix the pieces' `own` make together.
    fn whole(&self, own: impl Fn(&Piece) -> K12 + Sync) -> Skyline {
        let mut first: Vec<usize> = (0..self.count).collect();
        for p in &self.pieces {
            let at = self.places(p);
            let low = at.iter().flatten().min().copied().unwrap_or(0);
            at.iter()
                .flatten()
                .for_each(|&k| first[k] = first[k].min(low));
        }
        let mut out = Skyline::new(first);
        let all: Vec<K12> = self
            .pieces
            .par_iter()
            .map(|p| self.turned(p, &own(p)))
            .collect();
        for (p, k) in self.pieces.iter().zip(&all) {
            let at = self.places(p);
            for i in 0..12 {
                for j in 0..=i {
                    if let (Some(a), Some(b)) = (at[i], at[j]) {
                        out.add(a, b, k[i][j]);
                    }
                }
            }
        }
        out
    }

    /// A piece's matrix for the movements of its nodes.
    fn turned(&self, p: &Piece, k: &K12) -> K12 {
        let seen = self.seen(p);
        let mut half = [[0.0; 12]; 12];
        for i in 0..12 {
            for (r, row) in half.iter_mut().enumerate() {
                for (c, v) in seen[i] {
                    row[c] += k[r][i] * v;
                }
            }
        }
        let mut out = [[0.0; 12]; 12];
        for i in 0..12 {
            for (r, v) in seen[i] {
                for c in 0..12 {
                    out[r][c] += v * half[i][c];
                }
            }
        }
        out
    }

    /// A piece's stiffness with its pins taken out.
    fn own(&self, p: &Piece) -> K12 {
        let mut k = self.stiff(p);
        Fine::pinned(p, &mut k, &mut [0.0; 12]);
        k
    }

    /// The load on a beam for each mm, its weight with it.
    fn on_beam(&self, b: usize) -> Vec3 {
        let weight =
            self.f.gravity * (self.f.density * self.f.sections[self.f.beams[b].section].area);
        let own = self.f.spread.iter().filter(|s| s.0 == b);
        own.fold(weight, |a, s| a + s.1)
    }

    /// How each node moves and turns.
    fn moved(&self, x: &[f64]) -> Vec<[f64; 6]> {
        self.free
            .iter()
            .map(|n| n.map(|k| k.map_or(0.0, |k| x[k])))
            .collect()
    }

    /// The movements of a piece's ends in its own axes.
    fn local(&self, p: &Piece, u: &[[f64; 6]]) -> [f64; 12] {
        self.seen(p)
            .map(|row| row.iter().map(|(c, v)| v * u[p.ends[c / 6]][c % 6]).sum())
    }

    /// The stations' movements, beam by beam.
    fn shape(&self, u: &[[f64; 6]]) -> Vec<Vec<[Vec3; 2]>> {
        let at = |n: usize| [0, 3].map(|k| Vec3::new(u[n][k], u[n][k + 1], u[n][k + 2]));
        (self.pieces.chunks(PIECES))
            .map(|b| {
                let mut out = vec![at(b[0].ends[0])];
                out.extend(b.iter().map(|p| at(p.ends[1])));
                out
            })
            .collect()
    }

    fn solve(&self) -> Result<(FrameSolution, Skyline, Vec<f64>), String> {
        let f = self.f;
        if !(f.young > 0.0 && f.poisson > -1.0 && f.poisson < 0.5) {
            return Err("the material needs its elasticity".into());
        }
        let low = self.whole(|p| self.own(p)).factor();
        let low = low.ok_or("the frame can move: hold it at more places or brace it")?;
        let mut b = vec![0.0; self.count];
        let mut applied = Vec3::ZERO;
        let mut put = |n: usize, k: usize, v: f64| {
            if let Some(i) = self.free[n][k] {
                b[i] += v;
            }
        };
        for (n, force, moment) in &f.loads {
            if *n >= f.nodes.len() {
                return Err("a load is not on the frame".into());
            }
            applied += *force;
            let all = [force.x, force.y, force.z, moment.x, moment.y, moment.z];
            all.into_iter().enumerate().for_each(|(k, v)| put(*n, k, v));
        }
        let spread: Vec<Vec3> = (0..f.beams.len()).map(|b| self.on_beam(b)).collect();
        for p in &self.pieces {
            let q = spread[p.beam];
            applied += q * p.long;
            let mut own = self.spread(p, q);
            Fine::pinned(p, &mut self.stiff(p), &mut own);
            for (row, v) in self.seen(p).iter().zip(own) {
                row.iter()
                    .for_each(|(c, by)| put(p.ends[c / 6], c % 6, by * v));
            }
        }
        let x = low.solve(&b);
        let u = self.moved(&x);
        let mut out = FrameSolution {
            applied,
            ..FrameSolution::default()
        };
        let mut react = vec![[0.0; 6]; self.nodes.len()];
        for (k, pieces) in self.pieces.chunks(PIECES).enumerate() {
            let s = &f.sections[f.beams[k].section];
            let mut stations = Vec::with_capacity(PIECES + 1);
            for (i, p) in pieces.iter().enumerate() {
                let mut e = self.local(p, &u);
                let load = self.spread(p, spread[k]);
                let (mut stiff, mut left) = (self.stiff(p), load);
                // the turns of the pinned ends come back from the others, last first
                for (r, by, own) in Fine::pinned(p, &mut stiff, &mut left).into_iter().rev() {
                    e[r] = 0.0;
                    e[r] = own + by.iter().zip(&e).map(|(a, b)| a * b).sum::<f64>();
                }
                let k = self.stiff(p);
                let ends: [f64; 12] =
                    std::array::from_fn(|r| (0..12).map(|c| k[r][c] * e[c]).sum::<f64>() - load[r]);
                for (row, v) in self.seen(p).iter().zip(ends) {
                    row.iter()
                        .for_each(|(c, by)| react[p.ends[c / 6]][c % 6] += by * v);
                }
                let mut stop = |n: usize, along: f64, inside: [f64; 6]| {
                    let own = if along == 0.0 { 3 } else { 9 };
                    stations.push(Station {
                        along,
                        at: self.nodes[n],
                        moved: Vec3::new(u[n][0], u[n][1], u[n][2]),
                        turned: (0..3).fold(Vec3::ZERO, |a, k| a + p.axes[k] * e[own + k]),
                        inside,
                        stress: stress(s, &inside),
                    });
                };
                if i == 0 {
                    stop(p.ends[0], 0.0, std::array::from_fn(|k| -ends[k]));
                }
                stop(
                    p.ends[1],
                    p.long * (i + 1) as f64,
                    std::array::from_fn(|k| ends[k + 6]),
                );
            }
            out.beams.push(stations);
        }
        for (n, force, moment) in &f.loads {
            let all = [force.x, force.y, force.z, moment.x, moment.y, moment.z];
            (0..6).for_each(|k| react[*n][k] -= all[k]);
        }
        let mut seen = std::collections::BTreeSet::new();
        for (n, h) in &f.held {
            if seen.insert(*n) && h.iter().any(|h| *h) {
                let r = react[*n];
                let two = (Vec3::new(r[0], r[1], r[2]), Vec3::new(r[3], r[4], r[5]));
                out.reactions.push((*n, two.0, two.1));
            }
        }
        let all = || out.beams.iter().flatten();
        out.max_displacement = all().map(|s| s.moved.length()).fold(0.0, f64::max);
        out.max_stress = all().map(|s| s.stress).fold(0.0, f64::max);
        Ok((out, low, x))
    }

    /// The largest `count` of `m` with `G x = m K x`, `low` the factor of `K`, and their
    /// movements.
    fn largest(
        &self,
        low: &Skyline,
        g: &[K12],
        count: usize,
    ) -> Result<Vec<(f64, Vec<f64>)>, String> {
        let places: Vec<_> = self.pieces.iter().map(|p| self.places(p)).collect();
        let times = |x: &[f64]| {
            let mut y = vec![0.0; x.len()];
            for (at, k) in places.iter().zip(g) {
                for (i, a) in at.iter().enumerate() {
                    if let Some(a) = a {
                        let of = at
                            .iter()
                            .zip(&k[i])
                            .filter_map(|(b, v)| b.map(|b| v * x[b]));
                        y[*a] += of.sum::<f64>();
                    }
                }
            }
            y
        };
        crate::modal::largest(self.count, count, &times, &|b| low.solve(b))
    }

    fn mode(&self, value: f64, x: &[f64]) -> FrameMode {
        let mut shape = self.shape(&self.moved(x));
        let far = shape
            .iter()
            .flatten()
            .map(|v| v[0].length())
            .fold(1e-300, f64::max);
        shape
            .iter_mut()
            .flatten()
            .for_each(|v| *v = v.map(|v| v / far));
        FrameMode { value, shape }
    }
}

/// The largest von Mises stress in a section with these forces in it.
fn stress(s: &Section, inside: &[f64; 6]) -> f64 {
    let all = s.rings.iter().flatten().chain(&[[0.0; 2]]);
    all.map(|p| s.stress_at(inside, *p)[1]).fold(0.0, f64::max)
}

/// The deflections, forces and stresses of a frame.
pub fn solve_frame(f: &Frame) -> Result<FrameSolution, String> {
    Ok(Fine::new(f)?.solve()?.0)
}

/// The lowest shares of its loads a frame buckles at, up to `count`; empty when they pull it
/// straight.
pub fn frame_buckling(f: &Frame, count: usize) -> Result<Vec<FrameMode>, String> {
    let fine = Fine::new(f)?;
    let (s, low, _) = fine.solve()?;
    let g: Vec<K12> = (fine.pieces.iter().enumerate())
        .map(|(k, p)| {
            // the pull in the middle of the piece
            let at = &s.beams[p.beam][k % PIECES..];
            let pull = 0.5 * (at[0].inside[0] + at[1].inside[0]);
            let mut own = fine.drawn(p, -pull);
            for (r, by, _) in Fine::pinned(p, &mut fine.stiff(p), &mut [0.0; 12])
                .into_iter()
                .rev()
            {
                own = follows(&own, r, &by);
            }
            fine.turned(p, &own)
        })
        .collect();
    if g.iter().flatten().flatten().all(|v| *v == 0.0) {
        return Ok(Vec::new());
    }
    let found = fine.largest(&low, &g, count)?;
    let size = found.iter().fold(0.0f64, |a, m| a.max(m.0.abs()));
    let found = found
        .into_iter()
        .filter(|(m, _)| *m > 1e-9 * size && *m > 0.0);
    Ok(found.map(|(m, x)| fine.mode(1.0 / m, &x)).collect())
}

/// The lowest frequencies of a frame (its members' mass; loads play no part).
pub fn frame_modes(f: &Frame, count: usize) -> Result<Vec<FrameMode>, String> {
    if f.density <= 0.0 {
        return Err("the material needs a density".into());
    }
    let fine = Fine::new(f)?;
    let low = fine.whole(|p| fine.own(p)).factor();
    let low = low.ok_or("the frame can move: hold it at more places or brace it")?;
    let g: Vec<K12> = (fine.pieces.iter())
        .map(|p| {
            let mut own = fine.mass(p);
            for (r, by, _) in Fine::pinned(p, &mut fine.stiff(p), &mut [0.0; 12])
                .into_iter()
                .rev()
            {
                own = follows(&own, r, &by);
            }
            fine.turned(p, &own)
        })
        .collect();
    let found = fine.largest(&low, &g, count)?;
    let found = found.into_iter().filter(|(m, _)| *m > 0.0);
    Ok(found
        .map(|(m, x)| fine.mode(m.recip().sqrt() / std::f64::consts::TAU, &x))
        .collect())
}

/// A piece's matrix when its movement `r` follows the others by `by`.
fn follows(k: &K12, r: usize, by: &[f64; 12]) -> K12 {
    let way = |i: usize, j: usize| match i == r {
        true if j == r => 0.0,
        true => by[j],
        false => f64::from(i == j),
    };
    let half: K12 = std::array::from_fn(|a| {
        std::array::from_fn(|j| (0..12).map(|i| k[a][i] * way(i, j)).sum())
    });
    std::array::from_fn(|i| std::array::from_fn(|j| (0..12).map(|a| way(a, i) * half[a][j]).sum()))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    const E: f64 = 210_000.0;
    const Z: Vec3 = Vec3::new(0.0, 0.0, 1.0);
    const ALL: [bool; 6] = [true; 6];
    /// Held in place, free to turn.
    const PIN: [bool; 6] = [true, true, true, false, false, false];

    fn close(got: f64, want: f64, by: f64) {
        assert!((got - want).abs() <= by * want.abs(), "{got} for {want}");
    }

    /// A solid bar `w` across and `h` up.
    fn bar(w: f64, h: f64) -> Section {
        let (x, y) = (w / 2.0, h / 2.0);
        let o = vec![[-x, -y], [x, -y], [x, y], [-x, y]];
        let (long, thin) = (w.max(h), w.min(h));
        let twist = long * thin.powi(3) / 3.0 * (1.0 - 0.63 * thin / long);
        Section::of(&[o], [twist, thin / twist], [w * h / 1.2; 2]).unwrap()
    }

    fn frame(nodes: &[[f64; 3]], beams: &[[usize; 2]], s: Section) -> Frame {
        Frame {
            nodes: nodes.iter().map(|p| Vec3::new(p[0], p[1], p[2])).collect(),
            beams: beams
                .iter()
                .map(|e| Beam {
                    ends: *e,
                    section: 0,
                    up: Z,
                    pins: [false; 2],
                })
                .collect(),
            sections: vec![s],
            young: E,
            poisson: 0.3,
            density: 7.85e-9,
            ..Frame::default()
        }
    }

    #[test]
    fn a_section_has_its_main_axes() {
        let s = bar(20.0, 60.0);
        close(s.bend[0], 20.0 * 60f64.powi(3) / 12.0, 1e-12);
        close(s.bend[1], 60.0 * 20f64.powi(3) / 12.0, 1e-12);
        assert_eq!((s.lean, s.area), (0.0, 1200.0));
        // an equal angle 50 × 50 × 5: its main axes at 45 degrees
        let o = vec![
            [0.0, 0.0],
            [50.0, 0.0],
            [50.0, 5.0],
            [5.0, 5.0],
            [5.0, 50.0],
            [0.0, 50.0],
        ];
        let a = Section::of(&[o], [1.0; 2], [0.0; 2]).unwrap();
        close(a.area, 475.0, 1e-12);
        close(a.centre[0], (250.0 * 25.0 + 225.0 * 2.5) / 475.0, 1e-12);
        close(a.lean.abs(), PI / 4.0, 1e-9);
        // about 11 cm⁴ by the legs; the two main ones add up to twice that
        let by_legs = 50.0 * 125.0 / 12.0
            + 250.0 * (a.centre[1] - 2.5f64).powi(2)
            + 5.0 * 45f64.powi(3) / 12.0
            + 225.0 * (27.5 - a.centre[1]).powi(2);
        close(a.bend[0] + a.bend[1], 2.0 * by_legs, 1e-12);
        assert!(a.bend[0].max(a.bend[1]) > 3.0 * a.bend[0].min(a.bend[1]));
    }

    #[test]
    fn a_cantilever_bends_twists_and_stretches() {
        let mut f = frame(&[[0.0; 3], [1000.0, 0.0, 0.0]], &[[0, 1]], bar(20.0, 60.0));
        f.held = vec![(0, ALL)];
        f.loads = vec![(
            1,
            Vec3::new(5000.0, 100.0, -1000.0),
            Vec3::new(20_000.0, 0.0, 0.0),
        )];
        let s = solve_frame(&f).unwrap();
        let end = s.beams[0].last().unwrap();
        let (g, a) = (E / 2.6, 1000.0);
        let i = f.sections[0].bend;
        close(
            end.moved.z,
            -1000.0 * 1e9 / (3.0 * E * i[0]) - 1000.0 * 1000.0 / (g * a),
            1e-9,
        );
        close(
            end.moved.y,
            100.0 * 1e9 / (3.0 * E * i[1]) + 100.0 * 1000.0 / (g * a),
            1e-9,
        );
        close(end.moved.x, 5000.0 * 1000.0 / (E * 1200.0), 1e-9);
        let root = s.beams[0][0];
        close(root.inside[0], 5000.0, 1e-9);
        close(root.inside[3], 20_000.0, 1e-9);
        close(root.inside[4].abs(), 1e6, 1e-9);
        close(root.inside[5].abs(), 1e5, 1e-9);
        // at the corner where all three pull
        let pull: f64 = 5000.0 / 1200.0 + 1e6 * 30.0 / i[0] + 1e5 * 10.0 / i[1];
        let slip = 1000f64.hypot(100.0) / 1000.0 + 20_000.0 * f.sections[0].twist[1];
        close(root.stress, (pull * pull + 3.0 * slip * slip).sqrt(), 1e-9);
        let (_, force, moment) = s.reactions[0];
        assert!((force + f.loads[0].1).length() < 1e-6, "{force:?}");
        close(moment.y, -1e6, 1e-9);
        close(moment.x, -20_000.0, 1e-9);
        // nothing holds it: said so
        f.held = vec![(0, PIN)];
        assert!(solve_frame(&f).unwrap_err().contains("can move"));
    }

    #[test]
    fn a_beam_on_two_supports_sags_by_its_load() {
        let mut f = frame(&[[0.0; 3], [2000.0, 0.0, 0.0]], &[[0, 1]], bar(30.0, 50.0));
        f.sections[0].shear = [0.0; 2];
        f.held = vec![
            (0, [true, true, true, true, false, false]),
            (1, [false, true, true, false, false, false]),
        ];
        f.spread = vec![(0, Vec3::new(0.0, 0.0, -2.0))];
        f.gravity = Vec3::new(0.0, 0.0, -9810.0);
        let q = 2.0 + 7.85e-9 * 1500.0 * 9810.0;
        let s = solve_frame(&f).unwrap();
        let mid = s.beams[0][PIECES / 2];
        close(
            mid.moved.z,
            -5.0 * q * 2000f64.powi(4) / (384.0 * E * f.sections[0].bend[0]),
            1e-9,
        );
        close(mid.inside[4].abs(), q * 4e6 / 8.0, 1e-9);
        close(s.reactions[0].1.z, q * 1000.0, 1e-9);
        close(s.applied.z, -q * 2000.0, 1e-9);
        // built in at both ends but pinned there, it is the same beam
        f.held = vec![(0, ALL), (1, ALL)];
        f.beams[0].pins = [true, true];
        let p = solve_frame(&f).unwrap();
        close(p.beams[0][PIECES / 2].moved.z, mid.moved.z, 1e-9);
        assert!(p.beams[0][0].inside[4].abs() < 1e-3 && p.beams[0][PIECES].inside[4].abs() < 1e-3);
        // and built in, a fifth of it
        f.beams[0].pins = [false; 2];
        let b = solve_frame(&f).unwrap();
        close(b.beams[0][PIECES / 2].moved.z, mid.moved.z / 5.0, 1e-9);
        close(b.beams[0][0].inside[4].abs(), q * 4e6 / 12.0, 1e-9);
    }

    #[test]
    fn a_portal_shares_a_push_at_its_corner() {
        // two posts built in, a rail as stiff on them, a push at one corner: the rail's moments
        // are 3 k / (6 k + 1) of half the push times the height (k = I rail h / I post l = 0.6)
        let s = bar(40.0, 40.0);
        let n = [
            [0.0; 3],
            [0.0, 0.0, 3000.0],
            [5000.0, 0.0, 3000.0],
            [5000.0, 0.0, 0.0],
        ];
        let mut f = frame(&n, &[[0, 1], [1, 2], [2, 3]], s);
        f.sections[0].shear = [0.0; 2];
        f.sections[0].area = 1e7;
        f.beams
            .iter_mut()
            .for_each(|b| b.up = Vec3::new(0.0, 1.0, 0.0));
        f.held = vec![(0, ALL), (3, ALL)];
        f.loads = vec![(1, Vec3::new(1000.0, 0.0, 0.0), Vec3::ZERO)];
        let out = solve_frame(&f).unwrap();
        let k = 0.6;
        let top = 1000.0 * 3000.0 / 2.0 * 3.0 * k / (6.0 * k + 1.0);
        let foot = 1000.0 * 3000.0 / 2.0 - top;
        let bend = |s: &Station| s.inside[4].hypot(s.inside[5]);
        close(bend(&out.beams[1][0]), top, 1e-4);
        close(bend(&out.beams[0][0]), foot, 1e-4);
        let sum = out.reactions.iter().fold(Vec3::ZERO, |a, r| a + r.1);
        assert!((sum + Vec3::new(1000.0, 0.0, 0.0)).length() < 1e-3);
    }

    #[test]
    fn a_pulled_angle_bends_as_its_pull_is_off_its_centroid() {
        // the member is drawn on its heel, so a pull along that line bends it
        let o = vec![
            [0.0, 0.0],
            [50.0, 0.0],
            [50.0, 5.0],
            [5.0, 5.0],
            [5.0, 50.0],
            [0.0, 50.0],
        ];
        let a = Section::of(&[o], [4000.0, 1.0], [0.0; 2]).unwrap();
        let mut f = frame(&[[0.0; 3], [500.0, 0.0, 0.0]], &[[0, 1]], a);
        f.held = vec![(0, ALL)];
        f.loads = vec![(1, Vec3::new(1000.0, 0.0, 0.0), Vec3::ZERO)];
        let s = solve_frame(&f).unwrap();
        let (c, mid) = (f.sections[0].centre, s.beams[0][3]);
        let off = c[0].hypot(c[1]);
        close(mid.inside[4].hypot(mid.inside[5]), 1000.0 * off, 1e-9);
        // about the axis that is weakest to it: M L² / 2 E I at the end
        let i = f.sections[0].bend[0].min(f.sections[0].bend[1]);
        let end = s.beams[0][PIECES].moved;
        close(
            end.y.hypot(end.z),
            1000.0 * off * 250_000.0 / (2.0 * E * i),
            1e-3,
        );
    }

    #[test]
    fn a_pinned_truss_only_pulls_and_pushes() {
        // a post held by a stay at 45 degrees, pushed sideways at its top
        let n = [[0.0; 3], [1000.0, 0.0, 0.0], [0.0, 0.0, 1000.0]];
        let mut f = frame(&n, &[[0, 2], [1, 2]], bar(20.0, 20.0));
        f.beams.iter_mut().for_each(|b| b.pins = [true; 2]);
        f.held = vec![
            (0, ALL),
            (1, ALL),
            (2, [false, true, false, false, false, false]),
        ];
        f.loads = vec![(2, Vec3::new(500.0, 0.0, 0.0), Vec3::ZERO)];
        let s = solve_frame(&f).unwrap();
        close(s.beams[1][4].inside[0], -500.0 * 2f64.sqrt(), 1e-9);
        close(s.beams[0][4].inside[0], 500.0, 1e-9);
        assert!(s
            .beams
            .iter()
            .flatten()
            .all(|s| s.inside[4].abs() + s.inside[5].abs() < 1e-3));
        close(s.max_stress, 500.0 * 2f64.sqrt() / 400.0, 1e-6);
    }

    #[test]
    fn columns_buckle_at_eulers_loads() {
        let s = bar(20.0, 30.0);
        let i = s.bend[1];
        let mut f = frame(&[[0.0; 3], [0.0, 0.0, 1000.0]], &[[0, 1]], s);
        f.sections[0].shear = [0.0; 2];
        f.beams[0].up = Vec3::new(1.0, 0.0, 0.0);
        f.loads = vec![(1, Vec3::new(0.0, 0.0, -1000.0), Vec3::ZERO)];
        let euler = PI * PI * E * i / 1e6 / 1000.0;
        let top = [true, true, false, false, false, true];
        let guided = [true, true, false, true, true, true];
        for (held, by) in [
            (vec![(0, ALL)], 0.25),
            (vec![(0, PIN), (1, top)], 1.0),
            (vec![(0, ALL), (1, top)], 2.0457),
            (vec![(0, ALL), (1, guided)], 4.0),
        ] {
            f.held = held;
            let m = frame_buckling(&f, 2).unwrap();
            close(m[0].value, by * euler, 1e-3);
        }
        // pulled it does not
        f.loads[0].1.z = 1000.0;
        assert!(frame_buckling(&f, 2).unwrap().is_empty());
        // held in place but pinned to what holds it, it is the second case
        f.loads[0].1.z = -1000.0;
        f.beams[0].pins = [true, true];
        close(frame_buckling(&f, 1).unwrap()[0].value, euler, 1e-3);
    }

    #[test]
    fn a_cantilever_swings_at_its_frequencies() {
        let mut f = frame(&[[0.0; 3], [800.0, 0.0, 0.0]], &[[0, 1]], bar(20.0, 10.0));
        f.held = vec![(0, ALL)];
        let m = frame_modes(&f, 3).unwrap();
        let at =
            |b: f64, i: f64| b * b / (2.0 * PI * 640_000.0) * (E * i / (7.85e-9 * 200.0)).sqrt();
        let i = f.sections[0].bend;
        close(m[0].value, at(1.87510, i[0]), 1e-3);
        close(m[1].value, at(1.87510, i[1]), 2e-3);
        close(m[2].value, at(4.69409, i[0]), 3e-3);
    }
}
