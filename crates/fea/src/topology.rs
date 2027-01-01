//! The stiffest shape of a given weight: a part's body in small cubes, each with a density that
//! the optimisation moves between nothing and full, so that the work the loads do is least
//! (SIMP: stiffness goes with the cube of the density, so half-full cubes do not pay).
//!
//! The densities told apart by the optimisation are blurred over the thinnest wall wanted and
//! then sharpened, more and more as it goes on (density filter and Heaviside projection), which
//! keeps checkerboards and hairs out and ends with cubes that are there or not. The update is by
//! optimality criteria; the sensitivities are exact for the chain of filter and projection.

use crate::hold::Hold;
use crate::precond::Levels;
use crate::solve::{nodal_loads, pcg_until, Bsr, Problem, Until};
use nurbix_nurbs::Vec3;
use rayon::prelude::*;

/// What is wanted of the shape.
pub struct Wish<'a> {
    /// How much of the body's volume may stay.
    pub share: f64,
    /// The thinnest wall or rib.
    pub thinnest: f64,
    /// About how many cubes the body is taken in.
    pub cubes: usize,
    /// Where the body has to stay as it is.
    pub keep: &'a (dyn Fn(Vec3) -> bool + Sync),
    /// The same on both sides of the body's middle, along X, Y, Z.
    pub mirror: [bool; 3],
    /// The same all along X, Y or Z: a shape that can be cut out of a plate.
    pub through: Option<usize>,
}

/// Cubes in a box: their size, how many along X, Y, Z, and the corner they start from.
#[derive(Clone, Debug, Default)]
pub struct Grid {
    pub from: Vec3,
    pub cell: f64,
    pub n: [usize; 3],
}

impl Grid {
    fn cells(&self) -> usize {
        self.n[0] * self.n[1] * self.n[2]
    }

    pub fn at(&self, [i, j, k]: [usize; 3]) -> usize {
        i + self.n[0] * (j + self.n[1] * k)
    }

    fn place(&self, c: usize) -> [usize; 3] {
        let [x, y, _] = self.n;
        [c % x, c / x % y, c / (x * y)]
    }

    pub fn middle(&self, c: usize) -> Vec3 {
        let [i, j, k] = self.place(c).map(|v| (v as f64 + 0.5) * self.cell);
        self.from + Vec3::new(i, j, k)
    }
}

/// What came of it.
#[derive(Clone, Debug, Default)]
pub struct Shape {
    pub grid: Grid,
    /// The density of every cube, 0 where the body is not.
    pub density: Vec<f32>,
    /// What the densities were sharpened from: it passes one half where the shape ends.
    pub field: Vec<f32>,
    /// Which cubes are in the body.
    pub inside: Vec<bool>,
    /// How much of the body stays.
    pub share: f64,
    /// How far the loads move where they act, as many times as with the whole body.
    pub softer: f64,
    /// That, round by round.
    pub course: Vec<f64>,
}

/// How much stiffness an empty cube keeps, which keeps the equations solvable.
const EMPTY: f64 = 1e-6;
/// The power of the density.
const POWER: i32 = 3;
/// How sharp nothing and full are told apart, stretch by stretch: first on a few large cubes,
/// then on the small ones from what those gave.
const LARGE: [f64; 4] = [1.0, 2.0, 4.0, 8.0];
const SMALL: [f64; 3] = [4.0, 8.0, 16.0];
/// Rounds a stretch has at most, and the gain that is not worth another.
const ROUNDS: usize = 16;
const STILL: f64 = 1e-3;

/// The corners of a cube.
const CORNERS: [[usize; 3]; 8] = [
    [0, 0, 0],
    [1, 0, 0],
    [0, 1, 0],
    [1, 1, 0],
    [0, 0, 1],
    [1, 0, 1],
    [0, 1, 1],
    [1, 1, 1],
];

/// The stiffness of a cube of side 1 and Young's modulus 1, in blocks by its corners.
fn cube(nu: f64) -> Vec<[[f64; 3]; 3]> {
    let d = crate::solve::Material {
        young: 1.0,
        poisson: nu,
        density: 0.0,
    }
    .d();
    let mut out = vec![[[0.0; 3]; 3]; 64];
    let g = 0.5 / 3f64.sqrt();
    for q in CORNERS {
        let p = q.map(|v| if v == 1 { 0.5 + g } else { 0.5 - g });
        let dn: Vec<[f64; 3]> = CORNERS
            .iter()
            .map(|c| {
                let f = |k: usize| if c[k] == 1 { p[k] } else { 1.0 - p[k] };
                let s = |k: usize| if c[k] == 1 { 1.0 } else { -1.0 };
                [s(0) * f(1) * f(2), f(0) * s(1) * f(2), f(0) * f(1) * s(2)]
            })
            .collect();
        // strains of a corner's movement along each axis (xx, yy, zz, xy, yz, zx)
        let b = |n: &[f64; 3]| -> [[f64; 3]; 6] {
            [
                [n[0], 0.0, 0.0],
                [0.0, n[1], 0.0],
                [0.0, 0.0, n[2]],
                [n[1], n[0], 0.0],
                [0.0, n[2], n[1]],
                [n[2], 0.0, n[0]],
            ]
        };
        for (i, ni) in dn.iter().enumerate() {
            for (j, nj) in dn.iter().enumerate() {
                let (bi, bj) = (b(ni), b(nj));
                let block = &mut out[8 * i + j];
                for r in 0..3 {
                    for c in 0..3 {
                        for a in 0..6 {
                            let s: f64 = (0..6).map(|e| d[a][e] * bj[e][c]).sum();
                            block[r][c] += 0.125 * bi[a][r] * s;
                        }
                    }
                }
            }
        }
    }
    out
}

/// The body in cubes, and its equations.
struct Cubes {
    grid: Grid,
    inside: Vec<bool>,
    /// The cubes of the body, and for each its corners by their number among the nodes.
    cells: Vec<usize>,
    corners: Vec<[u32; 8]>,
    nodes: Vec<Vec3>,
    /// The eight cubes round every node (by their number in `cells`).
    round: Vec<[u32; 8]>,
    row: Vec<usize>,
    col: Vec<u32>,
    /// Where in its row a node's pair with each corner of each cube round it goes.
    slot: Vec<[[u8; 8]; 8]>,
    one: Vec<[[f64; 3]; 3]>,
}

const NONE: u32 = u32::MAX;

impl Cubes {
    fn new(p: &Problem, about: usize) -> Result<Cubes, String> {
        let mesh = p.mesh;
        let first = *mesh.nodes.first().ok_or("nothing to find")?;
        let (lo, hi) = mesh.nodes.iter().fold((first, first), |(a, b), p| {
            (
                Vec3::new(a.x.min(p.x), a.y.min(p.y), a.z.min(p.z)),
                Vec3::new(b.x.max(p.x), b.y.max(p.y), b.z.max(p.z)),
            )
        });
        let long = [hi.x - lo.x, hi.y - lo.y, hi.z - lo.z];
        // cubes that fill the longest side without a rest
        let whole = mesh.volume().max(1e-300);
        let most = long.iter().copied().fold(0.0, f64::max);
        let wanted = (whole / about.max(1000) as f64).cbrt();
        let cell = most / (most / wanted).round().max(1.0);
        let n = long.map(|l| ((l / cell - 0.05).ceil() as usize).max(1));
        // (the box stands in the middle of the cubes, so that a mirror falls on their sides)
        let spare = |k: usize| 0.5 * (long[k] - n[k] as f64 * cell);
        let from = lo + Vec3::new(spare(0), spare(1), spare(2));
        let grid = Grid { from, cell, n };
        if grid.cells() > 40_000_000 {
            return Err("the body is too thin for its size to be taken in cubes".into());
        }
        // what lies in the body: cubes whose middle is in one of its elements
        let mut inside = vec![false; grid.cells()];
        for e in &mesh.elems {
            let v = [e[0], e[1], e[2], e[3]].map(|i| mesh.nodes[i as usize]);
            let to = |p: Vec3| {
                let d = (p - from) / cell;
                [d.x, d.y, d.z]
            };
            let c = v.map(to);
            let range = |k: usize| {
                let (a, b) = c
                    .iter()
                    .fold((f64::MAX, f64::MIN), |a, v| (a.0.min(v[k]), a.1.max(v[k])));
                let from = (a - 0.5).floor().max(0.0) as usize;
                from..((b + 0.5).ceil().max(0.0) as usize).min(n[k])
            };
            let whole = crate::mesh::tet_volume(v[0], v[1], v[2], v[3]);
            for k in range(2) {
                for j in range(1) {
                    for i in range(0) {
                        let at = grid.at([i, j, k]);
                        if inside[at] {
                            continue;
                        }
                        let p = grid.middle(at);
                        let t = crate::mesh::tet_volume;
                        let parts = [
                            t(p, v[1], v[2], v[3]),
                            t(v[0], p, v[2], v[3]),
                            t(v[0], v[1], p, v[3]),
                            t(v[0], v[1], v[2], p),
                        ];
                        inside[at] = parts.iter().all(|s| s / whole > -1e-4);
                    }
                }
            }
        }
        let cells: Vec<usize> = (0..inside.len()).filter(|c| inside[*c]).collect();
        if cells.len() < 50 {
            return Err("the body is too thin to be taken in cubes: ask for more of them".into());
        }
        // the nodes: the corners of these cubes
        let m = [n[0] + 1, n[1] + 1, n[2] + 1];
        let node = |[i, j, k]: [usize; 3]| i + m[0] * (j + m[1] * k);
        let mut name = vec![NONE; m[0] * m[1] * m[2]];
        let corners_of = |c: usize| {
            let p = grid.place(c);
            CORNERS.map(|o| node([p[0] + o[0], p[1] + o[1], p[2] + o[2]]))
        };
        for c in &cells {
            corners_of(*c).iter().for_each(|n| name[*n] = 0);
        }
        let mut nodes = Vec::new();
        for (at, name) in name.iter_mut().enumerate().filter(|(_, n)| **n == 0) {
            *name = nodes.len() as u32;
            let p = [at % m[0], at / m[0] % m[1], at / (m[0] * m[1])].map(|v| v as f64 * cell);
            nodes.push(from + Vec3::new(p[0], p[1], p[2]));
        }
        let corners: Vec<[u32; 8]> = (cells.iter())
            .map(|c| corners_of(*c).map(|n| name[n]))
            .collect();
        let mut round = vec![[NONE; 8]; nodes.len()];
        for (e, c) in corners.iter().enumerate() {
            c.iter()
                .enumerate()
                .for_each(|(k, n)| round[*n as usize][k] = e as u32);
        }
        let near: Vec<Vec<u32>> = (round.par_iter())
            .map(|r| {
                let own = r.iter().filter(|e| **e != NONE);
                let mut all: Vec<u32> = own.flat_map(|e| corners[*e as usize]).collect();
                all.sort_unstable();
                all.dedup();
                all
            })
            .collect();
        let slot = (round.par_iter().zip(&near))
            .map(|(r, near)| {
                r.map(|e| match e {
                    NONE => [0; 8],
                    e => corners[e as usize]
                        .map(|n| near.binary_search(&n).unwrap_or_default() as u8),
                })
            })
            .collect();
        let mut row = vec![0; nodes.len() + 1];
        near.iter()
            .enumerate()
            .for_each(|(i, a)| row[i + 1] = row[i] + a.len());
        Ok(Cubes {
            one: cube(p.material.poisson),
            grid,
            inside,
            cells,
            corners,
            nodes,
            round,
            row,
            col: near.into_iter().flatten().collect(),
            slot,
        })
    }

    /// The stiffness with every cube as stiff as `of` says.
    fn stiffness(&self, of: &[f64]) -> Bsr {
        let mut val = vec![[[0.0; 3]; 3]; self.col.len()];
        let mut rest: &mut [[[f64; 3]; 3]] = &mut val;
        let mut rows = Vec::with_capacity(self.nodes.len());
        for w in self.row.windows(2) {
            let (a, b) = rest.split_at_mut(w[1] - w[0]);
            rows.push(a);
            rest = b;
        }
        rows.into_par_iter().enumerate().for_each(|(i, row)| {
            for (k, e) in self.round[i]
                .iter()
                .enumerate()
                .filter(|(_, e)| **e != NONE)
            {
                let by = of[*e as usize];
                for (j, at) in self.slot[i][k].iter().enumerate() {
                    let (to, from) = (&mut row[*at as usize], &self.one[8 * k + j]);
                    for r in 0..3 {
                        for c in 0..3 {
                            to[r][c] += by * from[r][c];
                        }
                    }
                }
            }
        });
        Bsr {
            row: self.row.clone(),
            col: self.col.clone(),
            val,
            ranks: Vec::new(),
        }
    }

    /// The work in every cube were it full and of Young's modulus 1 (twice).
    fn work(&self, u: &[Vec3]) -> Vec<f64> {
        (self.corners.par_iter())
            .map(|c| {
                let u = c.map(|n| {
                    let u = u[n as usize];
                    [u.x, u.y, u.z]
                });
                let mut sum = 0.0;
                for i in 0..8 {
                    for j in 0..8 {
                        let b = &self.one[8 * i + j];
                        for r in 0..3 {
                            sum += u[i][r] * (0..3).map(|c| b[r][c] * u[j][c]).sum::<f64>();
                        }
                    }
                }
                sum
            })
            .collect()
    }

    /// The cube of the body nearest to a point, by its number in `cells`.
    fn nearest(&self, number: &[u32], p: Vec3) -> usize {
        let g = &self.grid;
        let d = (p - g.from) / g.cell;
        let at = [d.x, d.y, d.z];
        let home: [i64; 3] =
            std::array::from_fn(|k| (at[k].floor() as i64).clamp(0, g.n[k] as i64 - 1));
        for reach in 0..g.n.iter().copied().max().unwrap_or(1) as i64 {
            let mut best = (f64::MAX, usize::MAX);
            let span = |k: usize| {
                let (a, b) = (home[k] - reach, home[k] + reach);
                a.max(0)..=b.min(g.n[k] as i64 - 1)
            };
            for k in span(2) {
                for j in span(1) {
                    for i in span(0) {
                        let c = g.at([i as usize, j as usize, k as usize]);
                        if number[c] != NONE {
                            let off = (g.middle(c) - p).length();
                            if off < best.0 {
                                best = (off, number[c] as usize);
                            }
                        }
                    }
                }
            }
            if best.1 != usize::MAX {
                return best.1;
            }
        }
        0
    }

    /// The corners of a cube and how much of a force at `p` in (or beside) it each takes.
    fn shares(&self, e: usize, p: Vec3) -> [(u32, f64); 8] {
        let g = &self.grid;
        let from = g.middle(self.cells[e]) - Vec3::new(0.5, 0.5, 0.5) * g.cell;
        let d = (p - from) / g.cell;
        let t = [d.x, d.y, d.z];
        std::array::from_fn(|k| {
            let w = (0..3).map(|a| match CORNERS[k][a] {
                1 => t[a],
                _ => 1.0 - t[a],
            });
            (self.corners[e][k], w.product())
        })
    }
}

/// A blur over cubes of the body within a radius, weighed by how near they are.
struct Blur {
    /// For every cube, its neighbours and their weights (they sum to 1).
    near: Vec<Vec<(u32, f32)>>,
}

impl Blur {
    fn new(c: &Cubes, number: &[u32], radius: f64) -> Blur {
        let r = (radius / c.grid.cell).max(1.5);
        let far = r.ceil() as i64;
        let mut around = Vec::new();
        for k in -far..=far {
            for j in -far..=far {
                for i in -far..=far {
                    let w = r - ((i * i + j * j + k * k) as f64).sqrt();
                    if w > 0.0 {
                        around.push(([i, j, k], w));
                    }
                }
            }
        }
        let near = (c.cells.par_iter())
            .map(|at| {
                let p = c.grid.place(*at).map(|v| v as i64);
                let mut own = Vec::with_capacity(around.len());
                for (o, w) in &around {
                    let q: [i64; 3] = std::array::from_fn(|k| p[k] + o[k]);
                    if (0..3).all(|k| q[k] >= 0 && q[k] < c.grid.n[k] as i64) {
                        let n = number[c.grid.at(q.map(|v| v as usize))];
                        if n != NONE {
                            own.push((n, *w as f32));
                        }
                    }
                }
                let sum: f32 = own.iter().map(|o| o.1).sum();
                own.iter_mut().for_each(|o| o.1 /= sum);
                own
            })
            .collect();
        Blur { near }
    }

    fn of(&self, x: &[f64]) -> Vec<f64> {
        (self.near.par_iter())
            .map(|n| n.iter().map(|(k, w)| x[*k as usize] * f64::from(*w)).sum())
            .collect()
    }

    /// What `dx` of the blurred is of what went in.
    fn back(&self, dx: &[f64]) -> Vec<f64> {
        let mut out = vec![0.0; dx.len()];
        for (n, d) in self.near.iter().zip(dx) {
            n.iter()
                .for_each(|(k, w)| out[*k as usize] += d * f64::from(*w));
        }
        out
    }
}

/// A density pushed to nothing or full, the more the larger `b`, and how fast that goes.
fn sharpen(x: f64, b: f64) -> (f64, f64) {
    let (half, all) = ((0.5 * b).tanh(), 2.0 * (0.5 * b).tanh());
    let t = (b * (x - 0.5)).tanh();
    ((half + t) / all, b * (1.0 - t * t) / all)
}

/// The stiffest shape. `told` hears how far it is (0 to 1) and may stop it.
pub fn stiffest(p: &Problem, wish: &Wish, told: &dyn Fn(f64) -> bool) -> Result<Shape, String> {
    if !(wish.share > 0.01 && wish.share < 0.99) {
        return Err("the share of the body that stays has to be between 1 and 99 %".into());
    }
    let small = Cubes::new(p, wish.cubes)?;
    let thin = match wish.thinnest > 0.0 {
        true => wish.thinnest,
        false => 4.0 * small.grid.cell,
    };
    // where walls are some cubes thick, the shape is first looked for in eight times larger ones
    let first = match thin > 3.99 * small.grid.cell && small.cells.len() > 8000 {
        true => Cubes::new(p, wish.cubes / 8).ok(),
        false => None,
    };
    let share = if first.is_some() { 0.25 } else { 0.0 };
    let mut start: Option<(Grid, Vec<f32>)> = None;
    let mut course = Vec::new();
    if let Some(c) = &first {
        let mut all = Work::new(p, wish, c, thin)?;
        let x = all.rounds(None, &LARGE, &mut course, &|t| told(share * t))?;
        let mut full = vec![-1.0; c.grid.cells()];
        c.cells
            .iter()
            .zip(&x)
            .for_each(|(at, x)| full[*at] = *x as f32);
        start = Some((c.grid.clone(), full));
    }
    let mut all = Work::new(p, wish, &small, thin)?;
    let go = |t: f64| told(share + (1.0 - share) * t);
    let x = match &start {
        Some((g, full)) => {
            let from = small.cells.iter().map(|at| {
                let d = (small.grid.middle(*at) - g.from) / g.cell;
                let d = [d.x, d.y, d.z];
                let q = std::array::from_fn(|k| (d[k].max(0.0) as usize).min(g.n[k] - 1));
                match full[g.at(q)] {
                    v if v < 0.0 => wish.share,
                    v => f64::from(v),
                }
            });
            all.rounds(Some(from.collect()), &SMALL, &mut course, &go)?
        }
        None => {
            let both: Vec<f64> = LARGE.iter().chain(&SMALL[2..]).copied().collect();
            all.rounds(None, &both, &mut course, &go)?
        }
    };
    let mut full: Vec<f64> = (all.physical(&x, SMALL[2]).iter()).map(|d| d[0]).collect();
    let mut soft = all.blur.of(&x);
    (soft.iter_mut().zip(&all.keep)).for_each(|(v, k)| *v = if *k { v.max(0.6) } else { *v });
    for k in all.adrift(&soft) {
        (full[k], soft[k]) = (0.0, 0.0);
    }
    let u = all.answer(&full, 1e-5)?;
    let on_grid = |v: &[f64]| -> Vec<f32> {
        let mut out = vec![0.0; small.grid.cells()];
        (small.cells.iter().zip(v)).for_each(|(at, d)| out[*at] = *d as f32);
        out
    };
    let (density, field) = (on_grid(&full), on_grid(&soft));
    Ok(Shape {
        softer: all.moved(&u) / all.whole,
        share: full.iter().sum::<f64>() / full.len() as f64,
        grid: small.grid.clone(),
        inside: small.inside.clone(),
        density,
        field,
        course,
    })
}

/// What the rounds work with, on one size of cubes.
struct Work<'a> {
    c: &'a Cubes,
    hold: Hold,
    held: Vec<bool>,
    force: Vec<Vec3>,
    keep: Vec<bool>,
    /// The first of the cubes that go by one density with it.
    group: Vec<u32>,
    blur: Blur,
    /// Young's modulus times a cube's side.
    young: f64,
    share: f64,
    /// The share of the body that stays whatever comes.
    must: f64,
    /// How far the loads move with the whole body.
    whole: f64,
    /// The last answer, and what made the solver quick with the steps it took at first.
    last: Option<Vec<Vec3>>,
    made: Option<(Levels, usize)>,
}

impl<'a> Work<'a> {
    fn new(p: &Problem, wish: &Wish, c: &'a Cubes, thin: f64) -> Result<Work<'a>, String> {
        let n = c.cells.len();
        let mut number = vec![NONE; c.grid.cells()];
        c.cells
            .iter()
            .enumerate()
            .for_each(|(k, at)| number[*at] = k as u32);
        // what acts, from the nodes of the mesh to the corners of the cubes they lie in
        let mut force = vec![Vec3::ZERO; c.nodes.len()];
        for (q, f) in p.mesh.nodes.iter().zip(nodal_loads(p.mesh, &p.loads)) {
            if f.length() > 0.0 {
                for (i, w) in c.shares(c.nearest(&number, *q), *q) {
                    force[i as usize] += f * w;
                }
            }
        }
        if force.iter().all(|f| f.length() == 0.0) {
            return Err("no load acts on the part".into());
        }
        // what holds: the corners of the cubes at the nodes held that lie nearest to them
        let (mut fixed, mut slides) = (Vec::new(), Vec::new());
        let at = |q: Vec3| -> Vec<u32> {
            let near = |i: &u32| {
                let d = c.nodes[*i as usize] - q;
                d.x.abs().max(d.y.abs()).max(d.z.abs()) < 0.75 * c.grid.cell
            };
            let all = c.corners[c.nearest(&number, q)];
            all.into_iter().filter(near).collect()
        };
        for i in &p.fixed {
            fixed.extend(at(p.mesh.nodes[*i as usize]));
        }
        for (i, way) in &p.slides {
            slides.extend(at(p.mesh.nodes[*i as usize]).into_iter().map(|k| (k, *way)));
        }
        fixed.sort_unstable();
        fixed.dedup();
        let hold = Hold::new(c.nodes.len(), &fixed, &slides);
        if !hold.loose(&c.nodes).is_empty() {
            return Err("the part can still move as a whole: hold it in more directions".into());
        }
        hold.mask(&mut force);
        let keep: Vec<bool> = (c.cells.par_iter())
            .map(|at| (wish.keep)(c.grid.middle(*at)))
            .collect();
        let must = keep.iter().filter(|k| **k).count() as f64 / n as f64;
        if must >= 0.95 * wish.share {
            return Err(format!(
                "what has to stay by itself is {:.0} % of the body: let more stay, or keep less round the faces",
                100.0 * must
            ));
        }
        let mut group: Vec<u32> = (0..n as u32).collect();
        if wish.mirror != [false; 3] || wish.through.is_some() {
            let mut first = std::collections::HashMap::new();
            for (k, at) in c.cells.iter().enumerate() {
                let mut q = c.grid.place(*at);
                for a in 0..3 {
                    if wish.mirror[a] {
                        q[a] = q[a].min(c.grid.n[a] - 1 - q[a]);
                    }
                    if wish.through == Some(a) {
                        q[a] = 0;
                    }
                }
                group[k] = *first.entry(q).or_insert(k as u32);
            }
        }
        let mut out = Work {
            c,
            held: hold.fixed(),
            hold,
            force,
            keep,
            group,
            blur: Blur::new(c, &number, 0.5 * thin),
            young: p.material.young * c.grid.cell,
            share: wish.share,
            must,
            whole: 1.0,
            last: None,
            made: None,
        };
        let u = out.answer(&vec![1.0; n], 1e-5)?;
        out.whole = out.moved(&u);
        Ok(out)
    }

    /// The densities after the blur and the sharpening, and how fast they go with the blurred.
    fn physical(&self, x: &[f64], b: f64) -> Vec<[f64; 2]> {
        (self.blur.of(x).into_par_iter().zip(&self.keep))
            .map(|(v, k)| match k {
                true => [1.0, 0.0],
                false => {
                    let (v, d) = sharpen(v, b);
                    [v, d]
                }
            })
            .collect()
    }

    /// The cubes of pieces that hang on to nothing that is held, loaded or kept.
    fn adrift(&self, soft: &[f64]) -> Vec<usize> {
        let c = self.c;
        let mut number = vec![NONE; c.grid.cells()];
        c.cells
            .iter()
            .enumerate()
            .for_each(|(k, at)| number[*at] = k as u32);
        let there = |k: usize| soft[k] > 0.5;
        let firm = |k: usize| {
            let on = |n: &u32| self.held[*n as usize] || self.force[*n as usize].length() > 0.0;
            self.keep[k] || c.corners[k].iter().any(on)
        };
        let mut seen: Vec<bool> = (0..soft.len()).map(|k| there(k) && firm(k)).collect();
        let mut next: Vec<usize> = (0..soft.len()).filter(|k| seen[*k]).collect();
        while let Some(k) = next.pop() {
            let p = c.grid.place(c.cells[k]);
            for a in 0..3 {
                for by in [-1i64, 1] {
                    let mut q = p;
                    q[a] = (p[a] as i64 + by).max(0) as usize;
                    if q == p || q[a] >= c.grid.n[a] {
                        continue;
                    }
                    let n = number[c.grid.at(q)];
                    if n != NONE && there(n as usize) && !seen[n as usize] {
                        seen[n as usize] = true;
                        next.push(n as usize);
                    }
                }
            }
        }
        (0..soft.len()).filter(|k| there(*k) && !seen[*k]).collect()
    }

    /// The mean over each group.
    fn together(&self, v: Vec<f64>) -> Vec<f64> {
        let mut sum = vec![(0.0, 0.0); v.len()];
        for (g, v) in self.group.iter().zip(&v) {
            let s = &mut sum[*g as usize];
            *s = (s.0 + v, s.1 + 1.0);
        }
        let of = |g: &u32| sum[*g as usize].0 / sum[*g as usize].1;
        self.group.iter().map(of).collect()
    }

    fn moved(&self, u: &[Vec3]) -> f64 {
        u.iter().zip(&self.force).map(|(u, f)| u.dot(*f)).sum()
    }

    /// How the cubes move with these densities.
    fn answer(&mut self, full: &[f64], tol: f64) -> Result<Vec<Vec3>, String> {
        let stiff = |d: &f64| self.young * (EMPTY + (1.0 - EMPTY) * d.powi(POWER));
        let of: Vec<f64> = full.iter().map(stiff).collect();
        let mut k = self.c.stiffness(&of);
        self.hold.fit(&mut k);
        let nodes = &self.c.nodes;
        // (made for a shape before, the quick solver soon is not any more: then it is made anew,
        // which costs about as much as ten steps)
        if let Some((quick, _)) = &mut self.made {
            quick.renew(&k, &self.hold.free);
        }
        for most in [None, Some(30_000)] {
            let fresh = most.is_some() || self.made.is_none();
            if fresh {
                self.made = Levels::new(&k, None, nodes, &self.hold.free).map(|l| (l, 0));
            }
            let first = self.made.as_ref().map_or(0, |m| m.1);
            let most = if fresh { 30_000 } else { first + 10 };
            let quick = self.made.as_ref().map(|m| &m.0);
            let from = self.last.as_deref();
            let until = Until {
                tol,
                less: 0.0,
                most,
            };
            let (mut x, steps, res) =
                pcg_until(&k, &self.force, &self.held, nodes, until, from, quick)?;
            self.hold.mask(&mut x);
            self.last = Some(x.clone());
            if fresh {
                self.made.iter_mut().for_each(|m| m.1 = steps);
            }
            if res <= tol {
                return Ok(x);
            }
        }
        Err("the solver did not find an answer".into())
    }

    /// The rounds from `start`, through the stretches of sharpness `sharp`.
    fn rounds(
        &mut self,
        start: Option<Vec<f64>>,
        sharp: &[f64],
        course: &mut Vec<f64>,
        told: &dyn Fn(f64) -> bool,
    ) -> Result<Vec<f64>, String> {
        let n = self.keep.len();
        let free = (self.share - self.must) / (1.0 - self.must);
        let mut x: Vec<f64> = start.unwrap_or_else(|| vec![free; n]);
        (x.iter_mut().zip(&self.keep)).for_each(|(x, k)| *x = if *k { 1.0 } else { *x });
        let wanted = self.share * n as f64;
        let all = (ROUNDS * sharp.len()) as f64;
        for (s, b) in sharp.iter().copied().enumerate() {
            let mut before: Vec<f64> = Vec::new();
            for round in 0..ROUNDS {
                if !told((s * ROUNDS + round) as f64 / all) {
                    return Err("stopped".into());
                }
                let now = self.physical(&x, b);
                let full: Vec<f64> = now.iter().map(|d| d[0]).collect();
                let u = self.answer(&full, 1e-3)?;
                let is = self.moved(&u) / self.whole;
                course.push(is);
                before.push(is);
                if let [.., a, _, _, c] = before[..] {
                    if round > 4 && (a - c).abs() < STILL * c {
                        break;
                    }
                }
                let by = f64::from(POWER) * (1.0 - EMPTY) * self.young;
                let less: Vec<f64> = (now.iter().zip(self.c.work(&u)))
                    .map(|(d, w)| by * d[0].powi(POWER - 1) * w * d[1])
                    .collect();
                let less = self.together(self.blur.back(&less));
                let more: Vec<f64> = now.iter().map(|d| d[1]).collect();
                let more = self.together(self.blur.back(&more));
                x = self.better(&x, b, &less, &more, wanted);
            }
        }
        Ok(x)
    }

    /// The next densities by what each gains (`less`) and costs (`more`), as many as wanted.
    fn better(&self, x: &[f64], b: f64, less: &[f64], more: &[f64], wanted: f64) -> Vec<f64> {
        let step = if b > 4.0 { 0.1 } else { 0.2 };
        let next = |l: f64| -> Vec<f64> {
            (x.par_iter().enumerate())
                .map(|(k, v)| {
                    if self.keep[k] {
                        return 1.0;
                    }
                    let by = (less[k] / (l * more[k]).max(1e-300)).max(0.0).sqrt();
                    (v * by).clamp((v - step).max(0.001), (v + step).min(1.0))
                })
                .collect()
        };
        let top = (less.iter().zip(more))
            .map(|(a, b)| a / b.max(1e-12))
            .fold(1e-300, f64::max);
        // the price at which as much stays as wanted, between two too low and too high
        let (mut lo, mut hi) = (1e-12 * top, 1e3 * top);
        for _ in 0..60 {
            let mid = (lo * hi).sqrt();
            let sum: f64 = self.physical(&next(mid), b).iter().map(|d| d[0]).sum();
            if sum > wanted {
                lo = mid;
            } else {
                hi = mid;
            }
            if hi / lo < 1.0 + 1e-5 {
                break;
            }
        }
        next((lo * hi).sqrt())
    }
}
