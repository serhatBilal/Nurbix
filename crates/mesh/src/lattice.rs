//! Lattices: a body whose inside is a cell repeated over and over, of thin walls that divide
//! space in two (gyroid and its like), of a honeycomb's, or of struts, with a skin round it or
//! without.

use crate::csg::BoolOp;
use crate::iso::Field;
use crate::tree::Tree;
use crate::weld::{QuickMap, Welder};
use crate::TriMesh;
use nurbix_nurbs::Vec3;
use rayon::prelude::*;
use std::f64::consts::TAU;

/// What is repeated.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum Cell {
    #[default]
    Gyroid,
    Diamond,
    Primitive,
    Lidinoid,
    /// Six-sided tubes along Z.
    Honeycomb,
    /// Struts along the edges of cubes.
    Cubic,
    /// From the corners of cubes to their middles.
    Centred,
    /// Tetrahedra and octahedra: the stiffest of its weight.
    Octet,
    /// As the atoms of diamond are bound.
    Tetrahedral,
    /// The edges of octahedra with their corners cut off, as in foam.
    Foam,
}

impl Cell {
    pub const ALL: [Cell; 10] = [
        Cell::Gyroid,
        Cell::Diamond,
        Cell::Primitive,
        Cell::Lidinoid,
        Cell::Honeycomb,
        Cell::Cubic,
        Cell::Centred,
        Cell::Octet,
        Cell::Tetrahedral,
        Cell::Foam,
    ];

    /// What files and tools call it.
    pub fn name(self) -> &'static str {
        match self {
            Cell::Gyroid => "gyroid",
            Cell::Diamond => "diamond",
            Cell::Primitive => "schwarz_p",
            Cell::Lidinoid => "lidinoid",
            Cell::Honeycomb => "honeycomb",
            Cell::Cubic => "cubic",
            Cell::Centred => "centred",
            Cell::Octet => "octet",
            Cell::Tetrahedral => "tetrahedral",
            Cell::Foam => "foam",
        }
    }

    /// The cell of that name.
    pub fn named(name: &str) -> Result<Cell, String> {
        let found = Cell::ALL.iter().find(|c| c.name() == name);
        found.copied().ok_or_else(|| {
            let all = Cell::ALL.map(Cell::name).join(", ");
            format!("there is no cell '{name}': {all}")
        })
    }

    /// Whether it is made of walls, not of struts.
    pub fn walls(self) -> bool {
        use Cell::*;
        matches!(self, Gyroid | Diamond | Primitive | Lidinoid | Honeycomb)
    }

    /// The nodes of a cell of size 1, and how far the two ends of a strut are apart.
    fn nodes(self) -> (Vec<[f64; 3]>, f64) {
        let faces = [[0.0, 0.5, 0.5], [0.5, 0.0, 0.5], [0.5, 0.5, 0.0]];
        let corner = [0.0; 3];
        match self {
            Cell::Centred => (vec![corner, [0.5; 3]], 0.75f64.sqrt()),
            Cell::Octet => {
                let all = std::iter::once(corner).chain(faces);
                (all.collect(), 0.5f64.sqrt())
            }
            Cell::Tetrahedral => {
                let all: Vec<[f64; 3]> = std::iter::once(corner).chain(faces).collect();
                let more = all.iter().map(|p| p.map(|v| v + 0.25));
                (all.iter().copied().chain(more).collect(), 0.1875f64.sqrt())
            }
            Cell::Foam => {
                let mut all = Vec::new();
                for k in 0..3 {
                    for (a, b) in [(0.25, 0.5), (0.75, 0.5), (0.5, 0.25), (0.5, 0.75)] {
                        let mut p = [0.0; 3];
                        (p[(k + 1) % 3], p[(k + 2) % 3]) = (a, b);
                        all.push(p);
                    }
                }
                (all, 0.125f64.sqrt())
            }
            _ => (vec![corner], 1.0),
        }
    }
}

/// A value and its slopes along X, Y and Z.
#[derive(Clone, Copy)]
struct Slope(f64, [f64; 3]);

impl Slope {
    fn with(self, o: Slope, a: f64, b: f64, v: f64) -> Slope {
        Slope(v, std::array::from_fn(|k| a * self.1[k] + b * o.1[k]))
    }
    fn plus(self, o: Slope) -> Slope {
        self.with(o, 1.0, 1.0, self.0 + o.0)
    }
    fn times(self, o: Slope) -> Slope {
        self.with(o, o.0, self.0, self.0 * o.0)
    }
    fn by(self, k: f64) -> Slope {
        Slope(k * self.0, self.1.map(|d| k * d))
    }
}

/// A lattice as it fills space.
#[derive(Clone, Debug)]
pub struct Lattice {
    pub cell: Cell,
    /// The cell along X, Y and Z; a honeycomb's tubes are the first one wide.
    pub size: [f64; 3],
    /// Its walls' or struts' thickness, and what that becomes by the other end of a way.
    pub thick: f64,
    pub grows: Option<(f64, Vec3, Vec3)>,
    /// How softly struts run into one another.
    pub round: f64,
    /// Where a cell begins, and the directions of its axes.
    pub origin: Vec3,
    pub axes: [Vec3; 3],
}

/// Where the places begin that a box is looked at in, `step` apart, and how many there are.
fn places(lo: Vec3, hi: Vec3, step: f64) -> (Vec3, [usize; 3]) {
    let room = 2.5 * step;
    let n = [hi.x - lo.x, hi.y - lo.y, hi.z - lo.z]
        .map(|l| ((l + 2.0 * room) / step).ceil() as usize + 1);
    (lo - Vec3::new(room, room, room), n)
}

impl Lattice {
    /// The thinnest there is, the skin with it.
    fn thinnest(&self, skin: f64) -> f64 {
        let least = self.grows.map_or(self.thick, |g| self.thick.min(g.0));
        if skin > 0.0 {
            least.min(skin)
        } else {
            least
        }
    }

    /// How far apart the places are that a body of this size is looked at in when it is filled
    /// with this under a skin, or why it cannot be.
    pub fn step(&self, size: Vec3, skin: f64) -> Result<f64, String> {
        let cell = self.size.iter().copied().fold(f64::MAX, f64::min);
        let thin = self.thinnest(skin);
        if !(thin > 0.0 && cell.is_finite() && cell > 0.0) {
            return Err("a lattice needs a cell and a thickness".into());
        }
        let most = self.grows.map_or(self.thick, |g| self.thick.max(g.0));
        if most >= 0.9 * cell {
            return Err("the walls are as thick as the cell: there is nothing between them".into());
        }
        // (round struts take more places across than flat walls)
        let share = if self.cell.walls() { 0.4 } else { 0.28 };
        let step = (share * thin).min(cell / 14.0);
        let (_, n) = places(Vec3::ZERO, size, step);
        let all = n.iter().map(|n| *n as f64).product::<f64>();
        if all > MOST {
            let by = (all / MOST).cbrt();
            return Err(format!(
                "the lattice is too fine for the body: make its walls and cells {:.1} times as large",
                (10.0 * by).ceil() / 10.0
            ));
        }
        Ok(step)
    }
}

/// A [`Lattice`] made ready.
pub struct Filling {
    of: Lattice,
    /// The struts that reach into a cell, by their ends.
    struts: Vec<[Vec3; 2]>,
}

fn v3(a: [f64; 3]) -> Vec3 {
    Vec3::new(a[0], a[1], a[2])
}

impl Filling {
    pub fn new(of: &Lattice) -> Filling {
        let mut struts = Vec::new();
        if !of.cell.walls() {
            let most = of.grows.map_or(of.thick, |g| of.thick.max(g.0));
            let far = 0.5 * most + 4.0 * of.round;
            let (nodes, long) = of.cell.nodes();
            let mut all = Vec::new();
            for i in -2..3 {
                for j in -2..3 {
                    for k in -2..3 {
                        let by = [i, j, k].map(f64::from);
                        let moved =
                            |n: &[f64; 3]| std::array::from_fn::<f64, 3, _>(|a| n[a] + by[a]);
                        all.extend(nodes.iter().map(moved));
                    }
                }
            }
            let size = v3(of.size);
            let scaled = |p: [f64; 3]| Vec3::new(p[0] * size.x, p[1] * size.y, p[2] * size.z);
            for (k, a) in all.iter().enumerate() {
                for b in &all[k + 1..] {
                    if ((v3(*a) - v3(*b)).length() - long).abs() > 1e-9 {
                        continue;
                    }
                    let ends = [scaled(*a), scaled(*b)];
                    // (how near it comes to the cell)
                    let near = (0..=64).map(|t| {
                        let p = ends[0] + (ends[1] - ends[0]) * (f64::from(t) / 64.0);
                        let off = |v: f64, l: f64| (-v).max(v - l).max(0.0);
                        let d = Vec3::new(off(p.x, size.x), off(p.y, size.y), off(p.z, size.z));
                        d.length()
                    });
                    let slack = (ends[1] - ends[0]).length() / 64.0;
                    if near.fold(f64::MAX, f64::min) <= far + slack {
                        struts.push(ends);
                    }
                }
            }
        }
        Filling {
            of: of.clone(),
            struts,
        }
    }

    /// In the lattice's own directions, from where a cell begins.
    fn own(&self, p: Vec3) -> [f64; 3] {
        let d = p - self.of.origin;
        self.of.axes.map(|a| d.dot(a))
    }

    /// The function whose zeros the walls lie on, with its slopes.
    fn wave(&self, p: [f64; 3]) -> Slope {
        let angle = |k: usize, by: f64| {
            let w = by * TAU / self.of.size[k];
            let (s, c) = (w * p[k]).sin_cos();
            let unit = |v: f64| std::array::from_fn(|i| if i == k { v } else { 0.0 });
            (Slope(s, unit(w * c)), Slope(c, unit(-w * s)))
        };
        let [(sx, cx), (sy, cy), (sz, cz)] = [0, 1, 2].map(|k| angle(k, 1.0));
        match self.of.cell {
            Cell::Gyroid => (sx.times(cy)).plus(sy.times(cz)).plus(sz.times(cx)),
            Cell::Diamond => {
                let minus = sx.times(sy).times(sz).by(-1.0);
                cx.times(cy).times(cz).plus(minus)
            }
            Cell::Lidinoid => {
                let [(ax, bx), (ay, by), (az, bz)] = [0, 1, 2].map(|k| angle(k, 2.0));
                let a = (ax.times(cy).times(sz))
                    .plus(ay.times(cz).times(sx))
                    .plus(az.times(cx).times(sy));
                let b = (bx.times(by)).plus(by.times(bz)).plus(bz.times(bx));
                a.by(0.5).plus(b.by(-0.5)).plus(Slope(0.15, [0.0; 3]))
            }
            _ => cx.plus(cy).plus(cz),
        }
    }

    /// How far a place is from the middle of the nearest wall or strut.
    pub fn off(&self, p: Vec3) -> f64 {
        let p = self.own(p);
        let size = self.of.size;
        match self.of.cell {
            Cell::Honeycomb => {
                let wide = size[0];
                let high = 3f64.sqrt() * wide;
                let middle = |by: f64| {
                    let near = |v: f64, l: f64| v - l * (v / l).round();
                    [near(p[0] - by * wide, wide), near(p[1] - by * high, high)]
                };
                let (a, b) = (middle(0.0), middle(0.5));
                let far = |q: [f64; 2]| q[0].hypot(q[1]);
                let q = if far(a) < far(b) { a } else { b };
                let (s, c) = (TAU / 6.0).sin_cos();
                let most = (q[0].abs()).max((q[0].abs() * c + q[1].abs() * s).abs());
                0.5 * wide - most
            }
            cell if cell.walls() => {
                // down the slope to the wall
                let least = size.iter().copied().fold(f64::MAX, f64::min);
                let mut q = p;
                for _ in 0..4 {
                    let Slope(f, d) = self.wave(q);
                    let l2: f64 = d.iter().map(|d| d * d).sum();
                    let step = f / l2.max(1e-300);
                    let long = (f.abs() / l2.max(1e-300).sqrt()).max(1e-300);
                    let k = step * (0.15 * least / long).min(1.0);
                    (0..3).for_each(|i| q[i] -= k * d[i]);
                }
                (v3(q) - v3(p)).length()
            }
            _ => {
                let q: [f64; 3] = std::array::from_fn(|k| p[k].rem_euclid(size[k]));
                let q = v3(q);
                let far = |[a, b]: &[Vec3; 2]| {
                    let way = *b - *a;
                    let t = ((q - *a).dot(way) / way.dot(way)).clamp(0.0, 1.0);
                    (*a + way * t - q).length()
                };
                let least = self.struts.iter().map(far).fold(f64::MAX, f64::min);
                let k = self.of.round;
                if k <= 0.0 {
                    return least;
                }
                let sum = self.struts.iter().map(|s| (-(far(s) - least) / k).exp());
                least - k * sum.sum::<f64>().ln()
            }
        }
    }

    /// Lines that show what one cell looks like: in a box of 1 by 1 by 1, for a picture of it
    /// seen from ahead, above and the right (from where x and y grow).
    pub fn picture(cell: Cell) -> Vec<Vec<Vec3>> {
        if cell == Cell::Honeycomb {
            // a tube and the walls that lead on from it
            let at = |k: usize| {
                let (s, c) = (TAU * (k as f64 + 0.5) / 6.0).sin_cos();
                (0.5 + 0.56 * c, 0.5 + 0.56 * s)
            };
            let mut out = Vec::new();
            for z in [0.0, 1.0] {
                out.push(
                    (0..7)
                        .map(|k| at(k % 6))
                        .map(|p| Vec3::new(p.0, p.1, z))
                        .collect(),
                );
            }
            for k in 0..6 {
                let p = at(k);
                out.push(vec![Vec3::new(p.0, p.1, 0.0), Vec3::new(p.0, p.1, 1.0)]);
            }
            return out;
        }
        let l = Lattice {
            cell,
            size: [1.0; 3],
            thick: 0.0,
            grows: None,
            round: 0.0,
            origin: Vec3::ZERO,
            axes: [
                Vec3::new(1.0, 0.0, 0.0),
                Vec3::new(0.0, 1.0, 0.0),
                Vec3::new(0.0, 0.0, 1.0),
            ],
        };
        let f = Filling::new(&l);
        let inside = |p: Vec3| {
            [p.x, p.y, p.z]
                .iter()
                .all(|v| (-1e-9..=1.0 + 1e-9).contains(v))
        };
        if !cell.walls() {
            let all = f.struts.iter();
            return all
                .filter(|s| inside(s[0]) && inside(s[1]))
                .map(|s| s.to_vec())
                .collect();
        }
        // where the walls meet the three sides seen (a little further in where the walls run
        // through the sides' own corners)
        let deep = match cell {
            Cell::Diamond => 0.9,
            Cell::Gyroid => 0.875,
            _ => 1.0,
        };
        const N: usize = 24;
        let mut out = Vec::new();
        for k in 0..3 {
            let on = |a: f64, b: f64| {
                let mut p = [1.0; 3];
                (p[(k + 1) % 3], p[(k + 2) % 3]) = (a, b);
                p
            };
            let value = |i: usize, j: usize| {
                let p = on(i as f64 / N as f64, j as f64 / N as f64);
                let v = f
                    .wave(std::array::from_fn(|a| if a == k { deep } else { p[a] }))
                    .0;
                // (not right on a corner)
                if v.abs() < 1e-9 {
                    1e-9
                } else {
                    v
                }
            };
            for i in 0..N {
                for j in 0..N {
                    let c = [(i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1)];
                    let v = c.map(|(i, j)| value(i, j));
                    let mut cut = Vec::new();
                    for s in 0..4 {
                        let t = (s + 1) % 4;
                        if (v[s] > 0.0) != (v[t] > 0.0) {
                            let at = v[s] / (v[s] - v[t]);
                            let way = |a: usize, b: usize| {
                                (a as f64 + at * (b as f64 - a as f64)) / N as f64
                            };
                            cut.push(v3(on(way(c[s].0, c[t].0), way(c[s].1, c[t].1))));
                        }
                    }
                    out.extend(cut.chunks_exact(2).map(<[Vec3]>::to_vec));
                }
            }
        }
        out
    }

    /// Half the thickness at a place.
    fn half(&self, p: Vec3) -> f64 {
        let t = match self.of.grows {
            None => self.of.thick,
            Some((then, from, to)) => {
                let way = to - from;
                let t = ((p - from).dot(way) / way.dot(way).max(1e-300)).clamp(0.0, 1.0);
                self.of.thick + t * (then - self.of.thick)
            }
        };
        0.5 * t
    }

    /// How far inside the lattice's material a place is (outside: less than nothing).
    pub fn depth(&self, p: Vec3) -> f64 {
        self.half(p) - self.off(p)
    }

    /// How far off places spread evenly over a cell are, the nearest first.
    fn spread(&self) -> Vec<f64> {
        const N: usize = 110_000;
        let l = &self.of;
        // (a honeycomb's cell is higher than wide, and any slice of it will do)
        let size = match l.cell {
            Cell::Honeycomb => [l.size[0], 3f64.sqrt() * l.size[0], l.size[0]],
            _ => l.size,
        };
        // (spread so that no row of places falls in with the cell's own)
        const WAYS: [f64; 3] = [
            0.819_172_513_396_164_4,
            0.671_043_606_703_789_2,
            0.549_700_477_901_970_1,
        ];
        let mut all: Vec<f64> = (0..N)
            .into_par_iter()
            .map(|at| {
                let q = (0..3).fold(l.origin, |s, k| {
                    s + l.axes[k] * (size[k] * (0.5 + WAYS[k] * at as f64).fract())
                });
                self.off(q)
            })
            .collect();
        all.sort_unstable_by(f64::total_cmp);
        all
    }

    /// The share of space that is material where the thickness is `thick`.
    pub fn share(&self, thick: f64) -> f64 {
        let all = self.spread();
        all.partition_point(|d| *d < 0.5 * thick) as f64 / all.len() as f64
    }

    /// The thickness at which the share is that.
    pub fn thick_for(&self, share: f64) -> f64 {
        let all = self.spread();
        let at = (share.clamp(0.0, 1.0) * all.len() as f64) as usize;
        2.0 * all[at.min(all.len() - 1)]
    }
}

/// How a body is filled.
#[derive(Clone, Debug)]
pub struct Skin<'a> {
    /// How thick the body stays under its faces; 0: no skin.
    pub thick: f64,
    /// Whether a triangle of the body is of a face left open.
    pub open: &'a [bool],
}

/// The sides of a mesh's triangles where faces of different names meet (`tags`, a name for each
/// triangle), but for two of the body's own that run on into each other. `other` is the
/// lattice's name.
pub fn borders(mesh: &TriMesh, tags: &[u32], other: u32) -> Vec<[Vec3; 2]> {
    let mut first: QuickMap<[u32; 2], u32> = QuickMap::default();
    let mut out = Vec::new();
    for (t, tri) in mesh.triangles.iter().enumerate() {
        for k in 0..3 {
            let (a, b) = (tri[k], tri[(k + 1) % 3]);
            let Some(o) = first.insert([a.min(b), a.max(b)], t as u32) else {
                continue;
            };
            let (f, g) = (tags[t], tags[o as usize]);
            let sharp = || {
                let n = [t, o as usize].map(|t| mesh.face_normal(t));
                matches!(n, [Some(a), Some(b)] if a.dot(b) < 0.96)
            };
            if f != g && (f == other || g == other || sharp()) {
                out.push([a, b].map(|i| mesh.vertices[i as usize]));
            }
        }
    }
    out
}

/// The most places the lattice is looked at in, and the triangles it may have.
const MOST: f64 = 6e7;

/// `body` (closed, `tags` naming its triangles' faces) with a lattice in place of its inside;
/// the lattice's own faces are tagged `other`. `told` hears how far it is, and says whether to
/// go on.
pub fn fill(
    body: &TriMesh,
    tags: &[u32],
    lattice: &Lattice,
    skin: &Skin,
    other: u32,
    told: &(dyn Fn(f64) -> bool + Sync),
) -> Result<(TriMesh, Vec<u32>), String> {
    let (lo, hi) = body.bounds().ok_or("the body has no volume")?;
    // (its faces' triangles joined along their edges)
    let mut welder = Welder::new(1e-9 * (hi - lo).length());
    let at: Vec<u32> = body.vertices.iter().map(|v| welder.place(*v)).collect();
    let (mut joined, mut names, mut open) = (TriMesh::default(), Vec::new(), Vec::new());
    for (t, tri) in body.triangles.iter().enumerate() {
        let tri = tri.map(|i| at[i as usize]);
        if tri[0] != tri[1] && tri[1] != tri[2] && tri[2] != tri[0] {
            joined.triangles.push(tri);
            names.push(tags.get(t).copied().unwrap_or(0));
            open.push(skin.open.get(t) == Some(&true));
        }
    }
    joined.vertices = welder.into_points();
    if !joined.is_closed() || joined.signed_volume() <= 0.0 {
        return Err("only a closed body can be filled: this one has gaps in its surface".into());
    }
    let (body, tags) = (&joined, &names[..]);
    let step = lattice.step(hi - lo, skin.thick)?;
    let thin = lattice.thinnest(skin.thick);
    let (from, n) = places(lo, hi, step);
    let filling = Filling::new(lattice);
    let tree = Tree::of_solid(body);
    let shut = (skin.thick > 0.0 && open.contains(&true)).then(|| {
        let of = (body.triangles.iter().zip(&open)).filter(|t| !t.1);
        Tree::new(&TriMesh {
            vertices: body.vertices.clone(),
            triangles: of.map(|t| *t.0).collect(),
            ..TriMesh::default()
        })
    });
    // what is looked for: the lattice itself, or what it leaves free under the skin
    let value = |p: Vec3, inside: f64| -> f64 {
        if skin.thick <= 0.0 {
            return filling.depth(p).min(inside + 1.5 * step);
        }
        let under = match &shut {
            None => inside,
            Some(t) => {
                let near = t.near(p, 0.0, f64::INFINITY);
                let far = near.first().map_or(f64::INFINITY, |n| n.0);
                far.min(inside + skin.thick + 1.5 * step)
            }
        };
        (under - skin.thick).min(-filling.depth(p))
    };
    let side = |p: Vec3| {
        let (inside, far) = tree.side(p);
        if inside {
            far
        } else {
            -far
        }
    };
    // block by block: what is far outside is not looked at, and far inside not where the faces
    // are
    const B: usize = 8;
    let blocks = n.map(|n| n.div_ceil(B));
    let reach = 0.5 * 3f64.sqrt() * B as f64 * step;
    let band = skin.thick + 2.0 * step;
    let count = blocks[0] * blocks[1];
    let done = std::sync::atomic::AtomicUsize::new(0);
    let slabs: Result<Vec<Vec<f32>>, ()> = (0..blocks[2])
        .into_par_iter()
        .map(|bk| {
            let high = (n[2] - bk * B).min(B);
            let mut own = vec![-1.0f32; n[0] * n[1] * high];
            for b in 0..count {
                let at = [b % blocks[0], b / blocks[0], bk].map(|v| v * B);
                let middle = at.map(|v| (v as f64 + 0.5 * B as f64) * step);
                let far = side(from + v3(middle));
                if far < -reach - 2.0 * step {
                    continue;
                }
                let deep = (far > reach + band).then_some(far - reach);
                for k in 0..high {
                    for j in at[1]..(at[1] + B).min(n[1]) {
                        for i in at[0]..(at[0] + B).min(n[0]) {
                            let p = from + v3([i, j, at[2] + k].map(|v| v as f64 * step));
                            let inside = deep.unwrap_or_else(|| side(p));
                            own[i + n[0] * (j + n[1] * k)] = value(p, inside) as f32;
                        }
                    }
                }
            }
            let k = done.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            told(0.6 * (k + 1) as f64 / blocks[2] as f64)
                .then_some(own)
                .ok_or(())
        })
        .collect();
    let stopped = || "stopped".to_string();
    let field = Field {
        from,
        cell: step,
        n,
        value: slabs.map_err(|()| stopped())?.concat(),
    };
    let found = field.surface(0.0);
    drop(field);
    if found.triangles.is_empty() {
        return Err("nothing of the lattice lies in the body".into());
    }
    if !told(0.7) {
        return Err(stopped());
    }
    // (where it is cut it stays as it was found: thinned, it may run through itself by a hair)
    let keep: Vec<bool> = match skin.thick > 0.0 && shut.is_none() {
        true => Vec::new(),
        false => (found.vertices.par_iter())
            .map(|p| side(*p).abs() < 1.8 * step)
            .collect(),
    };
    let mut found = found.decimate_keeping(0.03 * thin, &keep);
    if !told(0.85) {
        return Err(stopped());
    }
    if skin.thick > 0.0 && shut.is_none() {
        // (all of it under the skin: nothing is cut)
        found.flip();
        let mut out = TriMesh {
            vertices: body.vertices.clone(),
            triangles: body.triangles.clone(),
            ..TriMesh::default()
        };
        let mut names = tags.to_vec();
        names.resize(out.triangles.len(), other);
        out.append(&found);
        names.resize(out.triangles.len(), other);
        return Ok((out, names));
    }
    let op = match skin.thick > 0.0 {
        true => BoolOp::Subtract,
        false => BoolOp::Intersect,
    };
    let own = vec![other; found.triangles.len()];
    // (a corner of the lattice right on a face of the body: all of them moved a hair)
    for turn in 1..4u32 {
        let mut b = found.clone();
        for (k, v) in b.vertices.iter_mut().enumerate() {
            let way = |by: u32| {
                let h = (k as u32 ^ by).wrapping_mul(0x9E37_79B9).rotate_left(13);
                f64::from(h.wrapping_mul(0x85EB_CA6B)) / f64::from(u32::MAX) - 0.5
            };
            *v += Vec3::new(way(turn), way(turn + 97), way(turn + 211)) * (2e-5 * step);
        }
        if let Ok(done) = crate::corefine::boolean_tagged(body, tags, &b, &own, op) {
            return Ok(done);
        }
    }
    Err("the lattice could not be cut along the body's faces: change its cell or its thickness a little".into())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::shapes;

    fn lattice(cell: Cell, size: f64, thick: f64) -> Lattice {
        Lattice {
            cell,
            size: [size; 3],
            thick,
            grows: None,
            round: 0.0,
            origin: Vec3::ZERO,
            axes: [
                Vec3::new(1.0, 0.0, 0.0),
                Vec3::new(0.0, 1.0, 0.0),
                Vec3::new(0.0, 0.0, 1.0),
            ],
        }
    }

    fn close(got: f64, want: f64, by: f64) {
        assert!((got - want).abs() <= by * want.abs(), "{got} for {want}");
    }

    #[test]
    fn cells_hold_as_much_as_they_should() {
        // thin walls: the area of the minimal surfaces in a cell of 1 by the thickness
        for (cell, area) in [
            (Cell::Gyroid, 3.0915),
            (Cell::Diamond, 3.8378),
            (Cell::Primitive, 2.3451),
            (Cell::Honeycomb, 2.0),
        ] {
            let f = Filling::new(&lattice(cell, 10.0, 0.6));
            close(f.share(0.6), 0.06 * area, 0.03);
            close(f.thick_for(f.share(0.6)), 0.6, 0.05);
        }
        // struts: three round bars crossing, and the octet's 24 half diagonals when thin
        let f = Filling::new(&lattice(Cell::Cubic, 10.0, 3.0));
        let r: f64 = 0.15;
        let bars = 3.0 * std::f64::consts::PI * r * r - 8.0 * 2f64.sqrt() * r.powi(3);
        close(f.share(3.0), bars, 0.01);
        for (cell, long) in [
            (Cell::Centred, 8.0 * 0.75f64.sqrt()),
            (Cell::Octet, 24.0 * 0.5f64.sqrt()),
            (Cell::Tetrahedral, 16.0 * 0.1875f64.sqrt()),
            (Cell::Foam, 24.0 * 0.125f64.sqrt()),
        ] {
            let f = Filling::new(&lattice(cell, 10.0, 0.5));
            let r: f64 = 0.025;
            close(f.share(0.5), std::f64::consts::PI * r * r * long, 0.12);
        }
    }

    #[test]
    fn a_block_is_filled_under_its_skin_or_without_one() {
        let body = shapes::cuboid(40.0, 30.0, 20.0);
        let whole = body.signed_volume();
        let tags = vec![7; body.triangles.len()];
        for cell in [Cell::Gyroid, Cell::Octet] {
            let l = lattice(cell, 10.0, 1.0);
            let share = Filling::new(&l).share(1.0);
            let none = vec![false; body.triangles.len()];
            let top: Vec<bool> = (0..body.triangles.len())
                .map(|t| body.face_normal(t).unwrap().z > 0.5)
                .collect();
            let go = |thick: f64, open: &[bool]| {
                let (m, names) =
                    fill(&body, &tags, &l, &Skin { thick, open }, 99, &|_| true).unwrap();
                assert!(m.is_closed());
                // (the block's own twelve edges, whole or cut by what is not there)
                let lines = borders(&m, &names, 99);
                assert!(lines
                    .iter()
                    .flatten()
                    .all(|p| body.bounds().is_some_and(|(a, b)| {
                        let on = |v: f64, l: f64, h: f64| (v - l).abs().min((h - v).abs()) < 1e-6;
                        on(p.x, a.x, b.x) || on(p.y, a.y, b.y) || on(p.z, a.z, b.z)
                    })));
                assert_eq!(names.len(), m.triangles.len());
                assert!(names.contains(&7) && names.contains(&99));
                let (lo, hi) = m.bounds().unwrap();
                let (a, b) = body.bounds().unwrap();
                let off = (lo - a).length().max((hi - b).length());
                assert!(off < if thick > 0.0 { 1e-9 } else { 2.0 }, "{off}");
                m.signed_volume()
            };
            close(go(0.0, &none), share * whole, 0.06);
            let inner = 37.0 * 27.0 * 17.0;
            close(go(1.5, &none), whole - (1.0 - share) * inner, 0.03);
            let inner = 37.0 * 27.0 * 18.5;
            close(go(1.5, &top), whole - (1.0 - share) * inner, 0.03);
        }
        let mut gap = body.clone();
        gap.triangles.pop();
        let none = Skin {
            thick: 0.0,
            open: &[],
        };
        let l = lattice(Cell::Gyroid, 10.0, 1.0);
        assert!(fill(&gap, &tags, &l, &none, 99, &|_| true)
            .unwrap_err()
            .contains("gaps"));
        let fine = fill(
            &body,
            &tags,
            &lattice(Cell::Gyroid, 0.5, 0.05),
            &Skin {
                thick: 0.0,
                open: &[],
            },
            99,
            &|_| true,
        );
        assert!(fine.unwrap_err().contains("too fine"));
    }

    #[test]
    fn every_cell_has_a_picture() {
        for cell in Cell::ALL {
            let lines = Filling::picture(cell);
            assert!(lines.len() >= 4, "{cell:?}");
            for p in lines.iter().flatten() {
                let most = if cell == Cell::Honeycomb {
                    1.1
                } else {
                    1.0 + 1e-9
                };
                assert!([p.x, p.y, p.z]
                    .iter()
                    .all(|v| (1.0 - most..=most).contains(v)));
            }
        }
    }

    #[test]
    fn walls_grow_along_the_way_asked_for() {
        let mut l = lattice(Cell::Gyroid, 10.0, 0.6);
        l.grows = Some((1.8, Vec3::ZERO, Vec3::new(40.0, 0.0, 0.0)));
        let f = Filling::new(&l);
        assert!((f.half(Vec3::new(-5.0, 0.0, 0.0)) - 0.3).abs() < 1e-12);
        assert!((f.half(Vec3::new(20.0, 3.0, 1.0)) - 0.6).abs() < 1e-12);
        assert!((f.half(Vec3::new(90.0, 0.0, 0.0)) - 0.9).abs() < 1e-12);
    }
}
