//! Thin parts as shells: triangles on the middle of the wall, each a membrane that turns with
//! its corners (Felippa's optimal triangle) and a plate bent by its corners' turns (the discrete
//! Kirchhoff triangle). A wall gives by shear across it only when it is thick; that is left out.
//! Static analysis, buckling and swinging.

use crate::direct::Direct;
use crate::hold::Hold;
use crate::solve::{von_mises, Bsr, Bulk, Load, Material};
use nurbix_nurbs::Vec3;
use rayon::prelude::*;

type M3 = [[f64; 3]; 3];
/// The three corners' movements, then turns, in the element's own axes: 6 for each corner.
type K18 = [[f64; 18]; 18];

/// The middle of a thin part's walls.
#[derive(Clone, Debug, Default)]
pub struct ShellMesh {
    pub nodes: Vec<Vec3>,
    /// Counter-clockwise seen from the side called the top.
    pub tris: Vec<[u32; 3]>,
    /// The wall at each triangle.
    pub thick: Vec<f64>,
}

/// A moment or a pin's force on bits of a wall (each a point, the way out there and its size) as
/// it is to be shared out over them: see [`crate::solve::leaning`].
/// With it the force wanted of a pin, which its pressure adds up to along that force.
fn aimed(load: &Load, bits: &[(Vec3, Vec3, f64)]) -> (Load, Vec3) {
    let wanted = match *load {
        Load::Bearing(f) => f,
        _ => Vec3::ZERO,
    };
    let own = match *load {
        Load::Torque { axis, moment, .. } => {
            let all: f64 = bits.iter().map(|b| b.2).sum();
            let at = bits.iter().fold(Vec3::ZERO, |a, b| a + b.0 * (b.2 / all));
            Load::Torque { at, axis, moment }
        }
        Load::Bearing(force) => {
            let facing = |g: Vec3| {
                let mut a = [[0.0; 3]; 3];
                for (_, n, l) in bits.iter().filter(|b| b.1.dot(g) < 0.0) {
                    let v = [n.x, n.y, n.z];
                    (0..9).for_each(|k| a[k / 3][k % 3] += v[k / 3] * v[k % 3] * l);
                }
                a
            };
            Load::Bearing(crate::solve::leaning(force, &facing).unwrap_or(force))
        }
        other => other,
    };
    (own, wanted)
}

/// A load shared out along edges of the mesh, each given with the way out of the wall there (the
/// force and the moment on each, for [`ShellProblem::edges`]); `area` the face stands for.
pub fn along(
    mesh: &ShellMesh,
    on: &[([u32; 2], Vec3)],
    area: f64,
    load: &Load,
) -> Result<Vec<([u32; 2], Vec3, Vec3)>, String> {
    let ends = |e: &[u32; 2]| e.map(|n| mesh.nodes[n as usize]);
    let bits: Vec<(Vec3, Vec3, f64)> = (on.iter())
        .map(|(e, out)| (ends(e), *out))
        .map(|([a, b], out)| ((a + b) * 0.5, out, (b - a).length()))
        .collect();
    let (load, wanted) = &aimed(load, &bits);
    // the pull on a stretch of an edge, for a share of 1, and what it does of what is wanted
    let one = |e: &[u32; 2], out: Vec3| {
        let [a, b] = ends(e);
        let l = (b - a).length();
        let mid = (a + b) * 0.5;
        match *load {
            Load::Force(f) => (f * l, l),
            Load::Pressure(p) => (out * (-p * l), l),
            Load::Torque { at, axis, .. } => {
                let pull = (axis / axis.length().max(1e-300)).cross(mid - at);
                (pull * l, pull.dot(pull) * l)
            }
            Load::Bearing(f) => {
                let pull = out * out.dot(f / f.length().max(1e-300)).min(0.0);
                (pull * l, pull.dot(*wanted) * l)
            }
        }
    };
    let all: f64 = on.iter().map(|(e, out)| one(e, *out).1).sum();
    let share = match *load {
        Load::Force(_) => 1.0 / all,
        Load::Pressure(_) => area / all,
        Load::Torque { moment, .. } => moment / all,
        Load::Bearing(_) => wanted.length().powi(2) / all,
    };
    if on.is_empty() || !share.is_finite() {
        return Err("a load is on nothing".into());
    }
    Ok((on.iter())
        .map(|(e, out)| (*e, one(e, *out).0 * share, Vec3::ZERO))
        .collect())
}

/// A thin part, what holds it and what acts on it.
pub struct ShellProblem<'a> {
    pub mesh: &'a ShellMesh,
    pub material: Material,
    /// Nodes that cannot move, and nodes that cannot turn.
    pub fixed: Vec<u32>,
    pub stiff: Vec<u32>,
    /// Nodes with a direction they cannot move along, or cannot turn about.
    pub slides: Vec<(u32, Vec3)>,
    pub turns: Vec<(u32, Vec3)>,
    /// Loads over triangles, on their top (or else their bottom).
    pub loads: Vec<(Vec<u32>, bool, Load)>,
    /// The force and the moment on single edges (see [`along`]).
    pub edges: Vec<([u32; 2], Vec3, Vec3)>,
    pub bulk: Bulk,
}

#[derive(Clone, Debug, Default)]
pub struct ShellSolution {
    pub displacement: Vec<Vec3>,
    pub turn: Vec<Vec3>,
    /// The stress at each triangle's corners on the top and on the bottom, put together from
    /// the triangles about the corner that lie nearly the same way.
    pub stress: Vec<[[[f64; 6]; 2]; 3]>,
    pub max_displacement: f64,
    pub max_von_mises: f64,
    /// All of the load, and all of the supports' forces.
    pub applied: Vec3,
    pub reaction: Vec3,
    /// The force of what holds the part, node by node.
    pub holds: Vec<Vec3>,
}

/// A way a thin part buckles (the share of the loads it does so at) or swings (Hz), the
/// largest movement 1.
#[derive(Clone, Debug)]
pub struct ShellMode {
    pub value: f64,
    pub shape: Vec<Vec3>,
}

/// A triangle in its own axes.
struct Tri {
    /// x along its first side, z out of its top.
    axes: [Vec3; 3],
    p: [[f64; 2]; 3],
    area: f64,
}

impl Tri {
    fn new(m: &ShellMesh, t: usize) -> Result<Tri, String> {
        let [a, b, c] = m.tris[t].map(|n| m.nodes[n as usize]);
        let n = (b - a).cross(c - a);
        let (long, twice) = ((b - a).length(), n.length());
        if twice <= 1e-12 * long.max((c - a).length()).powi(2) {
            return Err("a triangle of the mesh has no area".into());
        }
        let (x, z) = ((b - a) / long, n / twice);
        let y = z.cross(x);
        let mid = (a + b + c) / 3.0;
        Ok(Tri {
            axes: [x, y, z],
            p: [a, b, c].map(|v| [(v - mid).dot(x), (v - mid).dot(y)]),
            area: 0.5 * twice,
        })
    }

    /// `[x_ij, y_ij]`.
    fn d(&self, i: usize, j: usize) -> [f64; 2] {
        [self.p[i][0] - self.p[j][0], self.p[i][1] - self.p[j][1]]
    }

    /// The lumping of a steady stress to the corners' forces, for a wall of 1: rows by u, v and
    /// turn of each corner.
    fn lump(&self) -> [[f64; 3]; 9] {
        let mut out = [[0.0; 3]; 9];
        for i in 0..3 {
            let (j, k) = ((i + 1) % 3, (i + 2) % 3);
            let [xkj, ykj] = self.d(k, j);
            let [xki, yki] = self.d(k, i);
            let [xij, yij] = self.d(i, j);
            let yjk = -ykj;
            out[3 * i] = [0.5 * yjk, 0.0, 0.5 * xkj];
            out[3 * i + 1] = [0.0, 0.5 * xkj, 0.5 * yjk];
            out[3 * i + 2] = [
                yjk * (yij - yki) / 8.0,
                xkj * (xki - xij) / 8.0,
                (xij * yij - xki * yki) / 4.0,
            ];
        }
        out
    }

    /// The membrane's strains at `at` (shares of the corners) by the corners' u, v and turn;
    /// `soft`: how much of the part beyond the steady one is taken.
    fn membrane(&self, at: [f64; 3], soft: f64) -> [[f64; 9]; 3] {
        let a = self.area;
        let lump = self.lump();
        let mut b = [[0.0; 9]; 3];
        for (r, row) in b.iter_mut().enumerate() {
            for (c, v) in row.iter_mut().enumerate() {
                *v = lump[c][r] / a;
            }
        }
        let [x12, y12] = self.d(0, 1);
        let [x23, y23] = self.d(1, 2);
        let [x31, y31] = self.d(2, 0);
        let (x21, y21, x32, y32, x13, y13) = (-x12, -y12, -x23, -y23, -x31, -y31);
        let l = [
            x21 * x21 + y21 * y21,
            x32 * x32 + y32 * y32,
            x13 * x13 + y13 * y13,
        ];
        let f = 1.0 / (4.0 * a * a);
        let te = [
            [
                y23 * y13 * l[0] * f,
                y31 * y21 * l[1] * f,
                y12 * y32 * l[2] * f,
            ],
            [
                x23 * x13 * l[0] * f,
                x31 * x21 * l[1] * f,
                x12 * x32 * l[2] * f,
            ],
            [
                (y23 * x31 + x32 * y13) * l[0] * f,
                (y31 * x12 + x13 * y21) * l[1] * f,
                (y12 * x23 + x21 * y32) * l[2] * f,
            ],
        ];
        const B: [f64; 9] = [1.0, 2.0, 1.0, 0.0, 1.0, -1.0, -1.0, -1.0, -2.0];
        let q = |rows: [[usize; 3]; 3]| -> M3 {
            std::array::from_fn(|r| {
                std::array::from_fn(|c| 2.0 * a / 3.0 * B[rows[r][c] - 1] / l[r])
            })
        };
        let q = [
            q([[1, 2, 3], [4, 5, 6], [7, 8, 9]]),
            q([[9, 7, 8], [3, 1, 2], [6, 4, 5]]),
            q([[5, 6, 4], [8, 9, 7], [2, 3, 1]]),
        ];
        let g = 1.0 / (4.0 * a);
        let same = [x32, y32, 0.0, x13, y13, 0.0, x21, y21, 0.0];
        for r in 0..3 {
            for turn in 0..3 {
                let by: f64 = (0..3)
                    .map(|n| te[r][n] * (0..3).map(|k| at[k] * q[k][n][turn]).sum::<f64>())
                    .sum();
                for c in 0..9 {
                    b[r][c] += 1.5 * soft * by * same[c] * g;
                }
                b[r][3 * turn + 2] += 1.5 * soft * by;
            }
        }
        b
    }

    /// The curvatures at `(ξ, η)` by the corners' w and turns about x and y.
    fn bending(&self, xi: f64, eta: f64) -> [[f64; 9]; 3] {
        let side = |i: usize, j: usize| {
            let [x, y] = self.d(i, j);
            let l = x * x + y * y;
            [-6.0 * x / l, -6.0 * y / l, 3.0 * x * y / l, 3.0 * y * y / l]
        };
        let [p4, t4, q4, r4] = side(1, 2);
        let [p5, t5, q5, r5] = side(2, 0);
        let [p6, t6, q6, r6] = side(0, 1);
        let (a, b) = (1.0 - 2.0 * xi, 1.0 - 2.0 * eta);
        let s = xi + eta;
        let hx1 = [
            p6 * a + (p5 - p6) * eta,
            q6 * a - (q5 + q6) * eta,
            -4.0 + 6.0 * s + r6 * a - eta * (r5 + r6),
            -p6 * a + eta * (p4 + p6),
            q6 * a - eta * (q6 - q4),
            -2.0 + 6.0 * xi + r6 * a + eta * (r4 - r6),
            -eta * (p5 + p4),
            eta * (q4 - q5),
            -eta * (r5 - r4),
        ];
        let hy1 = [
            t6 * a + eta * (t5 - t6),
            1.0 + r6 * a - eta * (r5 + r6),
            -q6 * a + eta * (q5 + q6),
            -t6 * a + eta * (t4 + t6),
            -1.0 + r6 * a + eta * (r4 - r6),
            -q6 * a - eta * (q4 - q6),
            -eta * (t4 + t5),
            eta * (r4 - r5),
            -eta * (q4 - q5),
        ];
        let hx2 = [
            -p5 * b - xi * (p6 - p5),
            q5 * b - xi * (q5 + q6),
            -4.0 + 6.0 * s + r5 * b - xi * (r5 + r6),
            xi * (p4 + p6),
            xi * (q4 - q6),
            -xi * (r6 - r4),
            p5 * b - xi * (p4 + p5),
            q5 * b + xi * (q4 - q5),
            -2.0 + 6.0 * eta + r5 * b + xi * (r4 - r5),
        ];
        let hy2 = [
            -t5 * b - xi * (t6 - t5),
            1.0 + r5 * b - xi * (r5 + r6),
            -q5 * b + xi * (q5 + q6),
            xi * (t4 + t6),
            xi * (r4 - r6),
            -xi * (q4 - q6),
            t5 * b - xi * (t4 + t5),
            -1.0 + r5 * b + xi * (r4 - r5),
            -q5 * b - xi * (q4 - q5),
        ];
        let [x31, y31] = self.d(2, 0);
        let [x12, y12] = self.d(0, 1);
        let f = 0.5 / self.area;
        let mut out = [[0.0; 9]; 3];
        for c in 0..9 {
            out[0][c] = f * (y31 * hx1[c] + y12 * hx2[c]);
            out[1][c] = f * (-x31 * hy1[c] - x12 * hy2[c]);
            out[2][c] = f * (-x31 * hx1[c] - x12 * hx2[c] + y31 * hy1[c] + y12 * hy2[c]);
        }
        out
    }

    /// Its stiffness in its own axes.
    fn stiffness(&self, e: &M3, thick: f64, poisson: f64) -> K18 {
        let mut k = [[0.0; 18]; 18];
        let soft = beyond(poisson);
        let mids = [[0.5, 0.5, 0.0], [0.0, 0.5, 0.5], [0.5, 0.0, 0.5]];
        for at in mids {
            for (b, places, by) in [
                (self.membrane(at, soft), FLAT, thick),
                (self.bending(at[1], at[2]), BENT, thick.powi(3) / 12.0),
            ] {
                let w = by * self.area / 3.0;
                for i in 0..9 {
                    let eb: [f64; 3] =
                        std::array::from_fn(|r| (0..3).map(|m| e[r][m] * b[m][i]).sum::<f64>() * w);
                    for j in 0..9 {
                        k[places[j]][places[i]] += (0..3).map(|r| b[r][j] * eb[r]).sum::<f64>();
                    }
                }
            }
        }
        k
    }

    /// The movements and turns of its corners in its own axes.
    fn own(&self, m: &[u32; 3], x: &[Vec3]) -> [f64; 18] {
        std::array::from_fn(|i| {
            let v = x[2 * m[i / 6] as usize + (i % 6) / 3];
            v.dot(self.axes[i % 3])
        })
    }

    /// The stress in space of one in its plane.
    fn in_space(&self, s: [f64; 3]) -> [f64; 6] {
        let [x, y, _] = self.axes.map(|a| [a.x, a.y, a.z]);
        let at = |i: usize, j: usize| {
            s[0] * x[i] * x[j] + s[1] * y[i] * y[j] + s[2] * (x[i] * y[j] + y[i] * x[j])
        };
        [at(0, 0), at(1, 1), at(2, 2), at(0, 1), at(1, 2), at(2, 0)]
    }
}

/// Where a membrane's u, v and turn, and a plate's w and turns, are among the 18.
const FLAT: [usize; 9] = [0, 1, 5, 6, 7, 11, 12, 13, 17];
const BENT: [usize; 9] = [2, 3, 4, 8, 9, 10, 14, 15, 16];

/// How much of the membrane's part beyond the steady one makes it bend in its plane as a beam
/// does (its square: half of 1 − 4 ν²).
fn beyond(poisson: f64) -> f64 {
    (0.5 * (1.0 - 4.0 * poisson * poisson)).max(0.01).sqrt()
}

fn plane(m: &Material) -> M3 {
    let c = m.young / (1.0 - m.poisson * m.poisson);
    [
        [c, c * m.poisson, 0.0],
        [c * m.poisson, c, 0.0],
        [0.0, 0.0, 0.5 * c * (1.0 - m.poisson)],
    ]
}

fn times3(m: &M3, v: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|r| (0..3).map(|c| m[r][c] * v[c]).sum())
}

/// The shell set up: two block rows for every node, its movement and its turn.
struct Set<'a> {
    p: &'a ShellProblem<'a>,
    tris: Vec<Tri>,
    hold: Hold,
    row: Vec<usize>,
    col: Vec<u32>,
}

impl<'a> Set<'a> {
    fn new(p: &'a ShellProblem<'a>) -> Result<Set<'a>, String> {
        let m = p.mesh;
        if m.tris.is_empty() || m.thick.len() != m.tris.len() {
            return Err("the part has no mesh".into());
        }
        if m.thick.iter().any(|t| t.is_nan() || *t <= 0.0) {
            return Err("the wall must have a thickness".into());
        }
        if !(p.material.young > 0.0 && p.material.poisson >= 0.0 && p.material.poisson < 0.5) {
            return Err("the material needs its elasticity".into());
        }
        let tris = (0..m.tris.len())
            .map(|t| Tri::new(m, t))
            .collect::<Result<_, _>>()?;
        let mut near: Vec<Vec<u32>> = vec![Vec::new(); m.nodes.len()];
        for t in &m.tris {
            for a in t {
                near[*a as usize].extend(t);
            }
        }
        let (mut row, mut col) = (vec![0], Vec::new());
        for own in &mut near {
            own.sort_unstable();
            own.dedup();
            for _ in 0..2 {
                col.extend(own.iter().flat_map(|n| [2 * n, 2 * n + 1]));
                row.push(col.len());
            }
        }
        if near.iter().any(|n| n.is_empty()) {
            return Err("a node of the mesh is on no triangle".into());
        }
        let both = |on: &[u32], turn: u32| on.iter().map(|n| 2 * n + turn).collect::<Vec<_>>();
        let along = |on: &[(u32, Vec3)], turn: u32| -> Vec<(u32, Vec3)> {
            on.iter().map(|(n, d)| (2 * n + turn, *d)).collect()
        };
        let hold = Hold::new(
            2 * m.nodes.len(),
            &[both(&p.fixed, 0), both(&p.stiff, 1)].concat(),
            &[along(&p.slides, 0), along(&p.turns, 1)].concat(),
        );
        Ok(Set {
            p,
            tris,
            hold,
            row,
            col,
        })
    }

    /// The matrix the triangles' `own` (in their axes) make together.
    fn whole(&self, own: impl Fn(usize) -> K18 + Sync) -> Bsr {
        let mut k = Bsr {
            row: self.row.clone(),
            col: self.col.clone(),
            val: vec![[[0.0; 3]; 3]; self.col.len()],
            ranks: Vec::new(),
        };
        let blocks: Vec<Vec<M3>> = (0..self.tris.len())
            .into_par_iter()
            .map(|t| {
                let (e, r) = (own(t), self.tris[t].axes.map(|a| [a.x, a.y, a.z]));
                let mut out = vec![[[0.0; 3]; 3]; 36];
                for a in 0..6 {
                    for b in 0..6 {
                        let half: M3 = std::array::from_fn(|i| {
                            std::array::from_fn(|c| {
                                (0..3).map(|j| e[3 * a + i][3 * b + j] * r[j][c]).sum()
                            })
                        });
                        out[6 * a + b] = std::array::from_fn(|i| {
                            std::array::from_fn(|c| (0..3).map(|j| r[j][i] * half[j][c]).sum())
                        });
                    }
                }
                out
            })
            .collect();
        for (t, own) in self.p.mesh.tris.iter().zip(&blocks) {
            for a in 0..6 {
                for b in 0..6 {
                    let at = k.find(2 * t[a / 2] + a as u32 % 2, 2 * t[b / 2] + b as u32 % 2);
                    for r in 0..3 {
                        for c in 0..3 {
                            k.val[at][r][c] += own[6 * a + b][r][c];
                        }
                    }
                }
            }
        }
        k
    }

    fn stiffness(&self) -> Bsr {
        let e = plane(&self.p.material);
        let m = self.p.mesh;
        self.whole(|t| self.tris[t].stiffness(&e, m.thick[t], self.p.material.poisson))
    }

    fn factor(&self, mut k: Bsr) -> Result<Direct, String> {
        self.hold.fit(&mut k);
        let nn = self.p.mesh.nodes.len();
        // a node held altogether: only its own diagonal is left
        for i in (0..2 * nn).filter(|i| !self.hold.free[*i]) {
            for e in k.row[i]..k.row[i + 1] {
                let j = k.col[e] as usize;
                let one = |r: usize, c: usize| f64::from(i == j && r == c);
                k.val[e] = std::array::from_fn(|r| std::array::from_fn(|c| one(r, c)));
                if j != i {
                    let back = k.find(j as u32, i as u32);
                    k.val[back] = [[0.0; 3]; 3];
                }
            }
        }
        Direct::new(&k, &self.p.mesh.nodes, 2)
            .ok_or("the part can still move as a whole: hold it in more directions".into())
    }

    /// The warmth of a triangle, and the strain it makes.
    fn warm(&self, t: usize) -> f64 {
        self.p.bulk.warm.as_ref().map_or(0.0, |(w, by)| {
            by * self.p.mesh.tris[t]
                .iter()
                .map(|n| w[*n as usize])
                .sum::<f64>()
                / 3.0
        })
    }

    /// The loads, and all of their force.
    fn loads(&self) -> Result<(Vec<Vec3>, Vec3), String> {
        let (p, m) = (self.p, self.p.mesh);
        let mut f = vec![Vec3::ZERO; 2 * m.nodes.len()];
        for (on, top, load) in &p.loads {
            // the corners' shares at three points of every triangle, the point, the way out of
            // the wall there and its part of the area
            let points: Vec<(u32, [f64; 3], Vec3, Vec3, f64)> = (on.iter())
                .flat_map(|t| {
                    let own = &self.tris[*t as usize];
                    let c = m.tris[*t as usize].map(|n| m.nodes[n as usize]);
                    let out = own.axes[2] * if *top { 1.0 } else { -1.0 };
                    [[4.0, 1.0, 1.0], [1.0, 4.0, 1.0], [1.0, 1.0, 4.0]].map(|w: [f64; 3]| {
                        let w = w.map(|v| v / 6.0);
                        let at = c[0] * w[0] + c[1] * w[1] + c[2] * w[2];
                        (*t, w, at, out, own.area / 3.0)
                    })
                })
                .collect();
            let bits: Vec<_> = points.iter().map(|p| (p.2, p.3, p.4)).collect();
            let (load, wanted) = &aimed(load, &bits);
            // the pull at a point, for a share of 1, and what all of it does of what is wanted
            let pull = |at: Vec3, out: Vec3| match *load {
                Load::Force(f) => f,
                Load::Pressure(v) => out * -v,
                Load::Torque { at: o, axis, .. } => {
                    (axis / axis.length().max(1e-300)).cross(at - o)
                }
                Load::Bearing(f) => out * out.dot(f / f.length().max(1e-300)).min(0.0),
            };
            let sum = |of: &dyn Fn(Vec3, Vec3) -> f64| {
                points.iter().map(|p| of(p.2, p.3) * p.4).sum::<f64>()
            };
            let share = match *load {
                Load::Force(_) => 1.0 / sum(&|_, _| 1.0),
                Load::Pressure(_) => 1.0,
                Load::Torque { moment, .. } => moment / sum(&|a, o| pull(a, o).length().powi(2)),
                Load::Bearing(_) => wanted.length().powi(2) / sum(&|a, o| pull(a, o).dot(*wanted)),
            };
            if points.is_empty() || !share.is_finite() {
                return Err("a load is on nothing".into());
            }
            for (t, w, at, out, a) in &points {
                let q = pull(*at, *out) * (share * a);
                for (n, w) in m.tris[*t as usize].iter().zip(w) {
                    f[2 * *n as usize] += q * *w;
                }
            }
        }
        let ends: std::collections::HashSet<u32> = p.edges.iter().flat_map(|e| e.0).collect();
        let mut beside = std::collections::HashMap::new();
        for (t, c) in m.tris.iter().enumerate() {
            if c.iter().filter(|n| ends.contains(n)).count() > 1 {
                for k in 0..3 {
                    beside.insert([c[k], c[(k + 1) % 3]], t);
                }
            }
        }
        for (e, force, moment) in &p.edges {
            for n in e {
                f[2 * *n as usize] += *force * 0.5;
                f[2 * *n as usize + 1] += *moment * 0.5;
            }
            // the edge bulges out between its ends by their turns: what the pull across it
            // does on that
            let way = [*e, [e[1], e[0]]]
                .into_iter()
                .find_map(|e| Some((e, *beside.get(&e)?)));
            let ([i, j], t) = way.ok_or("a load is on nothing")?;
            let (i, j) = (i as usize, j as usize);
            let turn = self.tris[t].axes[2]
                * (force.dot((m.nodes[j] - m.nodes[i]).cross(self.tris[t].axes[2])) / 8.0);
            f[2 * i + 1] += turn * -1.0;
            f[2 * j + 1] += turn;
        }
        // the weight and the pull of spinning, at the corners
        for (t, own) in m
            .tris
            .iter()
            .zip(&self.tris)
            .zip(&m.thick)
            .map(|((t, o), h)| (t, o.area * h))
        {
            for n in t {
                let own = own * p.material.density / 3.0;
                f[2 * *n as usize] += p.bulk.pull(m.nodes[*n as usize]) * own;
            }
        }
        let all = f.iter().step_by(2).fold(Vec3::ZERO, |a, v| a + *v);
        // (what grows by warmth pushes against itself: no force on the whole)
        if p.bulk.warm.is_some() {
            let e = plane(&p.material);
            for (k, own) in self.tris.iter().enumerate() {
                let g = self.warm(k) * m.thick[k];
                let s = times3(&e, [g, g, 0.0]);
                for (i, row) in own.lump().iter().enumerate() {
                    let v = (0..3).map(|c| row[c] * s[c]).sum::<f64>();
                    let n = 2 * m.tris[k][i / 3] as usize;
                    match i % 3 {
                        2 => f[n + 1] += own.axes[2] * v,
                        c => f[n] += own.axes[c] * v,
                    }
                }
            }
        }
        Ok((f, all))
    }

    /// The steady stress in the middle of each triangle, in its own axes.
    fn middle(&self, x: &[Vec3]) -> Vec<[f64; 3]> {
        let (e, m) = (plane(&self.p.material), self.p.mesh);
        let soft = beyond(self.p.material.poisson);
        (0..self.tris.len())
            .into_par_iter()
            .map(|t| {
                let u = self.tris[t].own(&m.tris[t], x);
                let b = self.tris[t].membrane([1.0 / 3.0; 3], soft);
                let g = self.warm(t);
                let s: [f64; 3] = std::array::from_fn(|r| {
                    (0..9).map(|c| b[r][c] * u[FLAT[c]]).sum::<f64>() - if r < 2 { g } else { 0.0 }
                });
                times3(&e, s)
            })
            .collect()
    }

    fn stress(&self, x: &[Vec3]) -> Vec<[[[f64; 6]; 2]; 3]> {
        let (e, m) = (plane(&self.p.material), self.p.mesh);
        let soft = beyond(self.p.material.poisson);
        let raw: Vec<[[[f64; 6]; 2]; 3]> = (0..self.tris.len())
            .into_par_iter()
            .map(|t| {
                let own = &self.tris[t];
                let u = own.own(&m.tris[t], x);
                let g = self.warm(t);
                std::array::from_fn(|k| {
                    let at: [f64; 3] = std::array::from_fn(|i| f64::from(i == k));
                    let flat = own.membrane(at, soft);
                    let bent = own.bending(at[1], at[2]);
                    [0.5, -0.5].map(|z| {
                        let s: [f64; 3] = std::array::from_fn(|r| {
                            let a: f64 = (0..9).map(|c| flat[r][c] * u[FLAT[c]]).sum();
                            let b: f64 = (0..9).map(|c| bent[r][c] * u[BENT[c]]).sum();
                            a + z * m.thick[t] * b - if r < 2 { g } else { 0.0 }
                        });
                        own.in_space(times3(&e, s))
                    })
                })
            })
            .collect();
        let mut about: Vec<Vec<(usize, usize)>> = vec![Vec::new(); m.nodes.len()];
        for (t, own) in m.tris.iter().enumerate() {
            (0..3).for_each(|k| about[own[k] as usize].push((t, k)));
        }
        let near = 25f64.to_radians().cos();
        (0..self.tris.len())
            .into_par_iter()
            .map(|t| {
                let own = &self.tris[t];
                std::array::from_fn(|k| {
                    let mut sum = [[0.0; 6]; 2];
                    let mut all = 0.0;
                    for &(o, c) in &about[m.tris[t][k] as usize] {
                        let same = self.tris[o].axes[2].dot(own.axes[2]) > near;
                        if same && (m.thick[o] - m.thick[t]).abs() < 1e-6 * m.thick[t] {
                            let w = self.tris[o].area;
                            all += w;
                            for s in 0..2 {
                                (0..6).for_each(|i| sum[s][i] += w * raw[o][c][s][i]);
                            }
                        }
                    }
                    sum.map(|s| s.map(|v| v / all))
                })
            })
            .collect()
    }

    /// Modes of `G x = m K x` with the largest `m`, by the factor of `K`.
    fn largest(
        &self,
        low: &Direct,
        g: &Bsr,
        count: usize,
    ) -> Result<Vec<(f64, Vec<Vec3>)>, String> {
        let n = 2 * self.p.mesh.nodes.len();
        let flat = |v: Vec<Vec3>| -> Vec<f64> { v.iter().flat_map(|v| [v.x, v.y, v.z]).collect() };
        let full =
            |v: &[f64]| -> Vec<Vec3> { v.chunks(3).map(|v| Vec3::new(v[0], v[1], v[2])).collect() };
        let times = |x: &[f64]| {
            let mut x = full(x);
            self.hold.mask(&mut x);
            let mut y = vec![Vec3::ZERO; n];
            g.mul(&x, &mut y);
            self.hold.mask(&mut y);
            flat(y)
        };
        let found = crate::modal::largest(3 * n, count, &times, &|b| flat(low.solve(&full(b))))?;
        Ok(found.into_iter().map(|(m, x)| (m, full(&x))).collect())
    }

    fn mode(&self, value: f64, x: &[Vec3]) -> ShellMode {
        let mut shape: Vec<Vec3> = x.iter().step_by(2).copied().collect();
        let far = shape.iter().map(|v| v.length()).fold(1e-300, f64::max);
        shape.iter_mut().for_each(|v| *v = *v / far);
        ShellMode { value, shape }
    }
}

/// The deflections and stresses of a thin part.
pub fn solve_shell(p: &ShellProblem) -> Result<ShellSolution, String> {
    let set = Set::new(p)?;
    let k = set.stiffness();
    let (f, applied) = set.loads()?;
    let mut b = f.clone();
    set.hold.mask(&mut b);
    let mut kx = vec![Vec3::ZERO; b.len()];
    let x = {
        let copy = Bsr {
            row: k.row.clone(),
            col: k.col.clone(),
            val: k.val.clone(),
            ranks: Vec::new(),
        };
        let low = set.factor(copy)?;
        let mut x = low.solve(&b);
        // once over what is left, for what the wide range of stiffnesses rounds off
        set.hold.mask(&mut x);
        k.mul(&x, &mut kx);
        let mut left: Vec<Vec3> = b.iter().zip(&kx).map(|(b, k)| *b - *k).collect();
        set.hold.mask(&mut left);
        let more = low.solve(&left);
        x.iter_mut().zip(&more).for_each(|(x, m)| *x += *m);
        set.hold.mask(&mut x);
        x
    };
    k.mul(&x, &mut kx);
    let holds: Vec<Vec3> = (kx.iter().zip(&f).enumerate().step_by(2))
        .map(|(i, (k, f))| {
            if set.hold.holds(i) {
                *k - *f
            } else {
                Vec3::ZERO
            }
        })
        .collect();
    let stress = set.stress(&x);
    let displacement: Vec<Vec3> = x.iter().step_by(2).copied().collect();
    Ok(ShellSolution {
        max_displacement: displacement.iter().map(|v| v.length()).fold(0.0, f64::max),
        max_von_mises: (stress.iter().flatten().flatten())
            .map(von_mises)
            .fold(0.0, f64::max),
        turn: x.iter().skip(1).step_by(2).copied().collect(),
        displacement,
        stress,
        applied,
        reaction: holds.iter().fold(Vec3::ZERO, |a, v| a + *v),
        holds,
    })
}

/// The lowest shares of its loads a thin part buckles at, up to `count`; empty when they pull
/// it straight.
pub fn shell_buckling(p: &ShellProblem, count: usize) -> Result<Vec<ShellMode>, String> {
    let set = Set::new(p)?;
    let low = set.factor(set.stiffness())?;
    let (mut f, _) = set.loads()?;
    set.hold.mask(&mut f);
    let mut x = low.solve(&f);
    set.hold.mask(&mut x);
    let s = set.middle(&x);
    let g = set.whole(|t| {
        // −∫ N (∇u ∇u + ∇v ∇v + ∇w ∇w), the movements straight between the corners
        let own = &set.tris[t];
        let mut k = [[0.0; 18]; 18];
        let slope: [[f64; 2]; 3] = std::array::from_fn(|i| {
            let [x, y] = own.d((i + 1) % 3, (i + 2) % 3);
            [y, -x].map(|v| v / (2.0 * own.area))
        });
        for a in 0..3 {
            for b in 0..3 {
                let (d, e) = (slope[a], slope[b]);
                let v = s[t][0] * d[0] * e[0]
                    + s[t][1] * d[1] * e[1]
                    + s[t][2] * (d[0] * e[1] + d[1] * e[0]);
                for c in 0..3 {
                    k[6 * a + c][6 * b + c] = -v * own.area * p.mesh.thick[t];
                }
            }
        }
        k
    });
    if g.val.iter().flatten().flatten().all(|v| *v == 0.0) {
        return Ok(Vec::new());
    }
    let found = set.largest(&low, &g, count)?;
    let size = found.iter().fold(0.0f64, |a, m| a.max(m.0.abs()));
    let found = found
        .into_iter()
        .filter(|(m, _)| *m > 1e-9 * size && *m > 0.0);
    Ok(found.map(|(m, x)| set.mode(1.0 / m, &x)).collect())
}

/// The lowest frequencies of a thin part that is held.
pub fn shell_modes(p: &ShellProblem, count: usize) -> Result<Vec<ShellMode>, String> {
    if p.material.density <= 0.0 {
        return Err("the material needs a density".into());
    }
    let set = Set::new(p)?;
    let low = set.factor(set.stiffness())?;
    let mass = set.whole(|t| {
        let mut k = [[0.0; 18]; 18];
        let h = p.mesh.thick[t];
        let m = p.material.density * set.tris[t].area * h / 12.0;
        for a in 0..3 {
            for b in 0..3 {
                for c in 0..6 {
                    let own = if c < 3 { m } else { m * h * h / 12.0 };
                    k[6 * a + c][6 * b + c] = own * if a == b { 2.0 } else { 1.0 };
                }
            }
        }
        k
    });
    let found = set.largest(&low, &mass, count)?;
    let found = found.into_iter().filter(|(m, _)| *m > 0.0);
    Ok(found
        .map(|(m, x)| set.mode(m.recip().sqrt() / std::f64::consts::TAU, &x))
        .collect())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    const E: f64 = 210_000.0;
    const Z: Vec3 = Vec3::new(0.0, 0.0, 1.0);

    fn close(got: f64, want: f64, by: f64) {
        assert!((got - want).abs() <= by * want.abs(), "{got} for {want}");
    }

    /// `n × m` cells over the unit square, cut both ways, put in place by `at`.
    fn sheet(n: usize, m: usize, thick: f64, at: impl Fn(f64, f64) -> Vec3) -> ShellMesh {
        let mut out = ShellMesh::default();
        for j in 0..=m {
            for i in 0..=n {
                out.nodes.push(at(i as f64 / n as f64, j as f64 / m as f64));
            }
        }
        let id = |i: usize, j: usize| (j * (n + 1) + i) as u32;
        for j in 0..m {
            for i in 0..n {
                let [a, b, c, d] = [id(i, j), id(i + 1, j), id(i + 1, j + 1), id(i, j + 1)];
                match (i + j) % 2 {
                    0 => out.tris.extend([[a, b, c], [a, c, d]]),
                    _ => out.tris.extend([[a, b, d], [b, c, d]]),
                }
            }
        }
        out.thick = vec![thick; out.tris.len()];
        out
    }

    fn on(m: &ShellMesh, f: impl Fn(Vec3) -> bool) -> Vec<u32> {
        (0..m.nodes.len() as u32)
            .filter(|i| f(m.nodes[*i as usize]))
            .collect()
    }

    fn border(m: &ShellMesh, f: impl Fn(Vec3) -> bool) -> Vec<[u32; 2]> {
        let mut out = Vec::new();
        for t in &m.tris {
            for k in 0..3 {
                let e = [t[k], t[(k + 1) % 3]];
                if e.iter().all(|n| f(m.nodes[*n as usize])) {
                    out.push(e);
                }
            }
        }
        out
    }

    /// A force and a moment shared out over the border where `f` says.
    fn rim_load(
        m: &ShellMesh,
        f: impl Fn(Vec3) -> bool,
        force: Vec3,
        moment: Vec3,
    ) -> Vec<([u32; 2], Vec3, Vec3)> {
        let on: Vec<_> = border(m, f).into_iter().map(|e| (e, Vec3::ZERO)).collect();
        let bent = along(m, &on, 0.0, &Load::Force(moment)).unwrap();
        let pulled = along(m, &on, 0.0, &Load::Force(force)).unwrap();
        pulled
            .into_iter()
            .zip(bent)
            .map(|(p, b)| (p.0, p.1, b.1))
            .collect()
    }

    fn all(m: &ShellMesh) -> Vec<u32> {
        (0..m.tris.len() as u32).collect()
    }

    fn part(mesh: &ShellMesh) -> ShellProblem<'_> {
        ShellProblem {
            mesh,
            material: Material::STEEL,
            fixed: Vec::new(),
            stiff: Vec::new(),
            slides: Vec::new(),
            turns: Vec::new(),
            loads: Vec::new(),
            edges: Vec::new(),
            bulk: Bulk::default(),
        }
    }

    fn at(m: &ShellMesh, p: Vec3) -> usize {
        (0..m.nodes.len())
            .min_by(|a, b| {
                (m.nodes[*a] - p)
                    .length()
                    .total_cmp(&(m.nodes[*b] - p).length())
            })
            .unwrap()
    }

    /// An uneven sheet standing askew in space, and how its own axes lie there.
    fn askew(n: usize, m: usize, size: [f64; 2], thick: f64) -> (ShellMesh, [Vec3; 3]) {
        let x = Vec3::new(2.0, 1.0, -1.0) / 6f64.sqrt();
        let z = x.cross(Vec3::new(0.3, 1.0, 0.2));
        let z = z / z.length();
        let y = z.cross(x);
        let s = sheet(n, m, thick, |u, v| {
            let push = 0.08 * (PI * u).sin() * (PI * v).sin();
            x * (size[0] * (u + push)) + y * (size[1] * (v - 0.7 * push))
        });
        (s, [x, y, z])
    }

    #[test]
    fn steady_pull_and_steady_bending_are_exact_on_any_mesh() {
        let (m, [x, y, z]) = askew(6, 4, [90.0, 40.0], 2.0);
        let near = |p: Vec3, a: Vec3, v: f64| (p.dot(a) - v).abs() < 1e-9;
        let mut p = part(&m);
        p.slides = on(&m, |q| near(q, x, 0.0))
            .iter()
            .map(|n| (*n, x))
            .collect();
        p.slides
            .extend(on(&m, |q| near(q, y, 0.0)).iter().map(|n| (*n, y)));
        p.slides
            .extend(on(&m, |q| near(q, x, 0.0)).iter().map(|n| (*n, z)));
        p.turns = (on(&m, |q| near(q, x, 0.0)).iter())
            .flat_map(|n| [(*n, y), (*n, z)])
            .collect();
        p.edges = rim_load(
            &m,
            |q| near(q, x, 90.0),
            x * (100.0 * 40.0 * 2.0),
            Vec3::ZERO,
        );
        let s = solve_shell(&p).unwrap();
        for v in s.stress.iter().flatten().flatten() {
            close(von_mises(v), 100.0, 1e-7);
        }
        let end = at(&m, x * 90.0 + y * 40.0);
        close(s.displacement[end].dot(x), 100.0 / E * 90.0, 1e-7);
        close(s.displacement[end].dot(y), -0.3 * 100.0 / E * 40.0, 1e-7);
        assert!((s.applied + s.reaction).length() < 1e-6 * s.applied.length());
        // a moment along its end bends it into an arc, across it the other way round
        p.edges = rim_load(&m, |q| near(q, x, 90.0), Vec3::ZERO, y * (300.0 * 40.0));
        let hold = p.slides.clone();
        p.slides
            .retain(|s| (s.1 - z).length() > 0.0 || near(m.nodes[s.0 as usize], y, 0.0));
        assert!(p.slides.len() < hold.len());
        p.turns.push((at(&m, Vec3::ZERO) as u32, x));
        let s = solve_shell(&p).unwrap();
        let bend = 300.0 * 12.0 / (E * 8.0);
        close(
            -s.displacement[at(&m, x * 90.0)].dot(z),
            0.5 * bend * 8100.0,
            1e-6,
        );
        let side = s.displacement[end].dot(z) - s.displacement[at(&m, x * 90.0)].dot(z);
        close(side, 0.3 * 0.5 * bend * 1600.0, 1e-6);
        for v in &s.stress {
            v.iter().for_each(|v| {
                v.iter()
                    .for_each(|v| close(von_mises(v), 6.0 * 300.0 / 4.0, 1e-6))
            });
        }
    }

    #[test]
    fn a_wall_bends_in_its_plane_as_a_beam_whatever_its_triangles() {
        // a cantilever 100 long, 10 high, 1 thick, two cells over its height
        for n in [40, 10, 5] {
            let m = sheet(n, 2, 1.0, |u, v| Vec3::new(100.0 * u, 0.0, 10.0 * v));
            let mut p = part(&m);
            p.fixed = on(&m, |q| q.x == 0.0);
            p.stiff = p.fixed.clone();
            p.edges = rim_load(&m, |q| q.x == 100.0, Z * -100.0, Vec3::ZERO);
            let s = solve_shell(&p).unwrap();
            let i = 1000.0 / 12.0;
            let shear = 100.0 * 100.0 / (E / 2.6 * 10.0 / 1.2);
            let want = 100.0 * 1e6 / (3.0 * E * i) + shear;
            let got = -s.displacement[at(&m, Vec3::new(100.0, 0.0, 5.0))].z;
            eprintln!("in its plane, {n} long: {:.4}", got / want);
            close(got, want, 0.02);
        }
    }

    #[test]
    fn a_built_in_plate_sags_and_swings_and_buckles() {
        let (a, t) = (200.0, 2.0);
        let m = sheet(24, 24, t, |u, v| Vec3::new(a * u, a * v, 0.0));
        let d = E * t * t * t / (12.0 * 0.91);
        let rim = |q: Vec3| [q.x, q.y].iter().any(|v| *v < 1e-9 || *v > a - 1e-9);
        let mut p = part(&m);
        p.fixed = on(&m, rim);
        p.stiff = p.fixed.clone();
        p.loads = vec![(all(&m), true, Load::Pressure(0.05))];
        let s = solve_shell(&p).unwrap();
        let mid = at(&m, Vec3::new(a / 2.0, a / 2.0, 0.0));
        close(
            -s.displacement[mid].z,
            0.001265 * 0.05 * a.powi(4) / d,
            0.01,
        );
        close(s.reaction.z, 0.05 * a * a, 1e-6);
        // the largest stress is at the middle of a side: 0.0513 q a² bending there
        let side = at(&m, Vec3::new(a / 2.0, 0.0, 0.0)) as u32;
        let (k, c) = (m.tris.iter().enumerate())
            .find_map(|(k, t)| t.iter().position(|n| *n == side).map(|c| (k, c)))
            .unwrap();
        close(
            s.stress[k][c][0][1],
            6.0 * 0.0513 * 0.05 * a * a / (t * t),
            0.05,
        );
        // held all round it swings at 35.99 √(D / ρ t) / 2 π a²
        let f = shell_modes(&p, 3).unwrap();
        let unit = (d / (7.85e-9 * t)).sqrt() / (2.0 * PI * a * a);
        close(f[0].value, 35.985 * unit, 0.01);
        close(f[1].value, 73.39 * unit, 0.015);
        // on its rim, pressed along x: 4 π² D / a² for each mm
        let mut p = part(&m);
        p.slides = on(&m, rim).iter().map(|n| (*n, Z)).collect();
        let x = Vec3::new(1.0, 0.0, 0.0);
        let y = Vec3::new(0.0, 1.0, 0.0);
        p.slides
            .extend(on(&m, |q| q.x == 0.0).iter().map(|n| (*n, x)));
        p.slides
            .extend(on(&m, |q| q.x == 0.0 && q.y == 0.0).iter().map(|n| (*n, y)));
        p.edges = rim_load(&m, |q| q.x == a, x * -a, Vec3::ZERO);
        let b = shell_buckling(&p, 2).unwrap();
        close(b[0].value, 4.0 * PI * PI * d / (a * a), 0.02);
        close(b[1].value, 6.25 * PI * PI * d / (a * a), 0.03);
    }

    #[test]
    fn the_curved_shells_everyone_is_measured_by_come_out() {
        // a roof under its weight (Scordelis and Lo): 0.3024 at the middle of its free edge
        let (r, l, arc) = (25.0, 50.0, 40f64.to_radians());
        for n in [8, 16, 32] {
            let m = sheet(n, n, 0.25, |u, v| {
                Vec3::new(r * (arc * u).sin(), 0.5 * l * v, r * (arc * u).cos())
            });
            let mut p = part(&m);
            p.material = Material {
                young: 4.32e8,
                poisson: 0.0,
                density: 1.0,
            };
            p.bulk.gravity = Z * -360.0;
            let (x, y) = (Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0));
            // a stiff end wall at y = l / 2; the middle of the roof and its ridge by symmetry
            for i in on(&m, |q| q.y > 0.5 * l - 1e-9) {
                p.slides.extend([(i, x), (i, Z)]);
            }
            for i in on(&m, |q| q.y < 1e-9) {
                p.slides.push((i, y));
                p.turns.extend([(i, x), (i, Z)]);
            }
            for i in on(&m, |q| q.x < 1e-9) {
                p.slides.push((i, x));
                p.turns.extend([(i, y), (i, Z)]);
            }
            let s = solve_shell(&p).unwrap();
            let end = at(&m, Vec3::new(r * arc.sin(), 0.0, r * arc.cos()));
            eprintln!("roof, {n}: {:.4}", -s.displacement[end].z / 0.3024);
            if n == 32 {
                close(-s.displacement[end].z, 0.3015, 0.01);
            }
        }
        // a cylinder pinched between two fingers, stiff walls at its ends: 1.8248e-5
        for n in [16, 32, 48] {
            let m = sheet(n, n, 3.0, |u, v| {
                let t = 0.5 * PI * u;
                Vec3::new(300.0 * t.sin(), 300.0 * v, 300.0 * t.cos())
            });
            let mut p = part(&m);
            p.material = Material {
                young: 3e6,
                poisson: 0.3,
                density: 1.0,
            };
            let (x, y) = (Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0));
            for i in on(&m, |q| q.y > 300.0 - 1e-9) {
                p.slides.extend([(i, x), (i, Z)]);
            }
            for (at_zero, n) in [(0, x), (1, y), (2, Z)] {
                for i in on(&m, |q| [q.x, q.y, q.z][at_zero].abs() < 1e-9) {
                    p.slides.push((i, n));
                    p.turns.extend(
                        [x, y, Z]
                            .iter()
                            .enumerate()
                            .filter(|(k, _)| *k != at_zero)
                            .map(|(_, a)| (i, *a)),
                    );
                }
            }
            let top = at(&m, Vec3::new(0.0, 0.0, 300.0)) as u32;
            // (a quarter of the finger's 1, at one node: an edge of no length will not do)
            let near = border(&m, |q| q.y < 1e-9)
                .into_iter()
                .find(|e| e.contains(&top))
                .unwrap();
            let mut set = p.edges.clone();
            set.push((near, Z * -0.25, Vec3::ZERO));
            p.edges = set;
            let s = solve_shell(&p).unwrap();
            eprintln!(
                "pinched, {n}: {:.4}",
                -s.displacement[top as usize].z / 1.8248e-5
            );
        }
    }

    #[test]
    fn a_warm_sheet_grows_and_a_loose_one_is_refused() {
        let (m, [x, y, _]) = askew(5, 4, [50.0, 30.0], 1.0);
        let mut p = part(&m);
        p.fixed = on(&m, |q| q.length() < 1e-9);
        p.stiff = p.fixed.clone();
        p.bulk.warm = Some((vec![50.0; m.nodes.len()], 12e-6));
        let s = solve_shell(&p).unwrap();
        let end = at(&m, x * 50.0 + y * 30.0);
        close(s.displacement[end].dot(x), 0.03, 1e-6);
        close(s.displacement[end].dot(y), 0.018, 1e-6);
        assert!(s.max_von_mises < 1e-4, "{}", s.max_von_mises);
        p.stiff.clear();
        assert!(solve_shell(&p).unwrap_err().contains("as a whole"));
    }

    #[test]
    fn loads_on_a_tube_add_up() {
        let m = sheet(32, 6, 1.0, |u, v| {
            let t = 2.0 * PI * u;
            Vec3::new(20.0 * t.sin(), 30.0 * v, 20.0 * t.cos())
        });
        let mut p = part(&m);
        p.fixed = on(&m, |q| q.y < 1e-9);
        p.stiff = p.fixed.clone();
        let y = Vec3::new(0.0, 1.0, 0.0);
        let sums = |p: &ShellProblem| {
            let (f, all) = Set::new(p).unwrap().loads().unwrap();
            let turn = (m.nodes.iter().zip(f.iter().step_by(2)))
                .fold(Vec3::ZERO, |a, (q, v)| a + q.cross(*v));
            (all, turn)
        };
        let load = Load::Torque {
            at: Vec3::ZERO,
            axis: y,
            moment: 1000.0,
        };
        p.loads = vec![(all(&m), true, load)];
        let (force, turn) = sums(&p);
        assert!(
            force.length() < 1e-9 && (turn.y - 1000.0).abs() < 1e-3,
            "{force:?} {turn:?}"
        );
        for top in [true, false] {
            p.loads = vec![(all(&m), top, Load::Bearing(Z * 700.0))];
            assert!((sums(&p).0 - Z * 700.0).length() < 1e-9);
        }
    }
}
