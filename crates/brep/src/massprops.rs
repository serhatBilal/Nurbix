//! Volume, area, centre of mass and inertia of a part from its surfaces, not from the flat
//! triangles that show it.
//!
//! The display mesh only says how each face is covered: every triangle edge gets a middle
//! point on the face's surface (or, on the face's border, on the edge's curve), and the
//! integrals of the divergence theorem run over the curved six-point triangles so made. With
//! the triangles following the surface to second order the error falls with the fourth power
//! of their size instead of the second: at the display's fineness parts in a million instead
//! of parts in two thousand. Planar faces with straight borders come out exact.

use crate::geom::{unwrap_near, Curve, Surface};
use crate::topo::{Edge, Face, Part};
use nurbix_mesh::TriMesh;
use nurbix_nurbs::Vec3;
use std::collections::HashMap;

/// What [`mass_props`] measures (uniform density 1, the part's own axes).
#[derive(Clone, Copy, Debug)]
pub struct MassProps {
    /// Signed: positive for a closed part whose faces look outwards.
    pub volume: f64,
    pub area: f64,
    /// Centre of mass; `None` if the volume vanishes.
    pub centroid: Option<Vec3>,
    /// Inertia tensor about the centre of mass.
    pub inertia: Option<[[f64; 3]; 3]>,
}

/// Gauss–Legendre points and weights on `[0, 1]`: five, exact to degree nine.
const GAUSS: [(f64, f64); 5] = [
    (0.046_910_077_030_668, 0.118_463_442_528_094_5),
    (0.230_765_344_947_158_5, 0.239_314_335_249_683_2),
    (0.5, 0.284_444_444_444_444_4),
    (0.769_234_655_052_841_5, 0.239_314_335_249_683_2),
    (0.953_089_922_969_332, 0.118_463_442_528_094_5),
];

/// Volume integrals gathered through the surface: 1, x, and the six products of coordinates.
#[derive(Clone, Copy, Default)]
struct Sums {
    area: f64,
    volume: f64,
    first: [f64; 3],
    /// xx, yy, zz, xy, yz, zx
    second: [f64; 6],
}

impl Sums {
    /// One surface sample at `p` whose (outward, unnormalised) area vector is `n`.
    /// Where a sliver's bulging edge folds it over (`n` against `side`) the area counts back.
    fn add(&mut self, p: Vec3, n: Vec3, side: Vec3) {
        self.area += n.length().copysign(n.dot(side));
        self.volume += p.dot(n) / 3.0;
        self.first[0] += 0.5 * p.x * p.x * n.x;
        self.first[1] += 0.5 * p.y * p.y * n.y;
        self.first[2] += 0.5 * p.z * p.z * n.z;
        self.second[0] += p.x * p.x * p.x * n.x / 3.0;
        self.second[1] += p.y * p.y * p.y * n.y / 3.0;
        self.second[2] += p.z * p.z * p.z * n.z / 3.0;
        self.second[3] += 0.5 * p.x * p.x * p.y * n.x;
        self.second[4] += 0.5 * p.y * p.y * p.z * n.y;
        self.second[5] += 0.5 * p.z * p.z * p.x * n.z;
    }

    fn join(mut self, o: Sums) -> Sums {
        self.area += o.area;
        self.volume += o.volume;
        for k in 0..3 {
            self.first[k] += o.first[k];
        }
        for k in 0..6 {
            self.second[k] += o.second[k];
        }
        self
    }
}

/// The curved triangle through corners `c` with edge middles `m` (`m[k]` between `c[k]` and
/// `c[k+1]`), added to `sums`; `side` looks out of the face here.
fn add_curved(sums: &mut Sums, c: [Vec3; 3], m: [Vec3; 3], side: Vec3) {
    for (s, ws) in GAUSS {
        for (t, wt) in GAUSS {
            // the square folded onto the triangle
            let (x, y) = (s, t * (1.0 - s));
            let w = ws * wt * (1.0 - s);
            let z = 1.0 - x - y;
            let p = c[0] * (z * (2.0 * z - 1.0))
                + c[1] * (x * (2.0 * x - 1.0))
                + c[2] * (y * (2.0 * y - 1.0))
                + m[0] * (4.0 * z * x)
                + m[1] * (4.0 * x * y)
                + m[2] * (4.0 * y * z);
            let dx = c[0] * (1.0 - 4.0 * z)
                + c[1] * (4.0 * x - 1.0)
                + m[0] * (4.0 * (z - x))
                + m[1] * (4.0 * y)
                - m[2] * (4.0 * y);
            let dy = c[0] * (1.0 - 4.0 * z) + c[2] * (4.0 * y - 1.0) - m[0] * (4.0 * x)
                + m[1] * (4.0 * x)
                + m[2] * (4.0 * (z - y));
            sums.add(p, dx.cross(dy) * w, side);
        }
    }
}

/// The curves round a face, with where its border points lie on them (each found once).
struct Border<'a> {
    edges: Vec<&'a Edge>,
    at: HashMap<(usize, u32), (f64, f64)>,
}

impl<'a> Border<'a> {
    fn of(face: &'a Face) -> Border<'a> {
        Border {
            edges: face
                .loops
                .iter()
                .flat_map(|l| &l.coedges)
                .map(|c| &*c.edge)
                .collect(),
            at: HashMap::new(),
        }
    }

    /// Parameter and distance of point `i` (at `p`) on edge `k`.
    fn place(&mut self, k: usize, i: u32, p: Vec3) -> (f64, f64) {
        let c = &self.edges[k].curve;
        *self.at.entry((k, i)).or_insert_with(|| {
            let t = c.inverse(p);
            (t, (c.point(t) - p).length())
        })
    }

    /// The middle of the stretch that the chord from `a` to `b` cuts off the edge it runs
    /// along; `None` if it runs along none.
    fn middle(&mut self, (ia, a): (u32, Vec3), (ib, b): (u32, Vec3)) -> Option<Vec3> {
        let mid = (a + b) * 0.5;
        let chord = (b - a).length();
        let mut best: Option<(f64, Vec3)> = None;
        for k in 0..self.edges.len() {
            let e = self.edges[k];
            let (lo, hi) = e.extent();
            let out = |x: f64, l: f64, h: f64| x < l - chord || x > h + chord;
            if out(mid.x, lo.x, hi.x) || out(mid.y, lo.y, hi.y) || out(mid.z, lo.z, hi.z) {
                continue;
            }
            // the chord's own curve passes through both its ends
            let (ta, da) = self.place(k, ia, a);
            if da > 1e-3 * chord {
                continue;
            }
            let (tb, db) = self.place(k, ib, b);
            if da + db > 1e-3 * chord || best.is_some_and(|(o, _)| da + db >= o) {
                continue;
            }
            let p = match &e.curve {
                Curve::Line { .. } | Curve::Polyline(_) => mid,
                c => {
                    let tb = c.period().map_or(tb, |per| unwrap_near(tb, ta, per));
                    let half = c.point(0.5 * (ta + tb));
                    // (over the seam of a closed B-spline the halfway point is elsewhere)
                    if (half - mid).length() <= 0.35 * chord {
                        half
                    } else {
                        c.point(c.inverse(mid))
                    }
                }
            };
            best = Some((da + db, p));
            if da + db < 1e-9 * chord {
                break;
            }
        }
        best.map(|(_, p)| p)
    }
}

/// The middle of the arc from `a` to `b` on a surface with normals `na` and `nb` there: the
/// cubic leaving and arriving square to them. For surfaces whose closest point is a search.
fn arc_middle(a: Vec3, b: Vec3, na: Vec3, nb: Vec3) -> Vec3 {
    let d = b - a;
    let len = d.length();
    let along = |n: Vec3| {
        let t = d - n * d.dot(n);
        let l = t.length();
        if l > 0.5 * len {
            t * (len / l)
        } else {
            d
        }
    };
    (a + b) * 0.5 + (along(na) - along(nb)) * 0.125
}

/// The middle point of every triangle edge, on the surface or on the border's curve.
fn edge_middles(
    pts: &[Vec3],
    normals: Option<&[Vec3]>,
    tris: &[[u32; 3]],
    face: &Face,
) -> HashMap<(u32, u32), Vec3> {
    let mut uses: HashMap<(u32, u32), u32> = HashMap::new();
    for &[a, b, c] in tris {
        for k in [key(a, b), key(b, c), key(c, a)] {
            *uses.entry(k).or_default() += 1;
        }
    }
    let flat = is_flat(face);
    let mut border = Border::of(face);
    uses.into_iter()
        .map(|((ia, ib), n)| {
            let (a, b) = (pts[ia as usize], pts[ib as usize]);
            let mid = (a + b) * 0.5;
            let on_surface = || match normals {
                Some(n) => arc_middle(a, b, n[ia as usize], n[ib as usize]),
                None => {
                    let (u, v) = face.surface.inverse(mid, None);
                    face.surface.point(u, v)
                }
            };
            // (a border no edge runs along is a seam of the surface itself)
            let mut along = || border.middle((ia, a), (ib, b));
            let curved = match (n, flat) {
                (1, true) => along(),
                (1, false) => Some(along().unwrap_or_else(on_surface)),
                (_, true) => None,
                (_, false) => Some(on_surface()),
            };
            // a point far off the chord is another part of the surface: the chord then
            let ok = |p: &Vec3| (*p - mid).length() <= 0.35 * (b - a).length();
            ((ia, ib), curved.filter(ok).unwrap_or(mid))
        })
        .collect()
}

fn key(a: u32, b: u32) -> (u32, u32) {
    (a.min(b), a.max(b))
}

fn is_flat(face: &Face) -> bool {
    matches!(face.surface, Surface::Plane(_) | Surface::Mesh(_))
}

/// Whether the closest point on the face's surface is a formula, not a search.
fn is_simple(face: &Face) -> bool {
    matches!(
        face.surface,
        Surface::Cylinder { .. }
            | Surface::Cone { .. }
            | Surface::Sphere { .. }
            | Surface::Torus { .. }
    )
}

/// Which way each triangle looks: by its corners' normals (a sliver's own is unsure).
fn sides_of(mesh: &TriMesh, tris: &[usize]) -> Vec<Vec3> {
    tris.iter()
        .map(|&t| {
            let [a, b, c] = mesh.triangle_vertices(t);
            let own = (b - a).cross(c - a);
            let n = |i: u32| mesh.normals.get(i as usize).copied().unwrap_or(own);
            let [i, j, k] = mesh.triangles[t];
            n(i) + n(j) + n(k)
        })
        .collect()
}

fn face_sums(mesh: &TriMesh, whole: &[usize], face: &Face, origin: Vec3) -> Sums {
    // the face's own points, numbered from nought
    let mut number: HashMap<u32, u32> = HashMap::new();
    let mut pts: Vec<Vec3> = Vec::new();
    let mut tris: Vec<[u32; 3]> = whole
        .iter()
        .map(|&t| {
            mesh.triangles[t].map(|i| {
                *number.entry(i).or_insert_with(|| {
                    pts.push(mesh.vertices[i as usize]);
                    pts.len() as u32 - 1
                })
            })
        })
        .collect();
    let mut sides: Vec<Vec3> = sides_of(mesh, whole);
    let mut normals = vec![Vec3::ZERO; pts.len()];
    for (i, k) in &number {
        normals[*k as usize] = mesh.normals.get(*i as usize).copied().unwrap_or(Vec3::ZERO);
    }
    let by_normals = (!is_simple(face)).then_some(&normals[..]);
    let mut middles = edge_middles(&pts, by_normals, &tris, face);
    if is_simple(face) {
        // a curved face once finer: each triangle in four, their corners on the surface
        let at: HashMap<(u32, u32), u32> = middles
            .iter()
            .map(|(k, p)| {
                pts.push(*p);
                (*k, pts.len() as u32 - 1)
            })
            .collect();
        tris = tris
            .iter()
            .flat_map(|&[a, b, c]| {
                let (d, e, f) = (at[&key(a, b)], at[&key(b, c)], at[&key(c, a)]);
                [[a, d, f], [d, b, e], [f, e, c], [d, e, f]]
            })
            .collect();
        sides = sides.iter().flat_map(|s| [*s; 4]).collect();
        middles = edge_middles(&pts, None, &tris, face);
    }
    let mut sums = Sums::default();
    for (&[a, b, c], side) in tris.iter().zip(&sides) {
        let p = |i: u32| pts[i as usize] - origin;
        let m = |i: u32, j: u32| middles[&key(i, j)] - origin;
        add_curved(
            &mut sums,
            [p(a), p(b), p(c)],
            [m(a, b), m(b, c), m(c, a)],
            *side,
        );
    }
    sums
}

/// Measures `part` from its tessellation (`tags[t]` the face of triangle `t`, as
/// [`crate::tess::tessellate_part_healed`] gives them).
pub fn mass_props(part: &Part, mesh: &TriMesh, tags: &[u32]) -> MassProps {
    use rayon::prelude::*;
    let mut of_face: Vec<Vec<usize>> = vec![Vec::new(); part.faces.len()];
    for (t, &f) in tags.iter().enumerate() {
        if let Some(list) = of_face.get_mut(f as usize) {
            list.push(t);
        }
    }
    let origin = mesh.bounds().map_or(Vec3::ZERO, |(lo, hi)| (lo + hi) * 0.5);
    // (gathered in face order: the sum does not depend on the threads)
    let each: Vec<Sums> = of_face
        .par_iter()
        .zip(&part.faces)
        .map(|(tris, face)| face_sums(mesh, tris, face, origin))
        .collect();
    let s = each.into_iter().fold(Sums::default(), Sums::join);
    let centroid =
        (s.volume.abs() > 1e-12).then(|| Vec3::new(s.first[0], s.first[1], s.first[2]) / s.volume);
    let inertia = centroid.map(|c| {
        let [mut xx, mut yy, mut zz, mut xy, mut yz, mut zx] = s.second;
        xx -= s.volume * c.x * c.x;
        yy -= s.volume * c.y * c.y;
        zz -= s.volume * c.z * c.z;
        xy -= s.volume * c.x * c.y;
        yz -= s.volume * c.y * c.z;
        zx -= s.volume * c.z * c.x;
        [
            [yy + zz, -xy, -zx],
            [-xy, xx + zz, -yz],
            [-zx, -yz, xx + yy],
        ]
    });
    MassProps {
        volume: s.volume,
        area: s.area,
        centroid: centroid.map(|c| c + origin),
        inertia,
    }
}
