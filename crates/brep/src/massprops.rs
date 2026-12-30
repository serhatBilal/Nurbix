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
use std::collections::{HashMap, HashSet};
use std::sync::Arc;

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

/// The middle of every stretch of a face's border between two of its points next to each other
/// on an edge: where the edge's curve is halfway, not the chord. (That the two lie on the curve
/// does not do: the ends of a straight edge across a disc lie on the disc's circle too, but not
/// next to each other there.)
fn border_middles(
    pts: &[Vec3],
    uses: &HashMap<(u32, u32), u32>,
    face: &Face,
) -> HashMap<(u32, u32), Vec3> {
    // the border's points, each with the longest chord of the border at it
    let mut chords: HashMap<u32, f64> = HashMap::new();
    for (&(a, b), _) in uses.iter().filter(|(_, n)| **n == 1) {
        let chord = (pts[b as usize] - pts[a as usize]).length();
        for i in [a, b] {
            let c = chords.entry(i).or_default();
            *c = c.max(chord);
        }
    }
    let mut chords: Vec<(u32, f64)> = chords.into_iter().collect();
    chords.sort_by_key(|c| c.0);
    let mut out: HashMap<(u32, u32), (f64, Vec3)> = HashMap::new();
    let mut seen: HashSet<*const Edge> = HashSet::new();
    for e in face.loops.iter().flat_map(|l| &l.coedges).map(|c| &c.edge) {
        if e.is_degenerate() || !seen.insert(Arc::as_ptr(e)) {
            continue;
        }
        let c = &e.curve;
        let (ta, tb) = e.range();
        let (from, to) = (ta.min(tb), ta.max(tb));
        let (first, last) = (c.point(from), c.point(to));
        let (lo, hi) = e.extent();
        // where the points lie along it: (parameter, how far off, point)
        let mut along: Vec<(f64, f64, u32)> = Vec::new();
        for &(i, chord) in &chords {
            let p = pts[i as usize];
            let out = |x: f64, l: f64, h: f64| x < l - chord || x > h + chord;
            if out(p.x, lo.x, hi.x) || out(p.y, lo.y, hi.y) || out(p.z, lo.z, hi.z) {
                continue;
            }
            let reach = 1e-3 * chord;
            let ends = [(from, first), (to, last)].map(|(t, q)| (t, (p - q).length()));
            let mut at_end = false;
            for (t, d) in ends {
                if d <= 1e-3 * reach {
                    along.push((t, d, i));
                    at_end = true;
                }
            }
            if at_end {
                continue;
            }
            let mut t = c.inverse(p);
            if let Some(per) = c.period() {
                t = unwrap_near(t, 0.5 * (from + to), per);
            }
            let d = (c.point(t) - p).length();
            if d <= reach && t >= from && t <= to {
                along.push((t, d, i));
            } else if let Some((t, d)) = ends.into_iter().find(|(_, d)| *d <= reach) {
                along.push((t, d, i));
            }
        }
        along.sort_by(|a, b| a.0.total_cmp(&b.0));
        // (points at one place, as either side of a seam, stand together)
        let same = 1e-9 * (to - from);
        let mut start = 0;
        let mut before = 0..0;
        while start < along.len() {
            let mut end = start + 1;
            while end < along.len() && along[end].0 - along[end - 1].0 <= same {
                end += 1;
            }
            for x in before.clone() {
                for y in start..end {
                    let ((s, da, i), (t, db, j)) = (along[x], along[y]);
                    let k = key(i, j);
                    if uses.get(&k) == Some(&1) && out.get(&k).is_none_or(|o| da + db < o.0) {
                        let p = match c {
                            Curve::Line { .. } | Curve::Polyline(_) => {
                                (pts[i as usize] + pts[j as usize]) * 0.5
                            }
                            _ => c.point(0.5 * (s + t)),
                        };
                        out.insert(k, (da + db, p));
                    }
                }
            }
            before = start..end;
            start = end;
        }
    }
    out.into_iter().map(|(k, (_, p))| (k, p)).collect()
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
    let border = border_middles(pts, &uses, face);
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
            let along = || border.get(&(ia, ib)).copied();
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

/// What each face of `part` adds, measured from `origin`.
fn sums(part: &Part, mesh: &TriMesh, tags: &[u32], origin: Vec3) -> Vec<Sums> {
    use rayon::prelude::*;
    let mut of_face: Vec<Vec<usize>> = vec![Vec::new(); part.faces.len()];
    for (t, &f) in tags.iter().enumerate() {
        if let Some(list) = of_face.get_mut(f as usize) {
            list.push(t);
        }
    }
    of_face
        .par_iter()
        .zip(&part.faces)
        .map(|(tris, face)| face_sums(mesh, tris, face, origin))
        .collect()
}

/// The area of each face of `part`, from the same.
pub fn face_areas(part: &Part, mesh: &TriMesh, tags: &[u32]) -> Vec<f64> {
    let each = sums(part, mesh, tags, Vec3::ZERO);
    each.iter().map(|s| s.area).collect()
}

/// Measures `part` from its tessellation (`tags[t]` the face of triangle `t`, as
/// [`crate::tess::tessellate_part_healed`] gives them).
pub fn mass_props(part: &Part, mesh: &TriMesh, tags: &[u32]) -> MassProps {
    let origin = mesh.bounds().map_or(Vec3::ZERO, |(lo, hi)| (lo + hi) * 0.5);
    // (gathered in face order: the sum does not depend on the threads)
    let each = sums(part, mesh, tags, origin);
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
