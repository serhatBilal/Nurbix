//! The faces of a scanned part: what the window and the MCP tool share. Finding them and
//! making a solid of them is the kernel's ([`nurbix_brep::recognize::scan`]).

use crate::i18n::tr;
use crate::model::{Geometry, Operand};
use crate::sketch::{SketchData, SketchPlane};
use nurbix_brep::recognize::scan::round::{self, Rounding};
use nurbix_brep::recognize::scan::{scan_faces, Outline, Piece, Region, Regions, Seek};
use nurbix_brep::recognize::Kind;
use nurbix_brep::topo::Part;
use nurbix_brep::Xform;
use nurbix_mesh::TriMesh;
use nurbix_nurbs::Vec3;
use std::sync::Arc;

/// The faces a mesh shows, its corners welded first.
pub fn find(mesh: &TriMesh, how: Seek) -> Result<Regions, String> {
    let mut mesh = mesh.clone();
    let size = mesh.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
    mesh.weld(1e-7 * size.max(1e-9));
    scan_faces(&mesh, how)
}

/// What a face is.
pub fn what(f: &Region) -> &'static str {
    match (f.shape, f.hollow) {
        (None, _) => "Freeform",
        (Some(Kind::Plane { .. }), _) => "Plane",
        (Some(Kind::Cylinder { .. }), true) => "Bore",
        (Some(Kind::Cylinder { .. }), false) => "Cylinder",
        (Some(Kind::Cone { .. }), _) => "Cone",
        (Some(Kind::Sphere { .. }), _) => "Sphere",
        (Some(Kind::Torus { .. }), _) => "Torus",
    }
}

/// A number with no more digits than it needs, three at most.
pub fn short(v: f64) -> String {
    let s = format!("{v:.3}");
    s.trim_end_matches('0').trim_end_matches('.').to_string()
}

/// The size of a face, its lengths `scale` times what they are in its mesh.
pub fn size(f: &Region, scale: f64) -> String {
    match f.shape {
        Some(Kind::Cylinder { r, .. }) => format!("Ø {}", short(2.0 * r * scale)),
        Some(Kind::Sphere { r, .. }) => format!("R {}", short(r * scale)),
        Some(Kind::Cone { semi, .. }) => format!("{}°", short(2.0 * semi.to_degrees())),
        Some(Kind::Torus { major, minor, .. }) => {
            format!("R {} / {}", short(major * scale), short(minor * scale))
        }
        _ => String::new(),
    }
}

/// Roundings of one size and kind, as the window and the tool tell them.
#[derive(Clone, Debug, PartialEq)]
pub struct Rounds {
    /// Whether they are made.
    pub on: bool,
    pub size: f64,
    pub chamfer: bool,
    pub edges: usize,
    pub long: f64,
    /// Which of the roundings they are.
    pub of: Vec<usize>,
}

/// The roundings by their sizes.
pub fn by_size(all: &[Rounding]) -> Vec<Rounds> {
    let mut out: Vec<Rounds> = Vec::new();
    for (i, r) in all.iter().enumerate() {
        let like = |g: &&mut Rounds| g.chamfer == r.chamfer && (g.size - r.size).abs() < 1e-9;
        match out.iter_mut().find(like) {
            Some(g) => {
                g.edges += r.edges.len();
                g.long += r.long;
                g.of.push(i);
            }
            None => out.push(Rounds {
                on: true,
                size: r.size,
                chamfer: r.chamfer,
                edges: r.edges.len(),
                long: r.long,
                of: vec![i],
            }),
        }
    }
    out
}

/// What became of a solid whose edges were rounded.
pub struct Rounded {
    /// The solid with a fillet or chamfer for each step, to be changed as any other.
    pub geom: Geometry,
    pub steps: usize,
    /// How many edges were rounded, and how many could not be.
    pub edges: usize,
    pub left: usize,
}

/// The solid with the roundings as the groups have them.
pub fn rounded(
    part: &Arc<Part>,
    all: &[Rounding],
    groups: &[Rounds],
    told: &dyn Fn(f64),
) -> Rounded {
    let mut wanted: Vec<Rounding> = Vec::new();
    for g in groups.iter().filter(|g| g.on && g.size > 0.0) {
        wanted.extend(g.of.iter().filter_map(|i| all.get(*i)).map(|r| Rounding {
            size: g.size,
            chamfer: g.chamfer,
            ..r.clone()
        }));
    }
    wanted.sort_by(|a, b| b.size.total_cmp(&a.size).then(a.chamfer.cmp(&b.chamfer)));
    let size = part.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
    let (steps, _, left) = round::rounded(part, &wanted, 1e-4 * size, told);
    let count = |of: &[Rounding]| of.iter().map(|r| r.edges.len()).sum::<usize>();
    let (edges, left) = (count(&wanted), count(&left));
    let mut geom = Geometry::Brep(part.clone());
    let many = steps.len();
    for s in steps {
        let Some((first, more)) = s.edges.split_first() else {
            continue;
        };
        geom = Geometry::Fillet {
            base: Arc::new(Operand {
                geom,
                xf: Xform::IDENTITY,
            }),
            edge: *first,
            size: s.size,
            size_end: None,
            chamfer: s.chamfer,
            bevel: None,
            smooth: false,
            chain: s.chain,
            more: more.to_vec(),
        };
    }
    Rounded {
        geom,
        steps: many,
        edges: edges - left,
        left,
    }
}

/// Where a body is put so that the frame at `o` with the axes `x` and `z` in its mesh is the
/// world's.
pub fn seated(o: Vec3, x: Vec3, z: Vec3) -> Xform {
    let y = z.cross(x);
    let r = [x, y, z].map(|e| [e.x, e.y, e.z]);
    Xform {
        r,
        t: Vec3::new(-o.dot(x), -o.dot(y), -o.dot(z)),
        s: 1.0,
    }
}

/// The plane square to a world axis at `offset`, as the section tool has it: its origin and
/// the directions of its two coordinates.
pub fn plane(axis: usize, offset: f64) -> (Vec3, Vec3, Vec3) {
    let unit = |a: usize| {
        let mut v = [0.0; 3];
        v[a % 3] = 1.0;
        Vec3::new(v[0], v[1], v[2])
    };
    let n = unit(axis);
    (n * offset, unit(axis + 1), unit(axis + 2))
}

/// The outlines where a plane of the world cuts the part, which stands at `at`.
pub fn outlines(r: &Regions, at: &Xform, axis: usize, offset: f64) -> Vec<Outline> {
    let back = at.inverse();
    let (o, x, y) = plane(axis, offset);
    let turn = |v: Vec3| {
        let w = back.dir(v);
        w * (1.0 / w.length().max(1e-300))
    };
    let mut all = r.section(back.point(o), turn(x), turn(y));
    // (its lengths are the mesh's own)
    let s = at.s.abs();
    if s != 1.0 {
        let by = |p: &mut [f64; 2]| *p = [p[0] * s, p[1] * s];
        for p in all.iter_mut().flat_map(|o| &mut o.pieces) {
            match p {
                Piece::Line(a, b) => [a, b].into_iter().for_each(by),
                Piece::Arc { c, r, from, to, .. } => {
                    [c, from, to].into_iter().for_each(by);
                    *r *= s;
                }
                Piece::Free(all) => all.iter_mut().for_each(by),
            }
        }
    }
    all
}

/// The points of a freeform piece a spline is drawn through: `step` apart at least.
fn thinned(p: &[[f64; 2]], step: f64) -> Vec<[f64; 2]> {
    let apart = |a: &[f64; 2], b: &[f64; 2]| (a[0] - b[0]).hypot(a[1] - b[1]);
    let last = p[p.len() - 1];
    let mut out = vec![p[0]];
    for q in &p[1..p.len() - 1] {
        if apart(q, &out[out.len() - 1]) >= step && apart(q, &last) >= 0.7 * step {
            out.push(*q);
        }
    }
    out.push(last);
    out
}

/// The outlines as a sketch on the plane they were cut with: lines, arcs and circles that
/// share their ends, and splines where the part is freeform.
pub fn sketch(all: &[Outline], axis: usize, offset: f64, step: f64) -> SketchData {
    let (o, x, _) = plane(axis, offset);
    let n = plane(axis, 1.0).0;
    let three = |v: Vec3| [v.x, v.y, v.z];
    let mut data = SketchData::new(SketchPlane::Custom {
        origin: three(o),
        normal: three(n),
        x: three(x),
    });
    let sk = &mut data.sk;
    for o in all {
        if let [Piece::Arc { c, r, from, to, .. }] = &o.pieces[..] {
            if from == to {
                let c = sk.add_point(c[0], c[1]);
                sk.add_circle(c, *r);
                continue;
            }
        }
        // (one point where two pieces meet)
        let mut joints: Vec<_> = (o.pieces.iter())
            .map(|p| p.ends().0)
            .map(|p| sk.add_point(p[0], p[1]))
            .collect();
        match (o.closed, o.pieces.last()) {
            (true, _) => joints.push(joints[0]),
            (false, Some(p)) => {
                let b = p.ends().1;
                joints.push(sk.add_point(b[0], b[1]));
            }
            _ => continue,
        }
        for (p, ends) in o.pieces.iter().zip(joints.windows(2)) {
            let (a, b) = (ends[0], ends[1]);
            match p {
                Piece::Line(..) => {
                    sk.add_line(a, b);
                }
                Piece::Arc { c, left, .. } => {
                    let c = sk.add_point(c[0], c[1]);
                    match left {
                        true => sk.add_arc(c, a, b),
                        false => sk.add_arc(c, b, a),
                    };
                }
                Piece::Free(all) => {
                    let few = thinned(all, step);
                    let mut on = vec![a];
                    for q in &few[1..few.len() - 1] {
                        on.push(sk.add_point(q[0], q[1]));
                    }
                    on.push(b);
                    sk.add_spline(on);
                }
            }
        }
    }
    data
}

/// How many faces there are of each sort: flat, round of one kind or another, freeform.
pub fn counts(r: &Regions) -> [usize; 3] {
    let mut n = [0; 3];
    for f in &r.faces {
        n[match f.shape {
            Some(Kind::Plane { .. }) => 0,
            Some(_) => 1,
            None => 2,
        }] += 1;
    }
    n
}

/// A face's name: its number in the list, what it is and its size.
pub fn named(r: &Regions, i: usize, scale: f64) -> String {
    let f = &r.faces[i];
    let size = size(f, scale);
    let name = tr(what(f));
    match size.is_empty() {
        true => format!("{} {name}", i + 1),
        false => format!("{} {name} {size}", i + 1),
    }
}

pub mod tests {
    use super::*;
    use crate::scans::tests::{block, Dice};
    use nurbix_mesh::scan::Skin;

    /// The mesh of a scan of a bearing block with points `gap` apart and a noise of a tenth of
    /// that, turned some way in space.
    pub fn scanned(gap: f64) -> TriMesh {
        let part = block();
        let mut fine = nurbix_brep::TessParams::for_part(&part);
        fine.deflection = fine.deflection.min(0.03 * gap);
        let mut mesh = nurbix_brep::tessellate_part(&part, &fine).0;
        mesh.weld(1e-6);
        let turn = Xform::rotation_about(Vec3::new(0.36, 0.48, 0.8), 0.6);
        let at = turn.then(&Xform::translation(Vec3::new(20.0, -30.0, 12.0)));
        mesh.vertices.iter_mut().for_each(|v| *v = at.point(*v));
        mesh.normals.clear();
        scan_of(&mesh, gap)
    }

    /// The mesh of a scan of `mesh` with points `gap` apart and a noise of a tenth of that.
    pub fn scan_of(mesh: &TriMesh, gap: f64) -> TriMesh {
        let count = (mesh.surface_area() / (gap * gap)) as usize;
        let mut scan = crate::scans::sampled(mesh, count);
        let ways = scan.normals.clone().unwrap_or_default();
        let mut dice = Dice(9);
        for (p, n) in scan.points.iter_mut().zip(&ways) {
            *p += *n * (0.1 * gap * dice.bell());
        }
        let how = Skin {
            cell: 1.3 * gap,
            smooth: 0.3,
            open: None,
        };
        scan.skin(how).unwrap_or_default()
    }

    #[test]
    fn a_scanned_block_is_put_on_its_axes_and_cut_into_a_sketch() {
        let mesh = scanned(0.6);
        let found = find(&mesh, Seek::default()).unwrap();
        let (even, ties) = found.evened(Some(0.5));
        assert!(ties.any());
        let names: Vec<String> = (0..even.faces.len())
            .map(|i| named(&even, i, 1.0))
            .collect();
        assert!(names[0].starts_with("1 Plane"), "{names:?}");
        let (floor, side) = even.usual_seat().unwrap();
        let (o, x, z) = even.seat(floor, side, None).unwrap();
        let at = seated(o, x, z);
        // on its foot, and its corner at the origin
        let low = (mesh.vertices.iter()).map(|p| at.point(*p));
        let low = low.fold([f64::MAX; 3], |l, p| {
            [l[0].min(p.x), l[1].min(p.y), l[2].min(p.z)]
        });
        assert!(low.iter().all(|d| d.abs() < 0.4), "{low:?}");
        // cut a little above it: lines and circles alone
        let all = outlines(&even, &at, 2, 3.0);
        assert!(!all.is_empty());
        let data = sketch(&all, 2, 3.0, 5.0);
        assert!(data.sk.num_lines() >= 4 && data.sk.num_circles() >= 1);
        assert_eq!(data.sk.num_splines(), 0, "{all:?}");
        // twice as large, twice as far
        let mut twice = at;
        twice.s = 2.0;
        twice.t = at.t * 2.0;
        let large = outlines(&even, &twice, 2, 6.0);
        assert_eq!(large.len(), all.len());
        let long = |o: &[Outline]| -> f64 {
            (o.iter().flat_map(|o| &o.pieces))
                .map(|p| p.ends())
                .map(|(a, b)| (a[0] - b[0]).hypot(a[1] - b[1]))
                .sum()
        };
        assert!((long(&large) - 2.0 * long(&all)).abs() < 1e-6 * long(&large));
    }
}
