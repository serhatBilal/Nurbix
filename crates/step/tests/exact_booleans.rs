//! Booleans of parts met in the sweeps (PLAN 161) that once fell to the mesh, read from the
//! STEP files in `tests/data` (the two operands of each, as written when it fell): each now made
//! on the faces for all three operations, closed, and their volumes agreeing with the operands'
//! (union + intersection = both, difference + intersection = the first), to a hundredth of the
//! smaller operand.
use nurbix_brep::{tessellate_part, Part, TessParams};
use nurbix_mesh::csg::BoolOp;

fn read(name: &str) -> Part {
    let path = format!("{}/tests/data/{name}", env!("CARGO_MANIFEST_DIR"));
    nurbix_step::read_step(&std::fs::read_to_string(path).unwrap())
        .unwrap()
        .parts
        .remove(0)
}

fn volume(p: &Part, what: &str) -> f64 {
    let size = p.bounds().map_or(1.0, |(l, h)| (h - l).length());
    let params = TessParams {
        deflection: size * 2e-5,
        max_angle: 0.05,
        refine: true,
    };
    let (mut m, rep) = tessellate_part(p, &params);
    m.weld(size * 1e-7);
    assert!(rep.failed_faces == 0 && m.is_watertight(), "{what}: open");
    m.signed_volume()
}

/// No face has an edge in two of its loops: the face on both sides of it (a seam is walked
/// both ways within one loop).
fn no_edge_between_loops(p: &Part, what: &str) {
    for (i, f) in p.faces.iter().enumerate() {
        for (j, l) in f.loops.iter().enumerate() {
            for m in &f.loops[j + 1..] {
                assert!(
                    !l.coedges.iter().any(|c| m
                        .coedges
                        .iter()
                        .any(|d| std::sync::Arc::ptr_eq(&c.edge, &d.edge))),
                    "{what}: face {i} has an edge in two loops"
                );
            }
        }
    }
}

/// The difference and the intersection only (the union of solids that only touch along an
/// edge is no manifold solid, and is refused so): difference + intersection = the first.
fn exact_cut(name: &str) {
    let (a, b) = (
        read(&format!("{name}.a.step")),
        read(&format!("{name}.b.step")),
    );
    let r = |op| match nurbix_brep::exact::boolean_exact(&a, &b, op) {
        Ok(p) => {
            no_edge_between_loops(&p, &format!("{name} {op:?}"));
            volume(&p, &format!("{name} {op:?}"))
        }
        Err(e) => panic!("{name} {op:?}: not made on the faces ({e:?})"),
    };
    let (va, vb) = (volume(&a, name), volume(&b, name));
    let (s, i) = (r(BoolOp::Subtract), r(BoolOp::Intersect));
    assert!(
        (s + i - va).abs() < 1e-2 * va.min(vb),
        "{name}: difference {s} + intersection {i} vs {va}"
    );
}

fn exact(name: &str) {
    let (a, b) = (
        read(&format!("{name}.a.step")),
        read(&format!("{name}.b.step")),
    );
    let r = |op| match nurbix_brep::exact::boolean_exact(&a, &b, op) {
        Ok(p) => {
            no_edge_between_loops(&p, &format!("{name} {op:?}"));
            volume(&p, &format!("{name} {op:?}"))
        }
        Err(e) => panic!("{name} {op:?}: not made on the faces ({e:?})"),
    };
    let (va, vb) = (volume(&a, name), volume(&b, name));
    let (u, s, i) = (r(BoolOp::Union), r(BoolOp::Subtract), r(BoolOp::Intersect));
    let tol = 1e-2 * va.min(vb);
    assert!(
        (u + i - va - vb).abs() < tol,
        "{name}: union {u} + intersection {i} vs {va} + {vb}"
    );
    assert!(
        (s + i - va).abs() < tol,
        "{name}: difference {s} + intersection {i} vs {va}"
    );
}

/// A chamfer's cutter whose slanted face holds an edge of the part, the edge ending at a
/// re-entrant corner of the part's face: the curve where that face meets the slanted one runs
/// along the edge and on past its end inside the face. The stretch along the edge is the edge
/// (it was a cut of its own as well, the two overlapping, and the walk round the face found two
/// ways on where they met).
#[test]
fn a_cut_running_on_from_an_edge_lying_on_the_other_face() {
    exact("runs_on_along_edge");
}

/// A round's cutter put on a part, a curve leaving an edge that lies on the other face just
/// where the curve ends: the vertex put at the edge's end (as above) and the curve's end are
/// one, and the stretch between them nothing, not a cut too small to follow.
#[test]
fn a_cut_leaving_a_lying_edge_where_it_ends() {
    exact("ends_on_edge_end");
}

/// A round's cutter for the lower end of an edge already rounded above: the cutter's round
/// face and the part's coincide over a strip, and the cutter's top rim, lying on the part's
/// round, was put on it as a cut with the face kept on both sides; it is joined over (it was
/// left in, the face's two loops walking it both ways, and the next boolean refused it).
#[test]
fn a_rim_lying_where_two_rounds_coincide_is_no_edge() {
    exact("round_on_round");
}

/// A round's cutter put to an edge whose end a round and a chamfer meet at: where the
/// cutter's curve leaves a corner of the round tangent to the round's edge, the curve fitted
/// through it lies off the true one by less than the tolerance, out of the face a little at
/// first; the walk round the face took that for the way the cut turns, and went round the
/// sliver between them twice. Edges leaving together are told apart only where they part by
/// more than the tolerance.
#[test]
fn a_cut_leaving_tangent_to_a_faces_edge() {
    exact_cut("cut_tangent_to_edge");
}

/// A round's cutter along an edge of a top with a ball's dent in it near the edge: the cut
/// over the dent leaves its rim tangent to it at both ends, and the walk round the dent
/// turns right back there, by an angle less than a fitted curve's error tells (as above).
#[test]
fn a_cut_turning_right_back_at_a_tangent_end() {
    exact("cut_cusp_on_dent");
}

/// A box set askew on a block, an edge of it coming through the block's top just inside the
/// top's front edge: where the box's bottom meets the top runs only from there to the front
/// edge, shorter than the tracer's grid. A start found on the grid, put on both surfaces from
/// the grid point's foot on the other, slid along the curve out of that stretch, and the
/// curve was missed (it is put again from the crossing's own foot); the walk round the top
/// then found the box on both sides of one piece.
#[test]
fn a_short_cut_between_a_corner_and_an_edge() {
    exact("short_cut_by_corner");
}

/// A concave round's cutter in a notch cut into a cylinder: the cutter rolls on a face of the
/// notch, so the curve where it meets the cylinder runs along the edge between the cylinder
/// and that face for a short stretch, the two meeting tangent. That stretch is the edge's
/// piece, lying on the cutter's round (it was a cut of its own as well, the walk round the
/// cylinder caught in the sliver between them); on the round it is a spur, walked out and
/// back, and goes. (The cylinder's face, its rim notched, also had its band's seam joined
/// across the notch at one fineness, the triangles spilling over it.)
#[test]
fn a_round_touching_an_edge_along_a_stretch() {
    exact("round_touching_an_edge");
}

/// A box cut into a cylinder, where the box meets the cylinder crossing the cylinder's seam
/// (no edge: its face is a band all round). A start of the tracer put there falls on the
/// line the band's outline is cut open along, and once counted as outside: the curve was cut
/// in two there, its end on no edge.
#[test]
fn a_cut_crossing_a_cylinders_seam() {
    exact("cut_ends_on_seam");
}
