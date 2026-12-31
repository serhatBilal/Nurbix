//! Modelled screw threads: the groove of the ISO 68-1 basic profile (60°, `H = √3/2 · P`)
//! swept along a helix, to be subtracted from a shaft (an external thread) or from the wall of
//! a hole (an internal thread). After the thread feature of cadrs
//! (`cadrs_core/src/thread.rs`, MIT or Apache-2.0).
//!
//! - **External** (`d` the major diameter): the groove runs from just outside the shaft down
//!   to the basic minor diameter `d − 5H/4`, where its flat is `P/4` wide.
//! - **Internal** (`D` the major diameter): from just inside the hole (its tap drill, about
//!   `D − P`) out to `D`, where its flat is `P/8` wide.
//!
//! The thread starts a pitch outside the end it is cut from, so that it runs out of it.

use crate::geom::Frame;
use crate::helix::{helix_sweep, HelixError};
use crate::profile::{Loop2, Profile, Seg2};
use crate::topo::Part;
use nurbix_nurbs::Vec3;

/// ISO 261 coarse pitches of the metric sizes M1 to M64 (mm): `(major diameter, pitch)`.
pub const ISO_COARSE: [(f64, f64); 26] = [
    (1.0, 0.25),
    (1.2, 0.25),
    (1.6, 0.35),
    (2.0, 0.4),
    (2.5, 0.45),
    (3.0, 0.5),
    (4.0, 0.7),
    (5.0, 0.8),
    (6.0, 1.0),
    (8.0, 1.25),
    (10.0, 1.5),
    (12.0, 1.75),
    (14.0, 2.0),
    (16.0, 2.0),
    (18.0, 2.5),
    (20.0, 2.5),
    (22.0, 2.5),
    (24.0, 3.0),
    (27.0, 3.0),
    (30.0, 3.5),
    (33.0, 3.5),
    (36.0, 4.0),
    (42.0, 4.5),
    (48.0, 5.0),
    (56.0, 5.5),
    (64.0, 6.0),
];

/// The coarse pitch of the metric size nearest `d`.
pub fn coarse_pitch(d: f64) -> f64 {
    ISO_COARSE
        .iter()
        .min_by(|a, b| (a.0 - d).abs().total_cmp(&(b.0 - d).abs()))
        .map_or(1.0, |s| s.1)
}

#[derive(Debug, PartialEq)]
pub enum ThreadError {
    /// A size, pitch or length that is not positive.
    BadSize,
    /// The shaft is thinner than the thread's minor diameter, or thicker than its major one;
    /// the hole wider than the major diameter, or narrower than the minor one.
    WrongCylinder,
    Helix(HelixError),
}

impl std::fmt::Display for ThreadError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            ThreadError::BadSize => f.write_str("the thread's diameter, pitch and length must be positive"),
            ThreadError::WrongCylinder => f.write_str(
                "the cylinder does not fit the thread (a shaft at the major diameter, a hole at the tap drill)",
            ),
            ThreadError::Helix(e) => write!(f, "{e}"),
        }
    }
}

/// The groove's section in the plane through the axis: x the distance from the axis, y along
/// it, centred on y = 0 (a closed counter-clockwise quadrilateral); `r` is the radius of the
/// cylinder it is cut into.
pub fn groove(d: f64, p: f64, r: f64, external: bool) -> Result<[[f64; 2]; 4], ThreadError> {
    if !(d > 0.0 && p > 0.0 && r > 0.0) {
        return Err(ThreadError::BadSize);
    }
    let h = 3f64.sqrt() / 2.0 * p;
    let tan30 = 1.0 / 3f64.sqrt();
    // no wider than this, or neighbouring turns would meet
    let widest = 0.48 * p;
    if external {
        let root = d / 2.0 - 5.0 * h / 8.0;
        let half = |rr: f64| p / 8.0 + (rr - root) * tan30;
        let reach = root + (widest - p / 8.0) / tan30;
        let top = (r.max(d / 2.0) + 0.05 * p).min(reach);
        if r <= root + 1e-6 || top <= r + 1e-6 {
            return Err(ThreadError::WrongCylinder);
        }
        let w = half(top);
        Ok([[root, -p / 8.0], [top, -w], [top, w], [root, p / 8.0]])
    } else {
        let root = d / 2.0;
        let half = |rr: f64| p / 16.0 + (root - rr) * tan30;
        let reach = root - (widest - p / 16.0) / tan30;
        let minor = d / 2.0 - 5.0 * h / 8.0;
        let bottom = (r.min(minor) - 0.1 * p).max(reach);
        if r >= root - 1e-6 || bottom >= r - 1e-6 || bottom <= 0.0 {
            return Err(ThreadError::WrongCylinder);
        }
        let w = half(bottom);
        Ok([
            [bottom, -w],
            [root, -p / 16.0],
            [root, p / 16.0],
            [bottom, w],
        ])
    }
}

/// The solid to subtract for a thread on the cylinder of radius `r` about the axis through
/// `start` along unit `dir` (from the end the thread is cut from into the cylinder), `x` square
/// to it: of major diameter `d` and pitch `p`, `length` long from `start`.
#[allow(clippy::too_many_arguments)]
pub fn thread_tool(
    start: Vec3,
    dir: Vec3,
    x: Vec3,
    r: f64,
    d: f64,
    p: f64,
    length: f64,
    external: bool,
) -> Result<Part, ThreadError> {
    if !(length > 0.0 && p > 0.0) {
        return Err(ThreadError::BadSize);
    }
    let section = groove(d, p, r, external)?;
    // a pitch before the end, to the length (less half the groove, so that the full thread is
    // as long as asked)
    let run_in = p;
    let height = run_in + length - p / 2.0;
    let turns = height / p;
    let dir = dir * (1.0 / dir.length());
    let x = x - dir * x.dot(dir);
    let x = x * (1.0 / x.length());
    // the section's plane: its x outwards, its y along the axis
    let plane = Frame {
        o: start - dir * run_in,
        x,
        y: dir,
        z: x.cross(dir),
    };
    let segs = (0..4)
        .map(|i| Seg2::Line {
            a: section[i],
            b: section[(i + 1) % 4],
        })
        .collect();
    let profile = Profile {
        outer: Loop2 { segs },
        holes: Vec::new(),
    };
    let mut part = helix_sweep(&profile, &plane, p, turns).map_err(ThreadError::Helix)?;
    part.name = "thread".into();
    Ok(part)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::boolean::boolean;
    use crate::exact::boolean_exact;
    use crate::massprops::mass_props;
    use crate::primitives::cylinder_part;
    use crate::tess::{tessellate_part, tessellate_part_tagged, TessParams};
    use nurbix_mesh::csg::BoolOp;

    fn measured(p: &Part) -> (f64, bool) {
        let (mut m, rep) = tessellate_part(p, &TessParams::for_part(p));
        assert_eq!(rep.failed_faces, 0, "{:?}", rep.failures);
        let v = m.signed_volume();
        let diag = m.bounds().map_or(1.0, |(a, b)| (b - a).length());
        m.weld(1e-7 * diag);
        (v, m.is_watertight())
    }

    /// The groove's `2π ∫ x dA` over the part of it inside `limit` (external: x ≤ r).
    fn swept_per_turn(sec: &[[f64; 2]; 4], r: f64, external: bool) -> f64 {
        // clip the quadrilateral to x ≤ r (external) or x ≥ r (internal), then Green's theorem
        let inside = |q: [f64; 2]| if external { q[0] <= r } else { q[0] >= r };
        let mut poly: Vec<[f64; 2]> = Vec::new();
        for i in 0..4 {
            let (a, b) = (sec[i], sec[(i + 1) % 4]);
            if inside(a) {
                poly.push(a);
            }
            if inside(a) != inside(b) {
                let t = (r - a[0]) / (b[0] - a[0]);
                poly.push([r, a[1] + (b[1] - a[1]) * t]);
            }
        }
        // ∫ x dA = Σ (x_i + x_j)(x_i y_j − x_j y_i) / 6
        let n = poly.len();
        let mut s = 0.0;
        for i in 0..n {
            let (a, b) = (poly[i], poly[(i + 1) % n]);
            s += (a[0] + b[0]) * (a[0] * b[1] - b[0] * a[1]) / 6.0;
        }
        std::f64::consts::TAU * s.abs()
    }

    #[test]
    fn an_m10_thread_on_a_shaft_takes_its_groove_out_turn_by_turn() {
        // a shaft d 10, 30 long along z; the thread from its top end, 15 long
        let shaft = cylinder_part(5.0, 30.0);
        let (d, p) = (10.0, coarse_pitch(10.0));
        assert_eq!(p, 1.5);
        let tool = thread_tool(
            Vec3::new(0.0, 0.0, 30.0),
            Vec3::new(0.0, 0.0, -1.0),
            Vec3::new(1.0, 0.0, 0.0),
            5.0,
            d,
            p,
            15.0,
            true,
        )
        .unwrap();
        let cut = boolean(&shaft, &tool, BoolOp::Subtract).expect("cut");
        let (v, closed) = measured(&cut);
        assert!(closed);
        let full = std::f64::consts::PI * 25.0 * 30.0;
        // the groove inside the shaft swept over the turns within it (run out at the top
        // end, half a groove short at the bottom)
        let sec = groove(d, p, 5.0, true).unwrap();
        let per_turn = swept_per_turn(&sec, 5.0, true);
        let removed = full - v;
        let turns = 15.0 / p;
        assert!(
            (removed - per_turn * turns).abs() < 0.05 * per_turn * turns,
            "removed {removed}, about {}",
            per_turn * turns
        );
    }

    #[test]
    fn an_m10_thread_in_a_tapped_hole_cuts_out_to_the_major_diameter() {
        // a 30 × 30 × 20 block with a tap drill hole (8.5) through it along z
        let block = crate::primitives::box_part(30.0, 30.0, 20.0);
        let drill = crate::primitives::cylinder_part(4.25, 40.0).transformed(
            &crate::xform::Xform::translation(Vec3::new(15.0, 15.0, -10.0)),
        );
        let holed = boolean(&block, &drill, BoolOp::Subtract).expect("hole");
        let (v0, _) = measured(&holed);
        let (d, p) = (10.0, 1.5);
        let tool = thread_tool(
            Vec3::new(15.0, 15.0, 20.0),
            Vec3::new(0.0, 0.0, -1.0),
            Vec3::new(1.0, 0.0, 0.0),
            4.25,
            d,
            p,
            20.0,
            false,
        )
        .unwrap();
        let cut = boolean(&holed, &tool, BoolOp::Subtract).expect("cut");
        let (v, closed) = measured(&cut);
        assert!(closed);
        let sec = groove(d, p, 4.25, false).unwrap();
        // the groove ends half a pitch short of the bottom
        let want = swept_per_turn(&sec, 4.25, false) * (20.0 - p / 2.0) / p;
        assert!(
            ((v0 - v) - want).abs() < 0.05 * want,
            "removed {}, about {want}",
            v0 - v
        );
    }

    #[test]
    fn grooves_fit_the_iso_profile_and_refuse_cylinders_that_do_not() {
        let (d, p) = (10.0, 1.5);
        let h = 3f64.sqrt() / 2.0 * p;
        let ext = groove(d, p, 5.0, true).unwrap();
        // the root at the minor diameter, P/4 wide
        assert!((ext[0][0] - (d / 2.0 - 5.0 * h / 8.0)).abs() < 1e-12);
        assert!((ext[3][1] - ext[0][1] - p / 4.0).abs() < 1e-12);
        let int = groove(d, p, (d - p) / 2.0, false).unwrap();
        assert!(
            (int[1][0] - d / 2.0).abs() < 1e-12 && (int[2][1] - int[1][1] - p / 8.0).abs() < 1e-12
        );
        assert_eq!(groove(d, p, 3.0, true), Err(ThreadError::WrongCylinder));
        assert_eq!(groove(d, p, 5.5, false), Err(ThreadError::WrongCylinder));
        assert_eq!(groove(d, 0.0, 5.0, true), Err(ThreadError::BadSize));
    }

    #[test]
    fn a_thread_of_whole_or_half_turns_is_cut_like_any_other() {
        // (its helix has its ends and its middles in line)
        let (d, p) = (16.0, 2.0);
        let (x, z) = (Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 1.0));
        let rod = cylinder_part(0.5 * d, 70.0);
        let gone = |long: f64| {
            let tool = thread_tool(Vec3::ZERO, z, x, 0.5 * d, d, p, long, true).unwrap();
            for ce in tool
                .faces
                .iter()
                .flat_map(|f| &f.loops)
                .flat_map(|l| &l.coedges)
            {
                let n = ce.edge.polyline(0.01).len();
                assert!(n == 2 || n as f64 > 16.0 * long / p, "{n} points");
            }
            let cut = boolean(&rod, &tool, BoolOp::Subtract).unwrap();
            let (v, closed) = measured(&cut);
            assert!(closed, "{long}");
            measured(&rod).0 - v
        };
        // 31, 31.5 and 32 turns, each of its groove
        let [a, b, c] = [61.0, 62.0, 63.0].map(gone);
        for (more, long) in [(b, 62.0), (c, 63.0)] {
            assert!((more / a - long / 61.0).abs() < 0.01, "{a} {more}");
        }
    }

    #[test]
    fn a_rod_is_threaded_from_both_ends() {
        // (its first groove winds the rod's outline many turns on: the second is cut in what
        // lies beyond them)
        let (d, p) = (12.0, 1.75);
        let (x, z) = (Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 1.0));
        let rod = cylinder_part(0.5 * d, 80.0);
        let low = thread_tool(Vec3::ZERO, z, x, 0.5 * d, d, p, 12.0, true).unwrap();
        let high = thread_tool(z * 80.0, z * -1.0, x, 0.5 * d, d, p, 30.0, true).unwrap();
        let cut = |a: &Part, b: &Part| boolean_exact(a, b, BoolOp::Subtract).unwrap();
        // (measured on the faces themselves: the triangles' own error is as large as the bound)
        let volume = |part: &Part| {
            assert!(measured(part).1);
            let (m, tags, _) = tessellate_part_tagged(part, &TessParams::for_part(part));
            mass_props(part, &m, &tags).volume
        };
        let gone = |part: &Part| volume(&rod) - volume(part);
        let (one, other) = (cut(&rod, &low), cut(&rod, &high));
        for f in &one.faces {
            if let crate::Surface::Cylinder { .. } = &f.surface {
                let outline = crate::tess::face_outline(f, 0.01).unwrap();
                for (h, within) in [(-1.0, false), (15.0, true), (45.0, true), (81.0, false)] {
                    let q = Vec3::new(0.5 * d * 0.6, 0.5 * d * 0.8, h);
                    assert_eq!(crate::tess::outline_contains(f, &outline, q), within, "{h}");
                }
            }
        }
        let both = gone(&one) + gone(&other);
        for part in [cut(&one, &high), cut(&other, &low)] {
            assert_eq!(part.faces.len(), 11);
            assert!(
                (gone(&part) / both - 1.0).abs() < 1e-5,
                "{} {both}",
                gone(&part)
            );
        }
    }
}
