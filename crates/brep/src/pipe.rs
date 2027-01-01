//! Tubes swept along a tangent-continuous planar path of lines and circular arcs.

use crate::geom::Frame;
use crate::piping::{tube, Bit};
use crate::profile::Seg2;
use crate::topo::Part;
use crate::xform::Xform;
use nurbix_nurbs::Vec3;
use std::f64::consts::FRAC_PI_2;

#[derive(Debug, PartialEq)]
pub enum PipeError {
    EmptyPath,
    /// Consecutive path segments must join with a common tangent.
    NotTangent,
    /// The tube would overlap itself on the inside of a bend.
    TooTight,
    BadSize,
}

impl std::fmt::Display for PipeError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            PipeError::EmptyPath => "path has no segments",
            PipeError::NotTangent => "path segments must be tangent continuous",
            PipeError::TooTight => "bend radius is smaller than the tube radius",
            PipeError::BadSize => "tube radius / wall thickness invalid",
        })
    }
}

impl std::error::Error for PipeError {}

/// One straight or circular piece of the path with its end stations.
#[derive(Clone, Copy)]
pub(crate) enum Piece {
    Line {
        a: Vec3,
        b: Vec3,
    },
    Arc {
        center: Vec3,
        r: f64,
        a0: f64,
        a1: f64,
    },
}

impl Piece {
    pub(crate) fn start(&self) -> Vec3 {
        match *self {
            Piece::Line { a, .. } => a,
            Piece::Arc { center, r, a0, .. } => center + Vec3::new(a0.cos(), a0.sin(), 0.0) * r,
        }
    }

    pub(crate) fn end(&self) -> Vec3 {
        match *self {
            Piece::Line { b, .. } => b,
            Piece::Arc { center, r, a1, .. } => center + Vec3::new(a1.cos(), a1.sin(), 0.0) * r,
        }
    }

    pub(crate) fn tangent(&self, at_end: bool) -> Vec3 {
        match *self {
            Piece::Line { a, b } => (b - a) * (1.0 / (b - a).length()),
            Piece::Arc { a0, a1, .. } => {
                let a = if at_end { a1 } else { a0 };
                let t = Vec3::new(-a.sin(), a.cos(), 0.0);
                if a1 > a0 {
                    t
                } else {
                    t * -1.0
                }
            }
        }
    }
}

pub(crate) fn pieces(path: &[Seg2]) -> Vec<Piece> {
    let mut out = Vec::new();
    for s in path {
        match *s {
            Seg2::Line { a, b } => out.push(Piece::Line {
                a: Vec3::new(a[0], a[1], 0.0),
                b: Vec3::new(b[0], b[1], 0.0),
            }),
            Seg2::Arc { center, r, a0, a1 } => {
                // pieces of at most 90° keep the torus parameterisation unambiguous
                // (a quarter that is one rounding error over stays one piece)
                let n = (((a1 - a0).abs() / FRAC_PI_2 - 1e-9).ceil() as usize).max(1);
                for k in 0..n {
                    let t0 = a0 + (a1 - a0) * k as f64 / n as f64;
                    let t1 = a0 + (a1 - a0) * (k + 1) as f64 / n as f64;
                    out.push(Piece::Arc {
                        center: Vec3::new(center[0], center[1], 0.0),
                        r,
                        a0: t0,
                        a1: t1,
                    });
                }
            }
        }
    }
    out
}

/// Tube of outer radius `radius` (hollow with wall `wall` when positive) along `path`,
/// drawn in the XY plane. Ends are closed with flat caps.
pub fn pipe_local(path: &[Seg2], radius: f64, wall: f64) -> Result<Part, PipeError> {
    let bits: Vec<Bit> = (pieces(path).into_iter())
        .map(|p| match p {
            Piece::Line { a, b } => Bit::Line { a, b },
            Piece::Arc { center, r, a0, a1 } => Bit::Arc {
                o: center,
                x: Vec3::new(a0.cos(), a0.sin(), 0.0),
                y: Vec3::new(-a0.sin(), a0.cos(), 0.0) * (a1 - a0).signum(),
                r,
                by: (a1 - a0).abs(),
            },
        })
        .collect();
    tube(&bits, radius, wall)
}

/// Like [`pipe_local`] with the path drawn on `plane` (its XY).
pub fn pipe(path: &[Seg2], plane: &Frame, radius: f64, wall: f64) -> Result<Part, PipeError> {
    Ok(pipe_local(path, radius, wall)?.transformed(&Xform::from_frames(&Frame::world(), plane)))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tess::{tessellate_part, TessParams};
    use std::f64::consts::PI;

    fn measure(p: &Part) -> (f64, bool, usize) {
        let (mut m, rep) = tessellate_part(p, &TessParams::for_part(p));
        let v = m.signed_volume();
        m.weld(1e-9);
        (v, m.is_watertight(), rep.failed_faces)
    }

    fn l(a: [f64; 2], b: [f64; 2]) -> Seg2 {
        Seg2::Line { a, b }
    }

    #[test]
    fn straight_pipe_is_a_cylinder_and_hollow_pipe_a_tube() {
        let path = [l([0.0, 0.0], [10.0, 0.0])];
        let (v, wt, bad) = measure(&pipe_local(&path, 2.0, 0.0).unwrap());
        assert_eq!(bad, 0);
        assert!(wt);
        assert!((v - PI * 4.0 * 10.0).abs() / (PI * 40.0) < 5e-3, "{v}");
        let (v, wt, _) = measure(&pipe_local(&path, 2.0, 0.5).unwrap());
        assert!(wt);
        let want = PI * (4.0 - 2.25) * 10.0;
        assert!((v - want).abs() / want < 5e-3, "{v} vs {want}");
    }

    #[test]
    fn bent_pipe_volume_follows_pappus() {
        // line, 270° bend of radius 8 (split into 90° pieces), line out again
        let r = 8.0;
        let path = [
            l([-10.0, -r], [0.0, -r]),
            Seg2::Arc {
                center: [0.0, 0.0],
                r,
                a0: -FRAC_PI_2,
                a1: -FRAC_PI_2 + 1.5 * PI,
            },
        ];
        // arc ends at angle π, i.e. (-8, 0) heading downwards; tangent at its start is +x ✓
        let part = pipe_local(&path, 1.5, 0.0).unwrap();
        let (v, wt, bad) = measure(&part);
        assert_eq!(bad, 0);
        assert!(wt);
        let want = PI * 1.5 * 1.5 * (10.0 + r * 1.5 * PI);
        assert!((v - want).abs() / want < 0.015, "{v} vs {want}");
        // clockwise bends work too
        let cw = [
            l([-5.0, 0.0], [0.0, 0.0]),
            Seg2::Arc {
                center: [0.0, -4.0],
                r: 4.0,
                a0: FRAC_PI_2,
                a1: 0.0,
            },
        ];
        let (v, wt, bad) = measure(&pipe_local(&cw, 1.0, 0.0).unwrap());
        assert_eq!(bad, 0);
        assert!(wt);
        let want = PI * (5.0 + 4.0 * FRAC_PI_2);
        assert!((v - want).abs() / want < 0.015, "cw {v} vs {want}");
    }

    #[test]
    fn bad_paths_are_rejected() {
        assert_eq!(pipe_local(&[], 1.0, 0.0).err(), Some(PipeError::EmptyPath));
        let kink = [l([0.0, 0.0], [5.0, 0.0]), l([5.0, 0.0], [5.0, 5.0])];
        assert_eq!(
            pipe_local(&kink, 1.0, 0.0).err(),
            Some(PipeError::NotTangent)
        );
        let tight = [Seg2::Arc {
            center: [0.0, 0.0],
            r: 1.0,
            a0: 0.0,
            a1: 1.0,
        }];
        assert_eq!(
            pipe_local(&tight, 2.0, 0.0).err(),
            Some(PipeError::TooTight)
        );
        assert_eq!(
            pipe_local(&[l([0.0, 0.0], [1.0, 0.0])], 1.0, 1.0).err(),
            Some(PipeError::BadSize)
        );
    }
}
