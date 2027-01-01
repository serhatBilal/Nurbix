//! Tubes along straight and round stretches in space that run on into one another.

use crate::geom::{Curve, Frame, Surface};
use crate::pipe::PipeError;
use crate::topo::{CoEdge, Edge, Face, Loop, Part};
use nurbix_nurbs::Vec3;
use std::sync::Arc;

/// A straight or a round stretch of a middle line.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Bit {
    Line {
        a: Vec3,
        b: Vec3,
    },
    /// About `o`, from `o + x·r` the way `y` goes, by the angle `by` (rad, of at most half a
    /// turn).
    Arc {
        o: Vec3,
        x: Vec3,
        y: Vec3,
        r: f64,
        by: f64,
    },
}

impl Bit {
    /// The arc of radius `r` round the corner `p` between the ways `into` and `out` it.
    pub fn round(p: Vec3, into: Vec3, out: Vec3, r: f64) -> Bit {
        let by = into.dot(out).clamp(-1.0, 1.0).acos();
        let side = out - into * out.dot(into);
        let side = side * (1.0 / side.length());
        let from = p - into * (r * (0.5 * by).tan());
        Bit::Arc {
            o: from + side * r,
            x: side * -1.0,
            y: into,
            r,
            by,
        }
    }

    /// Its point the share `t` along.
    pub fn at(&self, t: f64) -> Vec3 {
        match *self {
            Bit::Line { a, b } => a + (b - a) * t,
            Bit::Arc { o, x, y, r, by } => {
                let (s, c) = (by * t).sin_cos();
                o + (x * c + y * s) * r
            }
        }
    }

    pub fn start(&self) -> Vec3 {
        self.at(0.0)
    }

    pub fn end(&self) -> Vec3 {
        self.at(1.0)
    }

    /// The way it goes at its start, or at its end.
    pub fn way(&self, end: bool) -> Vec3 {
        match *self {
            Bit::Line { a, b } => (b - a) * (1.0 / (b - a).length()),
            Bit::Arc { x, y, by, .. } => {
                let (s, c) = (if end { by } else { 0.0 }).sin_cos();
                y * c - x * s
            }
        }
    }

    pub fn length(&self) -> f64 {
        match *self {
            Bit::Line { a, b } => (b - a).length(),
            Bit::Arc { r, by, .. } => r * by,
        }
    }

    /// The angle it turns by (rad).
    pub fn turn(&self) -> f64 {
        match *self {
            Bit::Line { .. } => 0.0,
            Bit::Arc { by, .. } => by,
        }
    }
}

fn ring(o: Vec3, way: Vec3, r: f64) -> Arc<Edge> {
    let frame = Frame::new(o, way, Vec3::new(0.0, 0.0, 1.0));
    let p = o + frame.x * r;
    Arc::new(Edge::new(Curve::Circle { frame, radius: r }, p, p, true))
}

fn co(e: &Arc<Edge>, forward: bool) -> CoEdge {
    CoEdge {
        edge: e.clone(),
        forward,
    }
}

/// The tube of outer radius `radius` along `path` (hollow with the wall `wall` where that is
/// more than nothing), its ends cut square. Arcs are of at most a quarter turn each.
pub fn tube(path: &[Bit], radius: f64, wall: f64) -> Result<Part, PipeError> {
    if path.is_empty() {
        return Err(PipeError::EmptyPath);
    }
    if radius <= 1e-9 || wall < 0.0 || wall >= radius {
        return Err(PipeError::BadSize);
    }
    for b in path {
        match *b {
            Bit::Line { a, b } if (b - a).length() < 1e-9 => return Err(PipeError::EmptyPath),
            Bit::Arc { r, .. } if r <= radius + 1e-9 => return Err(PipeError::TooTight),
            _ => {}
        }
    }
    for w in path.windows(2) {
        let (t0, t1) = (w[0].way(true), w[1].way(false));
        if (w[0].end() - w[1].start()).length() > 1e-6
            || t0.cross(t1).length() > 1e-6
            || t0.dot(t1) <= 0.0
        {
            return Err(PipeError::NotTangent);
        }
    }
    let hollow = wall > 0.0;
    let inner_r = radius - wall;
    let mut stations: Vec<(Vec3, Vec3)> = path.iter().map(|b| (b.start(), b.way(false))).collect();
    stations.extend(path.last().map(|b| (b.end(), b.way(true))));
    let rings =
        |r: f64| -> Vec<Arc<Edge>> { stations.iter().map(|&(o, t)| ring(o, t, r)).collect() };
    let outer = rings(radius);
    let inner = if hollow { rings(inner_r) } else { Vec::new() };
    let up = Vec3::new(0.0, 0.0, 1.0);

    let mut faces = Vec::new();
    for (i, b) in path.iter().enumerate() {
        for (rr, edges, outward) in [(radius, &outer, true), (inner_r, &inner, false)] {
            if !outward && !hollow {
                continue;
            }
            let surface = match *b {
                Bit::Line { a, b } => Surface::Cylinder {
                    frame: Frame::new(a, b - a, up),
                    radius: rr,
                },
                Bit::Arc { o, x, y, r, by } => {
                    let (s, c) = (0.5 * by).sin_cos();
                    Surface::Torus {
                        frame: Frame::new(o, x.cross(y), x * c + y * s),
                        major: r,
                        minor: rr,
                    }
                }
            };
            // the rings turn about the path: seen from outside the solid the outer wall lies
            // ahead of a ring run that way, the inner wall behind it
            faces.push(Face {
                surface,
                same_sense: outward,
                loops: vec![
                    Loop {
                        coedges: vec![co(&edges[i], outward)],
                    },
                    Loop {
                        coedges: vec![co(&edges[i + 1], !outward)],
                    },
                ],
            });
        }
    }
    for (k, sign) in [(0, -1.0), (path.len(), 1.0)] {
        let (o, t) = stations[k];
        let fwd = sign > 0.0;
        let mut loops = vec![Loop {
            coedges: vec![co(&outer[k], fwd)],
        }];
        if hollow {
            loops.push(Loop {
                coedges: vec![co(&inner[k], !fwd)],
            });
        }
        faces.push(Face {
            surface: Surface::Plane(Frame::new(o, t * sign, up)),
            same_sense: true,
            loops,
        });
    }
    Ok(Part {
        name: "pipe".into(),
        faces,
        ..Default::default()
    })
}
