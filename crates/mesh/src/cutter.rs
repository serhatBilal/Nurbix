//! A tool that may lean any way, as a solid of revolution, and how near it comes to a mesh.
//!
//! The tool is a few drums on one axis (its cutting end, its shank, its holder), each a convex
//! body: how far a point lies outside one is a convex function that changes no faster than the
//! point moves. So over a triangle it is nowhere less than what its value and slope at the
//! middle promise at the corners, and halving the triangles that promise less finds the
//! nearest place to any precision, whatever the shape of the tool's end.

use crate::render::{Bvh, Tri};
use crate::stock::{Shape, Tool};
use crate::TriMesh;
use nurbix_nurbs::Vec3;

/// A round body on the tool's axis between two heights above the tip, its lower rim rounded or
/// its lower end a point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Drum {
    pub from: f64,
    pub to: f64,
    pub radius: f64,
    pub corner: f64,
    /// Half of a drill point's angle (radians; 0: no point).
    pub point: f64,
}

impl Drum {
    /// How far a point `r` off the axis at the height `h` lies outside (under 0: inside; past
    /// the top's rim less than it is), and how that grows with `r` and `h`.
    pub fn off(&self, r: f64, h: f64) -> (f64, [f64; 2]) {
        if self.point > 0.0 {
            let (s, c) = self.point.sin_cos();
            let low = [
                (r - self.radius, [1.0, 0.0]),
                (r * c - (h - self.from) * s, [c, -s]),
                (h - self.to, [0.0, 1.0]),
            ];
            return low
                .into_iter()
                .fold(low[0], |a, b| if b.0 > a.0 { b } else { a });
        }
        let c = self.corner;
        let (a, b) = (r - (self.radius - c), self.from + c - h);
        let low = if a > 0.0 && b > 0.0 {
            let l = a.hypot(b);
            (l - c, [a / l, -b / l])
        } else if a > b {
            (a - c, [1.0, 0.0])
        } else {
            (b - c, [0.0, -1.0])
        };
        if h - self.to > low.0 {
            (h - self.to, [0.0, 1.0])
        } else {
            low
        }
    }
}

/// Where a tool stands: its tip, and the unit vector from there up its shank.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pose {
    pub at: Vec3,
    pub axis: Vec3,
}

impl Pose {
    /// Between two poses: the tip on the line between theirs, the axis turned evenly.
    pub fn between(&self, to: &Pose, f: f64) -> Pose {
        Pose {
            at: self.at + (to.at - self.at) * f,
            axis: slerp(self.axis, to.axis, f),
        }
    }

    /// The tool drawn back along its axis.
    pub fn up(&self, by: f64) -> Pose {
        Pose {
            at: self.at + self.axis * by,
            axis: self.axis,
        }
    }

    /// The farthest any point of the tool up to `long` above its tip goes from here to `to`.
    pub fn apart(&self, to: &Pose, long: f64) -> f64 {
        let tip = to.at - self.at;
        (tip.length()).max((tip + (to.axis - self.axis) * long).length())
    }
}

/// The angle between two unit vectors.
pub fn angle(a: Vec3, b: Vec3) -> f64 {
    a.cross(b).length().atan2(a.dot(b))
}

/// The unit vector `f` of the way from `a` to `b` round the angle between them.
pub fn slerp(a: Vec3, b: Vec3, f: f64) -> Vec3 {
    let t = angle(a, b);
    if t < 1e-9 {
        return unit(a + (b - a) * f);
    }
    if t > std::f64::consts::PI - 1e-6 {
        // (opposite: round by way of any direction square to both)
        let side = square(a);
        return if f < 0.5 {
            slerp(a, side, 2.0 * f)
        } else {
            slerp(side, b, 2.0 * f - 1.0)
        };
    }
    unit(a * ((1.0 - f) * t).sin() + b * (f * t).sin())
}

pub fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.length().max(1e-300))
}

/// A unit vector square to `a`.
pub fn square(a: Vec3) -> Vec3 {
    let e = if a.x.abs() < 0.6 {
        Vec3::new(1.0, 0.0, 0.0)
    } else {
        Vec3::new(0.0, 1.0, 0.0)
    };
    unit(a.cross(e))
}

/// How long a holder is taken to be: past it nothing is known of the machine.
const HOLDER: f64 = 100.0;

/// A tool's drums.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Body {
    /// What cuts: from the tip to the end of the flutes (or of the tool).
    pub cuts: Drum,
    pub shank: Option<Drum>,
    pub holder: Option<Drum>,
}

impl Body {
    pub fn new(t: &Tool) -> Body {
        let r = 0.5 * t.diameter;
        let (corner, point) = match t.shape {
            Shape::Flat => (0.0, 0.0),
            Shape::Ball => (r, 0.0),
            Shape::Bull(c) => (c.clamp(0.0, r), 0.0),
            Shape::Point(a) => (0.0, (0.5 * a).to_radians().clamp(0.05, 1.57)),
        };
        let long = if t.reach > 0.0 {
            t.reach
        } else {
            t.flute.max(4.0 * t.diameter)
        };
        let flute = if t.flute > 0.0 {
            t.flute.min(long)
        } else {
            long
        };
        let drum = |from: f64, to: f64, radius: f64, corner: f64| Drum {
            from,
            to,
            radius,
            corner,
            point: 0.0,
        };
        Body {
            cuts: Drum {
                point,
                ..drum(0.0, flute, r, corner)
            },
            shank: (flute < long).then(|| drum(flute, long, r, 0.0)),
            holder: (t.reach > 0.0 && t.holder > 0.0)
                .then(|| drum(t.reach, t.reach + HOLDER, 0.5 * t.holder, 0.0)),
        }
    }

    /// How far above its tip the tool ends in its holder.
    pub fn long(&self) -> f64 {
        self.shank.unwrap_or(self.cuts).to
    }
}

/// How far a point lies outside a drum of a tool that stands at `pose`, and which way that
/// grows.
fn off(d: &Drum, pose: &Pose, p: Vec3) -> (f64, Vec3) {
    let v = p - pose.at;
    let h = v.dot(pose.axis);
    let out = v - pose.axis * h;
    let r = out.length();
    let (f, g) = d.off(r, h);
    let out = if r > 1e-12 {
        out * (1.0 / r)
    } else {
        Vec3::ZERO
    };
    (f, out * g[0] + pose.axis * g[1])
}

/// What a tool must not cut into.
pub struct Keep(Bvh);

impl Keep {
    pub fn new(m: &TriMesh) -> Keep {
        let tris = (0..m.triangles.len()).map(|t| Tri {
            v: m.triangle_vertices(t),
            n: None,
            obj: t as u32,
        });
        // (a sliver without an area has nothing its neighbours have not)
        let flat = |t: &Tri| (t.v[1] - t.v[0]).cross(t.v[2] - t.v[0]).length() > 1e-14;
        Keep(Bvh::new(tris.filter(flat).collect()))
    }

    pub fn is_empty(&self) -> bool {
        self.0.tris.is_empty()
    }

    /// The nearest the mesh comes to the drum of a tool at `pose`, where that is nearer than
    /// `within`: how far outside the drum it is there (under 0: as deep inside), to a
    /// thousandth, and where. `any`: the first place found will do.
    pub fn nearest(&self, d: &Drum, pose: &Pose, within: f64, any: bool) -> Option<(f64, Vec3)> {
        const EPS: f64 = 1e-3;
        let nodes = &self.0.nodes;
        if nodes.is_empty() {
            return None;
        }
        let mut best = (within, None::<Vec3>);
        let mut stack: Vec<u32> = vec![0];
        let mut parts: Vec<[Vec3; 3]> = Vec::new();
        while let Some(i) = stack.pop() {
            let n = &nodes[i as usize];
            let (c, half) = (
                (n.bound.lo + n.bound.hi) * 0.5,
                (n.bound.hi - n.bound.lo) * 0.5,
            );
            let (f, g) = off(d, pose, c);
            // (no less anywhere in the box, by its slope there)
            let least = f - g.x.abs() * half.x - g.y.abs() * half.y - g.z.abs() * half.z;
            if least >= best.0 {
                continue;
            }
            if n.count & 0x8000_0000 != 0 {
                stack.extend([n.left, n.count & 0x7fff_ffff]);
                continue;
            }
            for t in &self.0.tris[n.left as usize..(n.left + n.count) as usize] {
                parts.push(t.v);
                while let Some([a, b, c]) = parts.pop() {
                    let m = (a + b + c) / 3.0;
                    let (f, g) = off(d, pose, m);
                    if f < best.0 {
                        best = (f, Some(m));
                        if any {
                            return Some((f, m));
                        }
                    }
                    let low = [a, b, c]
                        .map(|v| g.dot(v - m))
                        .into_iter()
                        .fold(0.0, f64::min);
                    if f + low >= best.0 - EPS {
                        continue;
                    }
                    let (ab, bc, ca) = ((a - b).length(), (b - c).length(), (c - a).length());
                    let widest = ab.max(bc).max(ca);
                    if widest < 1e-5 {
                        continue;
                    }
                    let (a, b, c) = match widest {
                        w if w == ab => (a, b, c),
                        w if w == bc => (b, c, a),
                        _ => (c, a, b),
                    };
                    let mid = (a + b) * 0.5;
                    // (the half that promises less is looked into first)
                    let (fa, fb) = (g.dot(a - m), g.dot(b - m));
                    if fa < fb {
                        parts.extend([[mid, b, c], [a, mid, c]]);
                    } else {
                        parts.extend([[a, mid, c], [mid, b, c]]);
                    }
                }
            }
        }
        best.1.map(|p| (best.0, p))
    }

    /// Whether the tool stands clear at `pose`: its cutting end no more than `bite` inside the
    /// mesh, its shank and holder no nearer than `room`.
    pub fn free(&self, b: &Body, pose: &Pose, bite: f64, room: f64) -> bool {
        let near =
            |d: &Option<Drum>| d.is_some_and(|d| self.nearest(&d, pose, room, true).is_some());
        !near(&b.holder) && !near(&b.shank) && self.nearest(&b.cuts, pose, -bite, true).is_none()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::shapes::cuboid;

    fn tool(shape: Shape) -> Tool {
        Tool {
            shape,
            diameter: 6.0,
            flute: 12.0,
            reach: 30.0,
            holder: 20.0,
        }
    }

    #[test]
    fn how_near_a_leaning_tool_is_agrees_with_a_dense_search() {
        // a block 40 × 30 × 10 from the origin up
        let m = cuboid(40.0, 30.0, 10.0);
        let keep = Keep::new(&m);
        let mut dots = Vec::new();
        for t in 0..m.triangles.len() {
            let [a, b, c] = m.triangle_vertices(t);
            let n = 240;
            for i in 0..=n {
                for j in 0..=n - i {
                    let (u, v) = (i as f64 / n as f64, j as f64 / n as f64);
                    dots.push(a + (b - a) * u + (c - a) * v);
                }
            }
        }
        let shapes = [
            Shape::Ball,
            Shape::Flat,
            Shape::Bull(1.0),
            Shape::Point(118.0),
        ];
        for (k, shape) in shapes.into_iter().enumerate() {
            let body = Body::new(&tool(shape));
            for s in 0..12 {
                let f = |a: f64| ((s + 5 * k) as f64 * a).sin();
                let pose = Pose {
                    at: Vec3::new(
                        20.0 + 25.0 * f(1.3),
                        15.0 + 18.0 * f(2.1),
                        9.0 + 4.0 * f(0.7),
                    ),
                    axis: unit(Vec3::new(f(3.1), f(1.7), 1.1)),
                };
                for d in [Some(body.cuts), body.shank, body.holder]
                    .into_iter()
                    .flatten()
                {
                    let want = (dots.iter())
                        .map(|p| off(&d, &pose, *p).0)
                        .fold(f64::MAX, f64::min);
                    let (got, at) = keep.nearest(&d, &pose, f64::MAX, false).unwrap();
                    assert!((off(&d, &pose, at).0 - got).abs() < 1e-9);
                    // (the dots miss the very nearest by a little, the search by a thousandth)
                    assert!(
                        got < want + 1.1e-3 && got > want - 0.1,
                        "{shape:?} {s}: {got} {want}"
                    );
                }
            }
        }
    }

    #[test]
    fn a_ball_touches_where_it_should() {
        let keep = Keep::new(&cuboid(40.0, 30.0, 10.0));
        let body = Body::new(&tool(Shape::Ball));
        let axis = unit(Vec3::new(0.5, 0.2, 1.0));
        // the ball's centre 3 over the top, wherever the tool leans
        let centre = Vec3::new(20.0, 15.0, 13.0);
        let pose = |by: f64| Pose {
            at: centre - axis * 3.0 + Vec3::new(0.0, 0.0, by),
            axis,
        };
        let near = keep.nearest(&body.cuts, &pose(0.0), 1.0, false).unwrap();
        assert!(near.0.abs() < 2e-3 && (near.1 - Vec3::new(20.0, 15.0, 10.0)).length() < 0.1);
        assert!(keep.free(&body, &pose(0.01), 0.005, 0.5));
        assert!(!keep.free(&body, &pose(-0.02), 0.005, 0.5));
        // lying nearly flat the holder meets the block
        let low = unit(Vec3::new(1.0, 0.0, 0.1));
        let lying = Pose {
            at: Vec3::new(0.0, 15.0, 13.0) - low * 3.0,
            axis: low,
        };
        assert!(keep
            .nearest(&body.holder.unwrap(), &lying, 0.5, true)
            .is_some());
    }

    #[test]
    fn directions_turn_evenly() {
        let (a, b) = (Vec3::new(1.0, 0.0, 0.0), unit(Vec3::new(0.0, 1.0, 1.0)));
        for k in 0..=4 {
            let d = slerp(a, b, k as f64 / 4.0);
            assert!((angle(a, d) - k as f64 * std::f64::consts::FRAC_PI_8).abs() < 1e-12);
        }
        let back = slerp(a, a * -1.0, 0.5);
        assert!((back.length() - 1.0).abs() < 1e-12 && back.dot(a).abs() < 1e-12);
    }
}
