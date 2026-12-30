//! A bounding volume hierarchy over triangles: segment crossings and nearest points.

use nurbix_nurbs::Vec3;

#[derive(Clone, Copy)]
struct Node {
    lo: Vec3,
    hi: Vec3,
    /// Inner node: children `a` and `b`; leaf: triangles `order[a..a + b]`.
    a: u32,
    b: u32,
    leaf: bool,
}

pub struct Bvh {
    pub tris: Vec<[Vec3; 3]>,
    nodes: Vec<Node>,
    order: Vec<u32>,
}

fn vmin(a: Vec3, b: Vec3) -> Vec3 {
    Vec3::new(a.x.min(b.x), a.y.min(b.y), a.z.min(b.z))
}

fn vmax(a: Vec3, b: Vec3) -> Vec3 {
    Vec3::new(a.x.max(b.x), a.y.max(b.y), a.z.max(b.z))
}

fn comp(v: Vec3, k: usize) -> f64 {
    match k {
        0 => v.x,
        1 => v.y,
        _ => v.z,
    }
}

/// Closest point of triangle `abc` to `p` (Ericson, Real-Time Collision Detection 5.1.5).
pub fn closest_on_triangle(p: Vec3, a: Vec3, b: Vec3, c: Vec3) -> Vec3 {
    let (ab, ac, ap) = (b - a, c - a, p - a);
    let (d1, d2) = (ab.dot(ap), ac.dot(ap));
    if d1 <= 0.0 && d2 <= 0.0 {
        return a;
    }
    let bp = p - b;
    let (d3, d4) = (ab.dot(bp), ac.dot(bp));
    if d3 >= 0.0 && d4 <= d3 {
        return b;
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        return a + ab * (d1 / (d1 - d3));
    }
    let cp = p - c;
    let (d5, d6) = (ab.dot(cp), ac.dot(cp));
    if d6 >= 0.0 && d5 <= d6 {
        return c;
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        return a + ac * (d2 / (d2 - d6));
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        return b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)));
    }
    let den = 1.0 / (va + vb + vc);
    a + ab * (vb * den) + ac * (vc * den)
}

impl Bvh {
    pub fn new(tris: Vec<[Vec3; 3]>) -> Bvh {
        let mut order: Vec<u32> = (0..tris.len() as u32).collect();
        let cent: Vec<Vec3> = tris.iter().map(|t| (t[0] + t[1] + t[2]) / 3.0).collect();
        let mut nodes = Vec::new();
        if !tris.is_empty() {
            Self::build(&tris, &cent, &mut order, 0, tris.len(), &mut nodes);
        }
        Bvh { tris, nodes, order }
    }

    fn build(
        tris: &[[Vec3; 3]],
        cent: &[Vec3],
        order: &mut [u32],
        start: usize,
        end: usize,
        nodes: &mut Vec<Node>,
    ) -> u32 {
        let (mut lo, mut hi) = (
            Vec3::new(f64::MAX, f64::MAX, f64::MAX),
            Vec3::new(f64::MIN, f64::MIN, f64::MIN),
        );
        for &t in &order[start..end] {
            for p in tris[t as usize] {
                lo = vmin(lo, p);
                hi = vmax(hi, p);
            }
        }
        let id = nodes.len() as u32;
        nodes.push(Node {
            lo,
            hi,
            a: start as u32,
            b: (end - start) as u32,
            leaf: true,
        });
        if end - start <= 4 {
            return id;
        }
        let ext = hi - lo;
        let axis = if ext.x >= ext.y && ext.x >= ext.z {
            0
        } else if ext.y >= ext.z {
            1
        } else {
            2
        };
        let mid = (start + end) / 2;
        order[start..end].select_nth_unstable_by(mid - start, |&x, &y| {
            comp(cent[x as usize], axis).total_cmp(&comp(cent[y as usize], axis))
        });
        let a = Self::build(tris, cent, order, start, mid, nodes);
        let b = Self::build(tris, cent, order, mid, end, nodes);
        nodes[id as usize] = Node {
            lo,
            hi,
            a,
            b,
            leaf: false,
        };
        id
    }

    /// Parameters (in `[0, 1]` from `p` to `q`) where the segment crosses triangles.
    pub fn crossings(&self, p: Vec3, q: Vec3) -> Vec<f64> {
        let mut out = Vec::new();
        if self.nodes.is_empty() {
            return out;
        }
        let (slo, shi) = (vmin(p, q), vmax(p, q));
        let d = q - p;
        let mut stack = vec![0u32];
        while let Some(n) = stack.pop() {
            let node = self.nodes[n as usize];
            if node.lo.x > shi.x
                || node.lo.y > shi.y
                || node.lo.z > shi.z
                || node.hi.x < slo.x
                || node.hi.y < slo.y
                || node.hi.z < slo.z
            {
                continue;
            }
            // (and the line itself past the box, seen along each axis)
            let (m, h) = ((node.lo + node.hi) * 0.5 - p, (node.hi - node.lo) * 0.5);
            let far = |a: f64, b: f64, m: [f64; 2], h: [f64; 2]| {
                let reach = a.abs() * h[1] + b.abs() * h[0];
                (a * m[1] - b * m[0]).abs() > reach * (1.0 + 1e-9) + 1e-12 * (a.abs() + b.abs())
            };
            if far(d.x, d.y, [m.x, m.y], [h.x, h.y])
                || far(d.y, d.z, [m.y, m.z], [h.y, h.z])
                || far(d.z, d.x, [m.z, m.x], [h.z, h.x])
            {
                continue;
            }
            if !node.leaf {
                stack.push(node.a);
                stack.push(node.b);
                continue;
            }
            for &t in &self.order[node.a as usize..(node.a + node.b) as usize] {
                let [a, b, c] = self.tris[t as usize];
                // Möller–Trumbore
                let (e1, e2) = (b - a, c - a);
                let pv = d.cross(e2);
                let det = e1.dot(pv);
                if det.abs() < 1e-300 {
                    continue;
                }
                let inv = 1.0 / det;
                let tv = p - a;
                let u = tv.dot(pv) * inv;
                if !(0.0..=1.0).contains(&u) {
                    continue;
                }
                let qv = tv.cross(e1);
                let v = d.dot(qv) * inv;
                if v < 0.0 || u + v > 1.0 {
                    continue;
                }
                let s = e2.dot(qv) * inv;
                if (0.0..=1.0).contains(&s) {
                    out.push(s);
                }
            }
        }
        out
    }

    /// The point of the triangles nearest to `p`, and its triangle.
    pub fn nearest(&self, p: Vec3) -> Option<(Vec3, u32)> {
        if self.nodes.is_empty() {
            return None;
        }
        let box_d2 = |n: &Node| {
            let dx = (n.lo.x - p.x).max(0.0).max(p.x - n.hi.x);
            let dy = (n.lo.y - p.y).max(0.0).max(p.y - n.hi.y);
            let dz = (n.lo.z - p.z).max(0.0).max(p.z - n.hi.z);
            dx * dx + dy * dy + dz * dz
        };
        let mut best = (f64::MAX, Vec3::ZERO, 0u32);
        let mut stack = vec![0u32];
        while let Some(n) = stack.pop() {
            let node = self.nodes[n as usize];
            if box_d2(&node) >= best.0 {
                continue;
            }
            if node.leaf {
                for &t in &self.order[node.a as usize..(node.a + node.b) as usize] {
                    let [a, b, c] = self.tris[t as usize];
                    let q = closest_on_triangle(p, a, b, c);
                    let d2 = (q - p).dot(q - p);
                    if d2 < best.0 {
                        best = (d2, q, t);
                    }
                }
                continue;
            }
            // nearer child last, so it is searched first
            let (ca, cb) = (self.nodes[node.a as usize], self.nodes[node.b as usize]);
            if box_d2(&ca) < box_d2(&cb) {
                stack.push(node.b);
                stack.push(node.a);
            } else {
                stack.push(node.a);
                stack.push(node.b);
            }
        }
        (best.0 < f64::MAX).then_some((best.1, best.2))
    }
}
