//! Photorealistic rendering on the CPU: a path tracer over triangle meshes. Rays are traced
//! through a bounding-volume hierarchy; surfaces are a diffuse base under a GGX specular layer
//! (metallic and roughness as in the usual PBR model, Schlick's Fresnel, Smith's shadowing);
//! light comes from a sky (brighter at the zenith than the horizon) and a sun, which is sampled
//! directly at every bounce with a shadow ray. An optional floor under the scene catches the
//! shadows. The result is tone mapped (ACES fit) to sRGB, and can be written as PNG.

use crate::look::Skin;
use crate::TriMesh;
use nurbix_nurbs::Vec3;
use rayon::prelude::*;
use std::f64::consts::PI;

/// A surface's look: linear base colour, metallic (0 dielectric, 1 metal), roughness (0 mirror,
/// 1 matte), how much goes through it as through glass (0 to 1), and the light it gives of its
/// own colour.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Material {
    pub color: [f64; 3],
    pub metallic: f64,
    pub roughness: f64,
    pub clear: f64,
    pub glow: f64,
}

impl Default for Material {
    fn default() -> Self {
        Material {
            color: [0.5; 3],
            metallic: 0.0,
            roughness: 0.45,
            clear: 0.0,
            glow: 0.0,
        }
    }
}

/// A mesh in world space (with vertex normals for smooth shading, or none for flat) and its
/// material.
#[derive(Clone, Debug, Default)]
pub struct Object {
    pub mesh: TriMesh,
    pub material: Material,
    /// The looks of its faces, and which of them each triangle has; the material where that is
    /// none of them.
    pub skins: Vec<Skin>,
    pub of: Vec<u32>,
}

/// The camera: where it is, what it looks at, which way is up, the vertical field of view
/// (radians), and the image size in pixels.
#[derive(Clone, Copy, Debug)]
pub struct View {
    pub eye: Vec3,
    pub target: Vec3,
    pub up: Vec3,
    pub fov_y: f64,
    pub width: usize,
    pub height: usize,
}

#[derive(Clone, Copy, Debug)]
pub struct Settings {
    /// Paths per pixel.
    pub samples: usize,
    /// The most bounces a path takes.
    pub bounces: usize,
    /// Towards the sun (any length).
    pub sun: Vec3,
    /// The sun's irradiance (on a surface facing it).
    pub sun_power: f64,
    /// The sky's radiance at the zenith (the horizon is brighter and paler); with `uniform` the
    /// same in every direction.
    pub sky: f64,
    pub uniform: bool,
    /// A floor under the scene (its lowest point) of this albedo; none when `None`.
    pub floor: Option<f64>,
    /// Multiplies the light before tone mapping.
    pub exposure: f64,
    pub seed: u64,
}

impl Default for Settings {
    fn default() -> Self {
        Settings {
            samples: 32,
            bounces: 5,
            sun: Vec3::new(0.4, -0.5, 0.75),
            sun_power: 3.0,
            sky: 0.6,
            uniform: false,
            floor: Some(0.6),
            exposure: 1.0,
            seed: 1,
        }
    }
}

/// An 8-bit sRGB image, rows top down.
#[derive(Clone, Debug, PartialEq)]
pub struct Image {
    pub width: usize,
    pub height: usize,
    pub rgb: Vec<u8>,
}

pub(crate) struct Tri {
    pub v: [Vec3; 3],
    pub n: Option<[Vec3; 3]>,
    pub obj: u32,
}

#[derive(Clone, Copy)]
pub(crate) struct Aabb {
    pub lo: Vec3,
    pub hi: Vec3,
}

impl Aabb {
    fn empty() -> Aabb {
        Aabb {
            lo: Vec3::new(f64::MAX, f64::MAX, f64::MAX),
            hi: Vec3::new(f64::MIN, f64::MIN, f64::MIN),
        }
    }
    fn grow(&mut self, p: Vec3) {
        self.lo = Vec3::new(self.lo.x.min(p.x), self.lo.y.min(p.y), self.lo.z.min(p.z));
        self.hi = Vec3::new(self.hi.x.max(p.x), self.hi.y.max(p.y), self.hi.z.max(p.z));
    }
    /// How far `p` is from the box (0 in it), squared.
    pub fn off_squared(&self, p: Vec3) -> f64 {
        let out = |x: f64, lo: f64, hi: f64| (lo - x).max(x - hi).max(0.0);
        let d = Vec3::new(
            out(p.x, self.lo.x, self.hi.x),
            out(p.y, self.lo.y, self.hi.y),
            out(p.z, self.lo.z, self.hi.z),
        );
        d.dot(d)
    }
    /// The box round a triangle.
    pub fn of(v: &[Vec3; 3]) -> Aabb {
        let mut b = Aabb::empty();
        v.iter().for_each(|p| b.grow(*p));
        b
    }
    pub fn meets(&self, b: &Aabb) -> bool {
        self.lo.x <= b.hi.x
            && b.lo.x <= self.hi.x
            && self.lo.y <= b.hi.y
            && b.lo.y <= self.hi.y
            && self.lo.z <= b.hi.z
            && b.lo.z <= self.hi.z
    }
    /// The entry distance of the ray (origin, 1/direction) if it meets the box before `far`.
    fn hit(&self, o: Vec3, inv: Vec3, far: f64) -> bool {
        let (mut t0, mut t1) = (0.0f64, far);
        for (lo, hi, o, i) in [
            (self.lo.x, self.hi.x, o.x, inv.x),
            (self.lo.y, self.hi.y, o.y, inv.y),
            (self.lo.z, self.hi.z, o.z, inv.z),
        ] {
            let (a, b) = ((lo - o) * i, (hi - o) * i);
            let (a, b) = if a < b { (a, b) } else { (b, a) };
            t0 = t0.max(a);
            t1 = t1.min(b);
            if t0 > t1 {
                return false;
            }
        }
        true
    }
}

/// A node: its box, and either two children or a run of triangles.
pub(crate) struct Node {
    pub bound: Aabb,
    pub left: u32,
    pub count: u32,
}

pub(crate) struct Bvh {
    pub nodes: Vec<Node>,
    pub tris: Vec<Tri>,
}

impl Bvh {
    pub fn new(mut tris: Vec<Tri>) -> Bvh {
        let mut nodes = Vec::new();
        let n = tris.len();
        if n > 0 {
            Self::build(&mut tris, 0, n, &mut nodes);
        }
        Bvh { nodes, tris }
    }

    /// Builds the node of `tris[a..b]` (median split on the widest axis of the centroids);
    /// returns its index.
    fn build(tris: &mut [Tri], a: usize, b: usize, nodes: &mut Vec<Node>) -> u32 {
        let mut bound = Aabb::empty();
        let mut cb = Aabb::empty();
        for t in &tris[a..b] {
            for v in t.v {
                bound.grow(v);
            }
            cb.grow((t.v[0] + t.v[1] + t.v[2]) / 3.0);
        }
        let at = nodes.len() as u32;
        nodes.push(Node {
            bound,
            left: 0,
            count: 0,
        });
        if b - a <= 4 {
            nodes[at as usize].left = a as u32;
            nodes[at as usize].count = (b - a) as u32;
            return at;
        }
        let d = cb.hi - cb.lo;
        let axis = if d.x >= d.y && d.x >= d.z {
            0
        } else if d.y >= d.z {
            1
        } else {
            2
        };
        let key = |t: &Tri| {
            let c = t.v[0] + t.v[1] + t.v[2];
            [c.x, c.y, c.z][axis]
        };
        let mid = (a + b) / 2;
        tris[a..b].select_nth_unstable_by(mid - a, |p, q| key(p).total_cmp(&key(q)));
        let l = Self::build(tris, a, mid, nodes);
        let r = Self::build(tris, mid, b, nodes);
        nodes[at as usize].left = l;
        // the right child follows the left subtree: store it in `count` with the top bit
        nodes[at as usize].count = r | 0x8000_0000;
        at
    }

    /// Every triangle after the `from`th (as they lie in the tree) whose leaf's box meets `b`.
    pub fn about(&self, b: &Aabb, from: usize, each: &mut dyn FnMut(usize)) {
        let mut stack = [0u32; 64];
        let mut n = usize::from(!self.nodes.is_empty());
        while n > 0 {
            n -= 1;
            let node = &self.nodes[stack[n] as usize];
            if !node.bound.meets(b) {
                continue;
            }
            if node.count & 0x8000_0000 != 0 {
                stack[n] = node.count & 0x7fff_ffff;
                stack[n + 1] = node.left;
                n += 2;
                continue;
            }
            (node.left as usize..(node.left + node.count) as usize)
                .filter(|k| *k > from)
                .for_each(&mut *each);
        }
    }

    /// How far along the ray from `o` along `d` each triangle it meets is, in no order, added to
    /// `out`.
    pub fn crossings(&self, o: Vec3, d: Vec3, out: &mut Vec<f64>) {
        if self.nodes.is_empty() {
            return;
        }
        let inv = Vec3::new(1.0 / d.x, 1.0 / d.y, 1.0 / d.z);
        // (halved at every node: never deeper than the bits of a triangle's number)
        let mut stack = [0u32; 64];
        let mut n = 1;
        while n > 0 {
            n -= 1;
            let node = &self.nodes[stack[n] as usize];
            if !node.bound.hit(o, inv, f64::MAX) {
                continue;
            }
            if node.count & 0x8000_0000 != 0 {
                stack[n] = node.count & 0x7fff_ffff;
                stack[n + 1] = node.left;
                n += 2;
                continue;
            }
            let run = node.left as usize..(node.left + node.count) as usize;
            let met = |t: &Tri| Some(meets(t, o, d)?.0);
            out.extend(self.tris[run].iter().filter_map(met));
        }
    }

    /// The nearest hit along the ray within `far`: distance, triangle, barycentric (u, v).
    pub fn hit(&self, o: Vec3, d: Vec3, far: f64) -> Option<(f64, usize, f64, f64)> {
        if self.nodes.is_empty() {
            return None;
        }
        let inv = Vec3::new(1.0 / d.x, 1.0 / d.y, 1.0 / d.z);
        let mut best: Option<(f64, usize, f64, f64)> = None;
        let mut stack = vec![0u32];
        while let Some(i) = stack.pop() {
            let n = &self.nodes[i as usize];
            let far_now = best.map_or(far, |b| b.0);
            if !n.bound.hit(o, inv, far_now) {
                continue;
            }
            if n.count & 0x8000_0000 != 0 {
                stack.push(n.count & 0x7fff_ffff);
                stack.push(n.left);
                continue;
            }
            for k in n.left as usize..(n.left + n.count) as usize {
                let Some((t, u, v)) = meets(&self.tris[k], o, d) else {
                    continue;
                };
                if t < best.map_or(far, |b| b.0) {
                    best = Some((t, k, u, v));
                }
            }
        }
        best
    }
}

/// Where the ray from `o` along `d` meets a triangle: how far along, and at which u and v of it.
fn meets(t: &Tri, o: Vec3, d: Vec3) -> Option<(f64, f64, f64)> {
    let [a, b, c] = t.v;
    let (e1, e2) = (b - a, c - a);
    let p = d.cross(e2);
    let det = e1.dot(p);
    if det.abs() < 1e-14 {
        return None;
    }
    let inv_det = 1.0 / det;
    let s = o - a;
    let u = s.dot(p) * inv_det;
    if !(0.0..=1.0).contains(&u) {
        return None;
    }
    let q = s.cross(e1);
    let v = d.dot(q) * inv_det;
    if v < 0.0 || u + v > 1.0 {
        return None;
    }
    let t = e2.dot(q) * inv_det;
    (t > 1e-9).then_some((t, u, v))
}

/// A small fast generator (PCG-like) per path.
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        let x = ((self.0 >> 18) ^ self.0) >> 27;
        let r = (self.0 >> 59) as u32;
        let out = (x as u32).rotate_right(r);
        out as f64 / 4_294_967_296.0
    }
}

fn mul(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] * b[0], a[1] * b[1], a[2] * b[2]]
}

fn scale(a: [f64; 3], k: f64) -> [f64; 3] {
    [a[0] * k, a[1] * k, a[2] * k]
}

fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

/// An orthonormal frame around `n`: (tangent, bitangent).
fn basis(n: Vec3) -> (Vec3, Vec3) {
    let a = if n.x.abs() > 0.9 {
        Vec3::new(0.0, 1.0, 0.0)
    } else {
        Vec3::new(1.0, 0.0, 0.0)
    };
    let t = n.cross(a);
    let t = t / t.length();
    (t, n.cross(t))
}

/// The light a ray that leaves the scene receives from the sky.
fn sky(s: &Settings, d: Vec3) -> [f64; 3] {
    if s.uniform {
        return [s.sky; 3];
    }
    let up = d.z.max(0.0);
    // the horizon pale and brighter, the zenith blue; below the horizon a dim ground
    if d.z < 0.0 {
        return scale([0.35, 0.33, 0.3], s.sky * 0.6);
    }
    let zen = [0.32, 0.5, 0.95];
    let hor = [1.0, 1.0, 1.0];
    let t = up.powf(0.5);
    scale(
        add(scale(hor, 1.0 - t), scale(zen, t)),
        s.sky * (1.4 - 0.4 * t),
    )
}

/// Schlick's Fresnel with reflectance `f0` at normal incidence.
fn fresnel(f0: [f64; 3], cos: f64) -> [f64; 3] {
    let k = (1.0 - cos).clamp(0.0, 1.0).powi(5);
    [
        f0[0] + (1.0 - f0[0]) * k,
        f0[1] + (1.0 - f0[1]) * k,
        f0[2] + (1.0 - f0[2]) * k,
    ]
}

/// GGX normal distribution and Smith's shadowing for roughness `a` (α = roughness²).
fn ggx_d(a: f64, nh: f64) -> f64 {
    let a2 = a * a;
    let d = nh * nh * (a2 - 1.0) + 1.0;
    a2 / (PI * d * d)
}

fn smith_g1(a: f64, nx: f64) -> f64 {
    let a2 = a * a;
    2.0 * nx / (nx + (a2 + (1.0 - a2) * nx * nx).sqrt())
}

/// The material's reflectance (BRDF times the cosine at the light) from `l` to `v`.
fn brdf_cos(m: &Material, n: Vec3, v: Vec3, l: Vec3) -> [f64; 3] {
    let (nl, nv) = (n.dot(l), n.dot(v));
    if nl <= 0.0 || nv <= 0.0 {
        return [0.0; 3];
    }
    let h = (l + v) / (l + v).length();
    let (nh, vh) = (n.dot(h).max(0.0), v.dot(h).max(0.0));
    let a = (m.roughness * m.roughness).max(1e-3);
    let f0 = add(
        scale([0.04; 3], 1.0 - m.metallic),
        scale(m.color, m.metallic),
    );
    let f = fresnel(f0, vh);
    let spec = ggx_d(a, nh) * smith_g1(a, nl) * smith_g1(a, nv) / (4.0 * nl * nv);
    let diffuse = scale(m.color, (1.0 - m.metallic) / PI);
    let kd = [1.0 - f[0], 1.0 - f[1], 1.0 - f[2]];
    scale(add(mul(diffuse, kd), scale(f, spec)), nl)
}

/// What the triangles of a scene are of.
enum Of<'a> {
    Plain(Material),
    Skin(&'a Skin),
}

struct Scene<'a> {
    bvh: Bvh,
    looks: Vec<Of<'a>>,
    floor: Option<(f64, Material)>,
}

/// How much glass bends light.
const GLASS: f64 = 1.5;

/// What a ray meets: distance, point, shading normal (facing the ray), material, and whether
/// the ray came from within.
struct Hit {
    t: f64,
    p: Vec3,
    n: Vec3,
    geo: Vec3,
    m: Material,
    within: bool,
}

/// What glass mirrors of light that falls on it at `cos` to its normal, going on at `eta`
/// times the speed; `None` for the way on where all of it is mirrored.
fn glass(cos: f64, eta: f64) -> (f64, Option<f64>) {
    let k = 1.0 - eta * eta * (1.0 - cos * cos);
    if k <= 0.0 {
        return (1.0, None);
    }
    let on = k.sqrt();
    let a = (eta * cos - on) / (eta * cos + on);
    let b = (cos - eta * on) / (cos + eta * on);
    (0.5 * (a * a + b * b), Some(on))
}

/// A half vector about `n` from the GGX distribution.
fn half_way(n: Vec3, a: f64, u1: f64, u2: f64) -> Vec3 {
    let (t, b) = basis(n);
    let phi = 2.0 * PI * u1;
    let cos_t = ((1.0 - u2) / (1.0 + (a * a - 1.0) * u2)).sqrt();
    let sin_t = (1.0 - cos_t * cos_t).max(0.0).sqrt();
    t * (sin_t * phi.cos()) + b * (sin_t * phi.sin()) + n * cos_t
}

fn half_vector(n: Vec3, a: f64, rng: &mut Rng) -> Vec3 {
    let (u1, u2) = (rng.next(), rng.next());
    half_way(n, a, u1, u2)
}

impl Scene<'_> {
    fn hit(&self, o: Vec3, d: Vec3, far: f64) -> Option<Hit> {
        let mut best = self.bvh.hit(o, d, far).map(|(t, k, u, v)| {
            let tri = &self.bvh.tris[k];
            let [a, b, c] = tri.v;
            let geo = (b - a).cross(c - a);
            let geo = geo / geo.length().max(1e-300);
            let p = o + d * t;
            let n = match tri.n {
                Some([na, nb, nc]) => {
                    let s = na * (1.0 - u - v) + nb * u + nc * v;
                    s / s.length().max(1e-300)
                }
                None => geo,
            };
            let (m, bumped) = match &self.looks[tri.obj as usize] {
                Of::Plain(m) => (*m, n),
                Of::Skin(s) => s.at(p, if n.dot(geo) < 0.0 { n * -1.0 } else { n }),
            };
            let within = geo.dot(d) > 0.0;
            let geo = if within { geo * -1.0 } else { geo };
            let facing = |n: Vec3| if n.dot(geo) < 0.0 { n * -1.0 } else { n };
            // (a bump that would be seen from behind is not seen)
            let n = match facing(bumped) {
                n if n.dot(d) < 0.0 => n,
                _ => facing(n),
            };
            Hit {
                t,
                p,
                n,
                geo,
                m,
                within,
            }
        });
        if let Some((z, m)) = self.floor {
            if d.z.abs() > 1e-12 {
                let t = (z - o.z) / d.z;
                if t > 1e-9 && t < best.as_ref().map_or(far, |h| h.t) {
                    let g = Vec3::new(0.0, 0.0, if o.z > z { 1.0 } else { -1.0 });
                    best = Some(Hit {
                        t,
                        p: o + d * t,
                        n: g,
                        geo: g,
                        m,
                        within: false,
                    });
                }
            }
        }
        best
    }

    /// What of the light from `d` comes to `p`: none behind a solid thing, some of it, in its
    /// colour, through glass (as if that did not bend it).
    fn open(&self, mut p: Vec3, d: Vec3) -> [f64; 3] {
        let mut left = [1.0; 3];
        for _ in 0..24 {
            let Some(h) = self.hit(p, d, f64::MAX) else {
                return left;
            };
            if h.m.clear <= 0.0 {
                return [0.0; 3];
            }
            let eta = if h.within { GLASS } else { 1.0 / GLASS };
            let (back, _) = glass(h.n.dot(d).abs(), eta);
            let k = h.m.clear * (1.0 - back);
            left = mul(left, h.m.color.map(|c| c.max(0.0).sqrt() * k));
            if left.iter().all(|c| *c < 1e-3) {
                return [0.0; 3];
            }
            p = h.p - h.geo * 1e-6 * (1.0 + h.p.length());
        }
        [0.0; 3]
    }

    /// The light along one camera path.
    fn trace(&self, mut o: Vec3, mut d: Vec3, s: &Settings, rng: &mut Rng) -> [f64; 3] {
        let sun = s.sun / s.sun.length();
        let mut light = [0.0; 3];
        let mut through = [1.0; 3];
        let mut bounce = 0;
        // (glass passed does not count as a bounce, but not for ever)
        let mut panes = 0;
        while bounce < s.bounces.max(1) {
            let Some(h) = self.hit(o, d, f64::MAX) else {
                light = add(light, mul(through, sky(s, d)));
                break;
            };
            let v = d * -1.0;
            let off = h.geo * 1e-6 * (1.0 + h.p.length());
            let p = h.p + off;
            if h.m.glow > 0.0 {
                light = add(light, mul(through, scale(h.m.color, h.m.glow)));
            }
            if h.m.clear > 0.0 && rng.next() < h.m.clear {
                panes += 1;
                if panes > 24 {
                    break;
                }
                let a = (h.m.roughness * h.m.roughness).max(1e-4);
                let n = half_vector(h.n, a, rng);
                let n = if n.dot(v) > 0.0 { n } else { h.n };
                let cos = n.dot(v).clamp(0.0, 1.0);
                let eta = if h.within { GLASS } else { 1.0 / GLASS };
                let (back, on) = glass(cos, eta);
                match on.filter(|_| rng.next() >= back) {
                    Some(on) => {
                        d = d * eta + n * (eta * cos - on);
                        d = d / d.length();
                        if d.dot(h.geo) >= 0.0 {
                            break;
                        }
                        through = mul(through, h.m.color.map(|c| c.max(0.0).sqrt()));
                        o = h.p - off;
                    }
                    None => {
                        d += n * (2.0 * cos);
                        d = d / d.length();
                        if d.dot(h.geo) <= 0.0 {
                            break;
                        }
                        o = p;
                    }
                }
                continue;
            }
            // the sun, straight: in view of it, its light by the material
            if s.sun_power > 0.0 && h.n.dot(sun) > 0.0 && h.geo.dot(sun) > 0.0 {
                let comes = scale(self.open(p, sun), s.sun_power);
                if comes != [0.0; 3] {
                    light = add(light, mul(through, mul(brdf_cos(&h.m, h.n, v, sun), comes)));
                }
            }
            // the next direction: the specular lobe or the diffuse one
            let m = &h.m;
            let f0 = add(
                scale([0.04; 3], 1.0 - m.metallic),
                scale(m.color, m.metallic),
            );
            let lum = |c: [f64; 3]| 0.2126 * c[0] + 0.7152 * c[1] + 0.0722 * c[2];
            let fv = fresnel(f0, h.n.dot(v).max(0.0));
            let ps = (lum(fv) + 0.5 * m.metallic).clamp(0.1, 0.9);
            let (t, b) = basis(h.n);
            let (u1, u2) = (rng.next(), rng.next());
            let weight;
            if rng.next() < ps {
                let a = (m.roughness * m.roughness).max(1e-3);
                let hv = half_way(h.n, a, u1, u2);
                let l = hv * (2.0 * v.dot(hv)) - v;
                let (nl, nv, nh, vh) = (h.n.dot(l), h.n.dot(v), h.n.dot(hv), v.dot(hv));
                if nl <= 0.0 || nv <= 0.0 || nh <= 0.0 || h.geo.dot(l) <= 0.0 {
                    break;
                }
                let f = fresnel(f0, vh);
                let g = smith_g1(a, nl) * smith_g1(a, nv);
                weight = scale(f, g * vh / (nv * nh) / ps);
                d = l;
            } else {
                // cosine-weighted: the diffuse BRDF times the cosine over the density is the
                // colour
                let r = u1.sqrt();
                let phi = 2.0 * PI * u2;
                let l = t * (r * phi.cos()) + b * (r * phi.sin()) + h.n * (1.0 - u1).sqrt();
                if h.geo.dot(l) <= 0.0 {
                    break;
                }
                let f = fresnel(f0, h.n.dot(v).max(0.0));
                let kd = [1.0 - f[0], 1.0 - f[1], 1.0 - f[2]];
                weight = scale(mul(m.color, kd), (1.0 - m.metallic) / (1.0 - ps));
                d = l;
            }
            through = mul(through, weight);
            o = p;
            // Russian roulette after a few bounces
            if bounce >= 2 {
                let q = lum(through).clamp(0.05, 0.95);
                if rng.next() > q {
                    break;
                }
                through = scale(through, 1.0 / q);
            }
            bounce += 1;
        }
        light
    }
}

fn build_scene(objects: &[Object], floor: Option<f64>) -> Scene<'_> {
    let mut tris = Vec::new();
    let mut low = f64::MAX;
    let mut looks = Vec::new();
    for o in objects {
        let m = &o.mesh;
        let plain = looks.len() as u32;
        looks.push(Of::Plain(o.material));
        looks.extend(o.skins.iter().map(Of::Skin));
        let smooth = m.normals.len() == m.vertices.len();
        for (i, t) in m.triangles.iter().enumerate() {
            let skin = o.of.get(i).filter(|s| (**s as usize) < o.skins.len());
            let v = t.map(|i| m.vertices[i as usize]);
            for p in v {
                low = low.min(p.z);
            }
            tris.push(Tri {
                v,
                n: smooth.then(|| t.map(|i| m.normals[i as usize])),
                obj: plain + skin.map_or(0, |s| s + 1),
            });
        }
    }
    let floor = floor.map(|albedo| {
        (
            if low.is_finite() { low } else { 0.0 },
            Material {
                color: [albedo; 3],
                roughness: 1.0,
                ..Material::default()
            },
        )
    });
    Scene {
        bvh: Bvh::new(tris),
        looks,
        floor,
    }
}

/// The light (linear RGB) at every pixel, rows top down: the mean of `samples` paths each.
pub fn render_linear(objects: &[Object], view: &View, s: &Settings) -> Vec<[f64; 3]> {
    let scene = build_scene(objects, s.floor);
    let f = (view.target - view.eye) / (view.target - view.eye).length();
    let r = f.cross(view.up);
    let r = r / r.length().max(1e-300);
    let u = r.cross(f);
    let (w, h) = (view.width.max(1), view.height.max(1));
    let half = (0.5 * view.fov_y).tan();
    let aspect = w as f64 / h as f64;
    (0..w * h)
        .into_par_iter()
        .map(|k| {
            nurbix_nurbs::work::checkpoint();
            let (x, y) = (k % w, k / w);
            let mut rng = Rng(s
                .seed
                .wrapping_mul(0x9E37_79B9_7F4A_7C15)
                .wrapping_add((k as u64).wrapping_mul(0xBF58_476D_1CE4_E5B9)));
            let mut sum = [0.0; 3];
            for _ in 0..s.samples.max(1) {
                let px = ((x as f64 + rng.next()) / w as f64 * 2.0 - 1.0) * half * aspect;
                let py = (1.0 - (y as f64 + rng.next()) / h as f64 * 2.0) * half;
                let d = f + r * px + u * py;
                sum = add(sum, scene.trace(view.eye, d / d.length(), s, &mut rng));
            }
            scale(sum, 1.0 / s.samples.max(1) as f64)
        })
        .collect()
}

/// Linear light to an 8-bit sRGB value through the ACES fit.
fn tone(x: f64) -> u8 {
    let x = x.max(0.0);
    let t = (x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14);
    let t = t.clamp(0.0, 1.0);
    let srgb = if t <= 0.003_130_8 {
        12.92 * t
    } else {
        1.055 * t.powf(1.0 / 2.4) - 0.055
    };
    (srgb * 255.0 + 0.5).clamp(0.0, 255.0) as u8
}

/// The scene rendered and tone mapped.
pub fn render(objects: &[Object], view: &View, s: &Settings) -> Image {
    let lin = render_linear(objects, view, s);
    Image {
        width: view.width.max(1),
        height: view.height.max(1),
        rgb: lin
            .iter()
            .flat_map(|c| c.map(|v| tone(v * s.exposure)))
            .collect(),
    }
}

/// The image as a PNG file (8-bit RGB, no filtering, zlib at level 6).
pub fn png(img: &Image) -> Vec<u8> {
    let mut raw = Vec::with_capacity((img.width * 3 + 1) * img.height);
    for row in img.rgb.chunks(img.width * 3) {
        raw.push(0);
        raw.extend_from_slice(row);
    }
    let mut out = vec![0x89, b'P', b'N', b'G', 0x0D, 0x0A, 0x1A, 0x0A];
    let chunk = |out: &mut Vec<u8>, kind: &[u8; 4], data: &[u8]| {
        out.extend_from_slice(&(data.len() as u32).to_be_bytes());
        let mut body = kind.to_vec();
        body.extend_from_slice(data);
        out.extend_from_slice(&body);
        out.extend_from_slice(&crc32fast::hash(&body).to_be_bytes());
    };
    let mut ihdr = Vec::new();
    ihdr.extend_from_slice(&(img.width as u32).to_be_bytes());
    ihdr.extend_from_slice(&(img.height as u32).to_be_bytes());
    ihdr.extend_from_slice(&[8, 2, 0, 0, 0]);
    chunk(&mut out, b"IHDR", &ihdr);
    chunk(
        &mut out,
        b"IDAT",
        &miniz_oxide::deflate::compress_to_vec_zlib(&raw, 6),
    );
    chunk(&mut out, b"IEND", &[]);
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::shapes::sphere;

    fn ball() -> Object {
        let mut m = sphere(1.0, 48);
        for v in &mut m.vertices {
            v.z += 1.0;
        }
        m.compute_normals();
        Object {
            mesh: m,
            material: Material {
                color: [0.8, 0.3, 0.2],
                roughness: 0.5,
                ..Material::default()
            },
            ..Object::default()
        }
    }

    fn mean(px: &[[f64; 3]]) -> f64 {
        px.iter().map(|c| (c[0] + c[1] + c[2]) / 3.0).sum::<f64>() / px.len() as f64
    }

    #[test]
    fn a_white_floor_under_an_even_sky_shows_its_albedo() {
        // nothing but the floor, looked straight down at, lit only by a sky of radiance 1
        let view = View {
            eye: Vec3::new(0.0, 0.0, 5.0),
            target: Vec3::new(0.0, 0.0, 0.0),
            up: Vec3::new(0.0, 1.0, 0.0),
            fov_y: 0.5,
            width: 16,
            height: 16,
        };
        let s = Settings {
            samples: 64,
            sun_power: 0.0,
            sky: 1.0,
            uniform: true,
            floor: Some(0.5),
            ..Settings::default()
        };
        // the floor sits at the lowest point of the scene: a speck far below the view
        let speck = Object {
            mesh: TriMesh {
                vertices: vec![
                    Vec3::new(1e4, 0.0, 0.0),
                    Vec3::new(1e4 + 1.0, 0.0, 0.0),
                    Vec3::new(1e4, 1.0, 0.0),
                ],
                normals: Vec::new(),
                triangles: vec![[0, 1, 2]],
            },
            material: ball().material,
            ..Object::default()
        };
        let m = mean(&render_linear(&[speck], &view, &s));
        // a matte floor: its albedo less the dielectric layer's reflection at most angles
        assert!((m - 0.5).abs() < 0.03, "{m}");
    }

    /// The middle of the picture of `o` alone, close, under an even sky of radiance 1.
    fn close(o: Object, samples: usize) -> f64 {
        let view = View {
            eye: Vec3::new(0.0, -3.0, 1.0),
            target: Vec3::new(0.0, 0.0, 1.0),
            up: Vec3::new(0.0, 0.0, 1.0),
            fov_y: 0.5,
            width: 16,
            height: 16,
        };
        let s = Settings {
            samples,
            sun_power: 0.0,
            sky: 1.0,
            uniform: true,
            floor: None,
            ..Settings::default()
        };
        mean(&render_linear(&[o], &view, &s))
    }

    #[test]
    fn clear_glass_under_an_even_sky_is_not_seen() {
        let mut o = ball();
        o.material = Material {
            color: [1.0; 3],
            roughness: 0.0,
            clear: 1.0,
            ..Material::default()
        };
        let m = close(o.clone(), 64);
        assert!((m - 1.0).abs() < 0.01, "{m}");
        // tinted glass takes its colour from what goes through it: twice the root of it, and
        // what is mirrored at the front stays
        o.material.color = [0.25; 3];
        let m = close(o, 256);
        assert!((0.25..0.35).contains(&m), "{m}");
        // how much a pane mirrors straight on, and that it mirrors all at a low angle from within
        assert!((glass(1.0, 1.0 / GLASS).0 - 0.04).abs() < 1e-12);
        assert_eq!(glass(0.3, GLASS), (1.0, None));
    }

    #[test]
    fn what_glows_is_as_bright_as_it_is_told() {
        let mut o = ball();
        o.material = Material {
            color: [0.5; 3],
            glow: 4.0,
            ..Material::default()
        };
        let lit = close(o.clone(), 64);
        o.material.glow = 0.0;
        assert!((lit - close(o, 64) - 2.0).abs() < 0.05, "{lit}");
    }

    #[test]
    fn a_sun_behind_a_pane_still_lights_what_is_under_it() {
        let pane = |clear: f64| {
            let v = [(-9.0, -9.0), (9.0, -9.0), (9.0, 9.0), (-9.0, 9.0)];
            Object {
                mesh: TriMesh {
                    vertices: v.iter().map(|(x, y)| Vec3::new(*x, *y, 5.0)).collect(),
                    normals: Vec::new(),
                    triangles: vec![[0, 1, 2], [0, 2, 3]],
                },
                material: Material {
                    color: [1.0; 3],
                    clear,
                    ..Material::default()
                },
                ..Object::default()
            }
        };
        let up = Vec3::new(0.0, 0.0, 1.0);
        for (clear, want) in [(1.0, 0.96), (0.5, 0.48), (0.0, 0.0)] {
            let o = [pane(clear)];
            let got = build_scene(&o, None).open(Vec3::ZERO, up);
            assert!((got[0] - want).abs() < 1e-9, "{got:?}");
        }
    }

    #[test]
    fn a_ball_in_the_sun_casts_a_shadow_and_is_bright_where_it_faces_the_sun() {
        let view = View {
            eye: Vec3::new(0.0, -8.0, 3.0),
            target: Vec3::new(0.0, 0.0, 1.0),
            up: Vec3::new(0.0, 0.0, 1.0),
            fov_y: 0.6,
            width: 48,
            height: 36,
        };
        let s = Settings {
            samples: 24,
            sun: Vec3::new(1.0, 0.0, 1.0),
            ..Settings::default()
        };
        let objs = [ball()];
        let lin = render_linear(&objs, &view, &s);
        // points to probe, projected into the image
        let px = |p: Vec3| {
            let f = (view.target - view.eye) / (view.target - view.eye).length();
            let r = f.cross(view.up);
            let r = r / r.length();
            let u = r.cross(f);
            let d = p - view.eye;
            let half = (0.5 * view.fov_y).tan();
            let (x, y) = (
                d.dot(r) / d.dot(f) / (half * 48.0 / 36.0),
                d.dot(u) / d.dot(f) / half,
            );
            let (i, j) = (
                ((x + 1.0) * 0.5 * 48.0) as usize,
                ((1.0 - y) * 0.5 * 36.0) as usize,
            );
            lin[j * 48 + i]
        };
        let bright = |c: [f64; 3]| c[0] + c[1] + c[2];
        // the floor in the ball's shadow (the sun up to the +x side: the shadow falls to -x)
        let shadow = bright(px(Vec3::new(-1.6, 0.0, 0.0)));
        let lit = bright(px(Vec3::new(2.6, 0.0, 0.0)));
        assert!(shadow < 0.5 * lit, "shadow {shadow} vs lit {lit}");
        // the ball's side towards the sun against the side away
        let near = bright(px(Vec3::new(0.7, -0.7, 1.2)));
        let far = bright(px(Vec3::new(-0.7, -0.7, 1.2)));
        assert!(near > 1.5 * far, "{near} vs {far}");
        // the same seed, the same picture
        assert_eq!(render(&objs, &view, &s), render(&objs, &view, &s));
    }

    #[test]
    fn the_png_has_its_chunks_and_its_pixels() {
        let img = Image {
            width: 3,
            height: 2,
            rgb: (0..18).map(|k| (k * 13) as u8).collect(),
        };
        let file = png(&img);
        assert_eq!(
            &file[..8],
            &[0x89, b'P', b'N', b'G', 0x0D, 0x0A, 0x1A, 0x0A]
        );
        // walk the chunks, checking each one's CRC; unpack the pixel data
        let mut at = 8;
        let mut kinds = Vec::new();
        let mut data = Vec::new();
        while at < file.len() {
            let len = u32::from_be_bytes(file[at..at + 4].try_into().unwrap()) as usize;
            let body = &file[at + 4..at + 8 + len];
            let crc = u32::from_be_bytes(file[at + 8 + len..at + 12 + len].try_into().unwrap());
            assert_eq!(crc32fast::hash(body), crc);
            kinds.push(String::from_utf8_lossy(&body[..4]).into_owned());
            if &body[..4] == b"IDAT" {
                data = miniz_oxide::inflate::decompress_to_vec_zlib(&body[4..]).unwrap();
            }
            at += 12 + len;
        }
        assert_eq!(kinds, ["IHDR", "IDAT", "IEND"]);
        assert_eq!(data.len(), 2 * (1 + 9));
        assert_eq!(&data[1..10], &img.rgb[..9]);
        assert_eq!(&data[11..20], &img.rgb[9..]);
    }
}
