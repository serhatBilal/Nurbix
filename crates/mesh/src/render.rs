//! Photorealistic rendering on the CPU: a path tracer over triangle meshes. Rays are traced
//! through a bounding-volume hierarchy; surfaces are a diffuse base under a GGX specular layer
//! (metallic and roughness as in the usual PBR model, Schlick's Fresnel, Smith's shadowing);
//! light comes from a map of it in every direction ([`crate::light`]: a studio, or a picture)
//! or a plain sky, from a sun, and from what glows. All of these are asked for straight at every
//! bounce, weighed against finding them by chance. An optional floor under the scene catches
//! the shadows. Pictures get better pass by pass ([`Tracer`]), can be smoothed by what is seen
//! in them ([`crate::denoise`]), are tone mapped to sRGB, and can be written as PNG.

use crate::light::{Env, Shares};
use crate::look::Skin;
use crate::TriMesh;
use nurbix_nurbs::Vec3;
use rayon::prelude::*;
use std::f64::consts::PI;
use std::sync::Arc;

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
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct View {
    pub eye: Vec3,
    pub target: Vec3,
    pub up: Vec3,
    pub fov_y: f64,
    pub width: usize,
    pub height: usize,
}

impl View {
    /// Its axes: ahead, to the right, up.
    fn axes(&self) -> [Vec3; 3] {
        let f = (self.target - self.eye) / (self.target - self.eye).length();
        let r = f.cross(self.up);
        let r = r / r.length().max(1e-300);
        [f, r, r.cross(f)]
    }

    /// The way seen at a place of the picture, 0 to 1 from its left and its top.
    pub fn ray(&self, [x, y]: [f64; 2]) -> Vec3 {
        let [f, r, u] = self.axes();
        let half = (0.5 * self.fov_y).tan();
        let aspect = self.width.max(1) as f64 / self.height.max(1) as f64;
        let d = f + r * ((x * 2.0 - 1.0) * half * aspect) + u * ((1.0 - y * 2.0) * half);
        d / d.length()
    }

    /// Where on the picture what lies `d` from the eye is; none behind it.
    pub fn place(&self, d: Vec3) -> Option<[f64; 2]> {
        let [f, r, u] = self.axes();
        let half = (0.5 * self.fov_y).tan();
        let aspect = self.width.max(1) as f64 / self.height.max(1) as f64;
        let far = d.dot(f);
        let x = d.dot(r) / far / half / aspect;
        let y = d.dot(u) / far / half;
        (far > 0.0).then_some([0.5 * (x + 1.0), 0.5 * (1.0 - y)])
    }
}

/// What the floor under a scene is of.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Floor {
    pub color: [f64; 3],
    pub roughness: f64,
}

impl Floor {
    pub fn grey(albedo: f64) -> Floor {
        Floor {
            color: [albedo; 3],
            roughness: 1.0,
        }
    }
}

/// What is seen behind the scene.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum Backdrop {
    /// Where the light comes from, and the floor as it is.
    #[default]
    Light,
    /// One colour (sRGB), with the shadow the scene throws on the floor.
    Plain([f32; 3]),
    /// Nothing: the picture is clear there, but for the shadow.
    Clear,
}

/// How light becomes the colours of a picture.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Tone {
    /// As film does: strong light and shade, bright colours run into white.
    #[default]
    Film,
    /// Colours as they are, only what is too bright for a picture drawn in.
    True,
}

#[derive(Clone, Debug)]
pub struct Settings {
    /// Paths per pixel.
    pub samples: usize,
    /// The most bounces a path takes.
    pub bounces: usize,
    /// Towards the sun (any length).
    pub sun: Vec3,
    /// The sun's irradiance (on a surface facing it), its colour, and how wide it is seen
    /// (degrees): the wider, the softer its shadows.
    pub sun_power: f64,
    pub sun_color: [f64; 3],
    pub sun_size: f64,
    /// The sky's radiance at the zenith (the horizon is brighter and paler); with `uniform` the
    /// same in every direction. Of a `map` how many times its light.
    pub sky: f64,
    pub uniform: bool,
    /// The light from every direction in place of the sky, and how far it is turned about the
    /// upright axis (radians).
    pub map: Option<Arc<Env>>,
    pub turn: f64,
    /// A floor under the scene (its lowest point); none when `None`.
    pub floor: Option<Floor>,
    /// How high the floor lies; at the lowest point when `None`.
    pub floor_at: Option<f64>,
    pub backdrop: Backdrop,
    /// The camera's lens: how wide it is (0: all is sharp), and how far ahead it is sharp.
    pub lens: f64,
    pub focus: f64,
    /// Multiplies the light before tone mapping.
    pub exposure: f64,
    pub tone: Tone,
    /// Whether the grain of too few paths is smoothed away.
    pub clean: bool,
    pub seed: u64,
}

impl Default for Settings {
    fn default() -> Self {
        Settings {
            samples: 32,
            bounces: 5,
            sun: Vec3::new(0.4, -0.5, 0.75),
            sun_power: 3.0,
            sun_color: [1.0; 3],
            sun_size: 0.5,
            sky: 0.6,
            uniform: false,
            map: None,
            turn: 0.0,
            floor: Some(Floor::grey(0.6)),
            floor_at: None,
            backdrop: Backdrop::Light,
            lens: 0.0,
            focus: 1.0,
            exposure: 1.0,
            tone: Tone::Film,
            clean: false,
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
    /// How much of the picture there is at each point; empty where all of it is.
    pub alpha: Vec<u8>,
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
    /// How far along the ray (origin, 1/direction) it comes into the box, if before `far`.
    fn enter(&self, o: Vec3, inv: Vec3, far: f64) -> Option<f64> {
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
                return None;
            }
        }
        Some(t0)
    }

    /// Half of its surface.
    fn around(&self) -> f64 {
        let d = self.hi - self.lo;
        match d.x >= 0.0 {
            true => d.x * d.y + d.y * d.z + d.z * d.x,
            false => 0.0,
        }
    }

    fn join(&mut self, b: &Aabb) {
        self.grow(b.lo);
        self.grow(b.hi);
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
            Self::build(&mut tris, 0, n, &mut nodes, 0);
        }
        Bvh { nodes, tris }
    }

    /// For many rays: split where they will have the least to do.
    fn for_rays(mut tris: Vec<Tri>) -> Bvh {
        let mut nodes = Vec::new();
        let n = tris.len();
        if n > 0 {
            Self::build(&mut tris, 0, n, &mut nodes, 40);
        }
        Bvh { nodes, tris }
    }

    /// Where to part `tris` so that the boxes of both halves are met least often, if `cb` (the
    /// bounds of their centroids) leaves a choice: the axis and the centroid (times three).
    fn best_split(tris: &[Tri], cb: &Aabb) -> Option<(usize, f64)> {
        const BINS: usize = 16;
        let (lo, d) = (cb.lo, cb.hi - cb.lo);
        let (lo, d) = ([lo.x, lo.y, lo.z], [d.x, d.y, d.z]);
        let mut best: Option<(f64, usize, f64)> = None;
        for axis in 0..3 {
            if d[axis] <= 1e-12 {
                continue;
            }
            let mut bins = [(0usize, Aabb::empty()); BINS];
            let k = BINS as f64 / (3.0 * d[axis]);
            for t in tris {
                let c = t.v[0] + t.v[1] + t.v[2];
                let at = ([c.x, c.y, c.z][axis] - 3.0 * lo[axis]) * k;
                let bin = &mut bins[(at as usize).min(BINS - 1)];
                bin.0 += 1;
                t.v.iter().for_each(|v| bin.1.grow(*v));
            }
            let mut left = [0.0; BINS];
            let (mut n, mut bound) = (0, Aabb::empty());
            for (i, b) in bins.iter().enumerate() {
                n += b.0;
                if b.0 > 0 {
                    bound.join(&b.1);
                }
                left[i] = n as f64 * bound.around();
            }
            let (mut n, mut bound) = (0, Aabb::empty());
            for i in (1..BINS).rev() {
                n += bins[i].0;
                if bins[i].0 > 0 {
                    bound.join(&bins[i].1);
                }
                let cost = left[i - 1] + n as f64 * bound.around();
                let apart = n > 0 && n < tris.len();
                if apart && best.is_none_or(|(c, ..)| cost < c) {
                    best = Some((cost, axis, 3.0 * lo[axis] + i as f64 / k));
                }
            }
        }
        best.map(|(_, axis, at)| (axis, at))
    }

    /// Builds the node of `tris[a..b]` (split by the least work for rays as deep as `fine`, below
    /// that in the middle of the widest axis of the centroids); returns its index.
    fn build(tris: &mut [Tri], a: usize, b: usize, nodes: &mut Vec<Node>, fine: usize) -> u32 {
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
        let mut mid = (a + b) / 2;
        let split = match fine > 0 {
            true => Self::best_split(&tris[a..b], &cb),
            false => None,
        };
        if let Some((axis, at)) = split {
            let first = |t: &Tri| {
                let c = t.v[0] + t.v[1] + t.v[2];
                [c.x, c.y, c.z][axis] < at
            };
            let mut n = a;
            for k in a..b {
                if first(&tris[k]) {
                    tris.swap(n, k);
                    n += 1;
                }
            }
            mid = n;
        }
        if split.is_none() || mid == a || mid == b {
            mid = (a + b) / 2;
            tris[a..b].select_nth_unstable_by(mid - a, |p, q| key(p).total_cmp(&key(q)));
        }
        let fine = fine.saturating_sub(1);
        let l = Self::build(tris, a, mid, nodes, fine);
        let r = Self::build(tris, mid, b, nodes, fine);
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
            if node.bound.enter(o, inv, f64::MAX).is_none() {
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

    /// Goes through the leaves the ray meets before `far`, the nearer ones first; `each` tells
    /// how far is still of interest, `None` ends it.
    fn along(&self, o: Vec3, d: Vec3, mut far: f64, mut each: impl FnMut(usize) -> Option<f64>) {
        if self.nodes.is_empty() {
            return;
        }
        let inv = Vec3::new(1.0 / d.x, 1.0 / d.y, 1.0 / d.z);
        let Some(t) = self.nodes[0].bound.enter(o, inv, far) else {
            return;
        };
        let mut stack = [(0u32, 0.0f64); 80];
        stack[0] = (0, t);
        let mut n = 1;
        while n > 0 {
            n -= 1;
            let (i, t) = stack[n];
            if t > far {
                continue;
            }
            let node = &self.nodes[i as usize];
            if node.count & 0x8000_0000 == 0 {
                for k in node.left as usize..(node.left + node.count) as usize {
                    match each(k) {
                        Some(f) => far = f,
                        None => return,
                    }
                }
                continue;
            }
            let two = [node.left, node.count & 0x7fff_ffff];
            let at = two.map(|i| self.nodes[i as usize].bound.enter(o, inv, far));
            let mut push = |k: usize| {
                if let Some(t) = at[k] {
                    stack[n] = (two[k], t);
                    n += 1;
                }
            };
            match at[0] > at[1] {
                true => [0, 1].map(&mut push),
                false => [1, 0].map(&mut push),
            };
        }
    }

    /// The nearest hit along the ray within `far`: distance, triangle, barycentric (u, v).
    pub fn hit(&self, o: Vec3, d: Vec3, far: f64) -> Option<(f64, usize, f64, f64)> {
        let mut best: Option<(f64, usize, f64, f64)> = None;
        self.along(o, d, far, |k| {
            let now = best.map_or(far, |b| b.0);
            match meets(&self.tris[k], o, d) {
                Some((t, u, v)) if t < now => {
                    best = Some((t, k, u, v));
                    Some(t)
                }
                _ => Some(now),
            }
        });
        best
    }

    /// Whether anything but triangle `but` is met before `far`.
    fn blocked(&self, o: Vec3, d: Vec3, far: f64, but: Option<u32>) -> bool {
        let mut is = false;
        self.along(o, d, far, |k| {
            let met =
                but != Some(k as u32) && meets(&self.tris[k], o, d).is_some_and(|m| m.0 < far);
            is |= met;
            (!met).then_some(far)
        });
        is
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

/// The numbers of one path: each question asked along it is answered by a pair from Sobol's
/// sequence, scrambled by pixel and question (Burley 2020), so that the paths of a pixel spread
/// evenly over everything that can happen.
struct Dice {
    seed: u32,
    index: u32,
    asked: u32,
}

fn mix(mut x: u32) -> u32 {
    x = (x ^ (x >> 16)).wrapping_mul(0x85eb_ca6b);
    x = (x ^ (x >> 13)).wrapping_mul(0xc2b2_ae35);
    x ^ (x >> 16)
}

/// The digits of `x` scrambled, each by those before it.
fn scrambled(x: u32, seed: u32) -> u32 {
    let mut x = x.reverse_bits();
    x ^= x.wrapping_mul(0x3d20_adea);
    x = x.wrapping_add(seed);
    x = x.wrapping_mul((seed >> 16) | 1);
    x ^= x.wrapping_mul(0x0552_6c56);
    x ^= x.wrapping_mul(0x53a2_2864);
    x.reverse_bits()
}

impl Dice {
    fn new(seed: u64, pixel: usize, index: usize) -> Dice {
        let a = mix(seed as u32 ^ 0x9e37_79b9).wrapping_add(mix((seed >> 32) as u32));
        Dice {
            seed: mix(a ^ mix(pixel as u32 ^ 0x5bd1_e995)),
            index: index as u32,
            asked: 0,
        }
    }

    fn pair(&mut self) -> (f64, f64) {
        self.asked += 1;
        let of = mix(self.seed ^ self.asked.wrapping_mul(0x9e37_79b9));
        let i = scrambled(self.index, of);
        // (the second direction numbers of Sobol's sequence)
        let (mut y, mut v, mut k) = (0u32, 1u32 << 31, i);
        while k != 0 {
            if k & 1 != 0 {
                y ^= v;
            }
            v ^= v >> 1;
            k >>= 1;
        }
        let x = scrambled(i.reverse_bits(), mix(of ^ 0x1234_5678));
        let y = scrambled(y, mix(of ^ 0x8765_4321));
        (x as f64 / 4_294_967_296.0, y as f64 / 4_294_967_296.0)
    }

    fn one(&mut self) -> f64 {
        self.pair().0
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

fn lum(c: [f64; 3]) -> f64 {
    0.2126 * c[0] + 0.7152 * c[1] + 0.0722 * c[2]
}

/// The light a ray that leaves the scene receives from a clear sky this bright above.
pub(crate) fn sky(bright: f64, d: Vec3) -> [f64; 3] {
    let up = d.z.max(0.0);
    // the horizon pale and brighter, the zenith blue; below the horizon a dim ground
    if d.z < 0.0 {
        return scale([0.35, 0.33, 0.3], bright * 0.6);
    }
    let zen = [0.32, 0.5, 0.95];
    let hor = [1.0, 1.0, 1.0];
    let t = up.powf(0.5);
    scale(
        add(scale(hor, 1.0 - t), scale(zen, t)),
        bright * (1.4 - 0.4 * t),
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

/// How often the next way is drawn from the glossy layer, the rest from the matt one.
fn glossy(m: &Material, n: Vec3, v: Vec3) -> f64 {
    let f0 = add(
        scale([0.04; 3], 1.0 - m.metallic),
        scale(m.color, m.metallic),
    );
    let f = lum(fresnel(f0, n.dot(v).max(0.0)));
    let matt = lum(m.color) * (1.0 - m.metallic) * (1.0 - f);
    match matt > 1e-6 {
        true => (f / (f + matt)).clamp(0.1, 0.9),
        false => 1.0,
    }
}

/// How close ways are drawn about `l`, per unit of solid angle.
fn closeness(m: &Material, n: Vec3, v: Vec3, l: Vec3, ps: f64) -> f64 {
    let nl = n.dot(l);
    if nl <= 0.0 {
        return 0.0;
    }
    let h = (l + v) / (l + v).length().max(1e-300);
    let (nh, vh) = (n.dot(h).max(0.0), v.dot(h).max(1e-9));
    let a = (m.roughness * m.roughness).max(1e-3);
    ps * ggx_d(a, nh) * nh / (4.0 * vh) + (1.0 - ps) * nl / PI
}

/// What a way counts that could have been drawn in two manners, this close in its own and that
/// close in the other.
fn weight(own: f64, other: f64) -> f64 {
    let (a, b) = (own * own, other * other);
    match (a + b).is_finite() && a + b > 0.0 {
        true => a / (a + b),
        false => f64::from(u8::from(own > other)),
    }
}

/// The light from afar.
struct Around<'a> {
    s: &'a Settings,
    turn: (f64, f64),
    shares: Option<Shares>,
}

impl<'a> Around<'a> {
    fn new(s: &'a Settings) -> Around<'a> {
        let mut out = Around {
            s,
            turn: (s.turn.cos(), s.turn.sin()),
            shares: None,
        };
        out.shares = (s.sky > 0.0).then(|| match &s.map {
            Some(e) => Shares::of(e),
            None => {
                let size = [64, 64];
                Shares::new(size, |x, y| {
                    let d = Env::way([(x as f64 + 0.5) / 64.0, (y as f64 + 0.5) / 64.0]);
                    lum(out.light(d))
                })
            }
        });
        out
    }

    /// A direction of the scene on the map, and back.
    fn on_map(&self, d: Vec3) -> Vec3 {
        let (c, s) = self.turn;
        Vec3::new(c * d.x + s * d.y, c * d.y - s * d.x, d.z)
    }

    fn off_map(&self, d: Vec3) -> Vec3 {
        let (c, s) = self.turn;
        Vec3::new(c * d.x - s * d.y, c * d.y + s * d.x, d.z)
    }

    fn of(&self, d: Vec3, at: impl Fn(&Env, Vec3) -> [f64; 3]) -> [f64; 3] {
        match &self.s.map {
            Some(e) => scale(at(e, self.on_map(d)), self.s.sky),
            None if self.s.uniform => [self.s.sky; 3],
            None => sky(self.s.sky, d),
        }
    }

    /// What comes from direction `d`.
    fn light(&self, d: Vec3) -> [f64; 3] {
        self.of(d, Env::plain)
    }

    /// The same for the eye.
    fn seen(&self, d: Vec3) -> [f64; 3] {
        self.of(d, Env::smooth)
    }

    /// A direction light comes from, and how close they are drawn there.
    fn draw(&self, (u, v): (f64, f64)) -> Option<(Vec3, f64)> {
        let (d, close) = self.shares.as_ref()?.draw(u, v);
        (close > 0.0).then(|| (self.off_map(d), close))
    }

    fn closeness(&self, d: Vec3) -> f64 {
        let s = self.shares.as_ref();
        s.map_or(0.0, |s| s.density_of(self.on_map(d)))
    }

    /// How much light falls on a table with nothing on it.
    fn on_table(&self) -> f64 {
        let s = self.s;
        let sky = match &s.map {
            Some(e) => e.on_table() * s.sky,
            None => Env::painted([128, 256], |d| self.light(d)).on_table(),
        };
        let up = (s.sun.z / s.sun.length().max(1e-300)).max(0.0);
        sky + s.sun_power * up * lum(s.sun_color)
    }
}

/// The triangles that give light: each with the sum of the shares up to it, and how close
/// points on it are drawn (per unit of area).
#[derive(Default)]
struct Lamps {
    sums: Vec<(u32, f64)>,
    close: std::collections::HashMap<u32, f64>,
}

impl Lamps {
    fn new(tris: &[Tri], looks: &[Of]) -> Lamps {
        let mut out = Lamps::default();
        let mut all = 0.0;
        for (k, t) in tris.iter().enumerate() {
            let m = looks[t.obj as usize].material();
            if m.glow <= 0.0 {
                continue;
            }
            let [a, b, c] = t.v;
            let area = 0.5 * (b - a).cross(c - a).length();
            let share = area * m.glow * lum(m.color).max(0.05);
            if area > 0.0 && share.is_finite() {
                all += share;
                out.sums.push((k as u32, all));
                out.close.insert(k as u32, share / area);
            }
        }
        out.close.values_mut().for_each(|c| *c /= all);
        out
    }

    /// A point on one of them.
    fn draw(&self, tris: &[Tri], u: f64, (v, w): (f64, f64)) -> Option<(u32, Vec3)> {
        let all = self.sums.last()?.1;
        let k = self.sums.partition_point(|(_, s)| *s <= u * all);
        let (k, _) = self.sums[k.min(self.sums.len() - 1)];
        let [a, b, c] = tris[k as usize].v;
        let r = v.sqrt();
        Some((k, a * (1.0 - r) + b * (r * (1.0 - w)) + c * (r * w)))
    }

    /// How close ways to triangle `k` are drawn, seen from `far` away at this cosine.
    fn closeness(&self, k: Option<u32>, far: f64, cos: f64) -> f64 {
        let c = k.and_then(|k| self.close.get(&k));
        c.map_or(0.0, |c| c * far * far / cos.abs().max(1e-9))
    }
}

/// What the triangles of a scene are of.
enum Of<'a> {
    Plain(Material),
    Skin(&'a Skin),
}

impl Of<'_> {
    fn material(&self) -> &Material {
        match self {
            Of::Plain(m) => m,
            Of::Skin(s) => &s.material,
        }
    }
}

struct Scene<'a> {
    bvh: Bvh,
    looks: Vec<Of<'a>>,
    floor: Option<(f64, Material)>,
    around: Around<'a>,
    lamps: Lamps,
    /// How bright a white floor with nothing on it is.
    table: f64,
    /// Whether any of it is of glass.
    glass: bool,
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
    /// The triangle; none of them the floor.
    tri: Option<u32>,
}

/// What one camera path found.
#[derive(Default)]
struct Found {
    light: [f64; 3],
    /// How much of it is of the scene, and how much of the floor that only takes its shadow,
    /// with the share of the light that falls there.
    cover: f64,
    ground: f64,
    shade: f64,
    /// The first face that is not glass: its colour, its direction, where it is, and what it is
    /// of in one number.
    color: [f64; 3],
    n: Vec3,
    p: Vec3,
    kind: f64,
    seen: f64,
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
                tri: Some(k as u32),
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
                        tri: None,
                    });
                }
            }
        }
        best
    }

    /// Whether anything is in the way from `p` along `d` before `far`, but for triangle `but`.
    fn blocked(&self, p: Vec3, d: Vec3, far: f64, but: Option<u32>) -> bool {
        let floor = self.floor.as_ref().is_some_and(|(z, _)| {
            let t = (z - p.z) / d.z;
            d.z.abs() > 1e-12 && t > 1e-9 && t < far
        });
        floor || self.bvh.blocked(p, d, far, but)
    }

    /// What of the light from `d` comes to `p`: none behind a solid thing, some of it, in its
    /// colour, through glass (as if that did not bend it).
    fn open(&self, mut p: Vec3, d: Vec3) -> [f64; 3] {
        let mut left = [1.0; 3];
        if !self.glass {
            let k = f64::from(u8::from(!self.blocked(p, d, f64::MAX, None)));
            return [k; 3];
        }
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

    /// The light that falls straight on a face seen from `v` and goes on to there, weighed
    /// against coming upon it by `closeness`.
    fn straight(&self, h: &Hit, p: Vec3, v: Vec3, ps: f64, dice: &mut Dice) -> [f64; 3] {
        let s = self.around.s;
        let mut out = [0.0; 3];
        if s.sun_power > 0.0 {
            let sun = self.sun(dice);
            if h.n.dot(sun) > 0.0 && h.geo.dot(sun) > 0.0 {
                let comes = mul(scale(self.open(p, sun), s.sun_power), s.sun_color);
                if comes != [0.0; 3] {
                    out = add(out, mul(brdf_cos(&h.m, h.n, v, sun), comes));
                }
            }
        }
        if let Some((l, close)) = self.around.draw(dice.pair()) {
            if h.n.dot(l) > 0.0 && h.geo.dot(l) > 0.0 {
                let by = brdf_cos(&h.m, h.n, v, l);
                // (what comes through glass is found by the ways that go there)
                if lum(by) > 0.0 && !self.blocked(p, l, f64::MAX, None) {
                    let k = weight(close, closeness(&h.m, h.n, v, l, ps)) / close;
                    out = add(out, scale(mul(by, self.around.light(l)), k));
                }
            }
        }
        let u = match self.lamps.sums.is_empty() {
            true => return out,
            false => dice.one(),
        };
        if let Some((k, at)) = self.lamps.draw(&self.bvh.tris, u, dice.pair()) {
            let far = (at - p).length().max(1e-300);
            let l = (at - p) / far;
            if h.n.dot(l) > 0.0 && h.geo.dot(l) > 0.0 && h.tri != Some(k) {
                let by = brdf_cos(&h.m, h.n, v, l);
                if lum(by) > 0.0 && !self.blocked(p, l, far * (1.0 - 1e-9), Some(k)) {
                    let tri = &self.bvh.tris[k as usize];
                    let [a, b, c] = tri.v;
                    let geo = (b - a).cross(c - a);
                    let geo = geo / geo.length().max(1e-300);
                    let on = match &self.looks[tri.obj as usize] {
                        Of::Plain(m) => *m,
                        Of::Skin(s) => s.at(at, geo).0,
                    };
                    let close = self.lamps.closeness(Some(k), far, geo.dot(l));
                    let k = weight(close, closeness(&h.m, h.n, v, l, ps)) / close;
                    out = add(out, scale(mul(by, on.color), on.glow * k));
                }
            }
        }
        out
    }

    /// A direction to the sun: its middle, or a place on it.
    fn sun(&self, dice: &mut Dice) -> Vec3 {
        let s = self.around.s;
        let to = s.sun / s.sun.length();
        let wide = (0.5 * s.sun_size.clamp(0.0, 90.0)).to_radians().tan();
        if wide <= 0.0 {
            return to;
        }
        let (u1, u2) = dice.pair();
        let (t, b) = basis(to);
        let (r, phi) = (wide * u1.sqrt(), 2.0 * PI * u2);
        let d = to + t * (r * phi.cos()) + b * (r * phi.sin());
        d / d.length()
    }

    /// The share of the light a floor at `p` gets that would fall there without the scene.
    fn shade(&self, p: Vec3, dice: &mut Dice) -> f64 {
        let s = self.around.s;
        let up = Vec3::new(0.0, 0.0, 1.0);
        let mut got = 0.0;
        let sun = self.sun(dice);
        if s.sun_power > 0.0 && sun.z > 0.0 {
            got += lum(mul(self.open(p, sun), s.sun_color)) * s.sun_power * sun.z;
        }
        if let Some((l, close)) = self.around.draw(dice.pair()).filter(|(l, _)| l.z > 0.0) {
            let k = l.z * weight(close, l.z / PI) / close;
            got += lum(mul(self.open(p, l), self.around.light(l))) * k;
        }
        let (u1, u2) = dice.pair();
        let (t, b) = basis(up);
        let (r, phi) = (u1.sqrt(), 2.0 * PI * u2);
        let l = t * (r * phi.cos()) + b * (r * phi.sin()) + up * (1.0 - u1).sqrt();
        let close = l.z / PI;
        if close > 0.0 {
            let k = PI * weight(close, self.around.closeness(l));
            got += lum(mul(self.open(p, l), self.around.light(l))) * k;
        }
        got / self.table.max(1e-300)
    }

    /// The light along one camera path.
    fn trace(&self, mut o: Vec3, mut d: Vec3, dice: &mut Dice) -> Found {
        let s = self.around.s;
        let mut out = Found {
            cover: 1.0,
            ..Found::default()
        };
        let mut through = [1.0; 3];
        let mut bounce = 0;
        // (glass passed does not count as a bounce, but not for ever)
        let mut panes = 0;
        // how close the way was drawn at the face it comes from; none where nothing could have
        // been asked for straight: from the camera and through glass
        let mut drawn: Option<f64> = None;
        let mut first = true;
        let behind = s.backdrop != Backdrop::Light;
        loop {
            let Some(h) = self.hit(o, d, f64::MAX) else {
                if first && behind {
                    out.cover -= lum(through).min(1.0);
                } else if first {
                    out.light = add(out.light, mul(through, self.around.seen(d)));
                } else {
                    let k = drawn.map_or(1.0, |own| weight(own, self.around.closeness(d)));
                    let comes = scale(self.around.light(d), k);
                    out.light = add(out.light, mul(through, comes));
                }
                break;
            };
            let v = d * -1.0;
            let off = h.geo * 1e-6 * (1.0 + h.p.length());
            let p = h.p + off;
            if first && behind && h.tri.is_none() {
                out.ground = lum(through).min(1.0);
                out.cover -= out.ground;
                out.shade = out.ground * self.shade(p, dice);
                (out.color, out.n, out.p) = ([1.0; 3], h.n, h.p);
                out.seen = 1.0;
                break;
            }
            if h.m.glow > 0.0 {
                let k = drawn.map_or(1.0, |own| {
                    weight(own, self.lamps.closeness(h.tri, h.t, h.geo.dot(d)))
                });
                let gives = scale(h.m.color, h.m.glow * k);
                out.light = add(out.light, mul(through, gives));
            }
            if h.m.clear > 0.0 && dice.one() < h.m.clear {
                panes += 1;
                if panes > 24 {
                    break;
                }
                drawn = None;
                let a = (h.m.roughness * h.m.roughness).max(1e-4);
                let (u1, u2) = dice.pair();
                let n = half_way(h.n, a, u1, u2);
                let n = if n.dot(v) > 0.0 { n } else { h.n };
                let cos = n.dot(v).clamp(0.0, 1.0);
                let eta = if h.within { GLASS } else { 1.0 / GLASS };
                let (back, on) = glass(cos, eta);
                match on.filter(|_| dice.one() >= back) {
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
                        // (what is mirrored in it is on it)
                        if first && behind && !h.within {
                            first = false;
                        }
                        o = p;
                    }
                }
                continue;
            }
            let m = &h.m;
            if out.seen == 0.0 {
                let base = scale([0.04; 3], 1.0 - m.metallic);
                out.color = add(m.color, base);
                (out.n, out.p) = (h.n, h.p);
                out.kind = 2.0 * m.metallic + m.roughness;
                out.seen = 1.0;
            }
            first = false;
            // (the last way is only followed to see whether it comes upon light)
            if bounce >= s.bounces.max(1) {
                break;
            }
            let ps = glossy(m, h.n, v);
            out.light = add(out.light, mul(through, self.straight(&h, p, v, ps, dice)));
            // the next direction: by the glossy layer or the matt one, and what it counts by
            // how close it is drawn by either
            let (u1, u2) = dice.pair();
            let l = if dice.one() < ps {
                let a = (m.roughness * m.roughness).max(1e-3);
                let hv = half_way(h.n, a, u1, u2);
                hv * (2.0 * v.dot(hv)) - v
            } else {
                let (t, b) = basis(h.n);
                let (r, phi) = (u1.sqrt(), 2.0 * PI * u2);
                t * (r * phi.cos()) + b * (r * phi.sin()) + h.n * (1.0 - u1).sqrt()
            };
            let close = closeness(m, h.n, v, l, ps);
            if close <= 0.0 || h.geo.dot(l) <= 0.0 {
                break;
            }
            through = mul(through, scale(brdf_cos(m, h.n, v, l), 1.0 / close));
            if lum(through) <= 0.0 {
                break;
            }
            drawn = Some(close);
            (o, d) = (p, l);
            // Russian roulette after a few bounces
            if bounce >= 2 {
                let q = lum(through).clamp(0.05, 0.95);
                if dice.one() > q {
                    break;
                }
                through = scale(through, 1.0 / q);
            }
            bounce += 1;
        }
        out
    }
}

fn build_scene<'a>(objects: &'a [Object], s: &'a Settings) -> Scene<'a> {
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
    let floor = s.floor.map(|f| {
        (
            s.floor_at.unwrap_or(if low < f64::MAX { low } else { 0.0 }),
            Material {
                color: f.color,
                roughness: f.roughness,
                ..Material::default()
            },
        )
    });
    let bvh = Bvh::for_rays(tris);
    let around = Around::new(s);
    Scene {
        lamps: Lamps::new(&bvh.tris, &looks),
        table: around.on_table(),
        glass: looks.iter().any(|l| l.material().clear > 0.0),
        bvh,
        looks,
        floor,
        around,
    }
}

/// What the paths through one pixel found so far, added up.
#[derive(Clone, Copy, Default)]
struct Cell {
    light: [f32; 3],
    /// Of the brightness of its light without the colour of what is seen, squared.
    square: f32,
    cover: f32,
    ground: f32,
    shade: f32,
    shade_square: f32,
    color: [f32; 3],
    n: [f32; 3],
    /// From what the camera looks at.
    p: [f32; 3],
    kind: f32,
    kind_square: f32,
    seen: f32,
}

/// A picture in the making: it gets better with every pass.
pub struct Tracer<'a> {
    scene: Scene<'a>,
    view: View,
    cells: Vec<Cell>,
    done: usize,
}

impl<'a> Tracer<'a> {
    pub fn new(objects: &'a [Object], view: &View, s: &'a Settings) -> Tracer<'a> {
        let size = view.width.max(1) * view.height.max(1);
        Tracer {
            scene: build_scene(objects, s),
            view: *view,
            cells: vec![Cell::default(); size],
            done: 0,
        }
    }

    /// The paths through each pixel so far.
    pub fn done(&self) -> usize {
        self.done
    }

    /// `n` more paths through each pixel.
    pub fn pass(&mut self, n: usize) {
        let s = self.scene.around.s;
        let v = self.view;
        let [f, r, u] = v.axes();
        let (w, h) = (v.width.max(1), v.height.max(1));
        let half = (0.5 * v.fov_y).tan();
        let aspect = w as f64 / h as f64;
        let (scene, from) = (&self.scene, self.done);
        self.cells.par_iter_mut().enumerate().for_each(|(k, cell)| {
            nurbix_nurbs::work::checkpoint();
            let (x, y) = (k % w, k / w);
            for i in from..from + n {
                let mut dice = Dice::new(s.seed, k, i);
                let (a, b) = dice.pair();
                let px = ((x as f64 + a) / w as f64 * 2.0 - 1.0) * half * aspect;
                let py = (1.0 - (y as f64 + b) / h as f64 * 2.0) * half;
                let mut d = f + r * px + u * py;
                let mut o = v.eye;
                if s.lens > 0.0 {
                    // through a point of the lens to where that is sharp
                    let (a, b) = dice.pair();
                    let (q, phi) = (s.lens * a.sqrt(), 2.0 * PI * b);
                    let sharp = o + d * s.focus.max(1e-9);
                    o = o + r * (q * phi.cos()) + u * (q * phi.sin());
                    d = sharp - o;
                }
                let got = scene.trace(o, d / d.length(), &mut dice);
                let plus = |a: &mut [f32; 3], b: [f64; 3]| {
                    a.iter_mut().zip(b).for_each(|(a, b)| *a += b as f32);
                };
                // (a way that came to nothing sensible is a dark one)
                if got.light.iter().all(|c| c.is_finite()) {
                    plus(&mut cell.light, got.light);
                    let bare = match got.seen > 0.0 {
                        true => lum(got.light) / lum(got.color).max(0.02),
                        false => lum(got.light),
                    };
                    cell.square += (bare * bare) as f32;
                }
                cell.cover += got.cover as f32;
                cell.ground += got.ground as f32;
                cell.shade += got.shade as f32;
                cell.shade_square += (got.shade * got.shade) as f32;
                plus(
                    &mut cell.color,
                    if got.seen > 0.0 { got.color } else { [1.0; 3] },
                );
                if got.seen > 0.0 {
                    let p = got.p - v.target;
                    plus(&mut cell.n, [got.n.x, got.n.y, got.n.z]);
                    plus(&mut cell.p, [p.x, p.y, p.z]);
                    cell.kind += got.kind as f32;
                    cell.kind_square += (got.kind * got.kind) as f32;
                    cell.seen += 1.0;
                }
            }
        });
        self.done += n;
    }

    /// The light (linear RGB) at every pixel, rows top down.
    pub fn light(&self) -> Vec<[f64; 3]> {
        let k = 1.0 / self.done.max(1) as f64;
        let of = |c: &Cell| c.light.map(|x| f64::from(x) * k);
        self.cells.iter().map(of).collect()
    }

    /// The picture as it is by now; `clean` with its grain smoothed away.
    pub fn picture(&self, clean: bool) -> Image {
        let s = self.scene.around.s;
        let (w, h) = (self.view.width.max(1), self.view.height.max(1));
        let n = self.done.max(1) as f32;
        let mean = |x: f32| x / n;
        let mut light: Vec<[f32; 3]> = self.cells.iter().map(|c| c.light.map(mean)).collect();
        let mut shade: Vec<f32> = self.cells.iter().map(|c| mean(c.shade)).collect();
        if clean && self.done > 1 {
            self.smooth(&mut light, &mut shade);
        }
        let back = match s.backdrop {
            Backdrop::Light => None,
            Backdrop::Plain(c) => Some(Some(c)),
            Backdrop::Clear => Some(None),
        };
        let mut rgb = Vec::with_capacity(w * h * 3);
        let mut alpha = Vec::new();
        for ((c, light), shade) in self.cells.iter().zip(&light).zip(&shade) {
            let Some(back) = back else {
                let of = light.map(|x| f64::from(x) * s.exposure);
                rgb.extend(toned(of, s.tone).map(byte));
                continue;
            };
            // the scene over its shadow over what is behind
            let cover = f64::from(mean(c.cover)).clamp(0.0, 1.0);
            let dark = f64::from(mean(c.ground) - shade).clamp(0.0, 1.0 - cover);
            let of = light.map(|x| f64::from(x) * s.exposure / cover.max(1e-3));
            let on = toned(of, s.tone).map(|x| x * cover);
            let all = cover + dark;
            match back {
                Some(b) => rgb.extend::<[u8; 3]>(std::array::from_fn(|k| {
                    byte(on[k] + f64::from(b[k]) * (1.0 - all))
                })),
                None => {
                    rgb.extend(on.map(|x| byte(x / all.max(1e-6))));
                    alpha.push(byte(all));
                }
            }
        }
        Image {
            width: w,
            height: h,
            rgb,
            alpha,
        }
    }

    fn smooth(&self, light: &mut [[f32; 3]], shade: &mut Vec<f32>) {
        use crate::denoise::{smoothed, Guide};
        let n = self.done as f32;
        // how far the mean of the paths may be off, squared
        let off = |sum: f32, square: f32| {
            let mean = sum / n;
            ((square / n - mean * mean) / (n - 1.0)).max(0.0)
        };
        let dot = |c: [f32; 3]| 0.2126 * c[0] + 0.7152 * c[1] + 0.0722 * c[2];
        let lens = self.scene.around.s.lens > 0.0;
        let guides: Vec<Guide> = (self.cells.iter())
            .map(|c| {
                let k = 1.0 / c.seen.max(1.0);
                let long = c.n.iter().map(|x| x * x).sum::<f32>().sqrt().max(1e-9);
                let kinds = (c.kind_square * k - (c.kind * k).powi(2)).max(0.0).sqrt();
                let part = c.seen / n;
                let mixed = kinds + (1.0 - long * k).max(0.0) + part * (1.0 - part);
                Guide {
                    n: c.n.map(|x| x / long),
                    p: c.p.map(|x| x * k),
                    kind: c.kind * k,
                    seen: part,
                    mixed: if lens { mixed } else { 0.0 },
                }
            })
            .collect();
        let v = &self.view;
        let eye = v.eye - v.target;
        let eye = [eye.x, eye.y, eye.z].map(|x| x as f32);
        let angle = (2.0 * (0.5 * v.fov_y).tan() / v.height.max(1) as f64) as f32;
        let size = [v.width.max(1), v.height.max(1)];
        let levels = if self.done < 64 { 4 } else { 3 };
        // the light without the colour of what it falls on, which is smooth where a pattern is
        // not
        let base: Vec<[f32; 3]> = (self.cells.iter())
            .map(|c| c.color.map(|x| (x / n).max(0.02)))
            .collect();
        let bare: Vec<[f32; 3]> = (light.iter().zip(&base))
            .map(|(l, b)| std::array::from_fn(|k| l[k] / b[k]))
            .collect();
        let noise: Vec<f32> = (self.cells.iter().zip(&bare))
            .map(|(c, b)| ((c.square / n - dot(*b).powi(2)) / (n - 1.0)).max(0.0))
            .collect();
        let clean = smoothed(size, bare, noise, &guides, eye, angle, levels);
        for ((l, c), b) in light.iter_mut().zip(clean).zip(&base) {
            *l = std::array::from_fn(|k| c[k] * b[k]);
        }
        if self.scene.around.s.backdrop != Backdrop::Light {
            let grey: Vec<[f32; 3]> = shade.iter().map(|s| [*s; 3]).collect();
            let noise: Vec<f32> = (self.cells.iter())
                .map(|c| off(c.shade, c.shade_square))
                .collect();
            let clean = smoothed(size, grey, noise, &guides, eye, angle, levels);
            *shade = clean.iter().map(|c| c[0]).collect();
        }
    }
}

/// The light (linear RGB) at every pixel, rows top down: the mean of `samples` paths each.
pub fn render_linear(objects: &[Object], view: &View, s: &Settings) -> Vec<[f64; 3]> {
    let mut t = Tracer::new(objects, view, s);
    t.pass(s.samples.max(1));
    t.light()
}

/// Light as a picture shows it, 0 to 1 in sRGB.
fn toned(c: [f64; 3], tone: Tone) -> [f64; 3] {
    let c = c.map(|x| x.max(0.0));
    let c = match tone {
        // the ACES fit
        Tone::Film => c.map(|x| (x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14)),
        // as the glTF viewers show products (Khronos PBR neutral)
        Tone::True => {
            let least = c[0].min(c[1]).min(c[2]);
            let off = match least < 0.08 {
                true => least - 6.25 * least * least,
                false => 0.04,
            };
            let c = c.map(|x| x - off);
            let most = c[0].max(c[1]).max(c[2]);
            let from = 0.8 - 0.04;
            if most < from {
                c
            } else {
                let room = 1.0 - from;
                let to = 1.0 - room * room / (most + room - from);
                let pale = 1.0 - 1.0 / (0.15 * (most - to) + 1.0);
                c.map(|x| {
                    let x = x * to / most;
                    x + (to - x) * pale
                })
            }
        }
    };
    c.map(|t| {
        let t = t.clamp(0.0, 1.0);
        match t <= 0.003_130_8 {
            true => 12.92 * t,
            false => 1.055 * t.powf(1.0 / 2.4) - 0.055,
        }
    })
}

fn byte(x: f64) -> u8 {
    (x * 255.0 + 0.5).clamp(0.0, 255.0) as u8
}

/// The scene rendered and tone mapped.
pub fn render(objects: &[Object], view: &View, s: &Settings) -> Image {
    let mut t = Tracer::new(objects, view, s);
    t.pass(s.samples.max(1));
    t.picture(s.clean)
}

/// The image as a PNG file (8-bit RGB, or RGBA where some of it is clear; no filtering, zlib
/// at level 6).
pub fn png(img: &Image) -> Vec<u8> {
    let clear = img.alpha.len() == img.width * img.height;
    let mut raw = Vec::with_capacity((img.width * 4 + 1) * img.height);
    for (y, row) in img.rgb.chunks(img.width * 3).enumerate() {
        raw.push(0);
        if clear {
            let alpha = &img.alpha[y * img.width..];
            for (c, a) in row.chunks(3).zip(alpha) {
                raw.extend_from_slice(c);
                raw.push(*a);
            }
        } else {
            raw.extend_from_slice(row);
        }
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
    ihdr.extend_from_slice(&[8, if clear { 6 } else { 2 }, 0, 0, 0]);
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
            floor: Some(Floor::grey(0.5)),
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
            let s = Settings::default();
            let got = build_scene(&o, &s).open(Vec3::ZERO, up);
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
            alpha: Vec::new(),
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

    /// A ball on a floor, a lamp beside it, in a studio.
    fn studio(samples: usize) -> (Vec<Object>, View, Settings) {
        let mut lamp = sphere(0.25, 24);
        for v in &mut lamp.vertices {
            *v += Vec3::new(-1.2, -1.0, 0.25);
        }
        let lamp = Object {
            mesh: lamp,
            material: Material {
                color: [1.0, 0.7, 0.3],
                glow: 4.0,
                ..Material::default()
            },
            ..Object::default()
        };
        let view = View {
            eye: Vec3::new(3.0, -5.0, 3.0),
            target: Vec3::new(0.0, 0.0, 0.7),
            up: Vec3::new(0.0, 0.0, 1.0),
            fov_y: 0.7,
            width: 96,
            height: 72,
        };
        let s = Settings {
            samples,
            sky: 1.0,
            sun_power: 0.0,
            map: Some(Arc::new(crate::light::Studio::Softboxes.map())),
            ..Settings::default()
        };
        (vec![ball(), lamp], view, s)
    }

    /// How far pictures are apart, as the eye sees it.
    fn apart(a: &Image, b: &Image) -> f64 {
        let d = a.rgb.iter().zip(&b.rgb);
        let sum: f64 = d.map(|(a, b)| (*a as f64 - *b as f64).powi(2)).sum();
        (sum / a.rgb.len() as f64).sqrt()
    }

    #[test]
    fn the_grain_goes_and_the_picture_stays() {
        let (o, mut view, s) = studio(1);
        (view.width, view.height) = (160, 120);
        let other = Settings {
            seed: 99,
            ..s.clone()
        };
        let mut right = Tracer::new(&o, &view, &other);
        right.pass(1024);
        let right = right.picture(false);
        let mut t = Tracer::new(&o, &view, &s);
        for (n, most) in [(8, 0.4), (24, 0.6), (96, 0.9)] {
            t.pass(n);
            let (raw, clean) = (t.picture(false), t.picture(true));
            let (raw, clean) = (apart(&raw, &right), apart(&clean, &right));
            println!("{} paths: {raw:.2} off, {clean:.2} smoothed", t.done());
            assert!(clean < most * raw, "{} paths: {raw} {clean}", t.done());
        }
    }

    #[test]
    fn passes_add_up_to_the_same_picture() {
        let (o, view, s) = studio(12);
        let mut t = Tracer::new(&o, &view, &s);
        for n in [1, 2, 9] {
            t.pass(n);
        }
        assert_eq!(t.picture(false), render(&o, &view, &s));
    }

    #[test]
    fn a_lamp_lights_a_floor_as_much_as_it_should() {
        // a ball of radius r shining L, its middle d above a matt floor: L (r / d)² of it
        // comes back per unit of albedo
        let (r, d, l) = (0.2, 2.0, 5.0);
        let mut m = sphere(r, 64);
        for v in &mut m.vertices {
            v.z += d;
        }
        let lamp = Object {
            mesh: m,
            material: Material {
                color: [1.0; 3],
                glow: l,
                ..Material::default()
            },
            ..Object::default()
        };
        // (a speck that holds the floor down)
        let mut speck = sphere(1e-4, 8);
        for v in &mut speck.vertices {
            v.x += 50.0;
        }
        let speck = Object {
            mesh: speck,
            ..Object::default()
        };
        let view = View {
            eye: Vec3::new(1.0, 0.0, 0.5),
            target: Vec3::ZERO,
            up: Vec3::new(0.0, 0.0, 1.0),
            fov_y: 0.01,
            width: 8,
            height: 8,
        };
        let s = Settings {
            samples: 128,
            sky: 0.0,
            sun_power: 0.0,
            floor: Some(Floor::grey(0.5)),
            ..Settings::default()
        };
        let got = mean(&render_linear(&[lamp, speck], &view, &s));
        let want = 0.5 * l * (r / d).powi(2);
        // (the thin gloss over the floor takes and gives a little)
        assert!((got / want - 1.0).abs() < 0.06, "{got} {want}");
    }

    #[test]
    fn light_from_a_map_falls_as_that_from_the_sky_does() {
        // the same lamp small and bright in a map: on a table as bright as the map adds up to
        let map = Env::painted([128, 64], |d| {
            let near = d.dot(Vec3::new(0.0, 0.6, 0.8)) > 0.99;
            [if near { 400.0 } else { 0.05 }; 3]
        });
        let mut speck = sphere(1e-4, 8);
        for v in &mut speck.vertices {
            v.x += 50.0;
        }
        let o = [Object {
            mesh: speck,
            ..Object::default()
        }];
        let view = View {
            eye: Vec3::new(0.0, 0.0, 3.0),
            target: Vec3::ZERO,
            up: Vec3::new(0.0, 1.0, 0.0),
            fov_y: 0.2,
            width: 8,
            height: 8,
        };
        let s = Settings {
            samples: 64,
            sky: 2.0,
            turn: 1.0,
            sun_power: 0.0,
            map: Some(Arc::new(map)),
            floor: Some(Floor::grey(0.5)),
            ..Settings::default()
        };
        let got = mean(&render_linear(&o, &view, &s));
        let want = 0.5 * Around::new(&s).on_table() / PI;
        assert!((got / want - 1.0).abs() < 0.06, "{got} {want}");
    }

    #[test]
    fn a_picture_without_a_background_keeps_the_shadow() {
        let (mut o, view, s) = studio(64);
        o.pop();
        let s = Settings {
            backdrop: Backdrop::Clear,
            sun_power: 4.0,
            sun: Vec3::new(1.0, -0.3, 1.0),
            ..s
        };
        let img = render(&o, &view, &s);
        assert_eq!(img.alpha.len(), 96 * 72);
        let at = |x: usize, y: usize| img.alpha[y * 96 + x];
        // (next to) nothing far behind, all of the ball, and some of its shadow to its left
        assert!(at(2, 2) < 12, "{}", at(2, 2));
        assert_eq!(at(48, 36), 255);
        let row = &img.alpha[52 * 96..53 * 96];
        assert!(row[..40].iter().any(|a| (60..250).contains(a)), "{row:?}");
        // (far from the ball the floor has all its light, but for a little grain)
        assert!(at(94, 70) < 12, "{}", at(94, 70));
        // over white it is the same picture with a white ground
        let on = Settings {
            backdrop: Backdrop::Plain([1.0; 3]),
            ..s
        };
        let on = render(&o, &view, &on);
        assert!(on.alpha.is_empty());
        assert!(on.rgb[(2 * 96 + 2) * 3] > 243);
        let png = png(&img);
        assert_eq!(png[25], 6);
    }

    #[test]
    fn a_lens_blurs_what_is_nearer_and_farther_than_it_is_set_to() {
        let (o, view, s) = studio(64);
        let far = (view.target - view.eye).length();
        // how hard the edge of the ball is: the most a point differs from the one beside it
        let edge = |lens: f64, focus: f64| {
            let s = Settings {
                lens,
                focus,
                backdrop: Backdrop::Plain([1.0; 3]),
                floor: None,
                ..s.clone()
            };
            let img = render(&o[..1], &view, &s);
            let row: Vec<i32> = (img.rgb[36 * 96 * 3..37 * 96 * 3].chunks(3))
                .map(|c| i32::from(c[1]))
                .collect();
            row.windows(2).map(|w| (w[0] - w[1]).abs()).max().unwrap()
        };
        let (sharp, set, off) = (edge(0.0, 1.0), edge(0.15, far), edge(0.15, 0.5 * far));
        assert!(
            set * 10 > sharp * 7 && off * 10 < sharp * 6,
            "{sharp} {set} {off}"
        );
    }

    #[test]
    fn places_on_the_picture_and_ways_go_both_ways() {
        let (_, view, _) = studio(1);
        for at in [[0.5, 0.5], [0.1, 0.9], [0.8, 0.2]] {
            let back = view.place(view.ray(at) * 7.0).unwrap();
            assert!((back[0] - at[0]).abs() < 1e-12 && (back[1] - at[1]).abs() < 1e-12);
        }
        assert!(view.place(view.ray([0.5, 0.5]) * -1.0).is_none());
    }
}
