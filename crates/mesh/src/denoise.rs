//! Grain taken out of a path-traced picture: a wavelet filter that stops at edges (Dammertz
//! and others, 2010), which knows them from what is seen at each point (which way the face
//! looks, where it is, what it is of) and how much of the difference to a neighbour can be
//! grain from how much the paths of the point differed among themselves (as McCool, 1999).

use rayon::prelude::*;

/// What is seen at a point of a picture.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Guide {
    /// Its face's direction, where it is, and what it is of in one number.
    pub n: [f32; 3],
    pub p: [f32; 3],
    pub kind: f32,
    /// The share of the point that is anything at all.
    pub seen: f32,
    /// How much of several things is seen there at once, as out of focus.
    pub mixed: f32,
}

fn bright(c: [f32; 3]) -> f32 {
    0.2126 * c[0] + 0.7152 * c[1] + 0.0722 * c[2]
}

fn dot(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// `light` of a picture without its grain. `noise` is how far each point may be off, squared;
/// `eye` is where it is seen from and `angle` how wide a point is seen; with each of the
/// `levels` the light of points twice as far away is asked.
pub(crate) fn smoothed(
    [w, h]: [usize; 2],
    mut light: Vec<[f32; 3]>,
    mut noise: Vec<f32>,
    guides: &[Guide],
    eye: [f32; 3],
    angle: f32,
    levels: usize,
) -> Vec<[f32; 3]> {
    despeckle([w, h], &mut light, &mut noise);
    // (how wide a point is where it lies)
    let wide: Vec<f32> = (guides.par_iter())
        .map(|g| {
            let d: [f32; 3] = std::array::from_fn(|k| g.p[k] - eye[k]);
            dot(d, d).sqrt() * angle
        })
        .collect();
    const KERNEL: [f32; 3] = [3.0 / 8.0, 1.0 / 4.0, 1.0 / 16.0];
    for level in 0..levels {
        nurbix_nurbs::work::checkpoint();
        let step = 1i64 << level;
        // what is known of the grain at a point is itself grainy: from its surroundings
        let calm: Vec<f32> = (0..w * h)
            .into_par_iter()
            .map(|k| {
                let (x, y) = ((k % w) as i64, (k / w) as i64);
                let (mut sum, mut all) = (0.0, 0.0);
                for dy in -1..=1i64 {
                    for dx in -1..=1i64 {
                        let (qx, qy) = (x + dx, y + dy);
                        if qx < 0 || qy < 0 || qx >= w as i64 || qy >= h as i64 {
                            continue;
                        }
                        let by = [0.5f32, 0.25][dx.unsigned_abs() as usize]
                            * [0.5f32, 0.25][dy.unsigned_abs() as usize];
                        sum += by * noise[qy as usize * w + qx as usize];
                        all += by;
                    }
                }
                sum / all
            })
            .collect();
        let next: Vec<([f32; 3], f32)> = (0..w * h)
            .into_par_iter()
            .map(|k| {
                let (x, y) = ((k % w) as i64, (k / w) as i64);
                let g = &guides[k];
                let here = bright(light[k]);
                let grain = 2.5 * calm[k].sqrt() + 1e-4 * here + 1e-6;
                let own = KERNEL[0] * KERNEL[0];
                let mut sum = light[k].map(|c| c * own);
                let (mut off, mut all) = (noise[k] * own * own, own);
                for dy in -2..=2i64 {
                    for dx in -2..=2i64 {
                        let (qx, qy) = (x + dx * step, y + dy * step);
                        if (dx, dy) == (0, 0)
                            || qx < 0
                            || qy < 0
                            || qx >= w as i64
                            || qy >= h as i64
                        {
                            continue;
                        }
                        let q = qy as usize * w + qx as usize;
                        let of = &guides[q];
                        let mut far =
                            12.0 * (g.seen - of.seen).abs() + 3.0 * (g.kind - of.kind).abs();
                        if g.seen > 0.0 && of.seen > 0.0 {
                            let d = std::array::from_fn(|k| of.p[k] - g.p[k]);
                            // (how far off the face here the other point lies)
                            let reach = wide[k] * step as f32 * 2.0;
                            far += dot(g.n, d).abs() / reach.max(1e-12);
                            far += 40.0 * (1.0 - dot(g.n, of.n)).max(0.0);
                        }
                        // (what is out of focus has no edges to stop at)
                        far /= 1.0 + 25.0 * g.mixed.max(of.mixed);
                        far += (bright(light[q]) - here).abs() / grain;
                        if far > 12.0 {
                            continue;
                        }
                        let by = KERNEL[dx.unsigned_abs() as usize]
                            * KERNEL[dy.unsigned_abs() as usize]
                            * (-far).exp();
                        for (s, c) in sum.iter_mut().zip(light[q]) {
                            *s += by * c;
                        }
                        off += by * by * noise[q];
                        all += by;
                    }
                }
                (sum.map(|c| c / all), off / (all * all))
            })
            .collect();
        for (k, (c, n)) in next.into_iter().enumerate() {
            (light[k], noise[k]) = (c, n);
        }
    }
    light
}

/// Single points far brighter than all round them, which one lucky path makes, brought down to
/// the brightest of those.
fn despeckle([w, h]: [usize; 2], light: &mut [[f32; 3]], noise: &mut [f32]) {
    let was = light.to_vec();
    let calm: Vec<([f32; 3], f32)> = (0..w * h)
        .into_par_iter()
        .map(|k| {
            let (x, y) = ((k % w) as i64, (k / w) as i64);
            let here = bright(was[k]);
            let mut round = [0.0f32; 8];
            let mut n = 0;
            for dy in -1..=1i64 {
                for dx in -1..=1i64 {
                    let (qx, qy) = (x + dx, y + dy);
                    if (dx, dy) != (0, 0) && qx >= 0 && qy >= 0 && qx < w as i64 && qy < h as i64 {
                        round[n] = bright(was[qy as usize * w + qx as usize]);
                        n += 1;
                    }
                }
            }
            let round = &mut round[..n];
            round.sort_by(|a, b| b.total_cmp(a));
            // (the second brightest: two such points may lie side by side)
            let most = round.get(1).copied().unwrap_or(here);
            if here > 1.5 * most && noise[k].sqrt() > 0.25 * here {
                let by = most / here;
                return (was[k].map(|c| c * by), noise[k] * by * by);
            }
            (was[k], noise[k])
        })
        .collect();
    for (k, (c, n)) in calm.into_iter().enumerate() {
        (light[k], noise[k]) = (c, n);
    }
}
