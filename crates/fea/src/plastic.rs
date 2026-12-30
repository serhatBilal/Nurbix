//! What stays when a part is loaded beyond its yield strength: von Mises plasticity with
//! hardening (small strains), the load put on step by step and taken off again. Every step is
//! solved by Newton's method with the tangent that belongs to the stress update; an element's
//! change of volume is taken as one (B-bar), so that plastic flow, which keeps the volume,
//! does not lock the mesh.

use crate::mesh::{gauss4, Tet10Mesh};
use crate::solve::{held, loads_of, pcg_with, space_derivs, strain, to_nodes};
use crate::solve::{von_mises, Bsr, Bulk, Problem, Solution};
use nurbix_nurbs::Vec3;
use rayon::prelude::*;

type D = [[f64; 6]; 6];

/// How the strength grows with plastic strain: (plastic strain, stress in MPa), from strain 0
/// on and rising; after the last point it stays.
#[derive(Clone, Debug, PartialEq)]
pub struct Hardening(pub Vec<[f64; 2]>);

impl Hardening {
    /// The strength `yields`, and beyond it stress growing by `tangent` for each strain up to
    /// the strength `most` (MPa).
    pub fn bilinear(young: f64, yields: f64, tangent: f64, most: f64) -> Hardening {
        if tangent <= 0.0 || most <= yields {
            return Hardening(vec![[0.0, yields]]);
        }
        let h = young * tangent / (young - tangent).max(1e-6 * young);
        Hardening(vec![[0.0, yields], [(most - yields) / h, most]])
    }

    fn check(&self) -> Result<(), String> {
        let p = &self.0;
        let sound = p.first().is_some_and(|a| a[0] == 0.0 && a[1] > 0.0)
            && p.iter().flatten().all(|v| v.is_finite())
            && p.windows(2)
                .all(|w| w[1][0] > w[0][0] && w[1][1] >= w[0][1]);
        match sound {
            true => Ok(()),
            false => Err("the strength over plastic strain must start at 0 and rise".into()),
        }
    }

    /// The strength at a plastic strain.
    fn at(&self, a: f64) -> f64 {
        let k = self.0.partition_point(|p| p[0] <= a);
        let (Some(p), next) = (self.0.get(k - 1), self.0.get(k)) else {
            return self.0[0][1];
        };
        next.map_or(p[1], |q| p[1] + (a - p[0]) * (q[1] - p[1]) / (q[0] - p[0]))
    }

    /// The plastic strain `g` a step adds from `a` on when the stress would be `q` without it
    /// (3 G `g` less with it), and how fast the strength grows there.
    fn flow(&self, a: f64, q: f64, g3: f64) -> (f64, f64) {
        let p = &self.0;
        let mut k = p.partition_point(|v| v[0] <= a).max(1);
        loop {
            let from = p[k - 1];
            let h = p
                .get(k)
                .map_or(0.0, |n| (n[1] - from[1]) / (n[0] - from[0]));
            // q − 3 G g = strength at a + g
            let g = (q - from[1] - h * (a - from[0])) / (g3 + h);
            match p.get(k) {
                Some(n) if a + g > n[0] => k += 1,
                _ => return (g.max(0.0), h),
            }
        }
    }
}

/// What a bit of the material has been through: its plastic strain (engineering shears) and
/// how much of it there was in all.
#[derive(Clone, Copy, Debug, Default)]
struct Past {
    strain: [f64; 6],
    sum: f64,
}

/// A part loaded beyond its strength.
#[derive(Clone, Debug, Default)]
pub struct Plastic {
    /// At the load reached.
    pub loaded: Solution,
    /// With the loads taken off again: what has stayed.
    pub after: Solution,
    /// The plastic strain at every node, under load.
    pub plastic: Vec<f64>,
    pub max_plastic: f64,
    /// The share of the loads the first bit yields at.
    pub first: f64,
    /// The share of the loads that was reached: less than 1 where the part gives way.
    pub reached: f64,
    /// The load's share and the largest displacement, step by step.
    pub path: Vec<[f64; 2]>,
    /// How many systems were solved.
    pub rounds: usize,
}

/// The stress for the strain `eps` of material that has been through `past`; what it has been
/// through then, and the tangent when `tangent`.
fn update(
    d: &D,
    hard: &Hardening,
    past: &Past,
    eps: &[f64; 6],
    tangent: bool,
) -> ([f64; 6], Past, D) {
    let mu = d[3][3];
    let mut s = [0.0; 6];
    let left: [f64; 6] = std::array::from_fn(|k| eps[k] - past.strain[k]);
    for i in 0..6 {
        s[i] = (0..6).map(|k| d[i][k] * left[k]).sum();
    }
    let q = von_mises(&s);
    let strength = hard.at(past.sum);
    if q <= strength * (1.0 + 1e-12) {
        return (s, *past, *d);
    }
    let (g, h) = hard.flow(past.sum, q, 3.0 * mu);
    let mean = (s[0] + s[1] + s[2]) / 3.0;
    let dev: [f64; 6] = std::array::from_fn(|k| if k < 3 { s[k] - mean } else { s[k] });
    let keep = 1.0 - 3.0 * mu * g / q;
    let mut now = *past;
    now.sum += g;
    let mut out = [0.0; 6];
    for k in 0..6 {
        // (the flow goes along the deviator: 3/2 s / q, twice that in engineering shears)
        let twice = if k < 3 { 1.0 } else { 2.0 };
        now.strain[k] += 1.5 * twice * g * dev[k] / q;
        out[k] = dev[k] * keep + if k < 3 { mean } else { 0.0 };
    }
    let mut t = *d;
    if tangent {
        let bulk = (d[0][0] + 2.0 * d[0][1]) / 3.0;
        let bar = 3.0 * mu / (3.0 * mu + h) - (1.0 - keep);
        // n n with n the deviator over its length, |s|² = 2/3 q²
        let nn = 2.0 * mu * bar * 1.5 / (q * q);
        for i in 0..6 {
            for j in 0..6 {
                let mut v = -nn * dev[i] * dev[j];
                if i < 3 && j < 3 {
                    v += bulk + 2.0 * mu * keep * (if i == j { 1.0 } else { 0.0 } - 1.0 / 3.0);
                } else if i == j {
                    v += mu * keep;
                }
                t[i][j] = v;
            }
        }
    }
    (out, now, t)
}

/// The shape derivatives at an element's Gauss points and their weights, and the mean of the
/// derivatives over the element.
type Shapes = ([([[f64; 3]; 10], f64); 4], [[f64; 3]; 10]);

fn shapes(x: &[Vec3; 10]) -> Option<Shapes> {
    let mut at = [([[0.0; 3]; 10], 0.0); 4];
    let mut mean = [[0.0; 3]; 10];
    let mut volume = 0.0;
    for (g, (l, w)) in gauss4().into_iter().enumerate() {
        let (dn, det) = space_derivs(x, l)?;
        at[g] = (dn, w * det);
        volume += w * det;
        for n in 0..10 {
            (0..3).for_each(|c| mean[n][c] += dn[n][c] * w * det);
        }
    }
    mean.iter_mut().flatten().for_each(|v| *v /= volume);
    Some((at, mean))
}

/// The strain at a Gauss point with the element's one change of volume.
fn strain_bar(dn: &[[f64; 3]; 10], mean: &[[f64; 3]; 10], u: &[Vec3; 10]) -> [f64; 6] {
    let mut e = strain(dn, u);
    let grows = |d: &[[f64; 3]; 10]| -> f64 {
        (0..10)
            .map(|n| d[n][0] * u[n].x + d[n][1] * u[n].y + d[n][2] * u[n].z)
            .sum()
    };
    let more = (grows(mean) - (e[0] + e[1] + e[2])) / 3.0;
    (0..3).for_each(|k| e[k] += more);
    e
}

struct Sim<'a> {
    p: &'a Problem<'a>,
    d: D,
    hard: &'a Hardening,
    /// A matrix with the pattern of the stiffness.
    pattern: Bsr,
}

/// What the material has been through at every Gauss point.
type State = Vec<[Past; 4]>;

impl Sim<'_> {
    fn mesh(&self) -> &Tet10Mesh {
        self.p.mesh
    }

    /// The forces the stresses put on the nodes for the displacements `u`, the stresses, and
    /// what the material has been through then. `share` of the warmth is there.
    #[allow(clippy::type_complexity)]
    fn inner(
        &self,
        u: &[Vec3],
        past: &State,
        share: f64,
    ) -> Result<(Vec<Vec3>, Vec<[[f64; 6]; 4]>, State), String> {
        let mesh = self.mesh();
        let own: Vec<Option<([Vec3; 10], [[f64; 6]; 4], [Past; 4])>> = (mesh.elems.par_iter())
            .zip(past)
            .map(|(e, past)| {
                let (at, mean) = shapes(&e.map(|i| mesh.nodes[i as usize]))?;
                let ue = e.map(|i| u[i as usize]);
                let (mut f, mut stress, mut now) = ([Vec3::ZERO; 10], [[0.0; 6]; 4], *past);
                for (g, (dn, w)) in at.iter().enumerate() {
                    let mut eps = strain_bar(dn, &mean, &ue);
                    let grown = share * self.p.bulk.grown(e, gauss4()[g].0);
                    (0..3).for_each(|k| eps[k] -= grown);
                    let (s, after, _) = update(&self.d, self.hard, &past[g], &eps, false);
                    (stress[g], now[g]) = (s, after);
                    let third = (s[0] + s[1] + s[2]) / 3.0;
                    for n in 0..10 {
                        let [x, y, z] = dn[n];
                        let m = mean[n];
                        f[n] += Vec3::new(
                            x * s[0] + y * s[3] + z * s[5] + third * (m[0] - x),
                            y * s[1] + x * s[3] + z * s[4] + third * (m[1] - y),
                            z * s[2] + y * s[4] + x * s[5] + third * (m[2] - z),
                        ) * *w;
                    }
                }
                Some((f, stress, now))
            })
            .collect();
        let mut f = vec![Vec3::ZERO; mesh.nodes.len()];
        let (mut stress, mut state) =
            (Vec::with_capacity(own.len()), Vec::with_capacity(own.len()));
        for (e, o) in mesh.elems.iter().zip(own) {
            let (fe, s, now) =
                o.ok_or("an element is turned inside out (mesh too coarse for the curvature)")?;
            (0..10).for_each(|k| f[e[k] as usize] += fe[k]);
            stress.push(s);
            state.push(now);
        }
        Ok((f, stress, state))
    }

    /// The stiffness against a further small movement.
    fn tangent(&self, u: &[Vec3], past: &State, share: f64) -> Bsr {
        let mesh = self.mesh();
        let blocks: Vec<Vec<[[f64; 3]; 3]>> = (mesh.elems.par_iter())
            .zip(past)
            .map(|(e, past)| {
                let mut k = vec![[[0.0; 3]; 3]; 100];
                let Some((at, mean)) = shapes(&e.map(|i| mesh.nodes[i as usize])) else {
                    return k;
                };
                let ue = e.map(|i| u[i as usize]);
                for (g, (dn, w)) in at.iter().enumerate() {
                    let mut eps = strain_bar(dn, &mean, &ue);
                    let grown = share * self.p.bulk.grown(e, gauss4()[g].0);
                    (0..3).for_each(|k| eps[k] -= grown);
                    let (_, _, d) = update(&self.d, self.hard, &past[g], &eps, true);
                    let b: [[[f64; 3]; 6]; 10] = std::array::from_fn(|n| {
                        let [x, y, z] = dn[n];
                        let m = [
                            (mean[n][0] - x) / 3.0,
                            (mean[n][1] - y) / 3.0,
                            (mean[n][2] - z) / 3.0,
                        ];
                        [
                            [x + m[0], m[1], m[2]],
                            [m[0], y + m[1], m[2]],
                            [m[0], m[1], z + m[2]],
                            [y, x, 0.0],
                            [0.0, z, y],
                            [z, 0.0, x],
                        ]
                    });
                    let db: [[[f64; 3]; 6]; 10] = std::array::from_fn(|n| {
                        std::array::from_fn(|i| {
                            std::array::from_fn(|c| (0..6).map(|m| d[i][m] * b[n][m][c]).sum())
                        })
                    });
                    for a in 0..10 {
                        for n in 0..10 {
                            let to = &mut k[a * 10 + n];
                            for r in 0..3 {
                                for c in 0..3 {
                                    to[r][c] +=
                                        w * (0..6).map(|m| b[a][m][r] * db[n][m][c]).sum::<f64>();
                                }
                            }
                        }
                    }
                }
                k
            })
            .collect();
        let mut k = self.pattern.clone();
        k.val.iter_mut().for_each(|b| *b = [[0.0; 3]; 3]);
        for (e, own) in mesh.elems.iter().zip(&blocks) {
            for a in 0..10 {
                for b in 0..10 {
                    let to = k.find(e[a], e[b]);
                    for r in 0..3 {
                        (0..3).for_each(|c| k.val[to][r][c] += own[a * 10 + b][r][c]);
                    }
                }
            }
        }
        k
    }

    fn solution(&self, u: &[Vec3], stress: &[[[f64; 6]; 4]]) -> Solution {
        let stress = to_nodes(self.mesh(), stress);
        let von: Vec<f64> = stress.iter().map(von_mises).collect();
        Solution {
            max_displacement: u.iter().map(|v| v.length()).fold(0.0, f64::max),
            max_von_mises: von.iter().copied().fold(0.0, f64::max),
            displacement: u.to_vec(),
            stress,
            von_mises: von,
            ..Solution::default()
        }
    }
}

/// The problem with a material that yields: the loads put on in steps, as far as they can be
/// carried, and taken off again. `told` hears how far it is (0 to 1) and stops it by `false`.
pub fn plastic(
    p: &Problem,
    hard: &Hardening,
    told: &dyn Fn(f64) -> bool,
) -> Result<Plastic, String> {
    hard.check()?;
    let hold = held(p)?;
    let nn = p.mesh.nodes.len();
    // (the warmth is in the strains, not among the loads)
    let cold = Bulk {
        warm: None,
        ..p.bulk.clone()
    };
    let (all, applied) = loads_of(p.mesh, &p.material, &p.loads, &cold);
    let sim = Sim {
        p,
        d: p.material.d(),
        hard,
        pattern: crate::solve::stiffness(p.mesh, &p.material)?,
    };
    let fixed = hold.fixed();
    let norm = |v: &[Vec3]| v.par_iter().map(|x| x.dot(*x)).sum::<f64>().sqrt();
    let mut rounds = 0;
    // the preconditioner of the part as it is before anything yields serves until a solution
    // takes many steps with it
    let mut state: State = vec![[Past::default(); 4]; p.mesh.elems.len()];
    let mut u = vec![Vec3::ZERO; nn];
    let mut elastic = sim.tangent(&u, &state, 0.0);
    hold.fit(&mut elastic);
    let two = std::cell::RefCell::new(crate::precond::Levels::new(
        &elastic,
        None,
        &p.mesh.nodes,
        &hold.free,
    ));
    // everything that acts, on the part as it was: its size is what misses are held against
    let mut full: Vec<Vec3> = {
        let (inner, ..) = sim.inner(&u, &state, 1.0)?;
        all.iter().zip(&inner).map(|(f, i)| *f - *i).collect()
    };
    hold.mask(&mut full);
    let size = norm(&full);
    if size == 0.0 {
        return Err("no load acts on the part".into());
    }
    // where the forces inside stand against the loads' share
    let left = |u: &[Vec3], state: &State, share: f64| {
        let (inner, stress, now) = sim.inner(u, state, share)?;
        let mut r: Vec<Vec3> = (all.par_iter().zip(&inner))
            .map(|(f, i)| *f * share - *i)
            .collect();
        hold.mask(&mut r);
        Ok::<_, String>((r, stress, now, inner))
    };
    // from `u` to equilibrium at `share`
    let settle = |start: &[Vec3], state: &State, share: f64, rounds: &mut usize| {
        let mut u = start.to_vec();
        let (mut r, mut stress, mut now, mut inner) = left(&u, state, share)?;
        let mut off = norm(&r);
        for _ in 0..14 {
            if off <= 1e-6 * size {
                return Ok::<_, String>(Some((u, stress, now, inner)));
            }
            let mut k = sim.tangent(&u, state, share);
            hold.fit(&mut k);
            *rounds += 1;
            let goal = (0.05 * 1e-6 * size / off).clamp(1e-8, 1e-3);
            let solved = pcg_with(
                &k,
                &r,
                &fixed,
                &p.mesh.nodes,
                goal,
                None,
                two.borrow().as_ref(),
            );
            let Ok((mut du, steps, _)) = solved else {
                return Ok(None);
            };
            if steps > 60 {
                if let Some(own) = crate::precond::Levels::new(&k, None, &p.mesh.nodes, &hold.free)
                {
                    two.replace(Some(own));
                }
            }
            hold.mask(&mut du);
            // the whole way, or less while that makes it worse
            let mut go = 1.0;
            loop {
                let next: Vec<Vec3> = u.iter().zip(&du).map(|(a, d)| *a + *d * go).collect();
                let tried = left(&next, state, share)?;
                let miss = norm(&tried.0);
                if miss.is_finite() && (miss < off || go < 0.1) {
                    u = next;
                    (r, stress, now, inner) = tried;
                    // (hardly nearer: it will not get there)
                    if miss > 0.98 * off && go < 0.1 {
                        return Ok(None);
                    }
                    off = miss;
                    break;
                }
                go *= 0.5;
                if go < 0.02 {
                    return Ok(None);
                }
            }
        }
        Ok((off <= 1e-5 * size).then_some((u, stress, now, inner)))
    };
    // as long as nothing yields it all grows with the load
    let strong = Sim {
        p,
        d: sim.d,
        hard: &Hardening(vec![[0.0, 1e300]]),
        pattern: sim.pattern.clone(),
    };
    let whole = {
        let (mut x, ..) = pcg_with(
            &elastic,
            &full,
            &fixed,
            &p.mesh.nodes,
            1e-9,
            None,
            two.borrow().as_ref(),
        )?;
        hold.mask(&mut x);
        x
    };
    rounds += 1;
    let (_, stress, _) = strong.inner(&whole, &state, 1.0)?;
    let most = stress.iter().flatten().map(von_mises).fold(0.0, f64::max);
    let first = hard.0[0][1] / most.max(1e-300);
    let mut path = vec![[0.0, 0.0]];
    let far = |u: &[Vec3]| u.iter().map(|v| v.length()).fold(0.0, f64::max);
    let mut share = first.min(1.0);
    u = whole.iter().map(|x| *x * share).collect();
    let (_, mut stress, _, mut inner) = left(&u, &state, share)?;
    path.push([share, far(&u)]);
    let mut slope = whole.clone();
    let mut step = (0.12 * first).clamp(0.02, 0.2);
    let least = 0.004 * first.min(1.0);
    while share < 1.0 {
        if !told(share.min(1.0) * 0.9) {
            return Err("stopped".into());
        }
        let to = if share + 1.2 * step > 1.0 {
            1.0
        } else {
            share + step
        };
        let start: Vec<Vec3> = u
            .iter()
            .zip(&slope)
            .map(|(a, s)| *a + *s * (to - share))
            .collect();
        let before = rounds;
        let done = match settle(&start, &state, to, &mut rounds)? {
            Some(d) => Some(d),
            None => settle(&u, &state, to, &mut rounds)?,
        };
        // (what stretches or moves so much has given way: small strains no longer hold)
        let held = |d: &(Vec<Vec3>, _, State, _)| {
            let most = d.2.iter().flatten().map(|p| p.sum).fold(0.0, f64::max);
            most < 0.25 && far(&d.0) < 25.0 * to * far(&whole)
        };
        let done = done.filter(held);
        let Some((next, s, now, i)) = done else {
            step = 0.4 * (to - share);
            if step < least {
                break;
            }
            continue;
        };
        slope = next
            .iter()
            .zip(&u)
            .map(|(a, b)| (*a - *b) * (1.0 / (to - share)))
            .collect();
        (u, stress, state, inner) = (next, s, now, i);
        share = to;
        path.push([share, far(&u)]);
        if rounds - before <= 4 {
            step *= 1.5;
        }
    }
    let mut loaded = sim.solution(&u, &stress);
    let force = |i: usize| match hold.holds(i) {
        true => inner[i] - all[i] * share,
        false => Vec3::ZERO,
    };
    loaded.holds = (0..nn).map(force).collect();
    loaded.applied = applied * share;
    loaded.reaction = loaded.holds.iter().fold(Vec3::ZERO, |a, v| a + *v);
    loaded.iterations = rounds;
    let sums: Vec<[[f64; 1]; 4]> = state.iter().map(|s| s.map(|p| [p.sum])).collect();
    let strains: Vec<f64> = to_nodes(p.mesh, &sums)
        .iter()
        .map(|v| v[0].max(0.0))
        .collect();
    let max_plastic = state.iter().flatten().map(|p| p.sum).fold(0.0, f64::max);
    // off again
    let after = if max_plastic > 0.0 {
        let start: Vec<Vec3> = u.iter().zip(&whole).map(|(a, b)| *a - *b * share).collect();
        match settle(&start, &state, 0.0, &mut rounds)? {
            Some((u, s, ..)) => sim.solution(&u, &s),
            None => return Err("the part could not be followed as the loads come off".into()),
        }
    } else {
        sim.solution(
            &vec![Vec3::ZERO; nn],
            &vec![[[0.0; 6]; 4]; p.mesh.elems.len()],
        )
    };
    told(1.0);
    Ok(Plastic {
        loaded,
        after,
        plastic: strains,
        max_plastic,
        first,
        reached: share,
        path,
        rounds,
    })
}
