use crate::bvh::Bvh;
use crate::mesh::Tet10Mesh;
use crate::solve::{solve, Load, Material, Problem};
use crate::stuff::stuff;
use nurbix_mesh::shapes::{cuboid, sphere};
use nurbix_nurbs::Vec3;

/// The 12 edges and 8 corners of the box `[0, s]`.
fn box_features(s: [f64; 3]) -> (Vec<Vec3>, Vec<Vec<Vec3>>) {
    let c = |i: usize| {
        Vec3::new(
            if i & 1 == 0 { 0.0 } else { s[0] },
            if i & 2 == 0 { 0.0 } else { s[1] },
            if i & 4 == 0 { 0.0 } else { s[2] },
        )
    };
    let corners: Vec<Vec3> = (0..8).map(c).collect();
    let mut edges = Vec::new();
    for i in 0..8usize {
        for bit in [1, 2, 4] {
            if i & bit == 0 {
                edges.push(vec![c(i), c(i | bit)]);
            }
        }
    }
    (corners, edges)
}

#[test]
fn a_cube_is_filled_with_good_conforming_tetrahedra() {
    let cube = cuboid(10.0, 10.0, 10.0);
    let mut m = stuff(&cube, 1.5).unwrap();
    let before = m.volume();
    let (corners, edges) = box_features([10.0; 3]);
    let moved = m.snap_features(&corners, &edges, 1.5, 8.0);
    eprintln!("cube: volume {before:.2} before snapping, {moved} nodes moved onto the edges");
    assert!(
        m.conforming(),
        "faces shared by more than two, or a boundary that does not close"
    );
    for t in &m.tets {
        let [a, b, c, d] = t.map(|i| m.nodes[i as usize]);
        assert!(crate::mesh::tet_volume(a, b, c, d) > 0.0);
    }
    let v = m.volume();
    assert!((v - 1000.0).abs() < 25.0, "volume {v}");
    let (lo, hi) = m.dihedral_range();
    eprintln!(
        "cube: {} nodes, {} tets, dihedral {lo:.1}°..{hi:.1}°, volume {v:.2}",
        m.nodes.len(),
        m.tets.len()
    );
    assert!(lo > 5.0 && hi < 175.0, "dihedral {lo}..{hi}");
}

#[test]
fn a_sphere_keeps_its_volume() {
    let s = sphere(5.0, 48);
    let target = s.signed_volume().abs();
    let m = stuff(&s, 0.8).unwrap();
    assert!(m.conforming());
    let v = m.volume();
    assert!((v - target).abs() / target < 0.02, "volume {v} of {target}");
    // every boundary node lies on the surface
    let bvh = Bvh::new(
        (0..s.triangles.len())
            .map(|t| s.triangle_vertices(t))
            .collect(),
    );
    for b in m.boundary() {
        for &n in &b.nodes {
            let p = m.nodes[n as usize];
            let (q, _) = bvh.nearest(p).unwrap();
            assert!(
                (q - p).length() < 1e-6,
                "boundary node off the surface by {}",
                (q - p).length()
            );
        }
    }
}

/// A 100 × 10 × 10 beam along x, its x = 0 end held.
fn beam(h: f64) -> (Tet10Mesh, Vec<u32>, Vec<crate::mesh::BoundaryFace>) {
    let surf = cuboid(100.0, 10.0, 10.0);
    let mut lin = stuff(&surf, h).unwrap();
    let (corners, edges) = box_features([100.0, 10.0, 10.0]);
    lin.snap_features(&corners, &edges, h, 8.0);
    let bvh = Bvh::new(
        (0..surf.triangles.len())
            .map(|t| surf.triangle_vertices(t))
            .collect(),
    );
    let quad = Tet10Mesh::from_linear(&lin, &|p| bvh.nearest(p).map_or(p, |(q, _)| q));
    let fixed: Vec<u32> = (0..quad.nodes.len() as u32)
        .filter(|&i| quad.nodes[i as usize].x.abs() < 1e-9)
        .collect();
    // a boundary face belongs to the side of the box its middle lies nearest to (as faces are
    // given to B-Rep faces)
    let end: Vec<crate::mesh::BoundaryFace> = lin
        .boundary()
        .into_iter()
        .filter(|b| {
            let c = b
                .nodes
                .iter()
                .fold(Vec3::ZERO, |a, &n| a + lin.nodes[n as usize])
                / 3.0;
            let to_end = (c.x - 100.0).abs();
            let others = [c.x, c.y, 10.0 - c.y, c.z, 10.0 - c.z];
            others.iter().all(|&d| to_end < d.abs())
        })
        .collect();
    (quad, fixed, end)
}

#[test]
fn cantilever_deflection_matches_beam_theory() {
    let (mesh, fixed, end) = beam(2.5);
    assert!(!fixed.is_empty() && !end.is_empty());
    let mat = Material::STEEL;
    let f = Vec3::new(0.0, 0.0, -100.0);
    let p = Problem {
        mesh: &mesh,
        material: mat,
        fixed,
        slides: Vec::new(),
        bulk: Default::default(),
        loads: vec![(end.clone(), Load::Force(f))],
    };
    let sol = solve(&p, 1e-9).unwrap();
    // equilibrium
    assert!((sol.applied - f).length() < 1e-9 * 100.0);
    assert!(
        (sol.reaction + sol.applied).length() < 1e-4 * 100.0,
        "{:?} vs {:?}",
        sol.reaction,
        sol.applied
    );
    // tip deflection: Euler–Bernoulli plus Timoshenko shear
    let (e, nu, l, b, hh) = (mat.young, mat.poisson, 100.0, 10.0, 10.0);
    let i = b * hh * hh * hh / 12.0;
    let g = e / (2.0 * (1.0 + nu));
    let expected = 100.0 * l * l * l / (3.0 * e * i) + 100.0 * l / (5.0 / 6.0 * g * b * hh);
    let tip: Vec<f64> = (0..mesh.nodes.len())
        .filter(|&k| (mesh.nodes[k].x - 100.0).abs() < 1e-9)
        .map(|k| -sol.displacement[k].z)
        .collect();
    let mean = tip.iter().sum::<f64>() / tip.len() as f64;
    eprintln!("cantilever: {} nodes, {} elements, {} iterations, tip {mean:.5} (theory {expected:.5}), max von Mises {:.2}", mesh.nodes.len(), mesh.elems.len(), sol.iterations, sol.max_von_mises);
    assert!(
        (mean - expected).abs() / expected < 0.03,
        "tip {mean} vs {expected}"
    );
    // bending stress on the top face at mid-span: M c / I = 100 · 50 · 5 / 833.3 = 30 MPa
    let top: Vec<f64> = (0..mesh.nodes.len())
        .filter(|&k| {
            let p = mesh.nodes[k];
            (p.x - 50.0).abs() < 2.0 && (p.z - 10.0).abs() < 1e-9 && (p.y - 5.0).abs() < 3.0
        })
        .map(|k| sol.von_mises[k])
        .collect();
    let avg = top.iter().sum::<f64>() / top.len() as f64;
    eprintln!(
        "cantilever: mid-span top stress {avg:.2} MPa over {} nodes (theory 30)",
        top.len()
    );
    assert!((avg - 30.0).abs() / 30.0 < 0.05, "{avg}");
}

#[test]
fn a_bar_in_tension_stretches_by_f_l_over_e_a() {
    let (mesh, fixed, end) = beam(2.5);
    let mat = Material::STEEL;
    // a pull of 1 MPa on the 100 mm² end of a planar face: 100 N along its normal (as the
    // application turns a pressure on a planar face into a force on its true area)
    let p = Problem {
        mesh: &mesh,
        material: mat,
        fixed,
        slides: Vec::new(),
        bulk: Default::default(),
        loads: vec![(end.clone(), Load::Force(Vec3::new(100.0, 0.0, 0.0)))],
    };
    let sol = solve(&p, 1e-9).unwrap();
    // a pull of 1 MPa on 100 mm²: 100 N; ΔL = F L / (E A) (the clamped end stiffens it a little)
    let expected = 100.0 * 100.0 / (mat.young * 100.0);
    let tip: Vec<f64> = (0..mesh.nodes.len())
        .filter(|&k| (mesh.nodes[k].x - 100.0).abs() < 1e-9)
        .map(|k| sol.displacement[k].x)
        .collect();
    let mean = tip.iter().sum::<f64>() / tip.len() as f64;
    assert!(
        (sol.applied - Vec3::new(100.0, 0.0, 0.0)).length() < 1e-9,
        "{:?}",
        sol.applied
    );
    assert!(
        (mean - expected).abs() / expected < 0.02,
        "stretch {mean} vs {expected}"
    );
    // away from the ends the stress is the 1 MPa pull
    let mid: Vec<f64> = (0..mesh.nodes.len())
        .filter(|&k| (mesh.nodes[k].x - 50.0).abs() < 3.0)
        .map(|k| sol.von_mises[k])
        .collect();
    let avg = mid.iter().sum::<f64>() / mid.len() as f64;
    assert!((avg - 1.0).abs() < 0.03, "{avg}");
    // decks: forces as nodal loads, pressures on element faces
    let deck = crate::export::calculix_inp("bar", &mesh, &mat, &p.fixed, &p.loads);
    assert!(deck.contains("TYPE=C3D10") && deck.contains("*CLOAD") && deck.contains("FIXED, 1, 3"));
    let pressed =
        crate::export::calculix_inp("bar", &mesh, &mat, &p.fixed, &[(end, Load::Pressure(-1.0))]);
    assert!(pressed.contains("*DLOAD") && !pressed.contains("*CLOAD"));
    let vtk = crate::export::vtk(&mesh, Some(&sol));
    assert!(vtk.contains("CELL_TYPES") && vtk.contains("von_mises"));
}

#[test]
fn the_14_point_rule_is_exact_to_degree_five() {
    let fact = |n: u32| (1..=n).map(f64::from).product::<f64>();
    for a in 0..=5u32 {
        for b in 0..=5 - a {
            for c in 0..=5 - a - b {
                for d in 0..=5 - a - b - c {
                    let rule: f64 = crate::modal::gauss14()
                        .iter()
                        .map(|(l, w)| {
                            w * l[0].powi(a as i32)
                                * l[1].powi(b as i32)
                                * l[2].powi(c as i32)
                                * l[3].powi(d as i32)
                        })
                        .sum();
                    let exact = fact(a) * fact(b) * fact(c) * fact(d) / fact(a + b + c + d + 3);
                    assert!(
                        (rule - exact).abs() < 1e-15,
                        "{a}{b}{c}{d}: {rule} vs {exact}"
                    );
                }
            }
        }
    }
}

#[test]
fn a_cantilever_vibrates_at_its_beam_frequencies() {
    // 100 × 10 × 10 steel, held at x = 0: first bending (both ways) at 1.875² / 2π · √(EI / ρAL⁴),
    // a little lower for shear and rotary inertia at this slenderness; each of those modes
    // carries 61% of the mass in its direction
    let (mesh, fixed, _) = beam(2.5);
    let mat = Material::STEEL;
    let t = std::time::Instant::now();
    let found = crate::modes(&mesh, mat, &fixed, &[], 4, 1e-6).unwrap();
    let (e, rho, l, a) = (mat.young, mat.density, 100.0f64, 100.0);
    let i = 10.0 * 1000.0 / 12.0;
    let f1 = 1.875_104f64.powi(2) / std::f64::consts::TAU * (e * i / (rho * a * l.powi(4))).sqrt();
    let f: Vec<f64> = found.modes.iter().map(|m| m.frequency).collect();
    eprintln!(
        "cantilever modes {f:?} Hz (Euler–Bernoulli {f1:.1}), {} iterations, {:.1?}",
        found.iterations,
        t.elapsed()
    );
    // the consistent mass integrates the density exactly over the elements
    assert!((found.mass - rho * mesh.volume()).abs() < 1e-9 * found.mass);
    for m in &found.modes[..2] {
        assert!(
            m.frequency > 0.94 * f1 && m.frequency < 1.01 * f1,
            "{} vs {f1}",
            m.frequency
        );
        let side = m.mass_fraction[1] + m.mass_fraction[2];
        assert!((side - 0.613).abs() < 0.03, "{:?}", m.mass_fraction);
        assert!(m.mass_fraction[0] < 1e-3);
        let big = m.shape.iter().map(|v| v.length()).fold(0.0, f64::max);
        assert!((big - 1.0).abs() < 1e-12);
    }
    assert!(f[2] > 4.0 * f[0], "the next modes are well above: {f:?}");
}

#[test]
fn a_free_beam_shows_its_rigid_modes_then_bends() {
    // held nowhere: six rigid-body modes at zero, left out; then the free–free bending pair at
    // 4.730² / 2π · √(EI / ρAL⁴) (less a little for shear)
    let (mesh, _, _) = beam(2.5);
    let mat = Material::STEEL;
    let found = crate::modes(&mesh, mat, &[], &[], 2, 1e-6).unwrap();
    assert_eq!(found.rigid, 6);
    let (e, rho, l, a) = (mat.young, mat.density, 100.0f64, 100.0);
    let i = 10.0 * 1000.0 / 12.0;
    let f1 = 4.730_04f64.powi(2) / std::f64::consts::TAU * (e * i / (rho * a * l.powi(4))).sqrt();
    let f: Vec<f64> = found.modes.iter().map(|m| m.frequency).collect();
    eprintln!(
        "free beam modes {f:?} Hz (Euler–Bernoulli {f1:.1}), {} iterations",
        found.iterations
    );
    for m in &found.modes {
        assert!(
            m.frequency > 0.9 * f1 && m.frequency < 1.01 * f1,
            "{} vs {f1}",
            m.frequency
        );
        // nothing of a free body's mass moves with an elastic mode
        assert!(
            m.mass_fraction.iter().all(|&x| x < 1e-6),
            "{:?}",
            m.mass_fraction
        );
    }
}

/// A 100 × 10 × 10 bar along x as quadratic tetrahedra on a grid of cubes (each in six
/// tetrahedra round its long diagonal: the box exactly, its ends flat), with the boundary faces
/// of its two ends (x = 0 and x = 100).
fn bar(
    cells: [usize; 3],
) -> (
    Tet10Mesh,
    Vec<crate::mesh::BoundaryFace>,
    Vec<crate::mesh::BoundaryFace>,
) {
    box_bar([100.0, 10.0, 10.0], cells)
}

/// [`bar`] of any size along x.
fn box_bar(
    size: [f64; 3],
    cells: [usize; 3],
) -> (
    Tet10Mesh,
    Vec<crate::mesh::BoundaryFace>,
    Vec<crate::mesh::BoundaryFace>,
) {
    let id = |i: usize, j: usize, k: usize| (i + (cells[0] + 1) * (j + (cells[1] + 1) * k)) as u32;
    let mut lin = crate::stuff::TetMesh::default();
    for k in 0..=cells[2] {
        for j in 0..=cells[1] {
            for i in 0..=cells[0] {
                lin.nodes.push(Vec3::new(
                    size[0] * i as f64 / cells[0] as f64,
                    size[1] * j as f64 / cells[1] as f64,
                    size[2] * k as f64 / cells[2] as f64,
                ));
            }
        }
    }
    // the six tetrahedra of a cube round its diagonal from corner 0 to corner 7
    let paths = [[1, 3], [3, 2], [2, 6], [6, 4], [4, 5], [5, 1]];
    for k in 0..cells[2] {
        for j in 0..cells[1] {
            for i in 0..cells[0] {
                let c = |b: usize| id(i + (b & 1), j + ((b >> 1) & 1), k + ((b >> 2) & 1));
                for [p, q] in paths {
                    let t = [c(0), c(p), c(q), c(7)];
                    let [a, b, cc, d] = t.map(|n| lin.nodes[n as usize]);
                    let t = if crate::mesh::tet_volume(a, b, cc, d) > 0.0 {
                        t
                    } else {
                        [t[0], t[2], t[1], t[3]]
                    };
                    lin.tets.push(t);
                }
            }
        }
    }
    let quad = Tet10Mesh::from_linear(&lin, &|p| p);
    let end = |x: f64| -> Vec<crate::mesh::BoundaryFace> {
        lin.boundary()
            .into_iter()
            .filter(|b| {
                b.nodes
                    .iter()
                    .all(|&n| (lin.nodes[n as usize].x - x).abs() < 1e-9)
            })
            .collect()
    };
    let (a, b) = (end(0.0), end(size[0]));
    (quad, a, b)
}

#[test]
fn heat_runs_straight_down_a_bar_between_two_temperatures() {
    use crate::thermal::{solve_thermal, ThermalBc, ThermalProblem};
    let (mesh, hot, cold) = bar([20, 3, 3]);
    // the whole of both ends
    assert!((crate::solve::faces_area(&mesh, &hot) - 100.0).abs() < 1e-9);
    assert!((crate::solve::faces_area(&mesh, &cold) - 100.0).abs() < 1e-9);
    let p = ThermalProblem {
        mesh: &mesh,
        conductivity: 0.05,
        faces: vec![
            (hot, ThermalBc::Temperature(100.0)),
            (cold, ThermalBc::Temperature(0.0)),
        ],
        source: 0.0,
    };
    let s = solve_thermal(&p, 1e-10).unwrap();
    // linear along the bar, which quadratic elements hold exactly
    for (x, t) in mesh.nodes.iter().zip(&s.temperature) {
        assert!(
            (t - 100.0 * (1.0 - x.x / 100.0)).abs() < 1e-6,
            "{t} at x {}",
            x.x
        );
    }
    for q in &s.flux {
        assert!(
            (q.x - 0.05).abs() < 1e-6 && q.y.abs() < 1e-6 && q.z.abs() < 1e-6,
            "{q:?}"
        );
    }
    // k A ΔT / L = 0.05 · 100 · 100 / 100 = 5 W in at the hot end, out at the cold one
    assert!((s.heat_in[0] - 5.0).abs() < 1e-6, "{:?}", s.heat_in);
    assert!((s.heat_in[1] + 5.0).abs() < 1e-6, "{:?}", s.heat_in);
    assert!((s.min, s.max) == (0.0, 100.0));
}

#[test]
fn a_bar_cooled_at_its_end_loses_heat_through_both_resistances() {
    use crate::thermal::{solve_thermal, ThermalBc, ThermalProblem};
    let (mesh, hot, end) = bar([20, 3, 3]);
    let p = ThermalProblem {
        mesh: &mesh,
        conductivity: 0.05,
        faces: vec![
            (hot, ThermalBc::Temperature(100.0)),
            (
                end,
                ThermalBc::Convection {
                    film: 1e-3,
                    ambient: 20.0,
                },
            ),
        ],
        source: 0.0,
    };
    let s = solve_thermal(&p, 1e-10).unwrap();
    // conduction 100 / (0.05 · 100) = 20 K/W, then the film 1 / (1e-3 · 100) = 10 K/W
    let q = 80.0 / 30.0;
    assert!((s.heat_in[0] - q).abs() < 1e-6, "{:?}", s.heat_in);
    assert!((s.heat_in[1] + q).abs() < 1e-6, "{:?}", s.heat_in);
    let t_end = 20.0 + q * 10.0;
    for (x, t) in mesh.nodes.iter().zip(&s.temperature) {
        let want = 100.0 + (t_end - 100.0) * x.x / 100.0;
        assert!((t - want).abs() < 1e-6, "{t} vs {want} at x {}", x.x);
    }
}

#[test]
fn heat_made_inside_a_slab_peaks_in_its_middle() {
    use crate::thermal::{solve_thermal, ThermalBc, ThermalProblem};
    let (mesh, a, b) = bar([20, 3, 3]);
    let (k, q) = (0.05, 1e-4);
    let p = ThermalProblem {
        mesh: &mesh,
        conductivity: k,
        faces: vec![
            (a, ThermalBc::Temperature(0.0)),
            (b, ThermalBc::Temperature(0.0)),
        ],
        source: q,
    };
    let s = solve_thermal(&p, 1e-12).unwrap();
    // T = q x (L − x) / 2k: quadratic, held exactly; 2.5 in the middle
    for (x, t) in mesh.nodes.iter().zip(&s.temperature) {
        let want = q * x.x * (100.0 - x.x) / (2.0 * k);
        assert!((t - want).abs() < 1e-6, "{t} vs {want} at x {}", x.x);
    }
    assert!((s.max - 2.5).abs() < 0.05, "{}", s.max);
    // 1 W made in the 10 000 mm³, half of it out at each end
    assert!((s.made - 1.0).abs() < 1e-9);
    for h in &s.heat_in {
        assert!((h + 0.5).abs() < 1e-6, "{:?}", s.heat_in);
    }
    // with nothing to hold a temperature it cannot be solved
    let free = ThermalProblem {
        mesh: &mesh,
        conductivity: k,
        faces: Vec::new(),
        source: q,
    };
    assert!(solve_thermal(&free, 1e-10).is_err());
}

#[test]
fn heat_balances_on_a_meshed_beam() {
    use crate::thermal::{solve_thermal, ThermalBc, ThermalProblem};
    // the stuffed beam: its far end held at 20, heat made inside, nothing else leaves
    let (mesh, _, end) = beam(3.0);
    let p = ThermalProblem {
        mesh: &mesh,
        conductivity: 0.05,
        faces: vec![(end, ThermalBc::Temperature(20.0))],
        source: 2e-4,
    };
    let s = solve_thermal(&p, 1e-10).unwrap();
    assert!(s.made > 0.0);
    assert!(
        (s.heat_in[0] + s.made).abs() < 1e-6 * s.made,
        "{:?} {}",
        s.heat_in,
        s.made
    );
    // hottest at the insulated end, as for a fin: about q L² / 2k = 20 + 2e-4 · 1e4 / 0.1
    assert!((s.max - 40.0).abs() < 1.0, "{}", s.max);
    assert!((s.min - 20.0).abs() < 1e-9);
}

#[test]
fn a_column_buckles_at_the_euler_load() {
    use crate::buckling::buckling;
    // a 100 long column, 5 × 5 square, clamped at x = 0 and pushed along its axis at the far end
    let (mesh, _, end) = box_bar([100.0, 5.0, 5.0], [40, 2, 2]);
    let fixed: Vec<u32> = (0..mesh.nodes.len() as u32)
        .filter(|&i| mesh.nodes[i as usize].x.abs() < 1e-9)
        .collect();
    let p = Problem {
        mesh: &mesh,
        material: Material::STEEL,
        fixed,
        slides: Vec::new(),
        bulk: Default::default(),
        loads: vec![(end, Load::Force(Vec3::new(-1000.0, 0.0, 0.0)))],
    };
    let b = buckling(&p, 4, 1e-6).unwrap();
    // Euler, clamped and free: π² E I / 4 L² = 2698.6 N, the second mode nine times that
    let i = 5.0f64.powi(4) / 12.0;
    let euler = std::f64::consts::PI.powi(2) * 210_000.0 * i / (4.0 * 100.0f64.powi(2));
    let f: Vec<f64> = b.modes.iter().map(|m| m.factor * 1000.0).collect();
    eprintln!(
        "buckling loads {f:?} vs Euler {euler:.1}, {} iterations",
        b.iterations
    );
    assert_eq!(f.len(), 4);
    // a square section bends either way at the same load
    for k in 0..2 {
        assert!((f[k] - euler).abs() < 0.03 * euler, "{f:?}");
    }
    for k in 2..4 {
        assert!((f[k] - 9.0 * euler).abs() < 0.1 * 9.0 * euler, "{f:?}");
    }
    // the first shape sways sideways most at the free end
    let tip = mesh
        .nodes
        .iter()
        .zip(&b.modes[0].shape)
        .filter(|(x, _)| (x.x - 100.0).abs() < 1e-9)
        .map(|(_, s)| (s.y * s.y + s.z * s.z).sqrt())
        .fold(0.0, f64::max);
    assert!((tip - 1.0).abs() < 0.05, "{tip}");
    // pulled instead, it does not buckle
    let pull = Problem {
        slides: Vec::new(),
        bulk: Default::default(),
        loads: vec![(
            p.loads[0].0.clone(),
            Load::Force(Vec3::new(1000.0, 0.0, 0.0)),
        )],
        ..p
    };
    let b = buckling(&pull, 1, 1e-6);
    assert!(b.map_or(true, |b| b.modes[0].factor > 100.0));
}

/// The boundary faces of a quadratic mesh made from a structured box (every face of its
/// linear tetrahedra used once).
fn boundary_of(mesh: &Tet10Mesh) -> Vec<crate::mesh::BoundaryFace> {
    let lin = crate::stuff::TetMesh {
        nodes: mesh.nodes[..mesh.corners].to_vec(),
        tets: mesh
            .elems
            .iter()
            .map(|e| [e[0], e[1], e[2], e[3]])
            .collect(),
    };
    lin.boundary()
}

#[test]
fn bonded_halves_of_a_bar_act_as_one() {
    use crate::assembly::{solve_assembly, Body};
    // two 50 long halves meshed differently, the second moved on to x = 50..100
    let (a, a0, _) = box_bar([50.0, 10.0, 10.0], [10, 2, 2]);
    let (mut b, _, b1) = box_bar([50.0, 10.0, 10.0], [8, 3, 3]);
    for n in &mut b.nodes {
        n.x += 50.0;
    }
    let (whole, w0, w1) = box_bar([100.0, 10.0, 10.0], [20, 2, 2]);
    let held = |m: &Tet10Mesh| -> Vec<u32> {
        (0..m.nodes.len() as u32)
            .filter(|&i| m.nodes[i as usize].x.abs() < 1e-9)
            .collect()
    };
    let _ = (a0, w0);
    let tip = |sol: &crate::solve::Solution, m: &Tet10Mesh| -> Vec3 {
        let pts: Vec<Vec3> = m
            .nodes
            .iter()
            .zip(&sol.displacement)
            .filter(|(x, _)| (x.x - 100.0).abs() < 1e-9)
            .map(|(_, u)| *u)
            .collect();
        pts.iter().fold(Vec3::ZERO, |s, u| s + *u) / pts.len() as f64
    };
    for (load, what) in [
        (Vec3::new(1000.0, 0.0, 0.0), "pulled"),
        (Vec3::new(0.0, 0.0, -100.0), "bent"),
    ] {
        for aluminium in [false, true] {
            let mat_b = if aluminium {
                Material::ALUMINIUM
            } else {
                Material::STEEL
            };
            let parts = [
                Body {
                    mesh: &a,
                    material: Material::STEEL,
                    boundary: boundary_of(&a),
                    fixed: held(&a),
                    slides: Vec::new(),
                    bulk: Default::default(),
                    loads: Vec::new(),
                },
                Body {
                    mesh: &b,
                    material: mat_b,
                    boundary: boundary_of(&b),
                    fixed: Vec::new(),
                    slides: Vec::new(),
                    bulk: Default::default(),
                    loads: vec![(b1.clone(), Load::Force(load))],
                },
            ];
            let s = solve_assembly(&parts, 1e-6, 1e-10).unwrap();
            assert!(s.ties > 20, "{} ties", s.ties);
            let got = tip(&s.parts[1], &b);
            if aluminium {
                if load.x > 0.0 {
                    // F / A (L_a / E_a + L_b / E_b)
                    let want = 10.0 * (50.0 / 210_000.0 + 50.0 / 70_000.0);
                    assert!(
                        (got.x - want).abs() < 0.01 * want,
                        "{what}: {} vs {want}",
                        got.x
                    );
                }
                continue;
            }
            // the same as the bar in one piece
            let one = solve(
                &Problem {
                    mesh: &whole,
                    material: Material::STEEL,
                    fixed: held(&whole),
                    slides: Vec::new(),
                    bulk: Default::default(),
                    loads: vec![(w1.clone(), Load::Force(load))],
                },
                1e-10,
            )
            .unwrap();
            let want = tip(&one, &whole);
            eprintln!("{what}: tip {got:?}, in one piece {want:?}");
            assert!(
                (got - want).length() < 0.01 * want.length(),
                "{what}: {got:?} vs {want:?}"
            );
        }
    }
}

/// Nodes of `m` on the plane x = `x`.
fn nodes_at_x(m: &Tet10Mesh, x: f64) -> Vec<u32> {
    (0..m.nodes.len() as u32)
        .filter(|&i| (m.nodes[i as usize].x - x).abs() < 1e-9)
        .collect()
}

/// The mean displacement of `m`'s nodes on the plane x = `x`.
fn mean_at_x(m: &Tet10Mesh, u: &[Vec3], x: f64) -> Vec3 {
    let at = nodes_at_x(m, x);
    at.iter().fold(Vec3::ZERO, |s, &i| s + u[i as usize]) / at.len() as f64
}

/// Two blocks end to end along x: A (10 long, held at x = 0) and B (10 long, finer, starting
/// at x = 10 + `gap`), 20 × 20 across, B's far end loaded.
fn stacked(gap: f64, load: Load) -> (Tet10Mesh, Tet10Mesh, Vec<crate::mesh::BoundaryFace>, Load) {
    let (a, _, _) = box_bar([10.0, 20.0, 20.0], [3, 4, 4]);
    let (mut b, _, b1) = box_bar([10.0, 20.0, 20.0], [4, 5, 5]);
    for n in &mut b.nodes {
        n.x += 10.0 + gap;
    }
    (a, b, b1, load)
}

fn stacked_bodies<'a>(
    a: &'a Tet10Mesh,
    b: &'a Tet10Mesh,
    b1: &[crate::mesh::BoundaryFace],
    load: Load,
) -> [crate::assembly::Body<'a>; 2] {
    use crate::assembly::Body;
    [
        Body {
            mesh: a,
            material: Material::STEEL,
            boundary: boundary_of(a),
            fixed: nodes_at_x(a, 0.0),
            slides: Vec::new(),
            bulk: Default::default(),
            loads: Vec::new(),
        },
        Body {
            mesh: b,
            material: Material::STEEL,
            boundary: boundary_of(b),
            fixed: Vec::new(),
            slides: Vec::new(),
            bulk: Default::default(),
            loads: vec![(b1.to_vec(), load)],
        },
    ]
}

#[test]
fn pressed_blocks_in_contact_carry_the_load_as_bonded_ones() {
    use crate::assembly::solve_assembly;
    use crate::contact::{solve_contact, solve_contact_with, PENALTY};
    let (a, b, b1, load) = stacked(0.0, Load::Pressure(10.0));
    let parts = stacked_bodies(&a, &b, &b1, load);
    let c = solve_contact(&parts, 1.0, 1e-10).unwrap();
    let bonded = solve_assembly(&parts, 1e-6, 1e-10).unwrap();
    // the whole load crosses the contact, evenly: 10 MPa over 20 × 20
    assert!(
        (c.force - 4000.0).abs() < 0.01 * 4000.0,
        "force {}",
        c.force
    );
    let face: Vec<f64> = nodes_at_x(&b, 10.0)
        .iter()
        .map(|&i| c.pressure[1][i as usize])
        .collect();
    let least = face.iter().copied().fold(f64::MAX, f64::min);
    assert!(least > 9.0, "pressure down to {least}");
    assert!(
        (c.max_pressure - 10.0).abs() < 1.0,
        "pressure {}",
        c.max_pressure
    );
    assert!(
        c.pressing == c.points && c.points > 100,
        "{} of {}",
        c.pressing,
        c.points
    );
    assert!(c.rounds <= 3 && c.overlap == 0.0, "{} rounds", c.rounds);
    assert!(c.penetration < 1e-3, "penetration {}", c.penetration);
    let end = |u: &[Vec3]| mean_at_x(&b, u, 20.0).x;
    let (got, want) = (
        end(&c.parts[1].displacement),
        end(&bonded.parts[1].displacement),
    );
    eprintln!("end moved {got} (bonded {want}), {} rounds", c.rounds);
    assert!(
        want < 0.0 && (got - want).abs() < 0.02 * want.abs(),
        "{got} vs {want}"
    );
    // a ten times stiffer penalty changes nothing that matters
    let stiffer = solve_contact_with(&parts, 1.0, 1e-10, 10.0 * PENALTY).unwrap();
    let again = end(&stiffer.parts[1].displacement);
    assert!((again - got).abs() < 0.01 * got.abs(), "{again} vs {got}");
}

#[test]
fn a_gap_closes_before_the_parts_press() {
    use crate::assembly::solve_assembly;
    use crate::contact::solve_contact;
    let (a, b, b1, load) = stacked(0.0, Load::Pressure(10.0));
    let bonded = solve_assembly(&stacked_bodies(&a, &b, &b1, load), 1e-6, 1e-10).unwrap();
    let want = mean_at_x(&b, &bonded.parts[1].displacement, 20.0).x - 0.05;
    let (a, b, b1, load) = stacked(0.05, Load::Pressure(10.0));
    let c = solve_contact(&stacked_bodies(&a, &b, &b1, load), 1.0, 1e-10).unwrap();
    let got = mean_at_x(&b, &c.parts[1].displacement, 20.05).x;
    eprintln!(
        "gap: end moved {got} (bonded less the gap {want}), {} rounds",
        c.rounds
    );
    assert!((got - want).abs() < 0.02 * want.abs(), "{got} vs {want}");
    assert!(
        (c.force - 4000.0).abs() < 0.01 * 4000.0,
        "force {}",
        c.force
    );
    assert!(c.rounds >= 2 && c.rounds <= 5, "{} rounds", c.rounds);
}

#[test]
fn contact_holds_no_pull_and_no_sideways_push() {
    use crate::contact::solve_contact;
    for (load, what) in [
        (Load::Force(Vec3::new(1000.0, 0.0, 0.0)), "pulled"),
        (
            Load::Force(Vec3::new(-1000.0, 300.0, 0.0)),
            "pushed sideways",
        ),
    ] {
        let (a, b, b1, load) = stacked(0.0, load);
        let err = solve_contact(&stacked_bodies(&a, &b, &b1, load), 1.0, 1e-10).unwrap_err();
        assert!(err.contains("part 2 is not held"), "{what}: {err}");
    }
    // overlapping parts press apart with no load: the overlap is reported
    let (a, b, b1, _) = stacked(-0.1, Load::Pressure(0.0));
    let mut parts = stacked_bodies(&a, &b, &b1, Load::Pressure(0.0));
    parts[1].fixed = nodes_at_x(&b, 19.9);
    parts[1].loads.clear();
    let c = solve_contact(&parts, 1.0, 1e-10).unwrap_or_else(|e| panic!("{e}"));
    assert!((c.overlap - 0.1).abs() < 1e-9, "overlap {}", c.overlap);
    assert!(c.force > 0.0 && c.pressing > 0);
}

#[test]
fn a_cantilever_rests_on_a_stop_once_it_bends_past_the_gap() {
    use crate::assembly::Body;
    use crate::contact::solve_contact;
    // a 100 × 10 × 10 cantilever along x, its tip over a stop 0.1 below it
    let (beam, _, tip) = box_bar([100.0, 10.0, 10.0], [20, 2, 2]);
    let gap = 0.1;
    let (mut stop, _, _) = box_bar([10.0, 10.0, 10.0], [3, 3, 3]);
    for n in &mut stop.nodes {
        n.x += 90.0;
        n.z -= 10.0 + gap;
    }
    let base: Vec<u32> = (0..stop.nodes.len() as u32)
        .filter(|&i| (stop.nodes[i as usize].z + 10.0 + gap).abs() < 1e-9)
        .collect();
    let free = |p: f64| {
        solve(
            &Problem {
                mesh: &beam,
                material: Material::STEEL,
                fixed: nodes_at_x(&beam, 0.0),
                slides: Vec::new(),
                bulk: Default::default(),
                loads: vec![(tip.clone(), Load::Force(Vec3::new(0.0, 0.0, -p)))],
            },
            1e-10,
        )
        .unwrap()
    };
    // the tip's bottom edge
    let edge = |u: &[Vec3]| -> f64 {
        let at: Vec<usize> = (0..beam.nodes.len())
            .filter(|&i| (beam.nodes[i].x - 100.0).abs() < 1e-9 && beam.nodes[i].z.abs() < 1e-9)
            .collect();
        at.iter().map(|&i| u[i].z).sum::<f64>() / at.len() as f64
    };
    let compliance = -edge(&free(100.0).displacement) / 100.0;
    for p in [20.0, 200.0] {
        let parts = [
            Body {
                mesh: &stop,
                material: Material::STEEL,
                boundary: boundary_of(&stop),
                fixed: base.clone(),
                slides: Vec::new(),
                bulk: Default::default(),
                loads: Vec::new(),
            },
            Body {
                mesh: &beam,
                material: Material::STEEL,
                boundary: boundary_of(&beam),
                fixed: nodes_at_x(&beam, 0.0),
                slides: Vec::new(),
                bulk: Default::default(),
                loads: vec![(tip.clone(), Load::Force(Vec3::new(0.0, 0.0, -p)))],
            },
        ];
        let c = solve_contact(&parts, 1.0, 1e-10).unwrap();
        let sag = -edge(&c.parts[1].displacement);
        eprintln!(
            "P {p}: tip {sag:.4} (free {:.4}), contact force {:.1}, {} rounds",
            p * compliance,
            c.force,
            c.rounds
        );
        if p * compliance < gap {
            // short of the stop: as if it were not there
            assert_eq!(c.pressing, 0);
            assert!((sag - p * compliance).abs() < 1e-3 * sag);
        } else {
            // on the stop: the tip stays near the gap, the stop takes the rest of the load
            let want = p - gap / compliance;
            assert!((c.force - want).abs() < 0.1 * want, "{} vs {want}", c.force);
            assert!(sag > gap && sag < gap * 1.2, "tip {sag}");
        }
    }
}

/// The nodes on the planes through 0 across x, y and z, each held only across its plane: a
/// bar held so can grow longer and thinner as it likes.
fn on_slides(mesh: &Tet10Mesh) -> Vec<(u32, Vec3)> {
    let mut out = Vec::new();
    for (i, p) in mesh.nodes.iter().enumerate() {
        for (v, n) in [
            (p.x, Vec3::new(1.0, 0.0, 0.0)),
            (p.y, Vec3::new(0.0, 1.0, 0.0)),
            (p.z, Vec3::new(0.0, 0.0, 1.0)),
        ] {
            if v.abs() < 1e-9 {
                out.push((i as u32, n));
            }
        }
    }
    out
}

fn close(got: f64, want: f64, by: f64) {
    assert!((got - want).abs() <= by * want.abs(), "{got} for {want}");
}

/// Where the middle of the bar's end went along x.
fn stretch(mesh: &Tet10Mesh, u: &[Vec3], long: f64) -> f64 {
    let i = (mesh.nodes.iter()).position(|p| (*p - Vec3::new(long, 0.0, 0.0)).length() < 1e-9);
    u[i.unwrap()].x
}

#[test]
fn a_bar_on_slides_is_pulled_warmed_weighed_and_spun() {
    let (mesh, _, end) = box_bar([100.0, 10.0, 10.0], [12, 2, 2]);
    let steel = Material::STEEL;
    let base = Problem {
        mesh: &mesh,
        material: steel,
        fixed: Vec::new(),
        slides: on_slides(&mesh),
        loads: Vec::new(),
        bulk: Default::default(),
    };
    let e = steel.young;
    // pulled: the same stress everywhere, right to the ends
    let pulled = solve(
        &Problem {
            loads: vec![(end.clone(), Load::Force(Vec3::new(10_000.0, 0.0, 0.0)))],
            slides: base.slides.clone(),
            ..problem(&base)
        },
        1e-11,
    )
    .unwrap();
    for s in &pulled.stress {
        close(s[0], 100.0, 1e-6);
        assert!(s[1..].iter().all(|v| v.abs() < 1e-4), "{s:?}");
    }
    close(
        stretch(&mesh, &pulled.displacement, 100.0),
        100.0 / e * 100.0,
        1e-6,
    );
    close(pulled.reaction.x, -10_000.0, 1e-6);
    // hung by its end: F L / 2 E A of its weight
    let g = 9810.0;
    let hung = solve(
        &Problem {
            bulk: crate::Bulk {
                gravity: Vec3::new(g, 0.0, 0.0),
                ..Default::default()
            },
            ..problem(&base)
        },
        1e-11,
    )
    .unwrap();
    close(hung.applied.x, steel.density * 1e4 * g, 1e-9);
    close(
        stretch(&mesh, &hung.displacement, 100.0),
        steel.density * g * 1e4 / (2.0 * e),
        5e-3,
    );
    // turned about its end: ρ ω² L³ / 3 E longer
    let w = 1000.0;
    let spun = solve(
        &Problem {
            bulk: crate::Bulk {
                spin: Some((Vec3::ZERO, Vec3::new(0.0, 0.0, 2.0), w)),
                ..Default::default()
            },
            ..problem(&base)
        },
        1e-11,
    )
    .unwrap();
    let want = steel.density * w * w * 1e6 / (3.0 * e);
    close(stretch(&mesh, &spun.displacement, 100.0), want, 5e-3);
    // 100 degrees warmer: longer without a stress, or pressed where it cannot be
    let warm = crate::Bulk {
        warm: Some((vec![100.0; mesh.nodes.len()], 12e-6)),
        ..Default::default()
    };
    let free = Problem {
        bulk: warm.clone(),
        ..problem(&base)
    };
    let grown = solve(&free, 1e-11).unwrap();
    close(stretch(&mesh, &grown.displacement, 100.0), 0.12, 1e-6);
    assert!(grown.max_von_mises < 1e-3, "{}", grown.max_von_mises);
    let mut both = on_slides(&mesh);
    for (i, p) in mesh.nodes.iter().enumerate() {
        if (p.x - 100.0).abs() < 1e-9 {
            both.push((i as u32, Vec3::new(1.0, 0.0, 0.0)));
        }
    }
    let kept = solve(
        &Problem {
            slides: both,
            ..free
        },
        1e-11,
    )
    .unwrap();
    for s in &kept.stress {
        close(s[0], -e * 12e-6 * 100.0, 1e-6);
    }
    // held only along x it can still go up, sideways and round
    let only: Vec<(u32, Vec3)> = (base.slides.iter())
        .filter(|s| s.1.x == 1.0)
        .copied()
        .collect();
    let hold = crate::hold::Hold::new(mesh.nodes.len(), &[], &only);
    assert_eq!(hold.loose(&mesh.nodes).len(), 3);
    let loose = Problem {
        slides: only.clone(),
        loads: vec![(end, Load::Force(Vec3::new(1.0, 0.0, 1.0)))],
        ..problem(&base)
    };
    let why = solve(&loose, 1e-8).map(|s| s.floats).unwrap_err();
    assert!(why.contains("as a whole"), "{why}");
    // it swings along its length as a quarter of a wave
    let sound = (e / steel.density).sqrt();
    let f = crate::modes(&mesh, steel, &[], &base.slides, 1, 1e-6).unwrap();
    close(f.modes[0].frequency, sound / 400.0, 2e-3);
}

/// `p` again, with its supports.
fn problem<'a>(p: &Problem<'a>) -> Problem<'a> {
    Problem {
        mesh: p.mesh,
        material: p.material,
        fixed: p.fixed.clone(),
        slides: p.slides.clone(),
        loads: p.loads.clone(),
        bulk: p.bulk.clone(),
    }
}

/// A quarter of a ring about z from radius `a` to `b`, held as the whole would be, with its
/// inner faces.
fn quarter_ring(
    a: f64,
    b: f64,
    thick: f64,
    n: [usize; 3],
) -> (Tet10Mesh, Vec<(u32, Vec3)>, Vec<crate::mesh::BoundaryFace>) {
    let (mut mesh, inner, _) = box_bar([1.0, 1.0, 1.0], n);
    let mut slides = Vec::new();
    for (i, p) in mesh.nodes.iter_mut().enumerate() {
        let i = i as u32;
        if p.y < 1e-9 {
            slides.push((i, Vec3::new(0.0, 1.0, 0.0)));
        }
        if p.y > 1.0 - 1e-9 {
            slides.push((i, Vec3::new(1.0, 0.0, 0.0)));
        }
        // (no thinner or thicker: a long tube)
        if p.z < 1e-9 || p.z > 1.0 - 1e-9 {
            slides.push((i, Vec3::new(0.0, 0.0, 1.0)));
        }
        let (r, t) = (a + (b - a) * p.x, p.y * std::f64::consts::FRAC_PI_2);
        *p = Vec3::new(r * t.cos(), r * t.sin(), thick * p.z);
    }
    (mesh, slides, inner)
}

#[test]
fn moments_and_pins_put_on_what_they_should() {
    let (mesh, _, inner) = quarter_ring(20.0, 40.0, 10.0, [3, 8, 2]);
    let up = Vec3::new(0.0, 0.0, 1.0);
    let sums = |load: Load| {
        let f = crate::solve::nodal_loads(&mesh, &[(inner.clone(), load)]);
        let force = f.iter().fold(Vec3::ZERO, |a, v| a + *v);
        let turn = (mesh.nodes.iter().zip(&f)).fold(Vec3::ZERO, |a, (p, v)| a + p.cross(*v));
        (force, turn)
    };
    let (force, turn) = sums(Load::Torque {
        at: Vec3::new(0.0, 0.0, 7.0),
        axis: up * 3.0,
        moment: 5000.0,
    });
    close(turn.z, 5000.0, 1e-4);
    // (a moment, and no force beside it, though the faces do not go round)
    assert!(force.length() < 1e-9 * 5000.0, "{force:?}");
    // a pin pressing at the middle of the quarter: all of the force, none of it turning
    let e = Vec3::new(1.0, 1.0, 0.0) / 2f64.sqrt();
    let (force, turn) = sums(Load::Bearing(e * 800.0));
    close(force.dot(e), 800.0, 1e-9);
    assert!(
        force.cross(e).length() < 1.0 && turn.z.abs() < 20.0,
        "{force:?} {turn:?}"
    );
    // to one side of the middle: that force too, though more of the quarter lies on the other
    let e = Vec3::new(0.35f64.cos(), 0.35f64.sin(), 0.0);
    let (force, turn) = sums(Load::Bearing(e * 800.0));
    assert!((force - e * 800.0).length() < 1e-3, "{force:?}");
    assert!(turn.z.abs() < 20.0, "{turn:?}");
    // pulled the other way it does not touch this quarter
    assert!(sums(Load::Bearing(e * -800.0)).0.length() == 0.0);
}

#[test]
fn a_pulled_bar_yields_hardens_and_keeps_its_stretch() {
    let (mesh, _, end) = box_bar([100.0, 10.0, 10.0], [10, 2, 2]);
    let (e, yields, tangent) = (210_000.0, 235.0, 2_100.0);
    let hard = crate::Hardening::bilinear(e, yields, tangent, 400.0);
    let problem = |stress: f64| Problem {
        mesh: &mesh,
        material: Material::STEEL,
        fixed: Vec::new(),
        slides: on_slides(&mesh),
        loads: vec![(
            end.clone(),
            Load::Force(Vec3::new(stress * 100.0, 0.0, 0.0)),
        )],
        bulk: Default::default(),
    };
    // beyond the strength: E up to it, the tangent from there on
    let out = crate::plastic(&problem(300.0), &hard, &|_| true).unwrap();
    eprintln!("bar: {} systems, {:?}", out.rounds, out.path);
    assert_eq!(out.reached, 1.0);
    close(out.first, 235.0 / 300.0, 1e-6);
    let long = (235.0 / e + 65.0 / tangent) * 100.0;
    close(stretch(&mesh, &out.loaded.displacement, 100.0), long, 1e-5);
    let stays = long - 300.0 / e * 100.0;
    close(stretch(&mesh, &out.after.displacement, 100.0), stays, 1e-5);
    close(out.max_plastic, stays / 100.0, 1e-5);
    assert!(
        out.after.max_von_mises < 0.01,
        "{}",
        out.after.max_von_mises
    );
    close(out.loaded.reaction.x, -30_000.0, 1e-5);
    // below it nothing stays
    let calm = crate::plastic(&problem(200.0), &hard, &|_| true).unwrap();
    assert_eq!((calm.max_plastic, calm.after.max_displacement), (0.0, 0.0));
    close(
        stretch(&mesh, &calm.loaded.displacement, 100.0),
        200.0 / e * 100.0,
        1e-6,
    );
    // without hardening it gives way at its strength
    let soft = crate::Hardening(vec![[0.0, yields]]);
    let gone = crate::plastic(&problem(300.0), &soft, &|_| true).unwrap();
    close(gone.reached, 235.0 / 300.0, 6e-3);
}

#[test]
fn a_thick_tube_gives_way_at_its_limit_pressure() {
    let (mesh, slides, inner) = quarter_ring(20.0, 40.0, 4.0, [6, 10, 1]);
    let yields = 200.0;
    let p = Problem {
        mesh: &mesh,
        material: Material::STEEL,
        fixed: Vec::new(),
        slides,
        loads: vec![(inner, Load::Pressure(200.0))],
        bulk: Default::default(),
    };
    // a = 20, b = 40: 2/√3 of the strength times ln(b / a)
    let limit = 2.0 / 3f64.sqrt() * yields * 2f64.ln();
    let hard = crate::Hardening(vec![[0.0, yields]]);
    let out = crate::plastic(&p, &hard, &|_| true).unwrap();
    eprintln!(
        "tube: first yield {:.2}, gives way at {:.2} for {limit:.2} MPa, {} systems",
        out.first * 200.0,
        out.reached * 200.0,
        out.rounds
    );
    close(out.reached * 200.0, limit, 0.015);
    // the bore is pressed together once the pressure is off: it carries more the next time
    let hoop = |s: &crate::Solution| {
        let i = (mesh.nodes.iter()).position(|p| (*p - Vec3::new(20.0, 0.0, 0.0)).length() < 1e-9);
        s.stress[i.unwrap()][1]
    };
    assert!(hoop(&out.after) < -0.5 * yields, "{}", hoop(&out.after));
}

#[test]
fn what_balances_needs_no_holding() {
    let long = 100.0;
    let (mesh, left, right) = box_bar([long, 10.0, 10.0], [20, 4, 4]);
    let along = Vec3::new(1.0, 0.0, 0.0);
    let with = |loads: Vec<(Vec<crate::mesh::BoundaryFace>, Load)>| Problem {
        mesh: &mesh,
        material: Material::STEEL,
        fixed: Vec::new(),
        slides: Vec::new(),
        bulk: Default::default(),
        loads,
    };
    // nothing holds it, pulled at both ends: it stretches evenly to both sides
    let pull = |f: f64| Load::Force(along * f);
    let s = solve(
        &with(vec![
            (left.clone(), pull(-1000.0)),
            (right.clone(), pull(1000.0)),
        ]),
        1e-10,
    )
    .unwrap();
    assert_eq!(s.floats, 6);
    let want = 1000.0 * long / (210_000.0 * 100.0);
    let (a, b) = (
        mean_at_x(&mesh, &s.displacement, 0.0),
        mean_at_x(&mesh, &s.displacement, long),
    );
    close(b.x, 0.5 * want, 0.01);
    close(-a.x, 0.5 * want, 0.01);
    assert!(s.reaction.length() < 1e-4, "{:?}", s.reaction);
    // on slides at its ends and along it, twisted there and back: only its turning is free
    let turn = |moment: f64| Load::Torque {
        at: Vec3::new(0.0, 5.0, 5.0),
        axis: along,
        moment,
    };
    let twisted = |back: f64| {
        let mut p = with(vec![(left.clone(), turn(back)), (right.clone(), turn(1e4))]);
        let axis = |i: &u32| {
            let q = mesh.nodes[*i as usize];
            (q.y - 5.0).abs() < 1e-9 && (q.z - 5.0).abs() < 1e-9
        };
        let on: Vec<u32> = (0..mesh.nodes.len() as u32).filter(axis).collect();
        for i in on {
            p.slides.push((i, Vec3::new(0.0, 1.0, 0.0)));
            p.slides.push((i, Vec3::new(0.0, 0.0, 1.0)));
        }
        p.slides.push((nodes_at_x(&mesh, 0.0)[0], along));
        solve(&p, 1e-10)
    };
    let s = twisted(-1e4).unwrap();
    assert_eq!(s.floats, 1);
    // the shear of a twisted square bar: T / (0.208 a³), at the middle of its sides
    let mid = (0..mesh.nodes.len()).filter(|i| {
        let q = mesh.nodes[*i];
        (q.x - 50.0).abs() < 1e-9 && (q.y - 5.0).abs() < 1e-9 && q.z < 1e-9
    });
    for i in mid {
        close(s.stress[i][3].abs(), 1e4 / (0.208 * 1000.0), 0.06);
    }
    // a quarter of the moment too little: it would turn
    let e = twisted(-0.75e4).err().unwrap();
    assert!(e.contains("does not balance"), "{e}");
    let e = twisted(1e4).err().unwrap();
    assert!(e.contains("still move as a whole"), "{e}");
}

/// A bar that only stretches: held at x = 0, kept from moving aside at two of its sides, and
/// of a material that does not grow thin; with a force of 1000 N at its free end.
fn stretching(mesh: &Tet10Mesh, end: Vec<crate::mesh::BoundaryFace>) -> Problem<'_> {
    let mut slides = Vec::new();
    for (i, p) in mesh.nodes.iter().enumerate() {
        for (off, way) in [
            (p.x, Vec3::new(1.0, 0.0, 0.0)),
            (p.y, Vec3::new(0.0, 1.0, 0.0)),
            (p.z, Vec3::new(0.0, 0.0, 1.0)),
        ] {
            if off.abs() < 1e-9 {
                slides.push((i as u32, way));
            }
        }
    }
    Problem {
        mesh,
        material: Material {
            poisson: 0.0,
            ..Material::STEEL
        },
        fixed: Vec::new(),
        slides,
        loads: vec![(end, Load::Force(Vec3::new(1000.0, 0.0, 0.0)))],
        bulk: Default::default(),
    }
}

/// The nodes at both ends of a bar 100 long.
fn ends(mesh: &Tet10Mesh) -> [u32; 2] {
    [0.0, 100.0].map(|x| {
        let at = |p: &Vec3| (p.x - x).abs() + (p.y - 5.0).abs() + (p.z - 5.0).abs();
        (0..mesh.nodes.len() as u32)
            .min_by(|a, b| at(&mesh.nodes[*a as usize]).total_cmp(&at(&mesh.nodes[*b as usize])))
            .unwrap()
    })
}

#[test]
fn a_bar_answers_swinging_loads_as_a_wave_does() {
    use crate::response::{Drive, Reduced};
    let (mesh, _, end) = bar([40, 2, 2]);
    let p = stretching(&mesh, end);
    let m = p.material;
    let found = crate::modes(&mesh, m, &[], &p.slides, 4, 1e-7).unwrap();
    // a quarter wave along the bar, then three, five and seven of them
    let c = (m.young / m.density).sqrt();
    let f1 = c / 400.0;
    for (k, mode) in found.modes.iter().enumerate() {
        let f = (2 * k + 1) as f64 * f1;
        assert!(
            (mode.frequency / f - 1.0).abs() < 2e-3,
            "{k}: {}",
            mode.frequency
        );
    }
    let nodes = ends(&mesh);
    let still = 1000.0 * 100.0 / (m.young * 100.0);
    let r = Reduced::new(&p, &found, Drive::Loads, 1e-4, &nodes).unwrap();
    // slowly: the static answer; faster: F L / EA · tan kL / kL at the end and F / A / cos kL
    // where it is held
    for share in [0.0, 0.25, 0.5, 0.8, 1.6] {
        let a = r.at(share * f1);
        let kl = share * std::f64::consts::FRAC_PI_2;
        let (moved, pulled) = match kl {
            0.0 => (1.0, 1.0),
            _ => (kl.tan().abs() / kl, 1.0 / kl.cos().abs()),
        };
        assert!(
            (a.moved[1] / (still * moved) - 1.0).abs() < 3e-3,
            "{share}: {}",
            a.moved[1]
        );
        assert!(
            (a.von_mises[0] / (10.0 * pulled) - 1.0).abs() < 1e-2,
            "{share}: {}",
            a.von_mises[0]
        );
    }
    // at its own frequency: 1 / 2ζ times what the first mode gives of the static answer
    let r = Reduced::new(&p, &found, Drive::Loads, 0.01, &nodes).unwrap();
    let pi2 = std::f64::consts::PI.powi(2);
    let top = 8.0 / pi2 * 50.0 * still;
    let curve = r.sweep(0.2 * f1, 2.0 * f1, 60);
    let most = curve
        .iter()
        .fold([0.0f64; 3], |a, b| if b[1] > a[1] { *b } else { a });
    assert!(
        (most[0] / f1 - 1.0).abs() < 3e-3 && (most[1] / top - 1.0).abs() < 3e-3,
        "{most:?} {top}"
    );
    // a load there at once: the end goes to twice the static answer, less what of the wave is
    // not among the modes, and comes back
    let r = Reduced::new(&p, &found, Drive::Loads, 1e-6, &nodes).unwrap();
    let run = r.run(&[[0.0, 1.0]], 2.0 / f1, 20).unwrap();
    let sum: f64 = (0..4).map(|k| f64::from(2 * k + 1).powi(-2)).sum();
    let want = still * (1.0 + 8.0 / pi2 * sum);
    assert!(
        (run.moved[1] / want - 1.0).abs() < 3e-3,
        "{} {want}",
        run.moved[1]
    );
    let at = run
        .curve
        .iter()
        .max_by(|a, b| a[1].total_cmp(&b[1]))
        .unwrap()[0];
    let round = (at * f1).fract();
    assert!((round - 0.5).abs() < 0.02, "{round}");
    // (the curve is of the largest of all: here the end's)
    assert!((run.curve.iter().map(|c| c[1]).fold(0.0, f64::max) - run.moved[1]).abs() < 1e-12);
    // nothing acts any more: what is left dies away by the damping
    let r = Reduced::new(&p, &found, Drive::Loads, 0.05, &nodes).unwrap();
    let knock = [[0.0, 0.0], [0.1 / f1, 1.0], [0.2 / f1, 0.0]];
    let run = r.run(&knock, 20.0 / f1, 2).unwrap();
    let late = run
        .curve
        .iter()
        .filter(|c| c[0] > 18.0 / f1)
        .map(|c| c[1])
        .fold(0.0, f64::max);
    assert!(
        late > 0.0 && late < 1.01 * run.moved[1] * (-0.05f64 * 17.0 * std::f64::consts::TAU).exp()
    );
    // swinging from rest it comes to the steady answer
    let swing: Vec<[f64; 2]> = (0..=4000)
        .map(|k| {
            [
                f64::from(k) / 100.0 / f1,
                (0.6 * std::f64::consts::TAU * f64::from(k) / 100.0).sin(),
            ]
        })
        .collect();
    let run = r.run(&swing, 40.0 / f1, 2).unwrap();
    let late = run
        .curve
        .iter()
        .filter(|c| c[0] > 30.0 / f1)
        .map(|c| c[1])
        .fold(0.0, f64::max);
    let steady = r.at(0.6 * f1).moved[1];
    assert!((late / steady - 1.0).abs() < 5e-3, "{late} {steady}");
}

#[test]
fn a_bar_shaken_at_its_foot_follows_its_first_mode() {
    use crate::response::{Drive, Reduced};
    let (mesh, _, end) = bar([40, 2, 2]);
    let p = stretching(&mesh, end);
    let m = p.material;
    let found = crate::modes(&mesh, m, &[], &p.slides, 4, 1e-7).unwrap();
    let c2 = m.young / m.density;
    let f1 = c2.sqrt() / 400.0;
    let (g, z) = (9806.65, 0.02);
    let shake = Drive::Shake(Vec3::new(g, 0.0, 0.0));
    let r = Reduced::new(&p, &found, shake, z, &ends(&mesh)).unwrap();
    // slowly: as under its own weight, a L² / 2c²
    let slow = r.at(0.0);
    assert!((slow.moved[1] / (g * 1e4 / (2.0 * c2)) - 1.0).abs() < 1e-3);
    assert!((slow.von_mises[0] / (m.density * g * 100.0) - 1.0).abs() < 1e-2);
    // white noise of 0.04 g²/Hz: the first mode is a single mass on a spring, which answers
    // with √(π/2 · f · Q · S) (Miles), and carries 4/π of that at the end
    let flat = [[0.02 * f1, 0.04], [5.0 * f1, 0.04]];
    let noise = r.noise(&flat).unwrap();
    let w2 = (std::f64::consts::TAU * f1).powi(2);
    let miles = g * (0.5 * std::f64::consts::PI * f1 / (2.0 * z) * 0.04).sqrt();
    let want = 4.0 / std::f64::consts::PI * miles / w2;
    assert!(
        (noise.moved[1] / want - 1.0).abs() < 0.01,
        "{} {want}",
        noise.moved[1]
    );
    assert!(r.noise(&flat[..1]).is_err());
    // not held: it cannot be shaken by what holds it
    let free = crate::modes(&mesh, m, &[], &[], 2, 1e-5).unwrap();
    assert!(Reduced::new(&p, &free, shake, z, &[0]).is_err());
}

/// The shares of a force spread evenly over faces that look along x, node by node.
fn spread(mesh: &Tet10Mesh, faces: &[crate::mesh::BoundaryFace]) -> Vec<(u32, f64)> {
    let one = vec![(faces.to_vec(), Load::Force(Vec3::new(1.0, 0.0, 0.0)))];
    let all = crate::solve::nodal_loads(mesh, &one);
    let some = all.iter().enumerate().filter(|(_, f)| f.x != 0.0);
    some.map(|(n, f)| (n as u32, f.x)).collect()
}

#[test]
fn friction_holds_blocks_pushed_sideways_until_it_is_used_up() {
    use crate::contact::{solve_joint, Joint, PENALTY};
    // 4000 N on the joint, 800 N along it
    let push = Load::Force(Vec3::new(-4000.0, 800.0, 0.0));
    let (a, b, b1, load) = stacked(0.0, push);
    let parts = stacked_bodies(&a, &b, &b1, load);
    let with = |friction: f64| {
        let joint = Joint {
            friction,
            ..Joint::default()
        };
        solve_joint(&parts, &joint, 1.0, 1e-9, PENALTY)
    };
    let c = with(0.4).unwrap();
    // it all goes through to what holds the other block
    let want = Vec3::new(4000.0, -800.0, 0.0);
    assert!(
        (c.parts[0].reaction - want).length() < 0.01 * want.length(),
        "{:?}",
        c.parts[0].reaction
    );
    assert!((c.force - 4000.0).abs() < 40.0, "{}", c.force);
    assert!(
        (c.friction_used - 0.5).abs() < 0.05 && c.sliding < c.pressing,
        "{} used, {} of {} slide",
        c.friction_used,
        c.sliding,
        c.pressing
    );
    let bonded = crate::assembly::solve_assembly(&parts, 1e-6, 1e-10).unwrap();
    let end = |u: &[Vec3]| mean_at_x(&b, u, 20.0).y;
    let (got, want) = (
        end(&c.parts[1].displacement),
        end(&bonded.parts[1].displacement),
    );
    assert!(got > want && got < 1.4 * want, "{got} vs {want} bonded");
    // 400 N is all there is
    let err = with(0.1).unwrap_err();
    assert!(err.contains("part 2 is not held"), "{err}");
}

#[test]
fn a_strip_pulled_out_slides_as_far_as_the_pull_reaches() {
    use crate::contact::{solve_joint, Joint, PENALTY};
    // a strip 100 × 10 × 2 pressed on a block by 10 MPa and pulled at one end: with a friction
    // of 0.2 every millimetre holds 20 N, so 1000 N reach 50 mm in, and the end comes
    // F a / 2 E A out
    let stiff = Material {
        poisson: 0.0,
        ..Material::STEEL
    };
    let (mut strip, _, end) = box_bar([100.0, 10.0, 2.0], [40, 4, 1]);
    let (base, _, _) = box_bar([100.0, 10.0, 5.0], [20, 2, 1]);
    strip.nodes.iter_mut().for_each(|n| n.z += 5.0);
    let top: Vec<crate::mesh::BoundaryFace> = boundary_of(&strip)
        .into_iter()
        .filter(|f| {
            f.nodes
                .iter()
                .all(|n| (strip.nodes[*n as usize].z - 7.0).abs() < 1e-9)
        })
        .collect();
    let parts = [
        crate::assembly::Body {
            mesh: &base,
            material: stiff,
            boundary: boundary_of(&base),
            fixed: (0..base.nodes.len() as u32).collect(),
            slides: Vec::new(),
            bulk: Default::default(),
            loads: Vec::new(),
        },
        crate::assembly::Body {
            mesh: &strip,
            material: stiff,
            boundary: boundary_of(&strip),
            fixed: Vec::new(),
            slides: Vec::new(),
            bulk: Default::default(),
            loads: vec![
                (top, Load::Pressure(10.0)),
                (end, Load::Force(Vec3::new(1000.0, 0.0, 0.0))),
            ],
        },
    ];
    let joint = Joint {
        friction: 0.2,
        ..Joint::default()
    };
    let c = solve_joint(&parts, &joint, 0.5, 1e-9, PENALTY).unwrap();
    let out = mean_at_x(&strip, &c.parts[1].displacement, 100.0).x;
    let want = 1000.0 * 50.0 / (2.0 * 210e3 * 20.0);
    eprintln!("out by {out} ({want}), {} rounds", c.rounds);
    assert!((out / want - 1.0).abs() < 0.05, "{out} vs {want}");
    // at the far end nothing moves
    let far = mean_at_x(&strip, &c.parts[1].displacement, 0.0).x;
    assert!(far.abs() < 0.01 * want, "{far}");
    assert!((c.friction_used - 0.5).abs() < 0.03, "{}", c.friction_used);
}

#[test]
fn a_tightened_bolt_takes_little_of_what_pulls_until_the_joint_opens() {
    use crate::contact::{solve_joint, Bolt, Joint, PENALTY};
    for (pull, opens) in [(0.0, false), (1000.0, false), (6000.0, true)] {
        let load = Load::Force(Vec3::new(pull, 0.0, 0.0));
        let (a, b, b1, load) = stacked(0.0, load);
        let mut parts = stacked_bodies(&a, &b, &b1, load);
        for p in &mut parts {
            p.material.poisson = 0.0;
        }
        let foot: Vec<crate::mesh::BoundaryFace> = boundary_of(&a)
            .into_iter()
            .filter(|f| f.nodes.iter().all(|n| a.nodes[*n as usize].x.abs() < 1e-9))
            .collect();
        let (tight, stiffness) = (4000.0, 1e6);
        let joint = Joint {
            friction: 0.0,
            bolts: vec![Bolt {
                seats: [(0, spread(&a, &foot)), (1, spread(&b, &b1))],
                axis: Vec3::new(1.0, 0.0, 0.0),
                preload: tight,
                stiffness,
            }],
            told: None,
        };
        let c = solve_joint(&parts, &joint, 1.0, 1e-9, PENALTY).unwrap();
        // the two springs side by side: the blocks (E A / L) and the bolt
        let blocks = 210e3 * 400.0 / 20.0;
        let want = match opens {
            true => pull,
            false => tight + pull * stiffness / (stiffness + blocks),
        };
        eprintln!(
            "pull {pull}: bolt {:.1} ({want:.1}), pressed {:.1}",
            c.bolts[0], c.force
        );
        assert!(
            (c.bolts[0] - want).abs() < 0.004 * want,
            "{} vs {want}",
            c.bolts[0]
        );
        assert!((c.force - (c.bolts[0] - pull)).abs() < 10.0, "{}", c.force);
        assert_eq!(c.pressing == 0, opens);
    }
}

/// A load across a wall at a distance from it is carried best by two bars at 45°, which no
/// other shape of the same volume beats (Michell): it moves by 4 F L² / (E V).
#[test]
fn what_stays_of_a_plate_between_a_wall_and_a_load_is_two_bars() {
    use crate::topology::{stiffest, Wish};
    let (long, high, thick) = (40.0, 90.0, 4.0);
    let (mesh, _, _) = box_bar([long, high, thick], [20, 46, 2]);
    let on = boundary_of(&mesh);
    let middle = |b: &crate::mesh::BoundaryFace| {
        let six = crate::solve::face_six(&mesh, b);
        six.iter()
            .fold(Vec3::ZERO, |s, n| s + mesh.nodes[*n as usize])
            / 6.0
    };
    let end: Vec<_> = (on.iter().copied())
        .filter(|b| {
            let p = middle(b);
            p.x > long - 1e-6 && (p.y - 0.5 * high).abs() < 2.0
        })
        .collect();
    let force = 100.0;
    let p = Problem {
        fixed: nodes_at_x(&mesh, 0.0),
        slides: Vec::new(),
        loads: vec![(end, Load::Force(Vec3::new(0.0, -force, 0.0)))],
        ..stretching(&mesh, Vec::new())
    };
    let share = 0.12;
    let wish = Wish {
        share,
        thinnest: 4.0,
        cubes: 14400,
        keep: &|_| false,
        mirror: [false, true, false],
        through: Some(2),
    };
    let s = stiffest(&p, &wish, &|_| true).unwrap();
    let whole = solve(&p, 1e-8).unwrap();
    let loads = crate::solve::nodal_loads(&mesh, &p.loads);
    let moved = |u: &[Vec3]| -> f64 { u.iter().zip(&loads).map(|(u, f)| u.dot(*f)).sum() };
    let least = {
        let v = share * long * high * thick;
        4.0 * force * force * long * long / (p.material.young * v)
    };
    let is = s.softer * moved(&whole.displacement);
    assert!((s.share - share).abs() < 0.01 * share);
    assert!(is > least && is < 1.05 * least, "{is} for {least}");
}
