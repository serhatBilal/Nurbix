use crate::format::{hollerith, real, DeInfo, Writer};
use crate::{read_iges, sew, write_iges};
use nurbix_brep::primitives::{box_part, cone_part, cylinder_part, sphere_part, torus_part};
use nurbix_brep::{tessellate_part, Part, TessParams, Xform};
use nurbix_nurbs::Vec3;
use std::collections::HashMap;
use std::sync::Arc;

fn volume(p: &Part) -> f64 {
    let (m, rep) = tessellate_part(p, &TessParams::for_part(p));
    assert_eq!(rep.failed_faces, 0, "{:?}", rep.failures);
    m.signed_volume()
}

fn watertight(p: &Part) -> bool {
    let (mut m, _) = tessellate_part(p, &TessParams::for_part(p));
    let diag = m.bounds().map_or(1.0, |(a, b)| (b - a).length());
    m.weld(diag * 1e-9);
    m.is_watertight()
}

/// Every edge is used twice, once each way.
fn consistent(p: &Part) -> bool {
    let mut uses: HashMap<*const nurbix_brep::Edge, Vec<bool>> = HashMap::new();
    for ce in p
        .faces
        .iter()
        .flat_map(|f| &f.loops)
        .flat_map(|l| &l.coedges)
    {
        uses.entry(Arc::as_ptr(&ce.edge))
            .or_default()
            .push(ce.forward);
    }
    uses.values().all(|u| u.len() == 2 && u[0] != u[1])
}

/// Global section up to the unit flag (1 inch, 2 mm).
fn header(unit: u8) -> Vec<String> {
    let mut g = vec![
        hollerith(","),
        hollerith(";"),
        hollerith("t"),
        hollerith("t.igs"),
    ];
    g.extend(["1Hx", "1Hx", "32", "38", "6", "308", "15", "1H.", "1."].map(String::from));
    g.push(unit.to_string());
    g
}

#[test]
fn round_trip_solids_come_back_closed() {
    let far = |p: Part, x: f64| p.transformed(&Xform::translation(Vec3::new(x, 0.0, 0.0)));
    let mut parts = vec![
        box_part(2.0, 3.0, 4.0),
        far(cylinder_part(1.5, 4.0), 10.0),
        far(cone_part(2.0, 5.0), 20.0),
        far(sphere_part(1.5), 30.0),
        far(torus_part(4.0, 1.0), 45.0),
    ];
    parts[0].color = Some([1.0, 0.0, 0.0]);
    let (text, report) = write_iges(&parts, "solids");
    assert_eq!(report.skipped_faces, 0);
    assert!(text.lines().all(|l| l.len() == 80));
    let back = read_iges(&text).unwrap();
    assert_eq!(back.warnings, Vec::<String>::new());
    assert_eq!(back.parts.len(), parts.len());
    // bodies come back in file order
    for (a, b) in parts.iter().zip(&back.parts) {
        let (va, vb) = (volume(a), volume(b));
        assert!((va - vb).abs() / va < 5e-3, "{va} vs {vb}");
        assert!(watertight(b));
    }
    assert_eq!(back.parts[0].color, Some([1.0, 0.0, 0.0]));
    assert!(
        consistent(&back.parts[0]),
        "box loops run opposite ways along shared edges"
    );
}

#[test]
fn orientation_is_repaired() {
    let good = box_part(2.0, 3.0, 4.0);
    let mut bad = good.clone();
    for (i, f) in bad.faces.iter_mut().enumerate() {
        if i % 2 == 0 {
            f.same_sense = !f.same_sense;
        }
        if i % 3 == 0 {
            for l in &mut f.loops {
                l.coedges.reverse();
                for c in &mut l.coedges {
                    c.forward = !c.forward;
                }
            }
        }
    }
    sew::orient(&mut bad);
    for (a, b) in good.faces.iter().zip(&bad.faces) {
        assert_eq!(a.same_sense, b.same_sense);
    }
    assert!(consistent(&bad));
    assert!((volume(&bad) - 24.0).abs() < 1e-9);
    // the whole box inside out comes back outwards too
    let mut inside_out = good.clone();
    for f in &mut inside_out.faces {
        f.same_sense = !f.same_sense;
    }
    sew::orient(&mut inside_out);
    assert!((volume(&inside_out) - 24.0).abs() < 1e-9);
}

#[test]
fn trimmed_plane_with_lines_arc_and_mirror() {
    // a 4 × 2 rectangle with a round end (arc), on a plane (108), mirrored in x by a 124
    let mut w = Writer::default();
    let r = |v: &[f64]| v.iter().map(|x| real(*x)).collect::<Vec<_>>();
    let dep = DeInfo {
        subordinate: 1,
        ..DeInfo::default()
    };
    let l1 = w.add(110, &r(&[0.0, 0.0, 0.0, 4.0, 0.0, 0.0]), dep);
    let arc = w.add(100, &r(&[0.0, 4.0, 1.0, 4.0, 0.0, 4.0, 2.0]), dep);
    let l2 = w.add(110, &r(&[4.0, 2.0, 0.0, 0.0, 2.0, 0.0]), dep);
    let l3 = w.add(110, &r(&[0.0, 2.0, 0.0, 0.0, 0.0, 0.0]), dep);
    let comp = w.add(
        102,
        &[
            "4".into(),
            l1.to_string(),
            arc.to_string(),
            l2.to_string(),
            l3.to_string(),
        ],
        dep,
    );
    let plane = w.add(108, &r(&[0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]), dep);
    let cos = w.add(
        142,
        &[
            "0".into(),
            plane.to_string(),
            "0".into(),
            comp.to_string(),
            "2".into(),
        ],
        dep,
    );
    let mirror = w.add(
        124,
        &r(&[-1.0, 0.0, 0.0, 10.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0]),
        DeInfo::default(),
    );
    let face = w.add(
        144,
        &[plane.to_string(), "1".into(), "0".into(), cos.to_string()],
        DeInfo::default(),
    );
    let mut text = w.finish("t", &header(2));
    // point the trimmed surface at the mirror (directory field 7 of its first line)
    let de_line = text
        .lines()
        .position(|l| l.ends_with(&format!("D{face:>7}")))
        .unwrap();
    let mut lines: Vec<String> = text.lines().map(String::from).collect();
    lines[de_line].replace_range(48..56, &format!("{mirror:>8}"));
    text = lines.join("\n");
    let m = read_iges(&text).unwrap();
    assert_eq!(m.warnings, Vec::<String>::new());
    assert_eq!(m.parts.len(), 1);
    let (mesh, _) = tessellate_part(&m.parts[0], &TessParams::for_part(&m.parts[0]));
    let area = 8.0 + std::f64::consts::PI / 2.0;
    assert!(
        (mesh.surface_area() - area).abs() < 1e-2,
        "{}",
        mesh.surface_area()
    );
    let (lo, hi) = mesh.bounds().unwrap();
    assert!(
        (lo.x - 5.0).abs() < 1e-9 && (hi.x - 10.0).abs() < 1e-9,
        "{lo:?} {hi:?}"
    );
}

#[test]
fn manifold_solid_cube() {
    // a unit cube as entity 186: vertex list, edge list of lines, planes (190) and loops
    let mut w = Writer::default();
    let r = |v: &[f64]| v.iter().map(|x| real(*x)).collect::<Vec<_>>();
    let dep = DeInfo {
        subordinate: 1,
        ..DeInfo::default()
    };
    let corners: Vec<[f64; 3]> = (0..8)
        .map(|i| [(i & 1) as f64, ((i >> 1) & 1) as f64, ((i >> 2) & 1) as f64])
        .collect();
    let mut vp = vec!["8".to_string()];
    for c in &corners {
        vp.extend(r(c));
    }
    let vl = w.add(502, &vp, DeInfo { form: 1, ..dep });
    // faces as corner cycles, counter-clockwise seen from outside
    let faces: [[usize; 4]; 6] = [
        [0, 2, 3, 1],
        [4, 5, 7, 6],
        [0, 1, 5, 4],
        [2, 6, 7, 3],
        [0, 4, 6, 2],
        [1, 3, 7, 5],
    ];
    let mut edges: Vec<(usize, usize)> = Vec::new();
    for f in &faces {
        for k in 0..4 {
            let (a, b) = (f[k], f[(k + 1) % 4]);
            if !edges.contains(&(a, b)) && !edges.contains(&(b, a)) {
                edges.push((a, b));
            }
        }
    }
    let mut ep = vec![edges.len().to_string()];
    for &(a, b) in &edges {
        let mut c = corners[a].to_vec();
        c.extend(corners[b]);
        let line = w.add(110, &r(&c), dep);
        ep.extend([
            line.to_string(),
            vl.to_string(),
            (a + 1).to_string(),
            vl.to_string(),
            (b + 1).to_string(),
        ]);
    }
    let el = w.add(504, &ep, DeInfo { form: 1, ..dep });
    let mut shell = vec![faces.len().to_string()];
    for f in &faces {
        let mut lp = vec!["4".to_string()];
        for k in 0..4 {
            let (a, b) = (f[k], f[(k + 1) % 4]);
            let (i, of) = match edges.iter().position(|&e| e == (a, b)) {
                Some(i) => (i, 1),
                None => (edges.iter().position(|&e| e == (b, a)).unwrap(), 0),
            };
            lp.extend([
                "0".into(),
                el.to_string(),
                (i + 1).to_string(),
                of.to_string(),
                "0".into(),
            ]);
        }
        let lde = w.add(508, &lp, DeInfo { form: 1, ..dep });
        let [p0, p1, p2] = [corners[f[0]], corners[f[1]], corners[f[3]]];
        let v = |a: [f64; 3]| Vec3::new(a[0], a[1], a[2]);
        let n = (v(p1) - v(p0)).cross(v(p2) - v(p0));
        let pt = w.add(116, &r(&p0), dep);
        let nd = w.add(123, &r(&[n.x, n.y, n.z]), dep);
        let surf = w.add(190, &[pt.to_string(), nd.to_string()], dep);
        let face = w.add(
            510,
            &[surf.to_string(), "1".into(), "1".into(), lde.to_string()],
            DeInfo { form: 1, ..dep },
        );
        shell.extend([face.to_string(), "1".into()]);
    }
    let sh = w.add(514, &shell, DeInfo { form: 1, ..dep });
    w.add(
        186,
        &[sh.to_string(), "1".into(), "0".into()],
        DeInfo::default(),
    );
    // inches: the cube comes back 25.4 mm wide
    let m = read_iges(&w.finish("cube", &header(1))).unwrap();
    assert_eq!(m.warnings, Vec::<String>::new());
    assert_eq!(m.parts.len(), 1);
    let p = &m.parts[0];
    assert_eq!(p.faces.len(), 6);
    assert!(consistent(p));
    assert!((volume(p) - 25.4f64.powi(3)).abs() < 1e-6 * 25.4f64.powi(3));
}

#[test]
fn sewing_closes_corner_gaps() {
    // every face of a box gets its own copy of its edges, with the corners moved by up to
    // 2e-6 (as a sender's tolerance leaves them): sewing shares and snaps them again
    let good = box_part(2.0, 3.0, 4.0);
    let mut faces = good.faces.clone();
    let mut k = 0u32;
    let mut jiggle = |p: Vec3| {
        k += 1;
        let h = |s: u32| {
            ((k.wrapping_mul(2654435761).wrapping_add(s) >> 8) % 1000) as f64 / 1000.0 - 0.5
        };
        p + Vec3::new(h(1), h(2), h(3)) * 4e-6
    };
    for f in &mut faces {
        for l in &mut f.loops {
            for c in &mut l.coedges {
                let e = &c.edge;
                let (s, t) = (jiggle(e.start), jiggle(e.end));
                let curve = nurbix_brep::Curve::Line { o: s, dir: t - s };
                c.edge = Arc::new(nurbix_brep::Edge::new(curve, s, t, true));
            }
        }
    }
    let shared = sew::sew(&mut faces, 1e-5);
    assert_eq!(shared, 12);
    let mut part = Part {
        faces,
        ..Part::default()
    };
    sew::orient(&mut part);
    assert!(consistent(&part));
    assert!(watertight(&part));
    assert!((volume(&part) - 24.0).abs() < 1e-4);
}

/// A small deterministic random sequence (xorshift), for mangling files the same way each run.
struct Mangler(u64);

impl Mangler {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }

    fn below(&mut self, n: usize) -> usize {
        (self.next() % n.max(1) as u64) as usize
    }

    /// `text` damaged one way: cut short, a character changed, a line lost, doubled or moved,
    /// a number made extreme.
    fn mangle(&mut self, text: &str) -> String {
        let mut out: Vec<String> = text.lines().map(|l| l.to_string()).collect();
        let k = self.below(out.len());
        match self.below(6) {
            0 => {
                let cut = self.below(text.len());
                let cut = (0..=cut)
                    .rev()
                    .find(|&c| text.is_char_boundary(c))
                    .unwrap_or(0);
                return text[..cut].to_string();
            }
            1 => {
                let line = &mut out[k];
                if !line.is_empty() {
                    let at = self.below(line.len());
                    if line.is_char_boundary(at) && line.is_char_boundary(at + 1) {
                        let set = b",;.ED-+0123456789HSGP ";
                        let c = set[self.below(set.len())] as char;
                        line.replace_range(at..at + 1, &c.to_string());
                    }
                }
            }
            2 => {
                out.remove(k);
            }
            3 => {
                let l = out[k].clone();
                out.insert(k, l);
            }
            4 => {
                let j = self.below(out.len());
                out.swap(k, j);
            }
            _ => {
                // a parameter field made extreme (in the free-format part of the line)
                let line = &mut out[k];
                if let Some(at) = line.find(',') {
                    let ext = ["1.0D300", "-1.0D300", "0.0", "999999999", "-1"][self.below(5)];
                    line.insert_str(at + 1, ext);
                    line.truncate(line.len().min(80));
                }
            }
        }
        out.join("\n")
    }
}

#[test]
fn damaged_iges_files_are_refused_or_read_but_never_crash() {
    let parts = vec![box_part(20.0, 10.0, 5.0), cylinder_part(3.0, 12.0)];
    let (text, _) = write_iges(&parts, "fuzz");
    assert!(read_iges(&text).is_ok());
    let mut rng = Mangler(0x9E37_79B9_7F4A_7C15);
    let mut crashed = Vec::new();
    // (3000 rounds in release mode find nothing either)
    let packed = crate::format::compress(&text).unwrap();
    for round in 0..60 {
        // every third round a file of the compressed form
        let bad = rng.mangle(if round % 3 == 2 { &packed } else { &text });
        let read = std::panic::catch_unwind(|| {
            if let Ok(m) = read_iges(&bad) {
                for p in &m.parts {
                    let _ = tessellate_part(p, &TessParams::for_part(p));
                }
            }
        });
        if read.is_err() {
            crashed.push(round);
        }
    }
    assert!(crashed.is_empty(), "crashed on rounds {crashed:?}");
}

/// Every face of `part` with its own copies of its edges (a seam, used twice by its face,
/// stays one edge), as loose faces come from a file.
fn loose_faces(part: &Part) -> Vec<nurbix_brep::Face> {
    let mut faces = part.faces.clone();
    for f in &mut faces {
        let mut own: HashMap<*const nurbix_brep::Edge, Arc<nurbix_brep::Edge>> = HashMap::new();
        for c in f.loops.iter_mut().flat_map(|l| &mut l.coedges) {
            let e = c.edge.clone();
            c.edge = own
                .entry(Arc::as_ptr(&e))
                .or_insert_with(|| {
                    Arc::new(nurbix_brep::Edge::new(
                        e.curve.clone(),
                        e.start,
                        e.end,
                        e.same_sense(),
                    ))
                })
                .clone();
        }
    }
    faces
}

#[test]
fn sewing_splits_edges_at_t_junctions() {
    // a box whose top is two faces side by side: the tops of two walls run along both
    let good = box_part(2.0, 3.0, 4.0);
    let mut faces = loose_faces(&good);
    let top = faces
        .iter()
        .position(|f| {
            f.loops[0]
                .coedges
                .iter()
                .all(|c| c.edge.start.z == 4.0 && c.edge.end.z == 4.0)
        })
        .unwrap();
    let whole = faces.remove(top);
    let quad = |c: [(f64, f64); 4]| {
        let p = |k: usize| Vec3::new(c[k].0, c[k].1, 4.0);
        let coedges = (0..4)
            .map(|k| {
                let (s, t) = (p(k), p((k + 1) % 4));
                nurbix_brep::CoEdge {
                    edge: Arc::new(nurbix_brep::Edge::new(
                        nurbix_brep::Curve::Line { o: s, dir: t - s },
                        s,
                        t,
                        true,
                    )),
                    forward: true,
                }
            })
            .collect();
        nurbix_brep::Face {
            surface: whole.surface.clone(),
            same_sense: whole.same_sense,
            loops: vec![nurbix_brep::Loop { coedges }],
        }
    };
    faces.push(quad([(0.0, 0.0), (1.0, 0.0), (1.0, 3.0), (0.0, 3.0)]));
    faces.push(quad([(1.0, 0.0), (2.0, 0.0), (2.0, 3.0), (1.0, 3.0)]));
    assert_eq!(sew::split_at_vertices(&mut faces.clone(), 1e-6), 2);
    let shared = sew::sew(&mut faces, 1e-6);
    // twelve edges of the box, two of them in halves, and the one between the top's faces
    assert_eq!(shared, 15);
    let mut part = Part {
        faces,
        ..Part::default()
    };
    sew::orient(&mut part);
    assert_eq!(part.edges().len(), 15);
    assert!(consistent(&part));
    assert!(watertight(&part));
    assert!((volume(&part) - 24.0).abs() < 1e-9);
}

#[test]
fn sewing_splits_circles_that_start_elsewhere() {
    // the caps' rims start a quarter turn from where the wall's do: each rim is split at
    // the other's vertex and the arcs are shared
    let good = cylinder_part(5.0, 8.0);
    let mut faces = loose_faces(&good);
    for f in &mut faces {
        if !matches!(f.surface, nurbix_brep::Surface::Plane(_)) {
            continue;
        }
        for c in f.loops.iter_mut().flat_map(|l| &mut l.coedges) {
            let e = &c.edge;
            let (ta, tb) = e.range();
            let at = e.curve.point(ta + 0.25 * (tb - ta));
            c.edge = Arc::new(nurbix_brep::Edge::new(
                e.curve.clone(),
                at,
                at,
                e.same_sense(),
            ));
        }
    }
    sew::sew(&mut faces, 1e-6);
    let mut part = Part {
        faces,
        ..Part::default()
    };
    sew::orient(&mut part);
    assert!(consistent(&part));
    assert!(watertight(&part));
    let want = std::f64::consts::PI * 25.0 * 8.0;
    assert!(
        (volume(&part) - want).abs() < 5e-3 * want,
        "{}",
        volume(&part)
    );
}

#[test]
fn compressed_files_read_like_fixed_ones() {
    let parts = vec![box_part(2.0, 3.0, 4.0), cylinder_part(5.0, 8.0)];
    let (fixed, _) = write_iges(&parts, "two");
    let packed = crate::format::compress(&fixed).unwrap();
    // the flag line, then no directory or parameter sections
    assert_eq!(packed.lines().next().unwrap().trim(), "C      1");
    assert!(packed
        .lines()
        .all(|l| !matches!(l.get(72..73), Some("D" | "P"))));
    assert!(
        packed.len() < fixed.len() / 2,
        "{} {}",
        packed.len(),
        fixed.len()
    );
    let (a, b) = (
        crate::format::parse(&fixed).unwrap(),
        crate::format::parse(&packed).unwrap(),
    );
    assert_eq!(a.entities.len(), b.entities.len());
    for (x, y) in a.entities.iter().zip(&b.entities) {
        assert_eq!(
            (x.ty, x.form, x.transform, x.color),
            (y.ty, y.form, y.transform, y.color)
        );
        assert_eq!((x.level, x.status, &x.label), (y.level, y.status, &y.label));
        assert_eq!(x.params, y.params);
    }
    let m = read_iges(&packed).unwrap();
    assert_eq!(m.warnings, Vec::<String>::new());
    assert_eq!(m.parts.len(), 2);
    assert!((volume(&m.parts[0]) - 24.0).abs() < 1e-6);
    // a directory number out of range is refused
    assert!(crate::format::parse(&packed.replacen("D1@", "D999999999@", 1)).is_err());
}

#[test]
fn parametric_spline_surface_114() {
    // two patches along u, one along v, of x = u, y = v, z = u³ − 2u²v + v³ (one cubic over
    // both patches: the second patch is the first shifted by its breakpoint)
    let (tu, tv) = ([0.0, 1.5, 2.0], [0.5, 2.5]);
    let z = |u: f64, v: f64| u.powi(3) - 2.0 * u * u * v + v.powi(3);
    // coefficients of s^a t^b about (u0, v0): derivatives of z over a! b!
    let patch = |u0: f64, v0: f64| -> Vec<f64> {
        let mut x = [0.0; 16];
        x[0] = u0;
        x[1] = 1.0;
        let mut y = [0.0; 16];
        y[0] = v0;
        y[4] = 1.0;
        let mut zc = [0.0; 16];
        zc[0] = z(u0, v0);
        zc[1] = 3.0 * u0 * u0 - 4.0 * u0 * v0;
        zc[2] = 3.0 * u0 - 2.0 * v0;
        zc[3] = 1.0;
        zc[4] = -2.0 * u0 * u0 + 3.0 * v0 * v0;
        zc[5] = -4.0 * u0;
        zc[6] = -2.0;
        zc[8] = 3.0 * v0;
        zc[12] = 1.0;
        x.iter().chain(&y).chain(&zc).copied().collect()
    };
    let mut params = vec!["3".to_string(), "1".into(), "2".into(), "1".into()];
    params.extend(tu.iter().chain(&tv).map(|v| real(*v)));
    for (i, u0) in tu.iter().enumerate() {
        for (j, v0) in tv.iter().enumerate() {
            if i < 2 && j < 1 {
                params.extend(patch(*u0, *v0).iter().map(|v| real(*v)));
            } else {
                // the placeholders past the last row and column
                params.extend(std::iter::repeat_n(String::new(), 48));
            }
        }
    }
    let mut w = Writer::default();
    w.add(114, &params, DeInfo::default());
    let m = read_iges(&w.finish("spline surface", &header(2))).unwrap();
    assert_eq!(m.warnings, Vec::<String>::new());
    let face = &m.parts[0].faces[0];
    let nurbix_brep::Surface::Nurbs(s) = &face.surface else {
        panic!("{:?}", face.surface);
    };
    for a in 0..=10 {
        for b in 0..=10 {
            let (u, v) = (2.0 * a as f64 / 10.0, 0.5 + 2.0 * b as f64 / 10.0);
            let got = s.point_at(u, v);
            let want = Vec3::new(u, v, z(u, v));
            assert!((got - want).length() < 1e-12, "{u} {v}: {got:?} {want:?}");
        }
    }
}

#[test]
fn a_whole_surface_closed_on_itself_is_read_as_two_halves() {
    // a square tube as one B-spline surface (128), its v direction running round the square
    let corners = [(0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (0.0, 2.0), (0.0, 0.0)];
    let mut params: Vec<String> = ["1", "4", "1", "1", "0", "1", "1", "0", "0"]
        .map(String::from)
        .to_vec();
    params.extend([0.0, 0.0, 1.0, 1.0].map(real));
    params.extend([0.0, 0.0, 1.0, 2.0, 3.0, 4.0, 4.0].map(real));
    params.extend(std::iter::repeat_n(real(1.0), 10));
    for (x, y) in corners {
        for z in [0.0, 5.0] {
            params.extend([x, y, z].map(real));
        }
    }
    params.extend([0.0, 1.0, 0.0, 4.0].map(real));
    let mut w = Writer::default();
    w.add(128, &params, DeInfo::default());
    let m = read_iges(&w.finish("tube", &header(2))).unwrap();
    assert_eq!(m.warnings, Vec::<String>::new());
    assert_eq!((m.parts.len(), m.sewn_edges), (1, 2));
    let part = &m.parts[0];
    assert_eq!(part.faces.len(), 2);
    // the two lines where the halves meet are shared; the ends of the tube stay open
    let mut uses: HashMap<*const nurbix_brep::Edge, usize> = HashMap::new();
    for c in part
        .faces
        .iter()
        .flat_map(|f| &f.loops)
        .flat_map(|l| &l.coedges)
    {
        *uses.entry(Arc::as_ptr(&c.edge)).or_default() += 1;
    }
    assert_eq!(uses.values().filter(|n| **n == 2).count(), 2);
    assert_eq!(uses.values().filter(|n| **n == 1).count(), 4);
    let (mesh, rep) = tessellate_part(part, &TessParams::for_part(part));
    assert_eq!(rep.failed_faces, 0);
    assert!(
        (mesh.surface_area() - 40.0).abs() < 1e-9,
        "{}",
        mesh.surface_area()
    );
}

/// A hole whose mouth is one closed free-form curve, as many programs write it, is a hole in the
/// file too.
#[test]
fn a_hole_with_one_closed_free_form_edge_is_written() {
    use nurbix_brep::{CoEdge, Curve, Edge, Face, Frame, Loop, Surface};
    let ring = |r: f64| -> Loop {
        let at = |k: usize| {
            let a = std::f64::consts::TAU * (k % 64) as f64 / 64.0;
            Vec3::new(r * a.cos(), 0.7 * r * a.sin(), 0.0)
        };
        let points: Vec<Vec3> = (0..=64).map(at).collect();
        let curve = nurbix_nurbs::fit::interpolate_curve(&points, 3).unwrap();
        let (ta, tb) = curve.domain();
        let edge = Edge::spanning(Curve::Nurbs(curve.into()), points[0], points[0], ta, tb);
        assert!(!edge.is_degenerate());
        Loop {
            coedges: vec![CoEdge {
                edge: Arc::new(edge),
                forward: r > 5.0,
            }],
        }
    };
    let up = Vec3::new(0.0, 0.0, 1.0);
    let face = Face {
        surface: Surface::Plane(Frame::new(Vec3::ZERO, up, Vec3::new(1.0, 0.0, 0.0))),
        same_sense: true,
        loops: vec![ring(10.0), ring(4.0)],
    };
    let part = Part {
        faces: vec![face],
        ..Default::default()
    };
    let area = |p: &Part| {
        tessellate_part(p, &TessParams::for_part(p))
            .0
            .surface_area()
    };
    let whole = std::f64::consts::PI * 0.7 * (100.0 - 16.0);
    assert!((area(&part) - whole).abs() < 0.02 * whole);
    let (text, _) = write_iges(&[part], "ring");
    let read = read_iges(&text).unwrap();
    let back: f64 = read.parts.iter().map(area).sum();
    assert!((back - whole).abs() < 0.02 * whole, "{back} for {whole}");
}

/// A thread runs over itself turn after turn: each of its faces is written over its own turns.
#[test]
fn a_long_thread_keeps_its_faces() {
    use nurbix_brep::{helix::helix_sweep_local, Loop2, Profile, Seg2};
    let c = [[4.0, 0.0], [5.0, 0.0], [5.0, 0.4], [4.0, 0.4]];
    let segs = (0..4).map(|i| Seg2::Line {
        a: c[i],
        b: c[(i + 1) % 4],
    });
    let profile = Profile {
        outer: Loop2 {
            segs: segs.collect(),
        },
        holes: Vec::new(),
    };
    let coil = helix_sweep_local(&profile, 1.5, 12.0).unwrap();
    let area = |p: &Part| {
        let (m, r) = tessellate_part(p, &TessParams::for_part(p));
        assert_eq!(r.failed_faces, 0);
        m.surface_area()
    };
    let (text, _) = write_iges(std::slice::from_ref(&coil), "coil");
    let back: f64 = read_iges(&text).unwrap().parts.iter().map(area).sum();
    let whole = area(&coil);
    assert!((back - whole).abs() < 0.01 * whole, "{back} for {whole}");
}
