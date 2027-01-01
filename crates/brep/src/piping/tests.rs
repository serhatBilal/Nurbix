use super::route::{square, Stop, Want};
use super::sizes::{size, Series};
use super::*;
use crate::tess::{tessellate_part, TessParams};
use std::f64::consts::PI;

fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3::new(x, y, z)
}

fn spec(name: &str) -> Spec {
    let s = size(name).unwrap();
    Spec {
        od: s.od,
        wall: s.walls[0].1,
        size: Some(s),
        corner: Corner::Elbow(s.elbow(false).unwrap()),
        flange: s.flange(s.series.classes()[0]),
    }
}

fn leg(path: &[Vec3], spec: usize, ends: [End; 2]) -> Leg {
    Leg {
        path: path.to_vec(),
        spec,
        ends,
    }
}

/// The volume of a piece's solid, which closes.
fn volume(p: &Piece, specs: &[Spec]) -> f64 {
    let t = std::time::Instant::now();
    let part = solid(p, specs).unwrap_or_else(|e| panic!("{:?}: {e}", p.kind));
    let (mut m, _) = tessellate_part(&part, &TessParams::for_part(&part));
    m.weld(1e-9);
    let took = t.elapsed();
    println!("{:?} {} faces {took:?}", p.kind, part.faces.len());
    assert!(m.is_closed(), "{:?}", p.kind);
    m.signed_volume()
}

fn near(a: f64, b: f64, by: f64) {
    assert!((a - b).abs() <= by * b.abs().max(1.0), "{a} is not {b}");
}

#[test]
fn a_run_with_elbows_and_flanges() {
    let specs = [spec("DN 50")];
    let flanged = End::Flange { gasket: true };
    let path = [v(0.0, 0.0, 0.0), v(0.0, 0.0, 500.0), v(800.0, 0.0, 500.0)];
    let laid = lay(
        &[leg(&path, 0, [flanged, End::Plain])],
        &specs,
        &How::default(),
    )
    .unwrap();
    let of = |f: fn(&Kind) -> bool| {
        laid.pieces
            .iter()
            .filter(|p| f(&p.kind))
            .collect::<Vec<_>>()
    };
    let pipes = of(|k| matches!(k, Kind::Pipe { .. }));
    let mut long: Vec<f64> = pipes.iter().map(|p| p.cut_length(60.3)).collect();
    long.sort_by(f64::total_cmp);
    // 500 less the gasket, the flange and the elbow; 800 less the elbow
    near(long[0], 500.0 - 2.0 - 45.0 - 76.0, 1e-9);
    near(long[1], 800.0 - 76.0, 1e-9);
    assert_eq!(of(|k| matches!(k, Kind::Elbow)).len(), 1);
    assert_eq!(laid.welds, [(60.3, 3)]);
    let ring = PI * (30.15f64.powi(2) - 27.25f64.powi(2));
    for p in &laid.pieces {
        let got = volume(p, &specs);
        match p.kind {
            Kind::Pipe { .. } => near(got, ring * p.middle(), 1e-2),
            Kind::Elbow => near(got, ring * 76.0 * PI / 2.0, 1e-2),
            Kind::Gasket { .. } => near(got, PI * 2.0 * (53.5f64.powi(2) - 30.15f64.powi(2)), 2e-3),
            _ => assert!(got > 1e5),
        }
    }
}

#[test]
fn tees_reducers_and_caps() {
    let specs = [spec("DN 80"), spec("DN 50"), spec("DN 80")];
    let run = [v(0.0, 0.0, 0.0), v(1000.0, 0.0, 0.0), v(1400.0, 0.0, 0.0)];
    let legs = [
        leg(&run[..2], 0, [End::Cap, End::Plain]),
        leg(&run[1..], 1, [End::Plain, End::Blind]),
        leg(
            &[v(400.0, 0.0, 0.0), v(400.0, 0.0, 300.0)],
            1,
            [End::Plain; 2],
        ),
        leg(
            &[v(700.0, 0.0, 0.0), v(700.0, 300.0, 0.0)],
            2,
            [End::Plain; 2],
        ),
    ];
    let laid = lay(&legs, &specs, &How::default()).unwrap();
    let count = |f: fn(&Kind) -> bool| laid.pieces.iter().filter(|p| f(&p.kind)).count();
    assert_eq!(count(|k| matches!(k, Kind::Tee { .. })), 2);
    assert_eq!(count(|k| matches!(k, Kind::Reducer { .. })), 1);
    assert_eq!(count(|k| matches!(k, Kind::Cap { .. })), 1);
    assert_eq!(count(|k| matches!(k, Kind::BlindFlange(_))), 1);
    assert!(laid.clashes.is_empty());
    for p in &laid.pieces {
        assert!(volume(p, &specs) > 0.0);
    }
    // the wall of a tee of one size: two pipes less what they share
    let tee = (laid.pieces.iter()).find(|p| matches!(p.kind, Kind::Tee { m, .. } if m == 86.0));
    let (r, q) = (44.45f64, 41.25f64);
    let solid = |r: f64| PI * r * r * (172.0 + 86.0) - 8.0 / 3.0 * r.powi(3);
    near(volume(tee.unwrap(), &specs), solid(r) - solid(q), 1e-2);
}

#[test]
fn branches_welded_on() {
    let mut specs = vec![spec("DN 80"), spec("DN 25"), spec("DN 80")];
    specs[2].size = None;
    let run = [v(0.0, 0.0, 0.0), v(1000.0, 0.0, 0.0)];
    let s = 0.5f64.sqrt();
    let legs = [
        leg(&run, 0, [End::Plain; 2]),
        leg(
            &[v(300.0, 0.0, 0.0), v(300.0, 0.0, 300.0)],
            1,
            [End::Plain; 2],
        ),
        leg(
            &[v(700.0, 0.0, 0.0), v(700.0 + 300.0 * s, 0.0, 300.0 * s)],
            1,
            [End::Plain; 2],
        ),
    ];
    let laid = lay(&legs, &specs, &How::default()).unwrap();
    assert_eq!(laid.pieces.len(), 3);
    let ring = |r: f64, w: f64| PI * (r * r - (r - w) * (r - w));
    for p in &laid.pieces {
        let got = volume(p, &specs);
        if p.leg == 0 {
            assert!(got < ring(44.45, 3.2) * 1000.0 - 2.0 * PI * 14.25f64.powi(2) * 3.0);
        } else {
            let long = p.cut_length(33.7);
            assert!(long < 300.0 && long > 240.0, "{long}");
            assert!(got < ring(16.85, 2.6) * long);
        }
        if p.leg == 1 {
            near(
                p.cut_length(33.7),
                300.0 - (44.45f64.powi(2) - 16.85f64.powi(2)).sqrt(),
                1e-4,
            );
        }
    }
}

#[test]
fn a_bent_tube_is_one_piece() {
    let mut s = spec("DN 15");
    s.corner = Corner::Bend(45.0);
    let path = [
        v(0.0, 0.0, 0.0),
        v(0.0, 0.0, 200.0),
        v(300.0, 0.0, 200.0),
        v(300.0, 400.0, 200.0),
        v(500.0, 600.0, 200.0),
    ];
    let specs = [s];
    let laid = lay(&[leg(&path, 0, [End::Plain; 2])], &specs, &How::default()).unwrap();
    let [p] = &laid.pieces[..] else { panic!() };
    assert_eq!(p.path.len(), 7);
    let t = 45.0 * (PI / 8.0).tan();
    let straight = 200.0 + 300.0 + 400.0 + 200.0 * 2f64.sqrt() - 4.0 * 45.0 - 2.0 * t;
    near(
        p.middle(),
        straight + 45.0 * (PI / 2.0 * 2.0 + PI / 4.0),
        1e-9,
    );
    near(
        volume(p, &specs),
        PI * (10.65f64.powi(2) - 8.65f64.powi(2)) * p.middle(),
        2e-2,
    );
}

#[test]
fn what_does_not_go_is_told() {
    let specs = [spec("DN 50"), spec("DN 15"), spec("DN 200")];
    let o = v(0.0, 0.0, 0.0);
    let says = |legs: &[Leg]| lay(legs, &specs, &How::default()).unwrap_err().what;
    let plain = [End::Plain; 2];
    let close = [
        o,
        v(100.0, 0.0, 0.0),
        v(100.0, 100.0, 0.0),
        v(200.0, 100.0, 0.0),
    ];
    assert!(says(&[leg(&close, 0, plain)]).contains("52.0 mm more"));
    let sharp = [o, v(500.0, 0.0, 0.0), v(200.0, 200.0, 0.0)];
    assert!(says(&[leg(&sharp, 0, plain)]).contains("90°"));
    let mid = v(500.0, 0.0, 0.0);
    let (a, b) = (
        leg(&[o, mid], 0, plain),
        leg(&[mid, v(900.0, 0.0, 0.0)], 2, plain),
    );
    assert!(says(&[a.clone(), b]).contains("no reducer"));
    assert!(says(&[a.clone(), a.clone()]).contains("one line"));
    let wide = leg(&[v(200.0, 0.0, 0.0), v(200.0, 900.0, 0.0)], 2, plain);
    assert!(says(&[a.clone(), wide]).contains("wider"));
    // two that pass through each other are laid, and told
    let over = leg(&[v(300.0, -400.0, 20.0), v(300.0, 400.0, 20.0)], 0, plain);
    assert_eq!(
        lay(&[a, over], &specs, &How::default())
            .unwrap()
            .clashes
            .len(),
        1
    );
}

#[test]
fn every_size_has_its_solids() {
    for series in [Series::Dn, Series::Nps] {
        let sizes = series.sizes();
        for (i, s) in sizes.iter().enumerate().step_by(3) {
            let specs: Vec<Spec> = (sizes[..=i].iter().rev()).map(|s| spec(s.name)).collect();
            let c = s.tee().unwrap();
            let x = 6.0 * s.od + 300.0;
            for (to, t) in specs.iter().enumerate() {
                let t = t.size.unwrap();
                let Some(m) = s.outlet(&t) else { continue };
                let run = [v(0.0, 0.0, 0.0), v(x, 0.0, 0.0)];
                let out = [v(0.5 * x, 0.0, 0.0), v(0.5 * x, 0.0, x)];
                let ends = [End::Flange { gasket: false }, End::Blind];
                let legs = [leg(&run, 0, ends), leg(&out, to, [End::Plain, End::Cap])];
                let laid = lay(&legs, &specs, &How::default()).unwrap();
                let tee = laid
                    .pieces
                    .iter()
                    .find(|p| matches!(p.kind, Kind::Tee { .. }));
                assert!(
                    matches!(tee.unwrap().kind, Kind::Tee { c: q, m: n, .. } if q == c && n == m)
                );
                for p in &laid.pieces {
                    assert!(volume(p, &specs) > 0.0);
                }
            }
        }
    }
}

const FREE: fn(Vec3, Vec3) -> bool = |_, _| true;

fn want() -> Want<'static> {
    Want {
        lead: [150.0; 2],
        least: 160.0,
        more: [&[]; 3],
    }
}

fn corners(way: &[Vec3]) -> usize {
    for w in way.windows(3) {
        let (a, b) = (w[1] - w[0], w[2] - w[1]);
        assert!(a.dot(b) >= -1e-6 * a.length() * b.length(), "{way:?}");
    }
    way.len() - 2
}

#[test]
fn ways_with_few_corners() {
    let (x, z) = (v(1.0, 0.0, 0.0), v(0.0, 0.0, 1.0));
    let stop = |at: Vec3, out: Option<Vec3>| Stop { at, out };
    let way = |a: Stop, b: Stop| square(&[a, b], &want(), &FREE).unwrap();
    let o = stop(v(0.0, 0.0, 0.0), Some(z));
    // straight on into the opening across
    assert_eq!(
        corners(&way(o, stop(v(0.0, 0.0, 900.0), Some(z * -1.0)))),
        0
    );
    // one corner, two, and over a hump between two that look up
    assert_eq!(
        corners(&way(o, stop(v(700.0, 0.0, 900.0), Some(x * -1.0)))),
        1
    );
    assert_eq!(
        corners(&way(o, stop(v(700.0, 0.0, 900.0), Some(z * -1.0)))),
        2
    );
    let hump = way(o, stop(v(700.0, 0.0, 300.0), Some(z)));
    assert_eq!(corners(&hump), 2);
    assert!((hump[1].z - 450.0).abs() < 1e-9);
    assert_eq!(corners(&way(o, stop(v(700.0, 500.0, 300.0), Some(z)))), 3);
    // x before y, whichever is longer
    for y in [500.0, 900.0] {
        let over = way(o, stop(v(700.0, y, 300.0), Some(z)));
        assert!((over[2] - v(700.0, 0.0, 450.0)).length() < 1e-9, "{over:?}");
    }
    // no higher over the hump than the higher opening asks for
    let low = way(o, stop(v(700.0, 0.0, 40.0), Some(z)));
    assert!(
        corners(&low) == 2 && (low[1].z - 190.0).abs() < 1e-9,
        "{low:?}"
    );
    // an offset too small for two elbows goes round
    let small = way(o, stop(v(40.0, 0.0, 900.0), Some(z * -1.0)));
    assert!(corners(&small) >= 3);
    for w in small.windows(2).skip(1).rev().skip(1) {
        assert!((w[1] - w[0]).length() >= 160.0 - 1e-6, "{small:?}");
    }
    // an opening that looks askew
    let lean = v(0.6, 0.0, 0.8);
    let askew = way(
        stop(v(0.0, 0.0, 0.0), Some(lean)),
        stop(v(900.0, 400.0, 700.0), None),
    );
    assert!((askew[1] - lean * 150.0).length() < 1e-9 && corners(&askew) <= 3);
    // through a point, and round what stands in between
    let by = [
        o,
        stop(v(0.0, 600.0, 400.0), None),
        stop(v(900.0, 600.0, 900.0), None),
    ];
    let way = square(&by, &want(), &FREE).unwrap();
    assert_eq!(corners(&way), 3);
    let wall = |a: Vec3, b: Vec3| {
        let (lo, hi) = (a.x.min(b.x), a.x.max(b.x));
        !(lo < 350.0 && hi > 250.0 && a.y.min(b.y) < 500.0 && a.y.max(b.y) > -500.0)
    };
    let ends = [o, stop(v(700.0, 0.0, 900.0), Some(z * -1.0))];
    assert!(square(&ends, &want(), &wall).is_none());
    let side = [-700.0, 700.0];
    let round = Want {
        more: [&[], &side, &[]],
        ..want()
    };
    let way = square(&ends, &round, &wall).unwrap();
    assert!(way.windows(2).all(|w| wall(w[0], w[1])));
    assert_eq!(corners(&way), 4);
}
