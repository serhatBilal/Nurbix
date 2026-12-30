use super::mesh_of::{Pair, PairKind};
use super::shaft::{key_for, key_length_within, keyway_of, ring_for};
use super::*;
use crate::model::{build, Geometry};
use nurbix_mesh::csg::BoolOp;
use nurbix_mesh::TriMesh;
use std::f64::consts::PI;

fn made(e: &Element) -> crate::model::Built {
    let b = build(&Geometry::Element(Box::new(e.clone())));
    assert!(
        b.error.is_none() && b.failed_faces == 0 && b.volume > 0.0,
        "{}: {:?} {}",
        e.name(),
        b.error,
        b.volume
    );
    b
}

fn closed(m: &TriMesh) -> bool {
    let mut m = m.clone();
    m.weld(1e-6);
    m.is_watertight()
}

fn bearing(kind: BearingKind, size: &str) -> Bearing {
    Bearing {
        kind,
        size: size.into(),
    }
}
use super::bearing::BearingKind;

#[test]
fn every_size_there_is_can_be_made() {
    for s in Key::sizes() {
        let k = Key {
            size: s,
            length: 63.0,
        };
        let [b, h, ..] = k.dims().unwrap();
        let v = made(&Element::Key(k)).volume;
        let want = h * ((63.0 - b) * b + 0.25 * PI * b * b);
        assert!((v / want - 1.0).abs() < 3e-3, "{v} {want}");
    }
    for inside in [false, true] {
        for size in Circlip::sizes(inside) {
            let c = Circlip {
                size: size.clone(),
                inside,
            };
            let [s, groove, wide] = c.dims().unwrap();
            let d: f64 = size.parse().unwrap();
            assert!((groove > d) == inside && wide > s, "{size}");
            let b = made(&Element::Circlip(c));
            assert!(closed(&b.mesh), "{size}");
            // a broad ring, open at its eyes
            let ring = PI * groove * (0.9 + 0.081 * groove) * s;
            assert!(
                (0.75..1.6).contains(&(b.volume / ring)),
                "{size}: {} {ring}",
                b.volume
            );
        }
    }
    for size in Pin::sizes() {
        let d: f64 = size.parse().unwrap();
        let v = made(&Element::Pin(Pin {
            size,
            length: 6.0 * d,
        }))
        .volume;
        assert!(
            (0.95..1.0).contains(&(v / (0.25 * PI * d * d * 6.0 * d))),
            "{d}: {v}"
        );
    }
    for d in [10.0, 25.0, 38.0, 100.0] {
        assert!(closed(&made(&Element::Seal(Seal::for_shaft(d))).mesh));
    }
    assert_eq!(Seal::for_shaft(25.0).name(), "DIN 3760 A 25x40x7");
}

#[test]
fn keys_and_rings_are_the_ones_of_the_sheets() {
    assert_eq!(key_for(25.0), Some([8.0, 7.0, 4.0, 3.3]));
    assert_eq!(key_for(30.0), Some([8.0, 7.0, 4.0, 3.3]));
    assert_eq!(key_for(5.0), None);
    assert_eq!(keyway_of(25.0), Ok([8.0, 28.3]));
    assert_eq!(key_length_within(39.0), 36.0);
    assert_eq!(
        Key::for_shaft(25.0, 36.0).unwrap().name(),
        "DIN 6885 A 8x7x36"
    );
    assert_eq!(ring_for(25.0, false), Some([1.2, 23.9, 1.3]));
    assert_eq!(ring_for(52.0, true), Some([2.0, 55.0, 2.15]));
}

#[test]
fn bearings_hold_their_rollers_and_bear_what_they_should() {
    // (the maker's own numbers, in kN: ours come near them)
    for (kind, size, dims, c, c0) in [
        (
            BearingKind::DeepGroove,
            "6205",
            [25.0, 52.0, 15.0],
            14.8,
            7.8,
        ),
        (
            BearingKind::DeepGroove,
            "6310",
            [50.0, 110.0, 27.0],
            65.0,
            38.0,
        ),
        (
            BearingKind::DeepGroove,
            "6008",
            [40.0, 68.0, 15.0],
            17.8,
            11.0,
        ),
        (
            BearingKind::AngularContact,
            "7208",
            [40.0, 80.0, 18.0],
            34.5,
            24.0,
        ),
        (
            BearingKind::Cylindrical,
            "NU 208",
            [40.0, 80.0, 18.0],
            62.0,
            53.0,
        ),
        (
            BearingKind::Tapered,
            "30208",
            [40.0, 80.0, 19.75],
            75.0,
            68.0,
        ),
    ] {
        let b = bearing(kind, size);
        assert_eq!(b.dims(), Some(dims));
        let r = b.rating().unwrap();
        println!("{size}: C {:.0} C0 {:.0}", r.moving, r.still);
        assert!((r.moving / 1000.0 / c - 1.0).abs() < 0.2, "{size} {r:?}");
        assert!((r.still / 1000.0 / c0 - 1.0).abs() < 0.25, "{size} {r:?}");
        // its volume fills its envelope as far as a bearing does; no two solids meet
        let built = made(&Element::Bearing(b.clone()));
        assert!(closed(&built.mesh), "{size}");
        let (lo, hi) = built.bounds;
        assert!(
            (hi.x - 0.5 * dims[1]).abs() < 0.05
                && lo.z.abs() < 1e-6
                && (hi.z - dims[2]).abs() < 1e-6,
            "{size} {lo:?} {hi:?}"
        );
        let all = 0.25 * PI * (dims[1].powi(2) - dims[0].powi(2)) * dims[2];
        assert!(
            (0.55..0.95).contains(&(built.volume / all)),
            "{size}: {}",
            built.volume / all
        );
        let parts = split(&built.mesh);
        for (i, a) in parts.iter().enumerate().take(4) {
            for b in &parts[i + 1..] {
                assert!(
                    shared(a, b) < 1e-3,
                    "{size}: solids meet by {}",
                    shared(a, b)
                );
            }
        }
    }
    for kind in BearingKind::ALL {
        for size in kind.sizes() {
            assert!(bearing(kind, &size).part().is_ok(), "{size}");
        }
    }
    let b = bearing(BearingKind::DeepGroove, "6205");
    // half the load: eight times as long
    let (h, twice) = (
        b.hours(2000.0, 0.0, 1500.0).unwrap(),
        b.hours(1000.0, 0.0, 1500.0).unwrap(),
    );
    assert!(
        (twice / h - 8.0).abs() < 1e-6 && (3000.0..7000.0).contains(&h),
        "{h}"
    );
    assert!(b.even_load(1000.0, 800.0).unwrap() > 1500.0);
    assert!(bearing(BearingKind::Cylindrical, "NU 208")
        .even_load(1.0, 1.0)
        .is_err());
    assert_eq!(
        BearingKind::DeepGroove.fitting(25.0, false),
        ["6005", "6205", "6305"]
    );
    assert_eq!(
        BearingKind::DeepGroove.fitting(62.0, true),
        ["6007", "6206", "6305"]
    );
}

/// The solids of a mesh, each on its own.
fn split(m: &TriMesh) -> Vec<TriMesh> {
    let mut m = m.clone();
    m.weld(1e-6);
    let mut of: Vec<usize> = (0..m.vertices.len()).collect();
    fn root(of: &mut [usize], mut i: usize) -> usize {
        while of[i] != i {
            of[i] = of[of[i]];
            i = of[i];
        }
        i
    }
    for t in &m.triangles {
        for k in 1..3 {
            let (a, b) = (root(&mut of, t[0] as usize), root(&mut of, t[k] as usize));
            of[a] = b;
        }
    }
    let mut out: std::collections::BTreeMap<usize, TriMesh> = Default::default();
    for t in &m.triangles {
        let r = root(&mut of, t[0] as usize);
        let c = out.entry(r).or_default();
        c.vertices = m.vertices.clone();
        c.triangles.push(*t);
    }
    out.into_values()
        .map(|mut c| {
            // (only its own points, for its bounds)
            let v: Vec<_> = c
                .triangles
                .iter()
                .flatten()
                .map(|i| c.vertices[*i as usize])
                .collect();
            c.triangles = (0..c.triangles.len() as u32)
                .map(|k| [3 * k, 3 * k + 1, 3 * k + 2])
                .collect();
            c.vertices = v;
            c.normals.clear();
            c.weld(1e-9);
            c
        })
        .collect()
}

/// The volume two closed meshes share.
fn shared(a: &TriMesh, b: &TriMesh) -> f64 {
    let ((al, ah), (bl, bh)) = (a.bounds().unwrap(), b.bounds().unwrap());
    if al.x > bh.x || bl.x > ah.x || al.y > bh.y || bl.y > ah.y || al.z > bh.z || bl.z > ah.z {
        return 0.0;
    }
    let [a, b] = [a, b].map(|m| {
        let mut m = m.clone();
        m.weld(1e-6);
        m
    });
    let meet = |b: &TriMesh| {
        nurbix_mesh::corefine::boolean(&a, b, BoolOp::Intersect).map(|m| m.signed_volume().abs())
    };
    // (ends in one plane: a hair apart)
    meet(&b)
        .or_else(|_| meet(&crate::model::nudged(&b, 1e-7 * (ah - al).length())))
        .unwrap()
}

#[test]
fn pairs_go_between_one_another() {
    let pairs = [
        Pair {
            bore: [20.0, 30.0],
            key: true,
            ..Default::default()
        },
        Pair {
            teeth: [12.0, 31.0],
            helix: 15.0,
            ..Default::default()
        },
        Pair {
            teeth: [18.0, 40.0],
            helix: 25.0,
            double: true,
            ..Default::default()
        },
        Pair {
            teeth: [17.0, 43.0],
            apart: 62.0,
            ..Default::default()
        },
        Pair {
            kind: PairKind::Ring,
            teeth: [20.0, 60.0],
            ..Default::default()
        },
        Pair {
            kind: PairKind::Rack,
            teeth: [14.0, 21.0],
            helix: -12.0,
            ..Default::default()
        },
        Pair {
            kind: PairKind::Bevel,
            teeth: [16.0, 32.0],
            width: 11.0,
            ..Default::default()
        },
        Pair {
            kind: PairKind::Bevel,
            teeth: [20.0, 25.0],
            width: 9.0,
            between: 70.0,
            ..Default::default()
        },
        Pair {
            kind: PairKind::Worm,
            teeth: [2.0, 30.0],
            width: 16.0,
            ..Default::default()
        },
    ];
    for p in pairs {
        let t = std::time::Instant::now();
        let laid = p.laid().unwrap_or_else(|e| panic!("{p:?}: {e}"));
        let m = [0, 1].map(|k| {
            let b = made(&laid.parts[k]);
            assert!(closed(&b.mesh), "{}", laid.parts[k].name());
            let mut m = (*b.mesh).clone();
            m.vertices
                .iter_mut()
                .for_each(|v| *v = laid.at[k].point(*v));
            m
        });
        let v = shared(&m[0], &m[1]);
        println!(
            "{} / {}: share {v:.4} mm³, {:?} {:?} {:.1?}",
            laid.parts[0].name(),
            laid.parts[1].name(),
            laid.figures,
            laid.notes,
            t.elapsed()
        );
        assert!(v < 0.05, "{p:?}: {v}");
        // and they do reach into one another: turned by half a tooth they collide
        let half = PI / p.teeth[0];
        let turn = nurbix_brep::Xform::rotation_about(nurbix_nurbs::Vec3::new(0.0, 0.0, 1.0), half)
            .then(&laid.at[0]);
        let mut a = (*made(&laid.parts[0]).mesh).clone();
        a.vertices.iter_mut().for_each(|v| *v = turn.point(*v));
        assert!(shared(&a, &m[1]) > 5.0, "{p:?}: {}", shared(&a, &m[1]));
    }
}

#[test]
fn what_cannot_run_is_told() {
    let e = |p: Pair| p.laid().map(|_| ()).unwrap_err();
    assert!(e(Pair {
        teeth: [2.0, 30.0],
        ..Default::default()
    })
    .contains("teeth"));
    e(Pair {
        kind: PairKind::Ring,
        teeth: [30.0, 34.0],
        ..Default::default()
    });
    e(Pair {
        kind: PairKind::Bevel,
        teeth: [16.0, 32.0],
        width: 30.0,
        ..Default::default()
    });
    e(Pair {
        apart: 20.0,
        ..Default::default()
    });
    // given shifts that undercut are made, and said
    let p = Pair {
        teeth: [10.0, 30.0],
        shift: Some([0.0, 0.0]),
        ..Default::default()
    };
    assert!(p
        .laid()
        .unwrap()
        .notes
        .iter()
        .any(|n| n.contains("undercut")));
    // left to choose, none is
    for z in [6.0, 9.0, 13.0, 25.0] {
        let p = Pair {
            teeth: [z, 40.0],
            ..Default::default()
        };
        let l = p.laid();
        assert!(
            l.as_ref()
                .is_ok_and(|l| !l.notes.iter().any(|n| n.contains("undercut"))),
            "{z}: {l:?}"
        );
    }
}

#[test]
fn values_are_named_once_and_can_be_set() {
    let all = [
        Element::Gear(Gear::default()),
        Element::RingGear(RingGear::default()),
        Element::Rack(Rack::default()),
        Element::Bevel(Bevel::default()),
        Element::Worm(Worm::default()),
        Element::WormWheel(WormWheel::default()),
        Element::Key(Key::for_shaft(20.0, 25.0).unwrap()),
        Element::Pin(Pin {
            size: "5".into(),
            length: 20.0,
        }),
        Element::Seal(Seal::for_shaft(25.0)),
        Element::Seat(Seat::Keyway {
            shaft: 25.0,
            width: 8.0,
            depth: 4.0,
            length: 36.0,
        }),
        Element::Seat(Seat::Groove {
            diameter: 25.0,
            floor: 23.9,
            width: 1.3,
        }),
        Element::Bearing(bearing(BearingKind::Tapered, "30208")),
        Element::Circlip(Circlip {
            size: "25".into(),
            inside: false,
        }),
    ];
    for mut e in all {
        let names: Vec<&str> = e.values().iter().map(|v| v.0).collect();
        for n in &names {
            assert_eq!(names.iter().filter(|m| *m == n).count(), 1, "{n}");
            assert!(e.value_mut(n).is_some());
        }
        assert!(closed(&made(&e).mesh), "{}", e.name());
        // it comes back out of a file as it was
        let s = serde_json::to_string(&e).unwrap();
        assert_eq!(serde_json::from_str::<Element>(&s).unwrap(), e, "{s}");
    }
}

#[test]
fn a_pair_turns_together_on_its_axes() {
    use super::insert::{pair, On};
    use crate::model::{refresh_cache, solve_mates, BuiltCache};
    use nurbix_brep::{Frame, Xform};
    use nurbix_nurbs::Vec3;
    let base = Xform::from_frames(
        &Frame::world(),
        &Frame::new(
            Vec3::new(30.0, -20.0, 10.0),
            Vec3::new(1.0, 2.0, 2.0),
            Vec3::new(1.0, 0.0, 0.0),
        ),
    );
    for p in [
        Pair {
            teeth: [17.0, 31.0],
            helix: 20.0,
            ..Default::default()
        },
        Pair {
            kind: PairKind::Ring,
            teeth: [19.0, 50.0],
            ..Default::default()
        },
        Pair {
            kind: PairKind::Rack,
            teeth: [15.0, 40.0],
            helix: 10.0,
            ..Default::default()
        },
        Pair {
            kind: PairKind::Bevel,
            teeth: [16.0, 29.0],
            width: 10.0,
            ..Default::default()
        },
        Pair {
            kind: PairKind::Worm,
            teeth: [2.0, 33.0],
            width: 15.0,
            ..Default::default()
        },
        Pair {
            kind: PairKind::Worm,
            teeth: [1.0, 30.0],
            left: true,
            width: 15.0,
            ..Default::default()
        },
    ] {
        let laid = p.laid().unwrap();
        let mut all = pair(&p, &laid, &base, On::Axes, [5, 6, 7]);
        assert_eq!(all.len(), 3);
        let mut cache = BuiltCache::default();
        for (n, by) in [0.0, 13.0, 77.0, 160.0].into_iter().enumerate() {
            let lead = all.iter().position(|b| b.id == 5).unwrap();
            all[lead].mates[0].gap += by;
            solve_mates(&mut all);
            for (k, b) in all.iter_mut().enumerate() {
                b.rev = (100 * (n + 1) + k) as u64;
            }
            refresh_cache(&all, &mut cache);
            let m: Vec<TriMesh> = all[1..]
                .iter()
                .map(|b| {
                    let mut m = (*cache.get(b.id).unwrap().mesh).clone();
                    let wx = b.world_xform();
                    m.vertices.iter_mut().for_each(|v| *v = wx.point(*v));
                    m
                })
                .collect();
            let v = shared(&m[0], &m[1]);
            assert!(v < 0.05, "{p:?} after {by}: {v}");
        }
    }
}

#[test]
fn things_sit_on_the_face_they_are_put_on() {
    use super::insert::{key_on, put, Round};
    use nurbix_brep::{boolean, primitives::cylinder_part, Xform};
    use nurbix_nurbs::Vec3;
    let z = Vec3::new(0.0, 0.0, 1.0);
    let shaft = cylinder_part(12.5, 80.0);
    let on = Round {
        from: Vec3::ZERO,
        dir: z,
        long: 80.0,
        d: 25.0,
        hole: false,
    };
    let vol = |p: &Part| {
        crate::model::build(&Geometry::Brep(std::sync::Arc::new(p.clone())))
            .measures()
            .volume
    };
    let meet = |a: &Part, b: &Part| boolean(a, b, BoolOp::Intersect).map_or(0.0, |p| vol(&p));
    let stand = |(e, x): &(Element, Xform)| e.part().unwrap().transformed(x);
    // a key, its way cut: the shaft loses the keyway, the key fills it to its depth
    let key = Element::Key(Key::for_shaft(25.0, 36.0).unwrap());
    let got = put(&key, &on, 5.0, 30.0, true).unwrap();
    let (key, cut) = (
        stand(got.part.as_ref().unwrap()),
        stand(got.cut.as_ref().unwrap()),
    );
    let with = boolean(&shaft, &cut, BoolOp::Subtract).unwrap();
    let gone = vol(&shaft) - vol(&with);
    let floor = (36.0 - 8.0) * 8.0 + 0.25 * PI * 64.0;
    assert!(gone > 3.0 * floor && gone < 4.0 * floor, "{gone} {floor}");
    assert!(
        (meet(&shaft, &key) - gone).abs() < 1.0,
        "{} {gone}",
        meet(&shaft, &key)
    );
    assert!(meet(&with, &key) < 1e-3);
    let (lo, hi) = key.bounds().unwrap();
    assert!(
        (lo.z - 5.0).abs() < 1e-6 && (hi.z - 41.0).abs() < 1e-6,
        "{lo:?} {hi:?}"
    );
    // a retaining ring in its groove
    let ring = Element::Circlip(Circlip {
        size: "25".into(),
        inside: false,
    });
    let got = put(&ring, &on, 60.0, 0.0, true).unwrap();
    let with = boolean(&shaft, &stand(got.cut.as_ref().unwrap()), BoolOp::Subtract).unwrap();
    let want = 0.25 * PI * (25.0f64.powi(2) - 23.9f64.powi(2)) * 1.3;
    assert!(
        (vol(&shaft) - vol(&with) - want).abs() < 0.02 * want,
        "{} {want}",
        vol(&shaft) - vol(&with)
    );
    assert!(meet(&with, &stand(got.part.as_ref().unwrap())) < 1e-3);
    // a bearing of the shaft's size, and none of another
    let b = |s: &str| Element::Bearing(bearing(BearingKind::DeepGroove, s));
    assert!(put(&b("6205"), &on, 10.0, 0.0, true).unwrap().cut.is_none());
    assert!(put(&b("6206"), &on, 10.0, 0.0, true)
        .unwrap_err()
        .contains("30 mm"));
    // in a hub: only its keyway
    let hub = boolean(
        &cylinder_part(25.0, 30.0),
        &cylinder_part(12.5, 30.0),
        BoolOp::Subtract,
    )
    .unwrap();
    let bore = Round {
        long: 30.0,
        hole: true,
        ..on
    };
    let got = put(&key_on(&bore).unwrap(), &bore, 0.0, 0.0, true).unwrap();
    assert!(got.part.is_none());
    let with = boolean(&hub, &stand(got.cut.as_ref().unwrap()), BoolOp::Subtract).unwrap();
    let gone = (vol(&hub) - vol(&with)) / 30.0;
    assert!(gone > 8.0 * 3.3 && gone < 8.0 * 4.1, "{gone}");
}
