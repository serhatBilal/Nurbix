use super::*;
use crate::model::{refresh_cache, Geometry, Operand, PlaneRef};
use nurbix_brep::xform::Xform;
use std::sync::Arc;

fn close(got: f64, want: f64, by: f64) {
    assert!((got - want).abs() <= by * want.abs(), "{got} for {want}");
}

fn world(geom: Vec<(Geometry, [f64; 3])>) -> (Vec<Body>, BuiltCache) {
    let own = geom.into_iter().zip(1..);
    let bodies: Vec<Body> = own
        .map(|((g, at), id)| crate::assembly::tests::body(id, g, at))
        .collect();
    let mut cache = BuiltCache::default();
    refresh_cache(&bodies, &mut cache);
    (bodies, cache)
}

fn block(sx: f64, sy: f64, sz: f64) -> Geometry {
    Geometry::Box { sx, sy, sz }
}

/// The face of a body whose every corner is where `f` says.
fn face(cache: &BuiltCache, body: u64, f: impl Fn(Vec3) -> bool) -> On {
    let part = cache.get(body).unwrap().part.clone().unwrap();
    let all = |k: &usize| part.faces[*k].loops[0].polyline(0.1).iter().all(|p| f(*p));
    let k = (0..part.faces.len()).find(all).expect("such a face");
    On::Face(FacePick::of(body, &part, k).unwrap())
}

fn study(body: u64, acts: &[(On, What)]) -> Study {
    let mut s = Study::new("t".into(), body);
    s.acts = acts
        .iter()
        .map(|(on, what)| Act {
            on: *on,
            what: *what,
        })
        .collect();
    s
}

fn figure(o: &Outcome, name: &str) -> f64 {
    let f = o
        .figures
        .iter()
        .find(|f| f.name == name)
        .unwrap_or_else(|| panic!("no {name}: {:?}", o.figures));
    f.value.split([' ', '%']).next().unwrap().parse().unwrap()
}

fn run(s: &Study, (bodies, cache): &(Vec<Body>, BuiltCache)) -> Outcome {
    work(s, bodies, cache, &|_| true).unwrap()
}

#[test]
fn a_bar_is_the_same_as_a_solid_and_as_a_wall() {
    let w = world(vec![(block(100.0, 20.0, 4.0), [0.0; 3])]);
    let (root, tip) = (
        face(&w.1, 1, |p| p.x < 1e-9),
        face(&w.1, 1, |p| p.x > 100.0 - 1e-9),
    );
    let mut s = study(
        1,
        &[(root, What::Fixed), (tip, What::Force([0.0, 0.0, -20.0]))],
    );
    let i = 20.0 * 64.0 / 12.0;
    let sag = 20.0 * 1e6 / (3.0 * 210e3 * i);
    let mut sags = Vec::new();
    for (model, size) in [(As::Solid, 3.0), (As::Thin, 0.0)] {
        (s.model, s.size) = (model, size);
        let o = run(&s, &w);
        // (a wide bar held all along its root sags a little less)
        close(figure(&o, "largest displacement"), sag, 0.04);
        sags.push(figure(&o, "largest displacement"));
        let (k, f) = o.reactions[0];
        assert!(
            k == 0 && (f - Vec3::new(0.0, 0.0, 20.0)).length() < 0.01,
            "{model:?} {f:?}"
        );
        // half way along the top it is pulled as a beam is: 6 F l / b h²
        let skin = &o.skins[0];
        let near = |p: &Vec3| (*p - Vec3::new(50.0, 10.0, 4.0)).length();
        let n = (0..skin.at.len())
            .min_by(|a, b| near(&skin.at[*a]).total_cmp(&near(&skin.at[*b])))
            .unwrap();
        let pull = &skin.fields.iter().find(|f| f.0 == Measure::Pull).unwrap().1;
        close(
            pull[n],
            6.0 * 20.0 * (100.0 - skin.at[n].x) / (20.0 * 16.0),
            0.06,
        );
    }
    close(sags[0], sags[1], 0.01);
    // and swings and buckles as one
    s.kind = Kind::Modes;
    let f1 = 1.8751f64.powi(2) / (2.0 * std::f64::consts::PI * 1e4)
        * (210e3 * i / (7.85e-9 * 80.0)).sqrt();
    let mut found = Vec::new();
    for (model, size) in [(As::Solid, 3.0), (As::Thin, 0.0)] {
        (s.model, s.size) = (model, size);
        let o = run(&s, &w);
        close(o.modes[0].0, f1, 0.03);
        assert_eq!(o.skins[0].moves.len(), 6);
        found.push(o.modes[0].0);
    }
    s.kind = Kind::Buckling;
    s.acts[1].what = What::Force([-100.0, 0.0, 0.0]);
    let euler = std::f64::consts::PI.powi(2) * 210e3 * i / 4e4 / 100.0;
    for (model, size) in [(As::Solid, 3.0), (As::Thin, 0.0)] {
        (s.model, s.size) = (model, size);
        close(run(&s, &w).modes[0].0, euler, 0.03);
    }
}

#[test]
fn a_shaft_twists_turns_and_bears() {
    let w = world(vec![(Geometry::Cylinder { r: 10.0, h: 100.0 }, [0.0; 3])]);
    let (low, high) = (
        face(&w.1, 1, |p| p.z < 1e-9),
        face(&w.1, 1, |p| p.z > 100.0 - 1e-9),
    );
    let polar = std::f64::consts::PI * 1e4 / 2.0;
    let mut s = study(1, &[(low, What::Fixed), (high, What::Torque(100.0))]);
    s.size = 3.0;
    let o = run(&s, &w);
    // the rim's way round: T L r / G J
    close(
        figure(&o, "largest displacement"),
        1e5 * 100.0 * 10.0 / (210e3 / 2.6 * polar),
        0.02,
    );
    // on its ends' rims turned freely, spun fast: ρ ω² r² (3 + ν) / 8 and more in a long one
    let part = w.1.get(1).unwrap().part.clone().unwrap();
    let k = part
        .faces
        .iter()
        .position(|f| !matches!(f.surface, Surface::Plane(_)))
        .unwrap();
    let round = On::Face(FacePick::of(1, &part, k).unwrap());
    s.acts = vec![
        Act {
            on: low,
            what: What::Fixed,
        },
        Act {
            on: round,
            what: What::Bearing([500.0, 0.0, -80.0]),
        },
    ];
    let o = run(&s, &w);
    assert!(
        (o.reactions[0].1 + Vec3::new(500.0, 0.0, -80.0)).length() < 0.1,
        "{:?}",
        o.reactions
    );
    s.acts.truncate(1);
    s.spin = Some(Spin {
        at: [0.0; 3],
        dir: [0.0, 0.0, 1.0],
        speed: 30_000.0,
    });
    let turns = 1000.0 * std::f64::consts::PI;
    let hoop = 7.85e-9 * turns * turns * 100.0 / 8.0 * (3.0 - 2.0 * 0.3) / 0.7;
    let o = run(&s, &w);
    // (in the middle of its length, on its axis, a long shaft's hoop stress; here on its skin)
    let rim = 7.85e-9 * turns * turns * 100.0 / 4.0 * (1.0 - 2.0 * 0.3) / 0.7;
    let skin = &o.skins[0];
    let pull = &skin.fields.iter().find(|f| f.0 == Measure::Pull).unwrap().1;
    let mid: Vec<f64> = (0..skin.at.len())
        .filter(|n| (skin.at[*n].z - 50.0).abs() < 3.0)
        .map(|n| pull[n])
        .collect();
    let mean = mid.iter().sum::<f64>() / mid.len() as f64;
    assert!(rim < hoop);
    close(mean, rim, 0.05);
}

#[test]
fn a_warm_bar_between_walls_is_pressed_and_heat_warms_it() {
    let w = world(vec![(block(100.0, 20.0, 10.0), [0.0; 3])]);
    let (a, b) = (
        face(&w.1, 1, |p| p.x < 1e-9),
        face(&w.1, 1, |p| p.x > 100.0 - 1e-9),
    );
    let (side, under) = (face(&w.1, 1, |p| p.y < 1e-9), face(&w.1, 1, |p| p.z < 1e-9));
    let slide = What::Slides { end: false };
    let mut s = study(1, &[(a, slide), (b, slide), (side, slide), (under, slide)]);
    s.size = 5.0;
    s.warm = Some(Warm::Even(50.0));
    let o = run(&s, &w);
    close(
        figure(&o, "largest von Mises stress"),
        210e3 * 12e-6 * 50.0,
        1e-3,
    );
    // warmed by what flows through it instead: 100 to 60 °C along it
    s.acts.push(Act {
        on: a,
        what: What::Temperature(100.0),
    });
    s.acts.push(Act {
        on: b,
        what: What::Convection(500.0, 20.0),
    });
    s.warm = Some(Warm::Flow(80.0));
    let o = run(&s, &w);
    let [lo, hi] = o.range(Measure::Warmth).unwrap();
    close(lo.0, 60.0, 2e-3);
    close(hi.0, 100.0, 1e-6);
    close(o.heat[0].1, 4.0, 5e-3);
    // (as warm as it is free of stress on the whole: next to nothing)
    assert!(
        o.reactions[0].1.x.abs() < 0.01 * 210e3 * 12e-6 * 20.0 * 200.0,
        "{:?}",
        o.reactions
    );
    s.kind = Kind::Heat;
    assert_eq!(run(&s, &w).skins[0].fields.len(), 1);
}

#[test]
fn beyond_its_strength_it_stays_bent_and_a_swinging_load_ends_it() {
    let w = world(vec![(block(100.0, 20.0, 10.0), [0.0; 3])]);
    let (root, tip) = (
        face(&w.1, 1, |p| p.x < 1e-9),
        face(&w.1, 1, |p| p.x > 100.0 - 1e-9),
    );
    // yield begins at the root at 235 · b h² / 6 / L = 783 N and is through at 1.5 times that
    let mut s = study(
        1,
        &[
            (root, What::Slides { end: false }),
            (tip, What::Force([0.0, 0.0, -1000.0])),
        ],
    );
    s.acts.insert(
        1,
        Act {
            on: root,
            what: What::Held([false, true, true]),
        },
    );
    s.size = 5.0;
    s.yields = true;
    s.stuff.poisson = 0.0;
    let o = run(&s, &w);
    assert!(
        (60.0..86.0).contains(&figure(&o, "yields from")),
        "{:?}",
        o.figures
    );
    assert!(figure(&o, "stays bent by") > 0.01 && o.skins[0].moves.len() == 2);
    assert!(o.borne(&s));
    s.acts[2].what = What::Force([0.0, 0.0, -1500.0]);
    s.stuff.hardens = 0.0;
    let o = run(&s, &w);
    // (its root cannot grow narrow: up to 2/√3 more)
    let least = 1175.0 / 1500.0 * 100.0;
    assert!(
        (least..1.16 * least).contains(&figure(&o, "gives way at")),
        "{:?}",
        o.figures
    );
    assert!(
        !o.borne(&s) && figure(&o, "largest displacement") < 100.0,
        "{:?}",
        o.figures
    );
    // pulled to 300 MPa and let go again and again: 150 about 150 of S235
    let tip_pull = What::Force([200.0 * 200.0, 0.0, 0.0]);
    let mut s = study(1, &[(root, What::Slides { end: false }), (tip, tip_pull)]);
    for (on, along) in [
        (face(&w.1, 1, |p| p.y < 1e-9), 1),
        (face(&w.1, 1, |p| p.z < 1e-9), 2),
    ] {
        let _ = along;
        s.acts.push(Act {
            on,
            what: What::Slides { end: false },
        });
    }
    s.size = 5.0;
    s.life = Some(Wear::default());
    let o = run(&s, &w);
    let left = 4.51 * 360f64.powf(-0.265);
    let even = 100.0 / (1.0 - 100.0 / 360.0);
    // (324 MPa at 10³, 180 · left at 10⁶)
    let end = 180.0 * left;
    let want = 1e3 * (even / 324.0f64).powf(3.0 / (end / 324.0).log10());
    let got = o.range(Measure::Life).unwrap()[0].0;
    if even > end {
        close(got, want, 0.02);
    } else {
        assert_eq!(
            o.figures.iter().find(|f| f.name == "life").unwrap().value,
            "for ever"
        );
    }
    close(
        figure(&o, "load it bears that often"),
        1.0 / (100.0 / end + 100.0 / 360.0),
        5e-3,
    );
}

/// A box 60 × 40 × 20 hollowed to walls of 1.5, open on top.
fn tray() -> Geometry {
    let base = Arc::new(Operand {
        geom: block(60.0, 40.0, 20.0),
        xf: Xform::IDENTITY,
    });
    let open = vec![PlaneRef {
        normal: [0.0, 0.0, 1.0],
        offset: 20.0,
        name: None,
    }];
    Geometry::Shell {
        base,
        thickness: 1.5,
        open,
    }
}

#[test]
fn a_hollowed_box_has_its_walls_middle_found() {
    let w = world(vec![
        (tray(), [0.0; 3]),
        (block(30.0, 30.0, 30.0), [0.0, 0.0, 50.0]),
    ]);
    let part = w.1.get(1).unwrap().part.clone().unwrap();
    let m = thin::middle(&part, 4.0, 0.0).unwrap();
    close(m.wall, 1.5, 1e-9);
    let area: f64 = (m.mesh.tris.iter())
        .map(|t| t.map(|n| m.mesh.nodes[n as usize]))
        .map(|[a, b, c]| 0.5 * (b - a).cross(c - a).length())
        .sum();
    // the floor and four walls between the middles of the walls
    let (x, y, z) = (58.5, 38.5, 19.25);
    close(area, x * y + 2.0 * z * (x + y), 1e-6);
    let solid = w.1.get(2).unwrap().part.clone().unwrap();
    assert!(thin::middle(&solid, 4.0, 0.0)
        .err()
        .unwrap()
        .contains("one thickness"));
    // pressed from inside it gives as much as the solid does
    let wall = |k: usize, at: f64| face(&w.1, 1, move |p| ([p.x, p.y, p.z][k] - at).abs() < 1e-9);
    let mut s = study(
        1,
        &[
            (wall(2, 0.0), What::Fixed),
            (wall(0, 1.5), What::Pressure(0.2)),
            (wall(1, 1.5), What::Pressure(0.2)),
        ],
    );
    s.model = As::Thin;
    s.size = 2.0;
    let o = run(&s, &w);
    // (nothing presses on the floor)
    let held = o.reactions[0].1;
    assert!(held.z.abs() < 1e-6 * held.length(), "{held:?}");
    let thin = figure(&o, "largest displacement");
    (s.model, s.size) = (As::Solid, 1.5);
    let solid = figure(&run(&s, &w), "largest displacement");
    eprintln!("tray: {thin} as a shell, {solid} as a solid");
    close(thin, solid, 0.06);
}

#[test]
fn a_weldment_is_a_frame() {
    let mut d = crate::sketch::SketchData::new(crate::sketch::SketchPlane::Xz);
    for [a, b] in [
        [[0.0, 0.0], [0.0, 1000.0]],
        [[0.0, 1000.0], [1000.0, 1000.0]],
        [[1000.0, 1000.0], [1000.0, 0.0]],
    ] {
        let (p, q) = (d.sk.add_point(a[0], a[1]), d.sk.add_point(b[0], b[1]));
        d.sk.add_line(p, q);
    }
    let op = crate::sketch::SketchOp::Weldment { section: 0 };
    let w = world(vec![(
        Geometry::Sketch {
            data: Arc::new(d),
            op,
        },
        [0.0; 3],
    )]);
    let m = beams::members(&w.0[0]).unwrap();
    assert_eq!((m.joints.len(), m.beams.len()), (4, 3));
    let i = (40f64.powi(4) - 34f64.powi(4)) / 12.0;
    close(m.sections[0].bend[0], i, 1e-12);
    // (held at the posts' feet, by their end faces)
    let foot = |x: f64| face(&w.1, 1, move |p| p.z.abs() < 1e-9 && (p.x - x).abs() < 21.0);
    let top = On::Joint([0.0, 0.0, 1000.0]);
    let mut s = study(
        1,
        &[
            (foot(0.0), What::Fixed),
            (foot(1000.0), What::Fixed),
            (top, What::Force([1000.0, 0.0, 0.0])),
        ],
    );
    s.model = As::Beams;
    let o = run(&s, &w);
    // the largest moment at a foot: P h / 2 · (3 k + 1) / (6 k + 1), k = 1
    close(
        figure(&o, "largest bending moment"),
        500.0 * 4.0 / 7.0,
        0.01,
    );
    close(
        figure(&o, "largest von Mises stress"),
        500e3 * 4.0 / 7.0 * 20.0 / i,
        0.05,
    );
    let sum = o.reactions.iter().fold(Vec3::ZERO, |a, r| a + r.1);
    assert!((sum + Vec3::new(1000.0, 0.0, 0.0)).length() < 1e-2);
    s.kind = Kind::Modes;
    assert_eq!(run(&s, &w).modes.len(), 6);
    // the same frame as a solid goes about as far
    let far = figure(&o, "largest displacement");
    let mut s = study(1, &[(foot(0.0), What::Fixed), (foot(1000.0), What::Fixed)]);
    let rail = face(&w.1, 1, |p| (p.x + 20.0).abs() < 1e-6);
    s.acts.push(Act {
        on: rail,
        what: What::Force([1.0, 0.0, 0.0]),
    });
    s.model = As::Beams;
    let spread = figure(&run(&s, &w), "largest displacement");
    assert!(spread > 0.0 && spread < far / 1000.0);
}

#[test]
fn what_cannot_be_is_said() {
    let w = world(vec![(block(10.0, 10.0, 10.0), [0.0; 3])]);
    let top = face(&w.1, 1, |p| p.z > 10.0 - 1e-9);
    let no = |s: &Study| work(s, &w.0, &w.1, &|_| true).unwrap_err();
    assert!(no(&study(1, &[])).contains("nothing holds"));
    assert!(no(&study(1, &[(top, What::Fixed)])).contains("nothing acts"));
    let mut s = study(
        1,
        &[
            (top, What::Slides { end: false }),
            (top, What::Force([1.0, 0.0, 0.0])),
        ],
    );
    s.size = 3.0;
    assert!(no(&s).contains("as a whole"), "{}", no(&s));
    s.model = As::Beams;
    assert!(no(&s).contains("frame of members"));
    s = study(
        7,
        &[(top, What::Fixed), (top, What::Force([1.0, 0.0, 0.0]))],
    );
    assert!(no(&s).contains("gone"));
}

#[test]
fn a_study_is_kept_as_text() {
    let w = world(vec![(block(10.0, 10.0, 10.0), [0.0; 3])]);
    let top = face(&w.1, 1, |p| p.z > 10.0 - 1e-9);
    let mut s = study(
        1,
        &[
            (top, What::Slides { end: true }),
            (On::Joint([1.0, 2.0, 3.0]), What::Convection(5.0, 20.0)),
        ],
    );
    s.life = Some(Wear::default());
    s.warm = Some(Warm::Flow(20.0));
    let text = serde_json::to_string(&s).unwrap();
    assert_eq!(serde_json::from_str::<Study>(&text).unwrap(), s, "{text}");
    // the least there can be
    let s: Study = serde_json::from_str(r#"{"body": 3}"#).unwrap();
    assert_eq!((s.body, s.count, s.stuff), (3, 6, Stuff::at(0)));
}

/// A member of the section `size` along `path`, as a body.
fn framed(path: nurbix_brep::Edge, size: &str, anchor: [f64; 2]) -> Geometry {
    use crate::derived::Make;
    use crate::frames::{Along, FrameGroup, Frames, Which};
    use nurbix_brep::structure::Group;
    let shape = nurbix_brep::profiles::find(size).unwrap().shape.clone();
    let group = FrameGroup {
        size: size.into(),
        is: Group {
            anchor,
            ..Group::of(shape)
        },
        lines: vec![Along::All(0)],
        which: Which::All,
    };
    let lines = Geometry::Brep(Arc::new(nurbix_brep::wire::wire_part(vec![path], "line")));
    let from = vec![crate::derived::Source::new(
        &crate::holding::body(9, lines),
        nurbix_brep::Xform::IDENTITY,
    )];
    Geometry::Linked {
        from,
        make: Make::Frame(Box::new(Frames::new(vec![group]))),
    }
}

fn straight(a: Vec3, b: Vec3) -> nurbix_brep::Edge {
    let line = nurbix_brep::Curve::Line { o: a, dir: b - a };
    nurbix_brep::Edge::new(line, a, b, true)
}

/// The torsion constants the tables give (cm⁴).
#[test]
fn sections_of_the_catalogue_twist_as_the_tables_say() {
    let (a, b) = (Vec3::ZERO, Vec3::new(1000.0, 0.0, 0.0));
    for (size, twist, tol) in [
        ("IPE 100", 1.20, 0.05),
        ("IPE 300", 20.1, 0.03),
        ("HEA 100", 5.24, 0.03),
        ("HEB 200", 59.3, 0.03),
        ("UPN 100", 2.81, 0.08),
        ("SHS 50x50x3", 32.1, 0.05),
        ("CHS 60.3x3.2", 2.0 * 23.5, 0.01),
    ] {
        let w = world(vec![(framed(straight(a, b), size, [0.0; 2]), [0.0; 3])]);
        let m = beams::members(&w.0[0]).unwrap();
        close(m.sections[0].twist[0] / 1e4, twist, tol);
    }
}

/// A bent cantilever gives by pi F R^3 / 4 E I where it is pushed towards its foot's plane;
/// one held at its edge bends under a pull.
#[test]
fn frames_of_members_are_worked_out_as_beams() {
    let r = 1000.0;
    let (foot, tip) = (Vec3::ZERO, Vec3::new(r, 0.0, r));
    let frame = nurbix_brep::Frame::new(
        Vec3::new(r, 0.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
        Vec3::new(-1.0, 0.0, 0.0),
    );
    let arc = nurbix_brep::Curve::Circle { frame, radius: r };
    let arc = nurbix_brep::Edge::new(arc, foot, tip, true);
    let w = world(vec![(framed(arc, "CHS 48.3x3.2", [0.0; 2]), [0.0; 3])]);
    let m = beams::members(&w.0[0]).unwrap();
    assert_eq!(m.meets, 2);
    assert!(m.joints.len() > 8);
    let fixed = On::Joint([0.0; 3]);
    let pushed = On::Joint([r, 0.0, r]);
    let mut s = study(
        1,
        &[
            (fixed, What::Fixed),
            (pushed, What::Force([0.0, 0.0, -100.0])),
        ],
    );
    s.model = As::Beams;
    let o = run(&s, &w);
    let down = o.skins[0].moves[0].iter().map(|v| -v.z);
    let i = m.sections[0].bend[0];
    close(
        down.fold(0.0, f64::max),
        std::f64::consts::PI * 100.0 * r.powi(3) / (4.0 * s.stuff.young * i),
        0.02,
    );
    // a pull through the top of its section: the bending goes with half its height
    let line = straight(Vec3::ZERO, Vec3::new(2000.0, 0.0, 0.0));
    let w = world(vec![(framed(line, "SHS 50x50x3", [0.0, 1.0]), [0.0; 3])]);
    let pulled = On::Joint([2000.0, 0.0, 0.0]);
    let mut s = study(
        1,
        &[
            (fixed, What::Fixed),
            (pulled, What::Force([1000.0, 0.0, 0.0])),
        ],
    );
    s.model = As::Beams;
    close(figure(&run(&s, &w), "largest bending moment"), 25.0, 0.01);
}

#[test]
fn a_tongue_shaken_answers_as_its_first_mode_does() {
    use super::shaken::Pulse;
    let w = world(vec![(block(100.0, 20.0, 4.0), [0.0; 3])]);
    let (root, tip) = (
        face(&w.1, 1, |p| p.x < 1e-9),
        face(&w.1, 1, |p| p.x > 100.0 - 1e-9),
    );
    let push = What::Force([0.0, 0.0, -20.0]);
    let mut s = study(1, &[(root, What::Fixed), (tip, push)]);
    s.size = 3.0;
    let i = 20.0 * 64.0 / 12.0;
    let (own, g) = (7.85e-9 * 80.0, 9806.65f64);
    let w1 = 1.8751f64.powi(2) / 1e4 * f64::sqrt(210e3 * i / own);
    let f1 = w1 / std::f64::consts::TAU;
    // the foot shaken by 1 g: at its own frequency the tip goes 1.566 / 2ζ times g / ω²
    s.kind = Kind::Harmonic;
    s.shaking.base = Some([0.0, 0.0, 1.0]);
    s.shaking.damping = 1.0;
    let o = run(&s, &w);
    close(figure(&o, "worst frequency"), f1, 0.03);
    let swing = 1.566 * g / (w1 * w1);
    close(figure(&o, "largest displacement"), swing * 50.0, 0.05);
    let still = own * g * 1e8 / (8.0 * 210e3 * i);
    close(
        figure(&o, "beside a still load"),
        swing * 50.0 / still,
        0.05,
    );
    assert_eq!((o.skins[0].moves.len(), o.skins[0].fields.len()), (2, 3));
    close(o.peaks(3)[0][0], f1, 0.03);
    // (shown from where it is farthest)
    close(o.farthest(0), swing * 50.0, 0.05);
    // the same by its levels: Miles' rule, and three times that
    s.kind = Kind::Random;
    s.shaking.levels = vec![[20.0, 0.01], [2000.0, 0.01]];
    close(s.shaking.whole(), (0.01f64 * 1980.0).sqrt(), 1e-9);
    let rms = (0.5 * std::f64::consts::PI * f1 * 50.0 * 0.01).sqrt();
    close(
        figure(&run(&s, &w), "largest displacement"),
        3.0 * swing * rms,
        0.05,
    );
    // a load there at once goes nearly twice as far as one put on slowly
    s.kind = Kind::Transient;
    s.shaking.base = None;
    let sag = 20.0 * 1e6 / (3.0 * 210e3 * i);
    let o = run(&s, &w);
    let far = figure(&o, "largest displacement") / sag;
    assert!(far > 1.85 && far < 2.0, "{far}");
    assert_eq!(o.times.len(), o.skins[0].moves.len());
    close(o.farthest(o.worst), far * sag, 0.02);
    close(figure(&o, "most at"), 500.0 / f1, 0.05);
    // one put on over ten swings does not
    s.shaking.pulse = Pulse::Table(vec![[0.0, 0.0], [1e4 / f1, 1.0]]);
    let far = figure(&run(&s, &w), "largest displacement") / sag;
    assert!(far > 0.97 && far < 1.06, "{far}");
    // (pulses of half a swing: π/2 and 2 times by the textbook, less for the damping, of the
    // 97% of the sag that is the first mode's)
    for (pulse, name, by) in [
        (Pulse::HalfSine, "half-sine", 1.50),
        (Pulse::Square, "square", 1.93),
    ] {
        assert_eq!(serde_json::to_value(&pulse).unwrap(), name);
        (s.shaking.pulse, s.shaking.lasts) = (pulse, 500.0 / f1);
        close(figure(&run(&s, &w), "largest displacement") / sag, by, 0.04);
    }
    let refused = |s: &Study| work(s, &w.0, &w.1, &|_| true).unwrap_err();
    s.acts.truncate(1);
    assert!(refused(&s).contains("nothing acts"));
    s.shaking.base = Some([0.0; 3]);
    assert!(refused(&s).contains("which way"));
    s.shaking.base = Some([1.0, 0.0, 0.0]);
    s.model = As::Thin;
    assert!(refused(&s).contains("solids only"));
}

/// Two plates on each other with a round hole through both, the lower one fixed at its sides:
/// 60 × 40, 10 and 12 thick, the hole of the upper `wide[0]` across, of the lower `wide[1]`.
fn plates(wide: [f64; 2]) -> (Vec<Body>, BuiltCache) {
    use nurbix_brep::primitives::{box_part, cylinder_part};
    let plate = |z: f64, t: f64, d: f64| {
        let at = |x: f64, y: f64, z: f64| Xform::translation(Vec3::new(x, y, z));
        let hole = cylinder_part(0.5 * d, t + 2.0).transformed(&at(30.0, 20.0, z - 1.0));
        let whole = box_part(60.0, 40.0, t).transformed(&at(0.0, 0.0, z));
        let made = nurbix_brep::boolean(&whole, &hole, nurbix_mesh::csg::BoolOp::Subtract);
        Geometry::Brep(Arc::new(made.unwrap()))
    };
    world(vec![
        (plate(12.0, 10.0, wide[0]), [0.0; 3]),
        (plate(0.0, 12.0, wide[1]), [0.0; 3]),
    ])
}

#[test]
fn a_bolt_finds_its_other_end_and_holds_by_friction() {
    use super::bolts::{Class, Screw};
    let screw = Screw::for_hole(11.0);
    assert_eq!((screw.size, screw.class), (10.0, Class::C88));
    // M10: 58 mm², 37 kN at which it yields
    close(screw.area(), 58.0, 0.01);
    close(screw.preload(), 0.7 * 37.1e3, 0.01);
    close(screw.torque(), 52.0, 0.02);
    for (wide, screwed) in [([11.0, 11.0], false), ([11.0, 8.5], true)] {
        let w = plates(wide);
        let hole = face(&w.1, 1, |p| {
            ((p.x - 30.0).hypot(p.y - 20.0) - 5.5).abs() < 0.2
        });
        let pushed = face(&w.1, 1, |p| p.x < 1e-9);
        let held = face(&w.1, 2, |p| p.x > 60.0 - 1e-9);
        let along = What::Force([3000.0, 0.0, 0.0]);
        let mut s = study(
            1,
            &[
                (held, What::Fixed),
                (pushed, along),
                (hole, What::Bolt(screw)),
            ],
        );
        (s.size, s.join, s.friction) = (8.0, Join::Touching, 0.2);
        let o = run(&s, &w);
        let [b] = &o.bolts[..] else {
            panic!("{:?}", o.bolts)
        };
        assert_eq!((b.act, b.screwed), (2, screwed));
        // pushed sideways it stays as tight as it was, and what it presses with holds
        close(b.tight, screw.preload(), 1e-9);
        close(b.loaded, b.tight, 0.01);
        close(b.used, 0.7, 0.02);
        close(figure(&o, "contact force"), b.loaded, 0.01);
        let used = figure(&o, "friction used");
        close(used, 100.0 * 3000.0 / (0.2 * b.loaded), 0.05);
        let (k, f) = o.reactions[0];
        assert!(
            k == 0 && (f - Vec3::new(-3000.0, 0.0, 0.0)).length() < 60.0,
            "{f:?}"
        );
        // more than friction bears: it slides away
        s.acts[1].what = What::Force([6000.0, 0.0, 0.0]);
        let e = work(&s, &w.0, &w.1, &|_| true).unwrap_err();
        assert!(e.contains("friction"), "{e}");
        // taken by itself a body has nothing to be bolted to
        s.join = Join::Alone;
        let e = work(&s, &w.0, &w.1, &|_| true).unwrap_err();
        assert!(e.contains("press on each other"), "{e}");
    }
    // nothing in line with it
    let w = plates([11.0, 30.0]);
    let hole = face(&w.1, 1, |p| {
        ((p.x - 30.0).hypot(p.y - 20.0) - 5.5).abs() < 0.2
    });
    let held = face(&w.1, 2, |p| p.x > 60.0 - 1e-9);
    let mut s = study(1, &[(held, What::Fixed), (hole, What::Bolt(screw))]);
    (s.size, s.join) = (5.0, Join::Touching);
    let e = work(&s, &w.0, &w.1, &|_| true).unwrap_err();
    assert!(e.contains("in line"), "{e}");
}

/// A plate held at one end and loaded across at the other, three fifths of it taken away.
#[test]
fn the_shape_found_bears_what_the_body_did() {
    let w = world(vec![(block(80.0, 40.0, 8.0), [0.0; 3])]);
    let (root, tip) = (
        face(&w.1, 1, |p| p.x < 1e-9),
        face(&w.1, 1, |p| p.x > 80.0 - 1e-9),
    );
    let push = What::Force([0.0, -1000.0, 0.0]);
    let mut s = study(1, &[(root, What::Fixed), (tip, push)]);
    let whole = figure(&run(&s, &w), "largest displacement");
    s.kind = Kind::Shape;
    (s.shape.share, s.shape.cubes, s.shape.through) = (40.0, 6000, Some(2));
    s.shape.mirror[1] = true;
    let o = run(&s, &w);
    let found = &o.found.as_ref().unwrap().mesh;
    assert!(found.is_closed());
    let (lo, hi) = found.bounds().unwrap();
    assert!(lo.length() < 1e-6 && (hi - Vec3::new(80.0, 40.0, 8.0)).length() < 1e-6);
    close(found.signed_volume() / (80.0 * 40.0 * 8.0), 0.4, 0.06);
    close(figure(&o, "stays"), 40.0, 0.06);
    // (a plate thinned evenly to this weight, its ends kept as they are, would give way
    // 2.9 times as far)
    let more = figure(&o, "gives way more");
    assert!(more > 1.1 && more < 2.6, "{more}");
    // and the solid made of it, meshed by itself, says the same
    close(figure(&o, "largest displacement") / whole, more, 0.15);
    let (_, f) = o.reactions[0];
    assert!((f - Vec3::new(0.0, 1000.0, 0.0)).length() < 10.0, "{f:?}");
    assert!(o.borne(&s), "{:?}", o.figures);
    // the same on both sides of its middle
    let m = nurbix_mesh::TriMesh::clone(found);
    let side = |up: bool| -> f64 {
        let all = (0..m.triangles.len()).map(|t| m.triangle_vertices(t));
        all.filter(|t| (t[0].y > 20.0) == up)
            .map(|[a, b, c]| (b - a).cross(c - a).length())
            .sum()
    };
    close(side(true), side(false), 0.08);
    let refused = |s: &Study| work(s, &w.0, &w.1, &|_| true).unwrap_err();
    s.shape.keep = 100.0;
    assert!(refused(&s).contains("has to stay"));
    (s.shape.keep, s.shape.share) = (0.0, 99.0);
    assert!(refused(&s).contains("between 2 and 95"));
    s.acts.truncate(1);
    assert!(refused(&s).contains("nothing acts"));
}

/// The page tells what the study is, and its pictures show the part where it is worst.
#[test]
fn a_report_tells_the_study_and_shows_it() {
    use super::picture::{draw, larger, Shot};
    let w = world(vec![(block(80.0, 20.0, 10.0), [0.0; 3])]);
    let (root, tip) = (
        face(&w.1, 1, |p| p.x < 1e-9),
        face(&w.1, 1, |p| p.x > 80.0 - 1e-9),
    );
    let mut s = study(
        1,
        &[(root, What::Fixed), (tip, What::Force([0.0, 0.0, -200.0]))],
    );
    s.name = "Arm <1>".into();
    let o = run(&s, &w);
    let asked = |s: &Study| {
        report::page(&report::Asked {
            project: "a & b",
            study: s,
            outcome: &o,
            bodies: &w.0,
            cache: &w.1,
        })
    };
    let page = asked(&s);
    for part in [
        "<h1>Arm &lt;1&gt;</h1>",
        "a &amp; b",
        "class=\"good\"",
        "Force 200 N",
        "0; 0; -200",
    ] {
        assert!(page.contains(part), "{part}");
    }
    // where the loads act, the stress, the displacement and the safety factor
    assert_eq!(page.matches("data:image/png;base64,").count(), 4);
    // all that is opened is closed
    for tag in ["table", "figure", "svg", "tr", "td", "p", "h2", "text"] {
        let (a, b) = (format!("<{tag}"), format!("</{tag}>"));
        let opened =
            page.matches(&format!("{a}>")).count() + page.matches(&format!("{a} ")).count();
        assert_eq!(opened, page.matches(&b).count(), "{tag}");
    }
    // a part from the front: as wide as it is long, its near side seen and its far one not
    let d = draw(&Shot {
        outcome: &o,
        measure: Some(Measure::Stress),
        moved: None,
        from: Vec3::new(0.0, -1.0, 0.0),
        size: [400, 300],
    });
    let (a, b) = (
        d.at(Vec3::new(0.0, 0.0, 0.0)),
        d.at(Vec3::new(80.0, 0.0, 10.0)),
    );
    close((b[0] - a[0]) / (a[1] - b[1]), 8.0, 1e-9);
    close(b[0] - a[0], 0.84 * 400.0, 1e-9);
    assert!(d.sees(Vec3::new(40.0, 0.0, 5.0)) && !d.sees(Vec3::new(40.0, 20.0, 5.0)));
    assert!(d.png.starts_with(&[0x89, b'P', b'N', b'G']));
    assert!(larger(&o) >= 1.0);
}
