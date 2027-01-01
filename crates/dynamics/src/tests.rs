use crate::*;
use std::f64::consts::{PI, TAU};

const G: f64 = 9.81;
const X: Vec3 = Vec3::new(1.0, 0.0, 0.0);
const Y: Vec3 = Vec3::new(0.0, 1.0, 0.0);
const Z: Vec3 = Vec3::new(0.0, 0.0, 1.0);

fn at(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3::new(x, y, z)
}

/// A solid with the same inertia `i` about its three axes, or with `(x, y, z)`.
fn solid(mass: f64, i: [f64; 3], centre: Vec3) -> Solid {
    Solid {
        mass,
        inertia: [[i[0], 0.0, 0.0], [0.0, i[1], 0.0], [0.0, 0.0, i[2]]],
        centre,
    }
}

fn mark(on: Option<usize>, p: Vec3, d: Vec3) -> Mark {
    let up = if d.cross(X).length() > 0.1 { X } else { Y };
    Mark {
        on,
        at: p,
        dir: d,
        up,
    }
}

fn hinge(own: usize, to: Option<usize>, p: Vec3, d: Vec3) -> Joint {
    Joint {
        own: mark(Some(own), p, d),
        to: mark(to, p, d),
        ties: vec![Tie::Point, Tie::Parallel],
        rail: None,
    }
}

fn slide(own: usize, to: Option<usize>, p: Vec3, d: Vec3) -> Joint {
    Joint {
        ties: vec![Tie::OnLine, Tie::Parallel, Tie::Turn],
        ..hinge(own, to, p, d)
    }
}

fn go(m: &Mechanism, seconds: f64, frames: usize) -> Run {
    let r = run(m, seconds, frames, &|_| {}).unwrap();
    assert!(r.stopped.is_none(), "{:?}", r.stopped);
    assert!(r.astray < 1e-6, "energy astray by {}", r.astray);
    r
}

fn close(a: f64, b: f64, by: f64) {
    assert!((a - b).abs() <= by, "{a} is not {b} (within {by})");
}

/// A rod of 2 kg and 1 m, hinged about Y at the origin, lying along X.
fn rod() -> Mechanism {
    let i = 2.0 / 12.0;
    Mechanism {
        solids: vec![solid(2.0, [1e-4, i, i], at(0.5, 0.0, 0.0))],
        joints: vec![hinge(0, None, Vec3::ZERO, Y)],
        freedoms: vec![Freedom::new(0, Way::Turn)],
        gravity: at(0.0, 0.0, -G),
        ..Mechanism::default()
    }
}

#[test]
fn a_rod_swings_as_long_as_it_should() {
    // let go level: a quarter of the period is K(sin 45°) √(2L/3g)
    let whole = 4.0 * 1.854_074_677_301_372 * (2.0 / (3.0 * G)).sqrt();
    let r = go(&rod(), whole, 4);
    assert_eq!((r.free, r.twice), (1, 0));
    let m = &r.moments;
    // straight down after a quarter, and level on the other side after a half
    close(m[1].freedoms[0].value.abs(), PI / 2.0, 1e-7);
    close(m[1].freedoms[0].speed.abs(), (3.0 * G).sqrt(), 1e-7);
    close(m[2].freedoms[0].value.abs(), PI, 1e-6);
    close(m[4].freedoms[0].value, 0.0, 1e-6);
    // it weighs two and a half times as much as it goes through
    let (f, moment) = m[1].joints[0];
    close(f.z, 2.5 * 2.0 * G, 1e-5);
    close(f.x, 0.0, 1e-5);
    close(moment.length(), 0.0, 1e-6);
    // and a quarter of its weight is on the hinge as it is let go
    close(m[0].joints[0].0.z, 0.25 * 2.0 * G, 1e-9);
}

#[test]
fn a_motor_turns_a_flywheel() {
    // run up to 100 rad/s in 0.5 s against friction, then held at speed
    let mut m = Mechanism {
        solids: vec![solid(5.0, [0.03, 0.03, 0.06], at(0.0, 0.0, 0.1))],
        joints: vec![
            hinge(0, None, Vec3::ZERO, Z),
            hinge(0, None, at(0.0, 0.0, 0.3), Z),
        ],
        freedoms: vec![Freedom {
            drive: Drive::Speed(Law::Table(vec![[0.0, 0.0], [0.5, 100.0]])),
            grip: 1.5,
            drag: 0.01,
            ..Freedom::new(0, Way::Turn)
        }],
        gravity: at(-G, 0.0, 0.0),
        ..Mechanism::default()
    };
    let r = go(&m, 1.0, 10);
    // (two bearings: the turn is free, five holds are there twice)
    assert_eq!((r.free, r.twice), (1, 5));
    let f = |k: usize| r.moments[k].freedoms[0];
    close(f(3).drive, 0.06 * 200.0 + 1.5 + 0.01 * 60.0, 1e-6);
    close(f(8).drive, 1.5 + 1.0, 1e-6);
    close(f(10).value, 25.0 + 50.0, 1e-6);
    // the weight on its two bearings
    let sum = r.moments[8].joints[0].0 + r.moments[8].joints[1].0;
    close(sum.x, 5.0 * G, 1e-6);
    // a third of it on the far one (or its moment on both: nothing pulls sideways)
    close(sum.y, 0.0, 1e-6);
    // the work: the energy it has, and what friction took
    close(r.work.0 - r.work.1, 0.5 * 0.06 * 1e4, 1e-3);

    // left to itself it stops by friction, and stays there
    m.freedoms[0] = Freedom {
        speed: Some(10.0),
        grip: 0.5,
        ..Freedom::new(0, Way::Turn)
    };
    let r = go(&m, 2.0, 8);
    let last = r.moments.last().unwrap().freedoms[0];
    close(last.value, 0.06 * 100.0 / (2.0 * 0.5), 1e-7);
    close(last.speed, 0.0, 1e-12);
    // (it stood after 1.2 s)
    assert!(r.moments[4].freedoms[0].speed > 1.0);
    close(r.moments[5].freedoms[0].speed, 0.0, 1e-12);
}

/// Two shafts with gears of 20 and 60 teeth, 80 mm apart.
fn reducer(hands: Hands) -> Mechanism {
    let (a, b) = (Vec3::ZERO, at(0.08, 0.0, 0.0));
    let own = |k: usize, p: Vec3| hinge(k, None, p, Z);
    Mechanism {
        solids: vec![
            solid(0.5, [1e-3, 1e-3, 1e-4], a),
            solid(3.0, [5e-3, 5e-3, 8e-3], b),
        ],
        joints: vec![own(0, a), own(1, b)],
        freedoms: vec![
            Freedom {
                drive: Drive::Speed(Law::Constant(150.0)),
                ..Freedom::new(0, Way::Turn)
            },
            Freedom {
                // a load of 30 N·m against the motion
                effort: Some(Arc::new(|_, _, v: f64| -30.0 * v.signum())),
                ..Freedom::new(1, Way::Turn)
            },
        ],
        couples: vec![Couple {
            leader: 0,
            follower: 1,
            ratio: -1.0 / 3.0,
            hands,
        }],
        ..Mechanism::default()
    }
}

#[test]
fn gears_hand_on_torque_and_load_their_bearings() {
    let pressure = 20f64.to_radians();
    let teeth = |helix: f64| Hands::Teeth {
        mid: Vec3::ZERO,
        pressure,
        helix,
    };
    let r = go(&reducer(teeth(0.0)), 0.2, 4);
    assert_eq!(r.free, 1);
    let m = &r.moments[3];
    close(m.freedoms[1].speed, -50.0, 1e-9);
    // 30 N·m out are 10 in, by 500 N at a radius of 20 mm
    close(m.freedoms[0].drive, 10.0, 1e-6);
    close(m.couples[0].abs(), 500.0, 1e-5);
    // the tooth's force leans by the pressure angle, away from the other gear
    let (f, g) = (m.joints[0].0, m.joints[1].0);
    close((f + g).length(), 0.0, 1e-6);
    close(f.length(), 500.0 / pressure.cos(), 1e-5);
    close(f.x, 500.0 * pressure.tan(), 1e-5);
    // helical teeth push along the shafts as well
    let beta = 15f64.to_radians();
    let r = go(&reducer(teeth(beta)), 0.2, 4);
    let f = r.moments[3].joints[0].0;
    close(f.z.abs(), 500.0 * beta.tan(), 1e-5);
    close(f.x, 500.0 * pressure.tan() / beta.cos(), 1e-5);
    // (the right hand's rule: a driver with right-handed teeth is pushed the way it turns
    // about, and its bearing holds it back)
    assert!(f.z < 0.0, "{f:?}");
    // without the teeth's places only the torques are handed on
    let r = go(&reducer(Hands::Plain), 0.2, 4);
    close(r.moments[3].freedoms[0].drive, 10.0, 1e-6);
    close(r.moments[3].joints[0].0.length(), 0.0, 1e-9);
}

#[test]
fn a_ring_gear_turns_with_its_pinion() {
    let teeth = Hands::Teeth {
        mid: Vec3::ZERO,
        pressure: 20f64.to_radians(),
        helix: 0.0,
    };
    let mut m = reducer(teeth);
    m.couples[0].ratio = 1.0 / 3.0;
    let r = go(&m, 0.2, 4);
    let s = &r.moments[3];
    close(s.freedoms[1].speed, 50.0, 1e-9);
    close(s.freedoms[0].drive, 10.0, 1e-6);
    // (the pinion's radius is half the distance here: 40 mm)
    close(s.couples[0].abs(), 250.0, 1e-5);
    // the pinion is pushed inwards, to the ring's middle, and held off it
    close(s.joints[0].0.x, -250.0 * 20f64.to_radians().tan(), 1e-5);
}

#[test]
fn a_belt_pulls_at_its_tight_side() {
    let belt = |tension: f64| Hands::Belt {
        mid: Vec3::ZERO,
        radius: 0.01,
        tension,
    };
    let mut m = reducer(belt(0.0));
    m.couples[0].ratio = 1.0 / 3.0;
    let r = go(&m, 0.2, 4);
    let s = &r.moments[3];
    close(s.freedoms[0].drive, 10.0, 1e-6);
    close(s.freedoms[1].speed, 50.0, 1e-9);
    // 10 N·m at 10 mm: one side pulls with 1000 N, at a slant
    let cos = (1.0f64 - 0.25 * 0.25).sqrt();
    close(s.joints[0].0.x, -1000.0 * cos, 1e-4);
    close(s.joints[0].0.length(), 1000.0, 1e-4);
    // put on with 800 N both sides pull: together twice that, straight across
    m.couples[0].hands = belt(800.0);
    let s = &go(&m, 0.2, 4).moments[3];
    close(s.joints[0].0.x, -1600.0 * cos, 1e-4);
    close(s.freedoms[0].drive, 10.0, 1e-6);
    close(s.joints[0].0.y.abs(), 1000.0 * 0.25, 1e-4);
}

#[test]
fn a_crank_drives_a_piston() {
    // crank 30 mm, rod 100 mm, at 60 rad/s in the plane of X and Y
    let (r, l, w) = (0.03, 0.1, 60.0);
    let m = Mechanism {
        solids: vec![
            solid(0.4, [1e-5, 1e-4, 1e-4], at(0.5 * r, 0.0, 0.0)),
            solid(0.3, [1e-5, 3e-4, 3e-4], at(r + 0.5 * l, 0.0, 0.0)),
            solid(0.5, [1e-4; 3], at(r + l, 0.0, 0.0)),
        ],
        joints: vec![
            hinge(0, None, Vec3::ZERO, Z),
            hinge(1, Some(0), at(r, 0.0, 0.0), Z),
            hinge(2, Some(1), at(r + l, 0.0, 0.0), Z),
            slide(2, None, at(r + l, 0.0, 0.0), X),
        ],
        freedoms: vec![
            Freedom {
                drive: Drive::Speed(Law::Constant(w)),
                ..Freedom::new(0, Way::Turn)
            },
            Freedom::new(3, Way::Slide),
        ],
        ..Mechanism::default()
    };
    let run = go(&m, TAU / w, 24);
    // (a plane loop of hinges about parallel axes holds three things twice)
    assert_eq!((run.free, run.twice), (1, 3));
    for s in &run.moments {
        let a = w * s.time;
        let (sin, cos) = a.sin_cos();
        let root = (l * l - r * r * sin * sin).sqrt();
        close(s.freedoms[1].value, r * cos + root - r - l, 1e-9);
        let v = -r * sin - r * r * sin * cos / root;
        close(s.freedoms[1].speed, w * v, 1e-7);
        let acc = -r * cos
            - r * r * (cos * cos - sin * sin) / root
            - r.powi(4) * (sin * cos).powi(2) / root.powi(3);
        close(s.freedoms[1].gain, w * w * acc, 1e-5);
        // the piston's pin pushes it: mass times what it gains
        close(s.joints[2].0.x, 0.5 * w * w * acc, 1e-5);
    }
    // the motor's work comes back over a turn
    close(run.work.0, 0.0, 1e-6);
}

#[test]
fn friction_holds_until_it_is_overcome() {
    // a block on a slope of 30°
    let slope = PI / 6.0;
    let down = at(slope.cos(), 0.0, -slope.sin());
    let block = |mu: f64| Mechanism {
        solids: vec![solid(2.0, [1e-3; 3], Vec3::ZERO)],
        joints: vec![slide(0, None, Vec3::ZERO, down)],
        freedoms: vec![Freedom {
            rub: Some((mu, 1.0)),
            ..Freedom::new(0, Way::Slide)
        }],
        gravity: at(0.0, 0.0, -G),
        ..Mechanism::default()
    };
    let r = go(&block(0.6), 1.0, 4);
    let s = r.moments[4].freedoms[0];
    close(s.value, 0.0, 1e-12);
    close(s.friction, -2.0 * G * 0.5, 1e-7);
    let r = go(&block(0.3), 1.0, 4);
    let s = r.moments[4].freedoms[0];
    close(s.gain, G * (slope.sin() - 0.3 * slope.cos()), 1e-8);
    close(s.value, 0.5 * s.gain, 1e-8);
    // pushed to and fro it stops at each turn, slips when the push is more than it holds
    let mut m = block(0.3);
    m.gravity = at(0.0, 0.0, -G);
    m.joints[0] = slide(0, None, Vec3::ZERO, X);
    m.freedoms[0].effort = Some(Arc::new(|t: f64, _, _| 7.0 * (3.0 * t).sin()));
    let r = go(&m, 4.0, 400);
    let most = 0.3 * 2.0 * G;
    let slips = (most / 7.0f64).asin() / 3.0;
    let first = r.moments.iter().find(|s| s.freedoms[0].speed.abs() > 1e-9);
    let first = first.unwrap().time;
    assert!(
        first > slips - 1e-9 && first < slips + 0.011,
        "{first} {slips}"
    );
    let rests = r
        .moments
        .iter()
        .filter(|s| s.freedoms[0].speed == 0.0)
        .count();
    assert!(rests > 60, "{rests}");
}

#[test]
fn many_shafts_in_a_row_are_quick() {
    // hinged rods let fall, a chain; and geared shafts with friction in each
    let n = 24;
    let step = 0.05;
    let chain = Mechanism {
        solids: (0..n)
            .map(|k| {
                solid(
                    0.1,
                    [1e-6, 2.1e-5, 2.1e-5],
                    at(step * (k as f64 + 0.5), 0.0, 0.0),
                )
            })
            .collect(),
        joints: (0..n)
            .map(|k| hinge(k, k.checked_sub(1), at(step * k as f64, 0.0, 0.0), Y))
            .collect(),
        gravity: at(0.0, 0.0, -G),
        ..Mechanism::default()
    };
    let t = std::time::Instant::now();
    let r = go(&chain, 1.0, 50);
    println!(
        "chain: {} steps in {:.2} s, astray {:.1e}",
        r.steps,
        t.elapsed().as_secs_f64(),
        r.astray
    );
    let t = std::time::Instant::now();
    let train = Mechanism {
        solids: (0..12)
            .map(|k| solid(1.0, [1e-3; 3], at(0.1 * k as f64, 0.0, 0.0)))
            .collect(),
        joints: (0..12)
            .map(|k| hinge(k, None, at(0.1 * k as f64, 0.0, 0.0), Z))
            .collect(),
        freedoms: (0..12)
            .map(|k| Freedom {
                grip: 0.1,
                rub: Some((0.1, 0.005)),
                effort: (k == 0).then(|| -> Effort { Arc::new(|t, _, _| 20.0 * t) }),
                ..Freedom::new(k, Way::Turn)
            })
            .collect(),
        couples: (1..12)
            .map(|k| Couple {
                leader: k - 1,
                follower: k,
                ratio: -1.0,
                hands: Hands::Teeth {
                    mid: Vec3::ZERO,
                    pressure: 0.35,
                    helix: 0.0,
                },
            })
            .collect(),
        ..Mechanism::default()
    };
    let r = go(&train, 1.0, 100);
    println!(
        "train: {} steps in {:.2} s, astray {:.1e}",
        r.steps,
        t.elapsed().as_secs_f64(),
        r.astray
    );
    assert_eq!(r.free, 1);
    // it stands until the push is more than all of the friction, then goes
    let first = r
        .moments
        .iter()
        .find(|s| s.freedoms[0].speed.abs() > 1e-9)
        .unwrap();
    assert!(first.time > 0.06, "{}", first.time);
    let last = r.moments.last().unwrap();
    close(last.freedoms[11].speed, -last.freedoms[0].speed, 1e-9);
}

#[test]
fn stops_are_hit_and_bounced_off() {
    // a mass falls 0.1 m onto its stop and comes up by the square of what it keeps
    let m = Mechanism {
        solids: vec![solid(1.0, [1e-3; 3], Vec3::ZERO)],
        joints: vec![slide(0, None, Vec3::ZERO, Z)],
        freedoms: vec![Freedom {
            ends: Some([-0.1, 1.0]),
            bounce: 0.5,
            ..Freedom::new(0, Way::Slide)
        }],
        gravity: at(0.0, 0.0, -G),
        ..Mechanism::default()
    };
    let falls = (0.2f64 / G).sqrt();
    // (the top of the first bounce: half as long again as it fell, up)
    let r = go(&m, 1.5 * falls, 3);
    let top = r.moments[3].freedoms[0];
    close(top.value, -0.1 + 0.025, 1e-8);
    close(top.speed, 0.0, 1e-7);
    // in the end it lies there, with its weight on the stop
    let r = go(&m, 1.0, 10);
    let end = r.moments[10].freedoms[0];
    close(end.value, -0.1, 1e-8);
    close(end.speed, 0.0, 1e-12);
    close(end.stop, G, 1e-8);
}

#[test]
fn springs_swing_and_die_down() {
    // 2 kg on 200 N/m with a damper of 4 N·s/m
    let mut m = Mechanism {
        solids: vec![solid(2.0, [1e-3; 3], Vec3::ZERO)],
        joints: vec![slide(0, None, Vec3::ZERO, X)],
        freedoms: vec![Freedom {
            spring: Some((200.0, 0.05)),
            drag: 4.0,
            ..Freedom::new(0, Way::Slide)
        }],
        ..Mechanism::default()
    };
    let t = 1.3f64;
    let w = (100.0f64 - 1.0).sqrt();
    let want = 0.05 * (1.0 - (-t).exp() * ((w * t).cos() + (w * t).sin() / w));
    close(go(&m, t, 5).moments[5].freedoms[0].value, want, 1e-8);
    // the same between two points
    m.freedoms[0] = Freedom::new(0, Way::Slide);
    m.springs = vec![Spring {
        ends: [(None, at(-1.0, 0.0, 0.0)), (Some(0), Vec3::ZERO)],
        stiffness: 200.0,
        damping: 4.0,
        slack: 1.05,
    }];
    close(go(&m, t, 5).moments[5].freedoms[0].value, want, 1e-8);
}

#[test]
fn a_top_goes_round_as_it_spins() {
    // held at a point below its centre, spinning fast: it goes round at about m g l / I w
    let (mass, l, i, w) = (1.0, 0.1, 2e-3, 300.0);
    let m = Mechanism {
        solids: vec![solid(mass, [i, 1.5e-3, 1.5e-3], at(l, 0.0, 0.0))],
        joints: vec![Joint {
            ties: vec![Tie::Point],
            ..hinge(0, None, Vec3::ZERO, Z)
        }],
        gravity: at(0.0, 0.0, -G),
        loads: vec![],
        ..Mechanism::default()
    };
    // started at the speed it goes round steadily with its axis level
    let round = mass * G * l / (i * w);
    let mut m = m;
    m.joints.push(Joint {
        own: mark(Some(0), Vec3::ZERO, X),
        to: mark(None, Vec3::ZERO, X),
        ties: vec![],
        rail: None,
    });
    m.joints.push(Joint {
        own: mark(Some(0), Vec3::ZERO, Z),
        to: mark(None, Vec3::ZERO, Z),
        ties: vec![],
        rail: None,
    });
    m.joints.push(Joint {
        own: mark(Some(0), Vec3::ZERO, Y),
        to: mark(None, Vec3::ZERO, Y),
        ties: vec![],
        rail: None,
    });
    m.freedoms = [(1, w), (2, round), (3, 0.0)]
        .map(|(j, v)| Freedom {
            speed: Some(v),
            ..Freedom::new(j, Way::Turn)
        })
        .to_vec();
    let r = go(&m, 0.5, 5);
    for s in &r.moments {
        let c = s.poses[0].at;
        close(c.z, 0.0, 1e-6);
        close(c.x, l * (round * s.time).cos(), 1e-6);
        close(c.y, l * (round * s.time).sin(), 1e-6);
    }
}

#[test]
fn a_screw_lifts_what_it_carries() {
    // a nut of 50 kg on a screw with a lead of 5 mm
    let lead = 0.005;
    let m = Mechanism {
        solids: vec![
            solid(1.0, [1e-3, 1e-3, 1e-4], Vec3::ZERO),
            solid(50.0, [0.1; 3], at(0.1, 0.0, 0.0)),
        ],
        joints: vec![
            hinge(0, None, Vec3::ZERO, Z),
            slide(1, None, at(0.1, 0.0, 0.0), Z),
        ],
        freedoms: vec![
            Freedom {
                drive: Drive::Place(Law::Smooth(vec![[0.0, 0.0], [1.0, 4.0 * TAU]])),
                ..Freedom::new(0, Way::Turn)
            },
            Freedom::new(1, Way::Slide),
        ],
        couples: vec![Couple {
            leader: 0,
            follower: 1,
            ratio: lead / TAU,
            hands: Hands::Plain,
        }],
        gravity: at(0.0, 0.0, -G),
        ..Mechanism::default()
    };
    let r = go(&m, 1.0, 10);
    let s = &r.moments;
    close(s[10].freedoms[1].value, 0.02, 1e-9);
    close(s[10].freedoms[1].speed, 0.0, 1e-9);
    // half way it neither gains nor loses speed: the weight alone
    close(s[5].freedoms[0].drive, 50.0 * G * lead / TAU, 1e-6);
    close(r.work.0, 50.0 * G * 0.02, 1e-6);
}

#[test]
fn motors_that_pull_against_each_other_are_refused() {
    let mut m = reducer(Hands::Plain);
    m.freedoms[1].drive = Drive::Speed(Law::Constant(20.0));
    let e = run(&m, 1.0, 10, &|_| {}).unwrap_err();
    assert!(e.contains("against each other"), "{e}");
    // both at speeds that agree share the load
    m.freedoms[1].drive = Drive::Speed(Law::Constant(-50.0));
    assert!(run(&m, 1.0, 10, &|_| {}).unwrap().stopped.is_none());
}

#[test]
fn a_linkage_past_its_reach_stops() {
    // a crank of 60 mm on a rocker of 30 through a rod of 80, 100 mm apart: no full turn
    let (p, q) = (at(0.03, 0.03 * 3f64.sqrt(), 0.0), at(0.1, 0.0, 0.0));
    // the rocker's end, 80 mm from p and 30 from q
    let d = p.distance(q);
    let along = (0.08f64.powi(2) - 0.03f64.powi(2) + d * d) / (2.0 * d);
    let e = (q - p) / d;
    let up = at(-e.y, e.x, 0.0);
    let s = p + e * along + up * (0.08f64.powi(2) - along * along).sqrt();
    let bar = |a: Vec3, b: Vec3| solid(0.2, [1e-4; 3], (a + b) * 0.5);
    let m = Mechanism {
        solids: vec![bar(Vec3::ZERO, p), bar(p, s), bar(s, q)],
        joints: vec![
            hinge(0, None, Vec3::ZERO, Z),
            hinge(1, Some(0), p, Z),
            hinge(2, Some(1), s, Z),
            hinge(2, None, q, Z),
        ],
        freedoms: vec![Freedom {
            drive: Drive::Speed(Law::Constant(2.0)),
            ..Freedom::new(0, Way::Turn)
        }],
        ..Mechanism::default()
    };
    let r = run(&m, 4.0, 40, &|_| {}).unwrap();
    let turns: Vec<f64> = r.moments.iter().map(|s| s.freedoms[0].value).collect();
    let (t, why) = r.stopped.unwrap_or_else(|| panic!("{turns:?}"));
    assert!(t > 0.05 && t < 3.0, "{t}");
    assert!(why.contains("held together"), "{why}");
    assert!(r.moments.len() > 1 && r.moments.len() < 41);
}

#[test]
fn what_is_no_number_is_refused() {
    let mut m = rod();
    m.freedoms[0].effort = Some(Arc::new(|t: f64, _, _| (0.5 - t).sqrt()));
    let r = run(&m, 1.0, 10, &|_| {}).unwrap();
    let (t, why) = r.stopped.unwrap();
    assert!(
        (t - 0.5).abs() < 1e-3 && why.contains("no number"),
        "{t} {why}"
    );
    m.solids[0].centre.x = f64::NAN;
    assert!(run(&m, 1.0, 10, &|_| {}).is_err());
}

#[test]
fn laws_run_through_their_points() {
    let l = Law::Smooth(vec![[0.0, 1.0], [1.0, 3.0], [3.0, 2.0]]);
    close(l.at(1.0, (0.0, 1.0))[0], 3.0, 1e-12);
    let (a, b) = (l.at(1.0, (0.0, 1.0)), l.at(1.0, (1.0, 3.0)));
    (0..3).for_each(|k| close(a[k], b[k], 1e-12));
    close(l.at(0.0, (0.0, 1.0))[1], 0.0, 1e-12);
    close(l.at(3.0, (1.0, 3.0))[1], 0.0, 1e-12);
    close(l.at(9.0, (3.0, 10.0))[0], 2.0, 0.0);
    let f = Law::Formula(Arc::new(|t: f64| (5.0 * t).sin()));
    let v = f.at(0.3, (0.0, 1.0));
    close(v[1], 5.0 * 1.5f64.cos(), 1e-9);
    close(v[2], -25.0 * 1.5f64.sin(), 1e-6);
}

/// A circle about the axis Y, or a helix about Z climbing by `climb` for every unit of arc of
/// its circle.
#[derive(Clone, Debug)]
struct Line {
    middle: Vec3,
    radius: f64,
    climb: Option<f64>,
}

impl Line {
    fn on(&self, s: f64) -> Foot {
        let r = self.radius;
        let Some(climb) = self.climb else {
            // (from the top, counter-clockwise seen against Y)
            let (sin, cos) = (s / r).sin_cos();
            let out = at(sin, 0.0, cos);
            let way = at(cos, 0.0, -sin);
            return Foot {
                s,
                at: self.middle + out * r,
                way,
                bend: out * (-1.0 / r),
                more: way * (-1.0 / (r * r)),
                up: Y,
                corner: false,
            };
        };
        let l = (1.0 + climb * climb).sqrt();
        let w = 1.0 / (r * l);
        let (sin, cos) = (w * s).sin_cos();
        let way = at(-sin / l, cos / l, climb / l);
        // its bend k and its twist t: up goes back by the twist against the middle
        let (k, t) = (r * w * w, climb / l * w);
        let inwards = at(-cos, -sin, 0.0);
        let up = inwards * (t * s).cos() - way.cross(inwards) * (t * s).sin();
        Foot {
            s,
            at: self.middle + at(r * cos, r * sin, climb / l * s),
            way,
            bend: inwards * k,
            more: at(sin, -cos, 0.0) * (k * w),
            up,
            corner: false,
        }
    }
}

impl Rail for Line {
    fn foot(&self, p: Vec3, near: Option<f64>) -> Foot {
        let p = p - self.middle;
        if self.climb.is_none() {
            return self.on((p.x.atan2(p.z) * self.radius).rem_euclid(TAU * self.radius));
        }
        let mut s = near.unwrap_or(0.0);
        for _ in 0..50 {
            let f = self.on(s);
            let off = p + self.middle - f.at;
            s += off.dot(f.way) / (1.0 - off.dot(f.bend));
        }
        self.on(s)
    }
    fn least(&self, n: Vec3) -> Foot {
        let way = n - Y * n.dot(Y);
        self.foot(self.middle - way, None)
    }
    fn round(&self) -> Option<f64> {
        self.climb.is_none().then_some(TAU * self.radius)
    }
    fn axis(&self) -> Vec3 {
        Y
    }
}

fn rail(own: usize, to: Option<usize>, p: Vec3, line: Line, ties: &[Tie]) -> Joint {
    Joint {
        ties: ties.to_vec(),
        rail: Some(Arc::new(line)),
        ..hinge(own, to, p, Y)
    }
}

#[test]
fn a_bead_on_a_ring_swings_as_a_pendulum_does() {
    // let go level with the middle: pressed by three times its weight at the bottom, and there
    // after a quarter of the period K(sin 45°) √(r/g) 4; it keeps the way the ring runs, or not
    let (r, mass, i) = (0.25, 0.4, 2e-3);
    for turns in [false, true] {
        let line = Line {
            middle: Vec3::ZERO,
            radius: r,
            climb: None,
        };
        let mut ties = vec![Tie::Along];
        if turns {
            ties.extend([Tie::Facing, Tie::Bank]);
        }
        let mut j = rail(0, None, at(r, 0.0, 0.0), line, &ties);
        j.own.dir = at(0.0, 0.0, -1.0);
        let m = Mechanism {
            solids: vec![solid(mass, [i; 3], at(r, 0.0, 0.0))],
            joints: vec![j],
            freedoms: vec![Freedom::new(0, Way::Along)],
            gravity: at(0.0, 0.0, -G),
            ..Mechanism::default()
        };
        let more = if turns { 1.0 + i / (mass * r * r) } else { 1.0 };
        let whole = 4.0 * 1.854_074_677_301_372 * (more * r / G).sqrt();
        let run = go(&m, whole, 4);
        assert_eq!((run.free, run.twice), (if turns { 1 } else { 4 }, 0));
        let [low, over, end] = [1, 2, 4].map(|k| &run.moments[k]);
        close(low.freedoms[0].value, 0.5 * PI * r, 1e-7);
        close(low.freedoms[0].speed, (2.0 * G * r / more).sqrt(), 1e-7);
        let press = mass * G * (1.0 + 2.0 / more);
        close(low.joints[0].0.z, press, 1e-5);
        close(over.poses[0].at.x, -r, 1e-7);
        close(end.freedoms[0].value, 0.0, 1e-6);
        close(end.poses[0].at.x, r, 1e-7);
        if turns {
            // (at the bottom it has turned by a quarter)
            close(low.poses[0].spin.y, low.freedoms[0].speed / r, 1e-6);
            close(low.poses[0].turn[0][0], 0.0, 1e-7);
        }
    }
}

#[test]
fn a_sledge_goes_down_a_spiral_slide() {
    let (r, climb, mass, i) = (0.3, 0.5, 2.0, 0.02);
    let line = Line {
        middle: at(0.1, 0.2, 0.3),
        radius: r,
        climb: Some(climb),
    };
    let start = line.on(0.0);
    let steep = climb / (1.0 + climb * climb).sqrt();
    let bend = 1.0 / (r * (1.0 + climb * climb));
    for (ties, free) in [
        (vec![Tie::Along], 4),
        (vec![Tie::Along, Tie::Facing], 2),
        (vec![Tie::Along, Tie::Facing, Tie::Bank], 1),
    ] {
        let mut j = rail(0, None, start.at, line.clone(), &ties);
        j.own.dir = start.way;
        let m = Mechanism {
            solids: vec![solid(mass, [i; 3], start.at)],
            joints: vec![j],
            freedoms: vec![Freedom::new(0, Way::Along)],
            gravity: at(0.0, 0.0, -G),
            ..Mechanism::default()
        };
        let run = go(&m, 1.0, 10);
        assert_eq!((run.free, run.twice), (free, 0));
        // it turns with the way it goes, which takes its share of the weight's work
        let more = if free < 4 {
            1.0 + i * bend * bend / mass
        } else {
            1.0
        };
        for k in [3, 10] {
            let m = &run.moments[k];
            let gone = 0.5 * G * steep / more * m.time * m.time;
            close(m.freedoms[0].value, -gone, 1e-6);
            let f = line.on(-gone);
            close((m.poses[0].at - f.at).length(), 0.0, 1e-6);
            if free < 4 {
                let d = m.poses[0].dir(start.way);
                close((d - f.way).length(), 0.0, 1e-6);
                let want = f.way.cross(f.bend) * m.freedoms[0].speed;
                close((m.poses[0].spin - want).length(), 0.0, 1e-5);
            }
            if free == 1 {
                close((m.poses[0].dir(start.up) - f.up).length(), 0.0, 1e-6);
            }
        }
    }
}

#[test]
fn a_cam_lifts_its_follower_as_its_outline_says() {
    // a round disc turning about a point off its middle
    let (big, off, roll, w, mass) = (0.04, 0.015, 0.01, 20.0, 0.5);
    for flat in [false, true] {
        let line = Line {
            middle: at(0.0, 0.0, off),
            radius: big,
            climb: None,
        };
        let top = off + big + if flat { 0.0 } else { roll };
        let tie = if flat { Tie::Under } else { Tie::Beside(roll) };
        // (the flat one looks down on the cam, which is on the side its direction points to)
        let mut j = rail(1, Some(0), at(0.0, 0.0, top), line, &[tie]);
        j.own.dir = at(0.0, 0.0, -1.0);
        let m = Mechanism {
            solids: vec![
                solid(3.0, [0.01; 3], at(0.0, 0.0, off)),
                solid(mass, [0.001; 3], at(0.0, 0.0, top + 0.05)),
            ],
            joints: vec![
                hinge(0, None, Vec3::ZERO, Y),
                slide(1, None, at(0.0, 0.0, top + 0.05), Z),
                j,
            ],
            freedoms: vec![
                Freedom {
                    drive: Drive::Speed(Law::Constant(w)),
                    ..Freedom::new(0, Way::Turn)
                },
                Freedom::new(1, Way::Slide),
            ],
            gravity: at(0.0, 0.0, -G),
            ..Mechanism::default()
        };
        let run = go(&m, TAU / w, 24);
        assert_eq!((run.free, run.twice), (1, 0));
        for x in &run.moments {
            let (s, c) = (w * x.time).sin_cos();
            let l = ((big + roll).powi(2) - (off * s).powi(2)).sqrt();
            let (lift, gain, lean) = match flat {
                true => (off * c + big, -off * c * w * w, 1.0),
                false => {
                    let bend =
                        off * off * (c * c - s * s) / l + (off * off * s * c).powi(2) / l.powi(3);
                    let lean = l / (big + roll);
                    (off * c + l, -w * w * (off * c + bend), lean)
                }
            };
            close(x.freedoms[1].value, lift - top, 1e-8);
            close(x.freedoms[1].gain, gain, 1e-5);
            close(x.press[2] * lean, mass * (G + gain), 1e-5);
        }
        // at the top it would lift off: it slows down faster than it falls
        let press = run.moments.iter().map(|m| m.press[2]);
        assert_eq!(press.fold(f64::MAX, f64::min) < 0.0, w * w * off > G);
    }
}
