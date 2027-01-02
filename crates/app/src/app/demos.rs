//! Scenes set up by name (`--demo`): for the guide's pictures and for checks.

use super::*;

impl NurbixApp {
    /// The project `open`, the scene `demo`, or the scene a new window starts with.
    pub(super) fn set_scene(&mut self, open: Option<PathBuf>, demo: Option<&str>) {
        let app = self;
        match (open, demo) {
            (_, Some("welcome")) => {}
            // a solid and its exact mirror image across YZ
            (_, Some("mirror")) => {
                app.open_sample(super::samples::sample("rounded-box").unwrap_or(0));
                app.selected = app.bodies.first().map(|b| b.id);
                app.mirror_selected([1.0, 0.0, 0.0]);
            }
            // a built-in sample, by its file's name (for pictures of it)
            (_, Some(d)) if d.starts_with("sample-") => {
                if let Some(k) = super::samples::sample(&d["sample-".len()..]) {
                    app.open_sample(k);
                }
            }
            // the gear reducer with its cover off ("reducer-open"), running ("reducer-motion"), or
            // its output shaft under its loads ("reducer-strength")
            (_, Some(d)) if d.starts_with("reducer-") => {
                app.work.inline = true;
                app.open_sample(super::samples::sample("gear-reducer").unwrap_or(0));
                if d == "reducer-strength" {
                    app.fea_open();
                    app.fea_work();
                    return;
                }
                let off = ["Cover", "Lid", "ISO", "Window", "Seal"];
                for b in app.bodies.iter_mut() {
                    b.visible = !off.iter().any(|n| b.name.starts_with(n));
                }
                if d == "reducer-motion" {
                    app.open_moving();
                    app.moving_work();
                    app.moving.at = 1.2;
                }
                app.fit_view();
            }
            // a lesson, by its place in the list
            (_, Some(d)) if d.starts_with("lesson-") => {
                if let Ok(k) = d["lesson-".len()..].parse::<usize>() {
                    app.begin_lesson(k);
                }
            }
            // the start card at its samples, its templates
            (_, Some("welcome-samples")) => app.start_tab = 1,
            (_, Some("welcome-templates")) => app.start_tab = 2,
            // the question before unsaved work is left
            (_, Some("leave")) => {
                app.demo_scene();
                app.closing = true;
            }
            // the Help windows (for the guide's pictures)
            (_, Some("help-guide")) => app.help.guide_open = true,
            (_, Some("help-shortcuts")) => app.help.shortcuts_open = true,
            (_, Some("help-report")) => {
                app.demo_scene();
                app.help.report_open = true;
            }
            (_, Some("boolean")) => app.demo_boolean(),
            (_, Some("revolve")) => app.demo_revolve(),
            (_, Some("loft")) => app.demo_loft(),
            (_, Some("text")) => app.demo_text(),
            (_, Some("surfaces")) => app.demo_surfaces(),
            (_, Some("blend")) => app.demo_blend(),
            (_, Some("fea")) => app.demo_fea(),
            (_, Some("modal")) => app.demo_modal(),
            (_, Some("harmonic")) => app.demo_shaken(crate::strength::Kind::Harmonic),
            (_, Some("transient")) => app.demo_shaken(crate::strength::Kind::Transient),
            (_, Some("random")) => app.demo_shaken(crate::strength::Kind::Random),
            (_, Some("thermal")) => app.demo_thermal(),
            (_, Some("buckling")) => app.demo_buckling(),
            (_, Some("bonded")) => app.demo_joined(false),
            (_, Some("contact")) => app.demo_joined(true),
            (_, Some("bolted")) => app.demo_bolted(),
            (_, Some("topology")) => app.demo_topology(),
            (_, Some("yielding")) => app.demo_yielding(),
            (_, Some("thin")) => app.demo_shell_study(),
            (_, Some("frame")) => app.demo_frame(),
            (_, Some("weldment")) => app.demo_weldment(),
            (_, Some("mold")) => {
                // a cup open upwards: parted at its rim, the pocket's core goes with the cavity
                let cup = app.add(
                    Geometry::Box {
                        sx: 60.0,
                        sy: 40.0,
                        sz: 30.0,
                    },
                    [0.0; 3],
                );
                let pocket = app.add(
                    Geometry::Box {
                        sx: 44.0,
                        sy: 24.0,
                        sz: 30.0,
                    },
                    [8.0, 8.0, 8.0],
                );
                app.combine(cup, pocket, BoolOp::Subtract);
                app.selected = app.bodies.last().map(|b| b.id);
                app.open_mold();
                app.make_mold();
                // the halves apart, to be seen
                let n = app.bodies.len();
                if n >= 2 {
                    app.bodies[n - 2].pos[2] += 40.0;
                    app.bodies[n - 1].pos[2] -= 40.0;
                }
                app.fit_view();
            }
            (_, Some("motion")) => {
                app.demo_slider();
                let collar = app.selected;
                // a stop over the rail (clear of it) in the collar's way near the end of its
                // travel
                app.add(
                    Geometry::Box {
                        sx: 8.0,
                        sy: 30.0,
                        sz: 15.0,
                    },
                    [45.0, -15.0, 15.0],
                );
                app.selected = collar;
                if let Some(id) = collar {
                    app.run_motion_study(id, 0);
                    if let Some(st) = &mut app.motion {
                        st.shown = st.steps.len() - 1;
                        let value = st.steps[st.shown].value;
                        if let Some(m) = app
                            .bodies
                            .iter_mut()
                            .find(|b| b.id == id)
                            .and_then(|b| b.mates.first_mut())
                        {
                            m.gap = value;
                        }
                    }
                }
            }
            (_, Some("finish")) => {
                app.demo_boolean();
                app.cam.finish_open = true;
                app.cam.finish.tool_diameter = 4.0;
                app.cam.finish.stepover = 1.0;
                app.cam.finish.strategy = nurbix_mesh::finish::Strategy::Waterline;
                app.cam.finish.z_step = 1.5;
                app.finish_generate();
            }
            (_, Some("simulate")) => {
                // roughing, then a ball finish, cut into a block; the stock added as a body
                app.demo_boolean();
                app.cam.params.tool_diameter = 4.0;
                app.cam.params.allowance = 0.3;
                app.cam_generate();
                app.cam.finish.tool_diameter = 3.0;
                app.cam.finish.stepover = 0.5;
                app.finish_generate();
                app.sim_run();
                if let Some(r) = &app.cam.sim {
                    let mesh = r.stock.mesh();
                    let id = app.add(Geometry::Mesh(Arc::new(mesh)), [0.0; 3]);
                    for b in app.bodies.iter_mut() {
                        b.visible = b.id == id;
                    }
                }
                app.fit_view();
            }
            (_, Some("drill")) => app.demo_drill(),
            (_, Some("joints")) => app.demo_joints(),
            (_, Some("deviation")) => {
                // a ball and a "scan" of it: noise of ±0.02, a dent and a bump
                let id = app.add(Geometry::Sphere { r: 15.0 }, [0.0, 0.0, 0.0]);
                app.selected = Some(id);
                refresh_cache(&app.bodies, &mut app.cache);
                let wx = app
                    .bodies
                    .iter()
                    .find(|b| b.id == id)
                    .map(|b| b.world_xform());
                let c = match (app.cache.get(id), wx) {
                    (Some(b), Some(wx)) => wx.point((b.bounds.0 + b.bounds.1) * 0.5),
                    _ => nurbix_nurbs::Vec3::ZERO,
                };
                let n = 30_000;
                let mut seed = 11u64;
                let points = (0..n)
                    .map(|k| {
                        // a Fibonacci sphere
                        let z = 1.0 - 2.0 * (k as f64 + 0.5) / n as f64;
                        let a = k as f64 * std::f64::consts::PI * (3.0 - 5f64.sqrt());
                        let d = nurbix_nurbs::Vec3::new(
                            (1.0 - z * z).sqrt() * a.cos(),
                            (1.0 - z * z).sqrt() * a.sin(),
                            z,
                        );
                        seed = seed
                            .wrapping_mul(6364136223846793005)
                            .wrapping_add(1442695040888963407);
                        let noise = ((seed >> 11) as f64 / (1u64 << 53) as f64 - 0.5) * 0.04;
                        let bump = 0.3
                            * (-(d - nurbix_nurbs::Vec3::new(0.0, -1.0, 0.3))
                                .dot(d - nurbix_nurbs::Vec3::new(0.0, -1.0, 0.3))
                                * 12.0)
                                .exp()
                            - 0.2
                                * (-(d - nurbix_nurbs::Vec3::new(0.7, 0.0, 0.7))
                                    .dot(d - nurbix_nurbs::Vec3::new(0.7, 0.0, 0.7))
                                    * 20.0)
                                    .exp();
                        c + d * (15.0 + noise + bump)
                    })
                    .collect();
                app.deviation.name = "demo scan".into();
                app.deviation.points = points;
                app.deviation.open = true;
                app.deviation_compute();
                app.fit_view();
            }
            (_, Some("vcarve")) => {
                // raised letters, V-carved into their top
                let mut data = SketchData::new(SketchPlane::Xy);
                if let Some(font) = crate::text::fonts().first() {
                    let made = crate::text::font_data(font).and_then(|d| {
                        crate::text::outlines(&d, font.index, "NURBIX", 25.0, [0.0, 0.0])
                    });
                    if let Ok(contours) = made {
                        crate::text::add_to_sketch(&mut data.sk, &contours, 0.02);
                    }
                }
                let mut s = SketchSession::new(data, None, SketchOp::Extrude { depth: 4.0 });
                s.set_status();
                app.sketch = Some(s);
                app.finish_sketch();
                app.fit_view();
                app.cut2d.v_params.max_depth = 2.0;
                app.cut2d.v_params.spacing = 0.1;
                app.cut2d.v_open = true;
                app.vcarve_generate();
            }
            (_, Some("gcode")) => {
                // a router program for a plate with a hole, written for a Fanuc with arcs,
                // read back in the G-code window
                use nurbix_mesh::cut2d::{plan, program, Cut2dParams, Machine};
                let plate = vec![
                    vec![[0.0, 0.0], [120.0, 0.0], [120.0, 70.0], [0.0, 70.0]],
                    (0..96)
                        .map(|k| {
                            let t = std::f64::consts::TAU * k as f64 / 96.0;
                            [90.0 + 15.0 * t.cos(), 35.0 + 15.0 * t.sin()]
                        })
                        .collect(),
                ];
                let p = Cut2dParams {
                    top: 6.0,
                    ..Cut2dParams::new(Machine::Router)
                };
                if let Ok(cut) = plan(&plate, &p) {
                    let post = nurbix_mesh::post::Post {
                        dialect: nurbix_mesh::post::Dialect::Fanuc,
                        arc_tolerance: 0.01,
                        ..Default::default()
                    };
                    let text = nurbix_mesh::post::write(&program(&cut, &p, "plate"), &post);
                    app.gcode_load("plate.nc".into(), &text);
                    app.camera.target = Vec3::new(60.0, 35.0, 3.0);
                    app.camera.dist = 220.0;
                }
            }
            (_, Some(d)) if d.starts_with("cut2d") => {
                // a 6 mm plate with a slot, two holes and rounded corners, cut out by the
                // machine named after "cut2d-" (router by default)
                let mut data = SketchData::new(SketchPlane::Xy);
                let sk = &mut data.sk;
                let p = [
                    sk.add_point(0.0, 0.0),
                    sk.add_point(120.0, 0.0),
                    sk.add_point(120.0, 70.0),
                    sk.add_point(0.0, 70.0),
                ];
                for i in 0..4 {
                    sk.add_line(p[i], p[(i + 1) % 4]);
                }
                for (x, y, r) in [(20.0, 20.0, 6.0), (20.0, 50.0, 6.0), (95.0, 35.0, 15.0)] {
                    let c = sk.add_point(x, y);
                    sk.add_circle(c, r);
                }
                let mut s = SketchSession::new(data, None, SketchOp::Extrude { depth: 6.0 });
                s.set_status();
                app.sketch = Some(s);
                app.finish_sketch();
                app.fit_view();
                let machine = match d.strip_prefix("cut2d-") {
                    Some("laser") => nurbix_mesh::cut2d::Machine::Laser,
                    Some("plasma") => nurbix_mesh::cut2d::Machine::Plasma,
                    Some("knife") => nurbix_mesh::cut2d::Machine::DragKnife,
                    _ => nurbix_mesh::cut2d::Machine::Router,
                };
                app.cut2d.params = nurbix_mesh::cut2d::Cut2dParams::new(machine);
                app.cut2d.open = true;
                app.cut2d_generate();
            }
            (_, Some("cam")) | (_, Some("cam-adaptive")) => {
                app.demo_boolean();
                app.cam.open = true;
                app.cam.params.tool_diameter = 4.0;
                app.cam.params.ramp_angle = 3.0;
                app.cam.params.adaptive = demo == Some("cam-adaptive");
                if app.cam.params.adaptive {
                    app.cam.params.stepover = 0.2;
                }
                app.cam_generate();
            }
            // a shaft milled all round on four axes, and a cone with holes square to its wall
            // on five ("…-op" one operation, "…-part" against the part, "…-play" on the way)
            (_, Some(d)) if d.starts_with("job-round") || d.starts_with("job-lean") => {
                let part = crate::job_lean::example_part(d.starts_with("job-lean"));
                app.add(Geometry::Brep(Arc::new(part)), [0.0; 3]);
                app.fit_view();
                app.work.inline = true;
                app.job_demo(d);
            }
            (_, Some("speeds")) => app.speeds.open = true,
            (_, Some(d @ ("nesting" | "nesting-cut" | "nesting-empty"))) => app.demo_nesting(d),
            (
                _,
                Some(
                    d @ ("controls" | "controls-wrong" | "controls-none" | "controls-wire"
                    | "controls-lathe"),
                ),
            ) => app.demo_controllers(d),
            (_, Some(d)) if d == "job" || d.starts_with("job-") => {
                // a plate with a bowl, a round pocket and holes, a pocket under it, machined out
                // of its blank from both sides: "job-part" against the finished part, "job-under"
                // its second setup, "job-play" half way through
                use nurbix_brep::{
                    primitives::{box_part, cylinder_part, sphere_part},
                    Xform,
                };
                let at = |p: nurbix_brep::Part, x: f64, y: f64, z: f64| {
                    p.transformed(&Xform::translation(Vec3::new(x, y, z)))
                };
                let mut cuts = vec![
                    at(sphere_part(24.0), 28.0, 30.0, 40.0),
                    at(cylinder_part(14.0, 20.0), 74.0, 30.0, 13.0),
                    at(box_part(60.0, 24.0, 6.0), 20.0, 18.0, -1.0),
                ];
                for (x, y) in [(8.0, 8.0), (92.0, 8.0), (92.0, 52.0), (8.0, 52.0)] {
                    cuts.push(at(cylinder_part(3.4, 40.0), x, y, -5.0));
                }
                let mut plate = box_part(100.0, 60.0, 25.0);
                for c in cuts {
                    if let Ok(p) =
                        nurbix_brep::boolean(&plate, &c, nurbix_mesh::csg::BoolOp::Subtract)
                    {
                        plate = p;
                    }
                }
                app.add(Geometry::Brep(Arc::new(plate)), [0.0; 3]);
                app.fit_view();
                app.work.inline = true;
                app.open_jobs();
                app.job_demo(d);
            }
            (_, Some(d)) if d == "wire" || d.starts_with("wire-") => {
                // a die: a round hole, an opening whose walls lean under its land, the block
                // itself; "wire-line" one outline picked, "wire-lean" the same for a control that
                // is told both outlines, "wire-play" part of the way through
                match crate::wire_job::demo_die() {
                    Ok(die) => {
                        app.add(Geometry::Brep(Arc::new(die)), [0.0; 3]);
                        app.fit_view();
                        app.work.inline = true;
                        app.erode_demo(d);
                    }
                    Err(e) => app.status = e,
                }
            }
            (_, Some(d)) if d == "lathe" || d.starts_with("lathe-") => {
                // a shaft with a thread, a run-out groove, a collar and a bore in its end, turned
                // from bar: "lathe-back" its second clamping, "lathe-part" against the finished
                // part, "lathe-op" one operation, "lathe-play" part of the way through;
                // "lathe-driven…" with a keyway, flats and holes across for driven tools
                use nurbix_brep::{Loop2, Profile, ProfileAxis, Seg2};
                // (counter-clockwise: along the axis, up at the far end, back over the top)
                let outline = [
                    [0.0, 0.0],
                    [66.5, 0.0],
                    [70.0, 6.0],
                    [100.0, 6.0],
                    [100.0, 11.5],
                    [99.0, 12.5],
                    [65.0, 12.5],
                    [65.0, 18.0],
                    [55.0, 18.0],
                    [55.0, 14.5],
                    [53.0, 12.5],
                    [29.0, 12.5],
                    [28.0, 11.5],
                    [28.0, 8.0],
                    [24.0, 8.0],
                    [24.0, 10.0],
                    [1.5, 10.0],
                    [0.0, 8.5],
                ];
                let n = outline.len();
                let segs = (0..n).map(|i| match i {
                    9 => Seg2::Arc {
                        center: [53.0, 14.5],
                        r: 2.0,
                        a0: 0.0,
                        a1: -0.5 * std::f64::consts::PI,
                    },
                    _ => Seg2::Line {
                        a: outline[i],
                        b: outline[(i + 1) % n],
                    },
                });
                let profile = Profile {
                    outer: Loop2 {
                        segs: segs.collect(),
                    },
                    holes: Vec::new(),
                };
                let made = nurbix_brep::revolve(
                    &profile,
                    &nurbix_brep::Frame::world(),
                    ProfileAxis::X,
                    std::f64::consts::TAU,
                );
                let made = made.map_err(|e| e.to_string());
                let made = match d.starts_with("lathe-driven") {
                    true => made.and_then(milled),
                    false => made,
                };
                match made {
                    Ok(p) => {
                        let shaft = Geometry::Brep(Arc::new(p));
                        let thread = crate::thread::Thread {
                            start: [0.0; 3],
                            dir: [1.0, 0.0, 0.0],
                            x: [0.0, 1.0, 0.0],
                            radius: 10.0,
                            major: 20.0,
                            pitch: 2.5,
                            length: 25.0,
                            external: true,
                            height: 24.0,
                        };
                        let of = |geom| {
                            Arc::new(crate::model::Operand {
                                geom,
                                xf: nurbix_brep::Xform::IDENTITY,
                            })
                        };
                        app.add(
                            Geometry::Boolean {
                                a: of(shaft),
                                b: of(Geometry::Thread(thread)),
                                op: nurbix_mesh::csg::BoolOp::Subtract,
                            },
                            [0.0; 3],
                        );
                        app.fit_view();
                        // (the bar reaches further back than the part)
                        app.camera.target.x += 18.0;
                        app.camera.dist *= 1.4;
                        app.work.inline = true;
                        app.lathe_demo(d);
                    }
                    Err(e) => app.status = e,
                }
            }
            (_, Some(d)) if d.starts_with("lattice") => app.demo_lattice(d),
            (_, Some("pipes-sheet")) => {
                app.demo_pipes("pipes");
                let run = app.bodies.len() - 1;
                app.bodies
                    .iter_mut()
                    .take(run)
                    .for_each(|b| b.visible = false);
                app.settings.drawing.sheets[0].cut_table = true;
                app.drawing_open = true;
            }
            (_, Some(d)) if d.starts_with("pipes") => app.demo_pipes(d),
            (_, Some("hose-sheet")) => {
                app.demo_hose("hose");
                app.settings.drawing.sheets[0].cut_table = true;
                app.drawing_open = true;
            }
            (_, Some(d)) if d.starts_with("hose") => app.demo_hose(d),
            (_, Some(d)) if d.starts_with("looks") => app.demo_looks(d),
            (_, Some("harness-sheet")) => {
                app.demo_harness("harness");
                app.settings.drawing.sheets[0].cut_table = true;
                app.drawing_open = true;
            }
            (_, Some(d)) if d.starts_with("harness") => app.demo_harness(d),
            (_, Some("minkowski")) => {
                // a plate rounded all over by a ball
                let plate = app.add(
                    Geometry::Box {
                        sx: 40.0,
                        sy: 25.0,
                        sz: 6.0,
                    },
                    [0.0; 3],
                );
                let ball = app.add(Geometry::Sphere { r: 3.0 }, [0.0; 3]);
                app.minkowski_apply(plate, ball);
                app.fit_view();
            }
            (_, Some("tools")) => {
                // the tool library, its 6 mm end mill put into the 2.5D window
                app.demo_boolean();
                app.tools.open = true;
                app.tools.tools = Some(crate::tooling::default_library());
            }
            (_, Some(d)) if d.starts_with("mechanism") => {
                // a train of gears driven, "mechanism-crank" a crank with its piston, or
                // "mechanism-cam" a cam with its followers
                match d {
                    "mechanism-crank" => drop(app.demo_linkage()),
                    "mechanism-cam" => app.demo_cam_mate(),
                    _ => app.demo_joints(),
                }
                app.moving_demo();
            }
            (_, Some("chain")) => app.demo_chain(),
            (_, Some(d)) if d.starts_with("film") => app.demo_film(d),
            (_, Some(d)) if d.starts_with("scans") => app.demo_scans(d),
            (_, Some(d)) if d.starts_with("scan-f") => app.demo_regions(d),
            (_, Some(d)) if d.starts_with("team") => app.demo_team(d),
            (_, Some(d)) if d.starts_with("macro") => app.demo_macros(d),
            (_, Some("keyway")) => app.demo_keyway(),
            (_, Some("slider")) => app.demo_slider(),
            (_, Some(d)) if d.starts_with("linkage") => {
                let crank = app.demo_linkage();
                if d == "linkage-study" {
                    app.work.inline = true;
                    app.motion_steps = 36;
                    app.run_motion_study(crank, 0);
                }
            }
            (_, Some("corner")) => {
                let id = app.add(
                    Geometry::Box {
                        sx: 40.0,
                        sy: 30.0,
                        sz: 20.0,
                    },
                    [0.0; 3],
                );
                if let Some(b) = app.bodies.iter_mut().find(|b| b.id == id) {
                    b.geom = Geometry::FilletCorner {
                        base: Arc::new(Operand {
                            geom: b.geom.clone(),
                            xf: nurbix_brep::Xform::IDENTITY,
                        }),
                        vertex: [40.0, 30.0, 20.0],
                        size: 6.0,
                    };
                }
                app.fit_view();
            }
            (_, Some("mates")) => app.demo_mates(),
            (_, Some("cam-mate")) => app.demo_cam_mate(),
            (_, Some("trolley")) => app.demo_trolley(),
            (_, Some("centred")) => app.demo_centred(),
            (_, Some("lift")) => app.demo_lift(),
            (_, Some(d @ ("apart" | "apart-sheet"))) => app.demo_apart(d == "apart-sheet"),
            (_, Some(d @ ("mirrored" | "drilled"))) => app.demo_mirrored(d == "drilled"),
            (_, Some("curvature")) => {
                app.add(
                    Geometry::Torus {
                        major: 30.0,
                        minor: 10.0,
                    },
                    [0.0; 3],
                );
                app.analysis = Analysis::Gaussian;
                app.fit_view();
            }
            (_, Some("relief")) => {
                // a lithophane of a made-up picture: rings round a dark middle
                let (w, h) = (160usize, 120usize);
                let gray: Vec<u8> = (0..h)
                    .flat_map(|r| {
                        (0..w).map(move |i| {
                            let (x, y) = (i as f64 - 80.0, r as f64 - 60.0);
                            let d = (x * x + y * y).sqrt();
                            (127.5 + 127.5 * (d / 6.0).cos() * (-d / 70.0).exp().min(1.0)) as u8
                        })
                    })
                    .collect();
                app.relief.map = nurbix_mesh::relief::HeightMap::from_gray(w, h, &gray);
                app.relief.name = "rings".into();
                app.relief.params = nurbix_mesh::relief::ReliefParams {
                    width: 100.0,
                    base: 0.8,
                    height: 2.4,
                    invert: true,
                };
                app.relief.open = true;
                app.relief_create();
                app.camera.set_view(-70.0, 40.0);
                app.fit_view();
            }
            (_, Some("roof")) => {
                // an L-shaped house with a courtyard, roofed at 35°
                let mut data = SketchData::new(SketchPlane::Xy);
                let ring = |sk: &mut nurbix_solver::Sketch, pts: &[[f64; 2]]| {
                    let ids: Vec<_> = pts.iter().map(|p| sk.add_point(p[0], p[1])).collect();
                    for k in 0..ids.len() {
                        sk.add_line(ids[k], ids[(k + 1) % ids.len()]);
                    }
                };
                ring(
                    &mut data.sk,
                    &[
                        [0.0, 0.0],
                        [60.0, 0.0],
                        [60.0, 24.0],
                        [24.0, 24.0],
                        [24.0, 50.0],
                        [0.0, 50.0],
                    ],
                );
                ring(
                    &mut data.sk,
                    &[[6.0, 6.0], [16.0, 6.0], [16.0, 16.0], [6.0, 16.0]],
                );
                let mut s = SketchSession::new(data, None, SketchOp::Roof { angle: 35.0 });
                s.set_status();
                app.sketch = Some(s);
                app.finish_sketch();
                app.camera.set_view(-60.0, 35.0);
                app.fit_view();
            }
            (_, Some("draft")) => {
                // walls with and without draft against +Z: a block, a cone, a ball
                app.add(
                    Geometry::Box {
                        sx: 30.0,
                        sy: 30.0,
                        sz: 20.0,
                    },
                    [-50.0, -15.0, 0.0],
                );
                app.add(Geometry::Cone { r: 15.0, h: 25.0 }, [0.0, 0.0, 0.0]);
                app.add(Geometry::Sphere { r: 15.0 }, [40.0, 0.0, 15.0]);
                app.selected = None;
                app.analysis = Analysis::Draft;
                app.fit_view();
            }
            (_, Some("interference")) => {
                // a pin 1 mm too thick for its hole, and a block sunk into the plate's edge
                let plate = app.add(
                    Geometry::Box {
                        sx: 60.0,
                        sy: 40.0,
                        sz: 10.0,
                    },
                    [0.0; 3],
                );
                let hole = app.add(Geometry::Cylinder { r: 5.0, h: 30.0 }, [30.0, 20.0, -10.0]);
                app.apply_boolean(plate, hole, BoolOp::Subtract);
                app.add(Geometry::Cylinder { r: 6.0, h: 30.0 }, [30.0, 20.0, -10.0]);
                app.add(
                    Geometry::Box {
                        sx: 15.0,
                        sy: 15.0,
                        sz: 15.0,
                    },
                    [50.0, -5.0, 5.0],
                );
                app.selected = None;
                app.interference_open = true;
                refresh_cache(&app.bodies, &mut app.cache);
                let report = interferences(&app.bodies, &app.cache);
                app.clash = Some((app.bodies_fingerprint(), report));
                app.camera.target = nurbix_nurbs::Vec3::new(35.0, 15.0, 5.0);
                app.camera.dist = 150.0;
                app.camera.set_view(-50.0, 30.0);
            }
            (_, Some("split")) => {
                // a plate with a hole split across X through the hole, shown pulled apart
                let plate = app.add(
                    Geometry::Box {
                        sx: 60.0,
                        sy: 40.0,
                        sz: 10.0,
                    },
                    [0.0; 3],
                );
                let hole = app.add(Geometry::Cylinder { r: 6.0, h: 30.0 }, [30.0, 20.0, -10.0]);
                app.apply_boolean(plate, hole, BoolOp::Subtract);
                if let Some(id) = app.selected {
                    let d = SplitDialog {
                        plane: 0,
                        at: 30.0,
                        keep: 0,
                    };
                    app.apply_split(id, d, None);
                }
                app.selected = None;
                app.explode_open = true;
                app.explode = 0.4;
                app.fit_view();
            }
            (_, Some("rib")) => {
                // an L bracket 20 wide about the XZ plane, a rib across its inside corner
                let base = app.add(
                    Geometry::Box {
                        sx: 40.0,
                        sy: 20.0,
                        sz: 5.0,
                    },
                    [0.0, -10.0, 0.0],
                );
                let wall = app.add(
                    Geometry::Box {
                        sx: 5.0,
                        sy: 20.0,
                        sz: 30.0,
                    },
                    [0.0, -10.0, 0.0],
                );
                app.apply_boolean(base, wall, BoolOp::Union);
                let mut d = SketchData::new(SketchPlane::Xz);
                let (p, q) = (d.sk.add_point(5.0, 25.0), d.sk.add_point(30.0, 5.0));
                d.sk.add_line(p, q);
                app.sketch = Some(SketchSession::new(
                    d,
                    None,
                    SketchOp::Rib { thickness: 3.0 },
                ));
                app.finish_sketch();
                app.selected = None;
                app.camera.target = nurbix_nurbs::Vec3::new(18.0, 0.0, 12.0);
                app.camera.dist = 110.0;
                app.camera.set_view(-60.0, 25.0);
            }
            (_, Some("offset")) => {
                // a plate with a hole: a sketch on its top face takes in the face's outline
                // and offsets it 4 inwards
                let plate = app.add(
                    Geometry::Box {
                        sx: 60.0,
                        sy: 40.0,
                        sz: 10.0,
                    },
                    [0.0; 3],
                );
                let hole = app.add(Geometry::Cylinder { r: 6.0, h: 30.0 }, [30.0, 20.0, -10.0]);
                app.apply_boolean(plate, hole, BoolOp::Subtract);
                refresh_cache(&app.bodies, &mut app.cache);
                let id = app.selected.unwrap_or(plate);
                let top = app
                    .cache
                    .get(id)
                    .and_then(|c| c.part.clone())
                    .and_then(|p| {
                        p.faces.iter().position(|f| match &f.surface {
                            nurbix_brep::Surface::Plane(fr) => {
                                (fr.o.z - 10.0).abs() < 1e-9 && fr.z.z.abs() > 0.99
                            }
                            _ => false,
                        })
                    });
                if let Some(f) = top {
                    app.selected_face = Some((id, f));
                    let plane = app.picked_face_plane();
                    if let Some(plane) = plane {
                        let mut s = SketchSession::new(
                            SketchData::new(plane),
                            None,
                            SketchOp::Extrude { depth: -3.0 },
                        )
                        .on_target(id, Join::Cut);
                        s.reference = app.sketch_reference(plane);
                        s.reference_asked = true;
                        s.use_reference();
                        s.select_curves(-4.0);
                        s.offset_selection();
                        app.sketch = Some(s);
                    }
                }
            }
            (_, Some(d)) if d.starts_with("full-round") => {
                // a rib on a plate, its top picked, or made one round
                let plate = app.add(
                    Geometry::Box {
                        sx: 80.0,
                        sy: 50.0,
                        sz: 8.0,
                    },
                    [0.0; 3],
                );
                let rib = app.add(
                    Geometry::Box {
                        sx: 80.0,
                        sy: 12.0,
                        sz: 30.0,
                    },
                    [0.0, 19.0, 0.0],
                );
                app.apply_boolean(plate, rib, BoolOp::Union);
                refresh_cache(&app.bodies, &mut app.cache);
                let part = (app.selected).and_then(|id| app.cache.get(id)?.part.clone());
                let top = part.as_ref().and_then(|p| {
                    let up = |i: &usize| {
                        crate::seat::plane_of(p, *i).is_some_and(|(o, n)| n.z > 0.99 && o.z > 29.0)
                    };
                    (0..p.faces.len()).find(up)
                });
                app.selected_face = app.selected.zip(top);
                app.fit_view();
                if d == "full-round" {
                    app.run_cmd(super::palette::Cmd::FullRound);
                }
            }
            (_, Some(d)) if d.starts_with("flex") => {
                // a slotted bar bent a quarter round, one twisted, a tube bent, a bar tapered and
                // one stretched; flex-ui: the bare bar with the window open
                let bar = |app: &mut Self, at: [f64; 3]| {
                    let (x, y, z) = (16.0, 8.0, 100.0);
                    let mut bar = app.add(
                        Geometry::Box {
                            sx: x,
                            sy: y,
                            sz: z,
                        },
                        at,
                    );
                    for h in [15.0, 50.0, 85.0] {
                        let hole = app.add(Geometry::Cylinder { r: 4.0, h: 30.0 }, at);
                        if let Some(b) = app.bodies.iter_mut().find(|b| b.id == hole) {
                            b.rot[0] = 90.0;
                            b.pos = [at[0] + x / 2.0, at[1] + 20.0, at[2] + h];
                        }
                        app.apply_boolean(bar, hole, BoolOp::Subtract);
                        bar = app.selected.unwrap_or(bar);
                    }
                    bar
                };
                let first = bar(app, [0.0; 3]);
                if d == "flex-ui" {
                    app.selected = Some(first);
                    app.camera.set_view(-50.0, 20.0);
                    app.fit_view();
                    app.run_cmd(super::palette::Cmd::Flex);
                } else {
                    use crate::flexed::{Flexed, Kind};
                    let how = |kind, amount, about: [f64; 3]| Flexed {
                        kind,
                        about,
                        along: [0.0, 0.0, 1.0],
                        towards: [0.0, 1.0, 0.0],
                        start: 25.0,
                        length: 50.0,
                        amount,
                    };
                    let middle = [8.0, 4.0, 0.0];
                    let at = [92.0, 4.0, 0.0];
                    let tube = app.add(Geometry::Cylinder { r: 8.0, h: 100.0 }, at);
                    let bore = app.add(Geometry::Cylinder { r: 6.5, h: 100.0 }, at);
                    app.apply_boolean(tube, bore, BoolOp::Subtract);
                    let tube = app.selected.unwrap_or(tube);
                    let all = [
                        (first, how(Kind::Bend, 90.0, middle)),
                        (bar(app, [28.0, 0.0, 0.0]), how(Kind::Twist, 180.0, middle)),
                        (bar(app, [56.0, 0.0, 0.0]), how(Kind::Taper, 0.4, middle)),
                        (tube, how(Kind::Bend, 135.0, [0.0; 3])),
                        (
                            bar(app, [112.0, 0.0, 0.0]),
                            how(Kind::Stretch, 80.0, middle),
                        ),
                    ];
                    for (id, how) in all {
                        if let Some(b) = app.bodies.iter_mut().find(|b| b.id == id) {
                            let geom = b.geom.clone();
                            b.geom = Geometry::FaceEdit {
                                base: std::sync::Arc::new(crate::model::Operand {
                                    geom,
                                    xf: nurbix_brep::Xform::IDENTITY,
                                }),
                                edit: crate::model::FaceEdit::Flex(how),
                            };
                            b.rev += 1;
                        }
                    }
                    app.selected = None;
                    app.camera.set_view(-50.0, 20.0);
                    app.fit_view();
                }
            }
            (_, Some(d)) if d.starts_with("wrap") => {
                // a jar with a word raised from its wall and a row of dots sunk into it;
                // wrap-sketch: the sketch of the word open; wrap-ui: the bare jar, its wall picked
                let jar = app.add(Geometry::Cylinder { r: 36.0, h: 80.0 }, [0.0; 3]);
                app.camera.set_view(-60.0, 22.0);
                let word = |sk: &mut nurbix_solver::Sketch, text: &str, h: f64, at: [f64; 2]| {
                    let font = crate::text::fonts().first();
                    let made = font.and_then(|f| {
                        let data = crate::text::font_data(f).ok()?;
                        crate::text::outlines(&data, f.index, text, h, at).ok()
                    });
                    crate::text::add_to_sketch(sk, &made.unwrap_or_default(), 1e-6);
                };
                let dots = |sk: &mut nurbix_solver::Sketch| {
                    for k in 0..9 {
                        let c = sk.add_point(12.0 * (k as f64 - 4.0), -14.0);
                        sk.add_circle(c, 3.5);
                    }
                };
                let steps: &[(super::palette::Cmd, bool)] = match d {
                    "wrap-ui" => &[],
                    "wrap-sketch" => &[(super::palette::Cmd::SketchBoss, true)],
                    _ => &[
                        (super::palette::Cmd::SketchBoss, true),
                        (super::palette::Cmd::SketchCut, false),
                    ],
                };
                let mut on = jar;
                let wall = |app: &mut NurbixApp, on: u64| {
                    refresh_cache(&app.bodies, &mut app.cache);
                    let part = app.cache.get(on).and_then(|c| c.part.clone());
                    let at = nurbix_nurbs::Vec3::new(18.0, -31.0, 40.0);
                    let round = |f: &nurbix_brep::Face| matches!(f.surface, nurbix_brep::Surface::Cylinder { radius, .. } if (radius - 36.0).abs() < 1e-9);
                    let face = part.as_ref().and_then(|p| p.faces.iter().position(round));
                    app.selected = Some(on);
                    app.selected_face = face.map(|f| (on, f));
                    app.face_hit = Some(at * (36.0 / 31.0f64.hypot(18.0)));
                    app.face_hit = app.face_hit.map(|p| nurbix_nurbs::Vec3 { z: 40.0, ..p });
                };
                wall(app, on);
                for (cmd, text) in steps {
                    app.run_cmd(*cmd);
                    if let Some(s) = &mut app.sketch {
                        match text {
                            true => word(&mut s.data.sk, "NURBIX", 18.0, [-36.0, 2.0]),
                            false => dots(&mut s.data.sk),
                        }
                        s.op = SketchOp::Wrap { depth: 2.0 };
                    }
                    if d != "wrap-sketch" {
                        app.finish_sketch();
                        on = app.selected.unwrap_or(on);
                        wall(app, on);
                    }
                }
                app.fit_view();
            }
            (_, Some(d)) if d.starts_with("split-faces") => {
                // a block whose top is split along a ring, the whole then by a plane;
                // split-faces-ui: a plain block with its top picked
                let size = Geometry::Box {
                    sx: 80.0,
                    sy: 50.0,
                    sz: 20.0,
                };
                let id = app.add(size, [0.0; 3]);
                refresh_cache(&app.bodies, &mut app.cache);
                let part = app.cache.get(id).and_then(|c| c.part.clone());
                let top = part.as_ref().and_then(|p| {
                    let up =
                        |i: &usize| crate::seat::plane_of(p, *i).is_some_and(|(_, n)| n.z > 0.99);
                    (0..p.faces.len()).find(up)
                });
                app.selected = Some(id);
                app.selected_face = top.map(|f| (id, f));
                app.fit_view();
                if d != "split-faces-ui" {
                    app.run_cmd(super::palette::Cmd::SketchSplit);
                    if let Some(s) = &mut app.sketch {
                        let f = s.data.plane.frame();
                        let q = nurbix_nurbs::Vec3::new(28.0, 25.0, 20.0) - f.o;
                        let c = s.data.sk.add_point(q.dot(f.x), q.dot(f.y));
                        s.data.sk.add_circle(c, 12.0);
                    }
                    app.finish_sketch();
                    if let Some(id) = app.selected {
                        let cut = SplitDialog {
                            plane: 0,
                            at: 55.0,
                            keep: 3,
                        };
                        app.apply_split(id, cut, None);
                    }
                }
            }
            (_, Some(d)) if d.starts_with("sketch-diagnose") => {
                // a rectangle held twice over (a parallel the horizontals already give) and,
                // with "-conflict", given a second width that cannot hold; a hole whose height
                // is not given stays free
                use nurbix_solver::Constraint as K;
                let mut data = SketchData::new(SketchPlane::Xy);
                let sk = &mut data.sk;
                let p = [
                    sk.add_point(0.2, -0.1),
                    sk.add_point(7.0, 0.3),
                    sk.add_point(7.3, 4.0),
                    sk.add_point(-0.2, 4.4),
                ];
                let l: Vec<nurbix_solver::Line> =
                    (0..4).map(|i| sk.add_line(p[i], p[(i + 1) % 4])).collect();
                sk.add_constraint(K::Fixed(p[0], [0.0, 0.0]));
                sk.add_constraint(K::Horizontal(p[0], p[1]));
                sk.add_constraint(K::Vertical(p[1], p[2]));
                sk.add_constraint(K::Horizontal(p[2], p[3]));
                sk.add_constraint(K::Vertical(p[3], p[0]));
                sk.add_constraint(K::HorizontalDistance(p[0], p[1], 80.0));
                sk.add_constraint(K::VerticalDistance(p[1], p[2], 50.0));
                sk.add_constraint(K::Parallel(l[0], l[2]));
                if d.ends_with("-conflict") {
                    sk.add_constraint(K::Distance(p[2], p[3], 70.0));
                }
                if d.ends_with("-reference") {
                    let r = sk.add_constraint(K::Distance(p[0], p[2], 0.0));
                    sk.set_reference(r, true);
                }
                let c = sk.add_point(30.0, 25.0);
                let hole = sk.add_circle(c, 8.0);
                sk.add_constraint(K::Radius(hole, 8.0));
                sk.add_constraint(K::HorizontalDistance(p[0], c, 30.0));
                let _ = sk.solve();
                let mut s = SketchSession::new(data, None, SketchOp::Extrude { depth: 12.0 });
                s.set_status();
                app.sketch = Some(s);
            }
            (_, Some("sketch-g2")) => {
                // a line, a spline and an arc: the spline meeting both with the same tangent
                // and curvature, its comb shown
                use nurbix_solver::{Geo, SplineEnd};
                let mut data = SketchData::new(SketchPlane::Xy);
                let sk = &mut data.sk;
                let (a, b) = (sk.add_point(0.0, 0.0), sk.add_point(30.0, 0.0));
                let l = sk.add_line(a, b);
                let (c0, s0, e0) = (
                    sk.add_point(70.0, 30.0),
                    sk.add_point(70.0, 15.0),
                    sk.add_point(85.0, 30.0),
                );
                let arc = sk.add_arc(c0, s0, e0);
                let (q1, q2) = (sk.add_point(45.0, 4.0), sk.add_point(58.0, 13.0));
                let s = sk.add_spline(vec![b, q1, q2, s0]);
                sk.set_spline_end(s, 0, SplineEnd::Curvature(Geo::Line(l)));
                sk.set_spline_end(s, 1, SplineEnd::Curvature(Geo::Arc(arc)));
                let mut s = SketchSession::new(data, None, SketchOp::Extrude { depth: 5.0 });
                s.combs = true;
                s.set_status();
                app.sketch = Some(s);
            }
            (_, Some("sketch-pattern")) => {
                // a flange sketch: six holes repeated round the centre, and a notch mirrored
                // across a construction line
                use crate::sketch::{mirror_entities, pattern_entities};
                let mut d = SketchData::new(SketchPlane::Xy);
                let sk = &mut d.sk;
                let o = sk.add_point(0.0, 0.0);
                sk.add_circle(o, 30.0);
                let h = sk.add_point(22.0, 0.0);
                let hole = sk.add_circle(h, 3.0);
                let turn = |q: [f64; 2], k: usize| {
                    let t = std::f64::consts::TAU * k as f64 / 6.0;
                    [
                        q[0] * t.cos() - q[1] * t.sin(),
                        q[0] * t.sin() + q[1] * t.cos(),
                    ]
                };
                let holes = crate::sketch::Curves {
                    circles: vec![hole],
                    ..Default::default()
                };
                let _ = pattern_entities(sk, &holes, 6, &turn);
                let (a, b) = (sk.add_point(0.0, -36.0), sk.add_point(0.0, 36.0));
                let axis = sk.add_line(a, b);
                sk.set_construction(nurbix_solver::Geo::Line(axis), true);
                let p: Vec<_> = [[4.0, 8.0], [12.0, 8.0], [8.0, 14.0]]
                    .iter()
                    .map(|q| sk.add_point(q[0], q[1]))
                    .collect();
                let notch: Vec<_> = (0..3).map(|i| sk.add_line(p[i], p[(i + 1) % 3])).collect();
                let notch = crate::sketch::Curves {
                    lines: notch,
                    ..Default::default()
                };
                let _ = mirror_entities(sk, &notch, axis);
                let _ = sk.solve();
                app.sketch = Some(SketchSession::new(
                    d,
                    None,
                    SketchOp::Extrude { depth: 6.0 },
                ));
            }
            (_, Some(d)) if d == "spline" || d == "spline-ui" => {
                // a cam: a closed spline through six points with an elliptic hole, extruded
                let mut data = SketchData::new(SketchPlane::Xy);
                let sk = &mut data.sk;
                let p: Vec<_> = [
                    [30.0, 0.0],
                    [18.0, 16.0],
                    [-4.0, 18.0],
                    [-16.0, 6.0],
                    [-14.0, -10.0],
                    [10.0, -16.0],
                ]
                .iter()
                .map(|q| sk.add_point(q[0], q[1]))
                .collect();
                let mut ring = p.clone();
                ring.push(p[0]);
                sk.add_spline(ring);
                let (c, m) = (sk.add_point(2.0, 0.0), sk.add_point(10.0, 3.0));
                sk.add_ellipse(c, m, 4.0);
                let session = SketchSession::new(data, None, SketchOp::Extrude { depth: 8.0 });
                app.sketch = Some(session);
                if d == "spline" {
                    app.finish_sketch();
                    app.camera.dist = 110.0;
                    app.camera.set_view(-60.0, 35.0);
                }
            }
            (_, Some(d)) if d == "holes" || d == "holes-ui" => {
                // a block with a hole of each kind: M6 clearance, M8 counterbored, M8
                // countersunk (through), M8 tapped 10 deep; holes-ui opens the Hole window on
                // the top face
                use crate::hole::{Fit, HoleKind, HoleSpec, SIZES};
                use nurbix_nurbs::Vec3;
                let mut body = app.add(
                    Geometry::Box {
                        sx: 80.0,
                        sy: 50.0,
                        sz: 20.0,
                    },
                    [0.0; 3],
                );
                let k = |n: &str| SIZES.iter().position(|s| s.name == n).unwrap_or(0);
                let holes = [
                    (HoleKind::Simple, "M6", None, 12.0),
                    (HoleKind::Counterbore, "M8", None, 30.0),
                    (HoleKind::Countersink, "M8", None, 50.0),
                    (HoleKind::Tapped, "M8", Some(10.0), 68.0),
                ];
                for (kind, size, depth, x) in holes {
                    let h = HoleSpec::standard(kind, k(size), Fit::Normal, depth, 400.0);
                    let data = h.sketch(
                        Vec3::new(x, 25.0, 20.0),
                        Vec3::new(0.0, 0.0, 1.0),
                        Vec3::new(1.0, 0.0, 0.0),
                    );
                    let tool = app.add(
                        Geometry::Sketch {
                            data: Arc::new(data),
                            op: crate::hole::OP,
                        },
                        [0.0; 3],
                    );
                    app.combine(body, tool, BoolOp::Subtract);
                    body = app.bodies.last().map_or(body, |b| b.id);
                }
                app.selected = Some(body);
                app.camera.set_view(-50.0, 35.0);
                app.fit_view();
                if d == "holes-ui" {
                    refresh_cache(&app.bodies, &mut app.cache);
                    let top = app.bodies.iter().find(|b| b.id == body).and_then(|b| {
                        let built = app.cache.get(body)?;
                        let n = built.part.as_ref()?.faces.len();
                        (0..n).find(|&f| {
                            matches!(face_plane(b, built, f),
                                Some(SketchPlane::Custom { origin, normal, .. })
                                    if normal[2] > 0.99 && (origin[2] - 20.0).abs() < 1e-6)
                        })
                    });
                    app.selected_face = top.map(|f| (body, f));
                    app.face_hit = Some(Vec3::new(40.0, 10.0, 20.0));
                    app.open_hole();
                }
            }
            (_, Some(d))
                if d == "feature-pattern"
                    || d == "feature-pattern-ui"
                    || d == "standard-parts"
                    || d == "standard-parts-ui" =>
            {
                // a plate with an M6 hole repeated six times about its middle and a pocket
                // mirrored across it; feature-pattern-ui opens the window
                use crate::hole::{Fit, HoleKind, HoleSpec, SIZES};
                use crate::pattern::PatternKind;
                use nurbix_nurbs::Vec3;
                let mut body = app.add(
                    Geometry::Box {
                        sx: 120.0,
                        sy: 80.0,
                        sz: 10.0,
                    },
                    [0.0; 3],
                );
                let m6 = SIZES.iter().position(|s| s.name == "M6").unwrap_or(0);
                let hole = HoleSpec::standard(HoleKind::Simple, m6, Fit::Normal, None, 200.0);
                let up = Vec3::new(0.0, 0.0, 1.0);
                let x = Vec3::new(1.0, 0.0, 0.0);
                let mut pocket = SketchData::new(SketchPlane::Custom {
                    origin: [0.0, 0.0, 10.0],
                    normal: [0.0, 0.0, 1.0],
                    x: [1.0, 0.0, 0.0],
                });
                let p: Vec<_> = [[10.0, 30.0], [30.0, 30.0], [30.0, 50.0], [10.0, 50.0]]
                    .iter()
                    .map(|q| pocket.sk.add_point(q[0], q[1]))
                    .collect();
                for i in 0..4 {
                    pocket.sk.add_line(p[i], p[(i + 1) % 4]);
                }
                let tools = [
                    (
                        hole.sketch(Vec3::new(85.0, 40.0, 10.0), up, x),
                        crate::hole::OP,
                    ),
                    (pocket, SketchOp::Extrude { depth: -5.0 }),
                ];
                for (data, op) in tools {
                    let tool = app.add(
                        Geometry::Sketch {
                            data: Arc::new(data),
                            op,
                        },
                        [0.0; 3],
                    );
                    app.combine(body, tool, BoolOp::Subtract);
                    body = app.bodies.last().map_or(body, |b| b.id);
                }
                let kinds = [
                    (
                        1,
                        PatternKind::Circular {
                            point: [60.0, 40.0, 0.0],
                            dir: [0.0, 0.0, 1.0],
                            angle: 360.0,
                            count: 6.0,
                        },
                    ),
                    (
                        2,
                        PatternKind::Mirror {
                            point: [60.0, 0.0, 0.0],
                            normal: [1.0, 0.0, 0.0],
                        },
                    ),
                ];
                for (seed, kind) in kinds {
                    app.apply_feature_pattern(body, seed, kind);
                }
                app.selected = Some(body);
                app.camera.set_view(-50.0, 40.0);
                app.fit_view();
                if d == "feature-pattern-ui" {
                    app.open_feature_pattern();
                }
                if d == "standard-parts" || d == "standard-parts-ui" {
                    // pick the wall of the first hole: an M6 bolt, washer and nut in all six
                    refresh_cache(&app.bodies, &mut app.cache);
                    let wall = app.cache.get(body).and_then(|c| {
                        c.part.as_ref()?.faces.iter().position(|f| {
                            matches!(f.surface, nurbix_brep::Surface::Cylinder { radius, .. }
                                if (radius - 3.3).abs() < 1e-9)
                        })
                    });
                    app.selected_face = wall.map(|f| (body, f));
                    app.demo_face = app.selected_face;
                    if d == "standard-parts" {
                        use crate::fastener::FastenerKind as K;
                        app.demo_fill_holes(&[K::Washer, K::HexBolt, K::HexNut]);
                        app.camera.set_view(-35.0, -25.0);
                        app.fit_view();
                    } else {
                        app.open_standard_part();
                    }
                }
            }
            (_, Some(d @ ("part-shelf" | "part-shelf-threads"))) => {
                // every standard part once, in M8 or as near as it comes, in rows of eight
                use crate::fastener::{Fastener, FastenerKind, Form};
                for (i, kind) in FastenerKind::all().enumerate() {
                    let sizes = kind.sizes();
                    let off = |s: &str| {
                        let d = Fastener::new(kind, s, 1.0).dims();
                        d.map_or(f64::MAX, |d| (d.d - 8.0).abs())
                    };
                    let size = sizes.iter().min_by(|a, b| off(a).total_cmp(&off(b)));
                    let mut part = Fastener::new(kind, size.copied().unwrap_or("M8"), 25.4);
                    if d == "part-shelf-threads" && kind.has_thread() {
                        part.form = Form::Threaded;
                    }
                    let (row, at) = (i / 8, i % 8);
                    let place = [26.0 * at as f64, 44.0 * -(row as f64), 0.0];
                    let name = part.name();
                    let id = app.add(Geometry::Fastener(part), place);
                    if let Some(b) = app.bodies.iter_mut().find(|b| b.id == id) {
                        (b.name, b.color) = (name, [0.62, 0.64, 0.68]);
                        // (heads up and towards the eye)
                        b.rot = [-25.0, 0.0, 0.0];
                    }
                }
                app.selected = None;
                app.camera.set_view(-90.0, 48.0);
                app.fit_view();
            }
            (_, Some("tolerance-chain")) => app.chain_demo(),
            (_, Some("changes")) => app.changes_demo(),
            (_, Some(d)) if d.starts_with("gears") || d.starts_with("element") => {
                app.elements_demo(d)
            }
            (_, Some(d)) if d == "knit" || d == "knit-done" => {
                // a box's six faces as surface bodies of their own: the Knit window, or knit
                let cube = nurbix_brep::primitives::box_part(40.0, 30.0, 20.0);
                for (i, f) in cube.faces.iter().enumerate() {
                    let sheet = nurbix_brep::Part {
                        name: tf!("Sheet {}", i + 1),
                        faces: vec![f.clone()],
                        ..Default::default()
                    }
                    .transformed(&nurbix_brep::Xform::IDENTITY);
                    let id = app.add(Geometry::Brep(Arc::new(sheet)), [0.0; 3]);
                    if let Some(b) = app.bodies.iter_mut().find(|b| b.id == id) {
                        b.name = tf!("Sheet {}", i + 1);
                    }
                }
                app.camera.set_view(-50.0, 30.0);
                app.fit_view();
                app.open_knit();
                if d == "knit-done" {
                    if let Some(k) = app.knit_dialog.take() {
                        app.apply_knit(&k);
                    }
                }
            }
            (_, Some(d)) if d.starts_with("components") => app.demo_components(d),
            (_, Some(d)) if d.starts_with("part-data") => {
                // what is written about the parts of the flange joints: in the inspector, in
                // the bill of materials ("part-data-list"), on a drawing ("part-data-sheet")
                use crate::card::DESCRIPTION;
                app.demo_components("components");
                for b in app.bodies.iter_mut() {
                    b.density = 7.85e-3;
                    if let Geometry::Fastener(f) = &b.geom {
                        b.name = f.name();
                    }
                }
                app.settle_components();
                let lines = crate::model::bom_tree(&app.bodies, |_| None);
                crate::assembly::number_lines(&mut app.bodies, &lines, "FJ-101");
                for (_, l) in &lines {
                    let text = match l.name.as_str() {
                        n if n == tr("Flange joint") => tr("Bolted joint DN 50"),
                        n if n.starts_with("ISO") => "8.8",
                        n if n == tr("Bolt set") => "",
                        _ => tr("S235, turned"),
                    };
                    let m = &mut app.bodies;
                    crate::assembly::write_field(m, l.def, &l.bodies, DESCRIPTION, text);
                    if l.name.starts_with("ISO") {
                        let (name, text) = (tr("Coating"), tr("zinc"));
                        crate::assembly::write_field(m, l.def, &l.bodies, name, text);
                    }
                }
                app.settle_components();
                app.bom_open = d == "part-data-list";
                app.drawing_open = d == "part-data-sheet";
            }
            (_, Some(d)) if d.starts_with("cam-curve") => {
                // a cam by its formula, made a solid that follows it; cam-curve-ui: the curve
                // with the window open
                use crate::derived::{Curve, Make, Source};
                let cam = crate::equation::READY.len() - 1;
                let eq = Box::new(crate::equation::Equation::ready(cam));
                let curve = app.add(
                    Geometry::Linked {
                        from: Vec::new(),
                        make: Make::Wires(crate::derived::Wires::Equation(eq)),
                    },
                    [0.0; 3],
                );
                app.selected = Some(curve);
                if d == "cam-curve" {
                    refresh_cache(&app.bodies, &mut app.cache);
                    if let Some(b) = app.bodies.iter().find(|b| b.id == curve) {
                        let make = Make::Sheet {
                            curves: vec![Curve::Edge {
                                from: 0,
                                edge: nurbix_brep::EdgeRef::index(0),
                            }],
                            dir: None,
                            from: 0.0,
                            to: 8.0,
                            solid: true,
                        };
                        let from = vec![Source::new(b, nurbix_brep::Xform::IDENTITY)];
                        let id = app.add(Geometry::Linked { from, make }, [0.0; 3]);
                        app.selected = Some(id);
                    }
                }
                app.camera.set_view(-60.0, 35.0);
                app.fit_view();
                if d == "cam-curve-ui" {
                    app.run_cmd(super::palette::Cmd::SurfSheet);
                }
            }
            (_, Some("curve-points")) => {
                app.demo_curves(false);
                app.wire_wanted = app
                    .bodies
                    .iter()
                    .find(|b| b.visible && b.geom.is_curves())
                    .map(|b| b.id);
            }
            (_, Some(d)) if d.starts_with("sweep-along") => app.demo_along(d.ends_with("-ui")),
            (_, Some(d)) if d == "comb" || d == "joins" => app.demo_quality(d),
            (_, Some(d)) if d == "curves" || d == "curves-ui" => app.demo_curves(d == "curves-ui"),
            (_, Some(d)) if d == "loft-sections" || d == "loft-sections-ui" => {
                app.demo_loft_sections(d == "loft-sections-ui")
            }
            (_, Some(d)) if d == "on-plane" || d == "on-plane-ui" => {
                app.demo_on_plane(d == "on-plane-ui")
            }
            (_, Some(d)) if d == "on-face" || d == "on-face-ui" => {
                app.demo_on_face(d == "on-face-ui")
            }
            (_, Some(d)) if d == "linked" || d == "mirror-tool" => {
                app.demo_linked(d == "mirror-tool")
            }
            (_, Some(d)) if d == "parameters" || d == "parameters-bound" => {
                // a plate w × d × t with a hole through its middle and a peg in that, sizes
                // and places all from Edit ▸ Parameters; NURBIX_W sets w
                let w = std::env::var("NURBIX_W").unwrap_or_else(|_| "60".into());
                app.settings.parameters = [
                    ("w", w.as_str()),
                    ("d", "w * 2 / 3"),
                    ("t", "8"),
                    ("hole", "w / 8"),
                ]
                .iter()
                .map(|(n, e)| (n.to_string(), e.to_string()))
                .collect();
                let bind = |body: u64, field: &str, expr: &str| crate::doc::Binding {
                    body,
                    at: vec![0],
                    field: field.into(),
                    expr: expr.into(),
                };
                let plate = app.add(
                    Geometry::Box {
                        sx: 1.0,
                        sy: 1.0,
                        sz: 1.0,
                    },
                    [0.0; 3],
                );
                app.settings.bindings.extend([
                    bind(plate, "Length X", "w"),
                    bind(plate, "Length Y", "d"),
                    bind(plate, "Length Z", "t"),
                ]);
                let mut sketch = SketchData::new(SketchPlane::Xy);
                let o = sketch.sk.add_point(0.0, 0.0);
                let c = sketch.sk.add_point(30.0, 20.0);
                let circle = sketch.sk.add_circle(c, 5.0);
                sketch
                    .sk
                    .add_constraint(nurbix_solver::Constraint::Fixed(o, [0.0, 0.0]));
                for (k, e) in [
                    (
                        nurbix_solver::Constraint::HorizontalDistance(o, c, 30.0),
                        "w / 2",
                    ),
                    (
                        nurbix_solver::Constraint::VerticalDistance(o, c, 20.0),
                        "d / 2",
                    ),
                    (nurbix_solver::Constraint::Radius(circle, 5.0), "hole"),
                ] {
                    let i = sketch.sk.add_constraint(k);
                    sketch.sk.set_expr(i, Some(e.into()));
                }
                let tool = app.add(
                    Geometry::Sketch {
                        data: Arc::new(sketch),
                        op: SketchOp::Extrude { depth: 10.0 },
                    },
                    [0.0, 0.0, -1.0],
                );
                app.settings.bindings.push(bind(tool, "Depth", "t + 2"));
                app.combine(plate, tool, BoolOp::Subtract);
                let peg = app.add(Geometry::Cylinder { r: 1.0, h: 1.0 }, [0.0; 3]);
                let own = |field: &str, expr: &str| crate::doc::Binding {
                    at: Vec::new(),
                    ..bind(peg, field, expr)
                };
                app.settings.bindings.extend([
                    bind(peg, "Radius", "hole - 0.5"),
                    bind(peg, "Height", "3 * t"),
                    own("Position X", "w / 2"),
                    own("Position Y", "d / 2"),
                ]);
                app.apply_parameters();
                app.selected = Some(peg);
                app.params_open = d == "parameters";
                app.camera.set_view(-60.0, 30.0);
                app.fit_view();
            }
            (_, Some("own-curved")) => {
                // features on a shaft and on a ball: square to them, down to them all round
                use crate::model::FaceEdit;
                use crate::own::{find, Placed};
                let put = |geom: &Geometry, name: &str, at: Vec3| {
                    let part = geom.part()?;
                    let near = |i: &usize| {
                        let q = crate::seat::touching(&part, *i, at);
                        q.map_or(f64::MAX, |q| (q.0 - at).length())
                    };
                    let face = (0..part.faces.len()).min_by(|a, b| near(a).total_cmp(&near(b)))?;
                    let p = Placed::on(find(name).ok()?, None, &part, face, at, None).ok()?;
                    Some(Geometry::FaceEdit {
                        base: Arc::new(Operand {
                            geom: geom.clone(),
                            xf: nurbix_brep::Xform::IDENTITY,
                        }),
                        edit: FaceEdit::Placed(Arc::new(p)),
                    })
                };
                let mut shaft = Geometry::Cylinder { r: 14.0, h: 80.0 };
                for (name, turn, z) in [
                    ("standoff", 0.0f64, 14.0),
                    ("standoff", 50.0, 14.0),
                    ("standoff", 25.0, 34.0),
                    ("keyhole", 25.0, 58.0),
                ] {
                    let (s, c) = turn.to_radians().sin_cos();
                    let at = Vec3::new(14.0 * c, 14.0 * s, z);
                    shaft = put(&shaft, name, at).unwrap_or(shaft);
                }
                app.add(shaft, [0.0; 3]);
                let mut ball = Geometry::Sphere { r: 26.0 };
                for d in [[0.7, 0.1, 0.7], [0.5, 0.8, 0.35], [0.95, -0.2, 0.0]] {
                    let d = Vec3::new(d[0], d[1], d[2]);
                    let at = d * (26.0 / d.length());
                    ball = put(&ball, "standoff", at).unwrap_or(ball);
                }
                app.add(ball, [20.0, 70.0, 30.0]);
                app.camera.set_view(25.0, 25.0);
                app.fit_view();
            }
            (_, Some("own")) => {
                // a plate with two features on it, a third being placed
                use crate::model::FaceEdit;
                use crate::own::{find, Placed};
                let mut geom = Geometry::Box {
                    sx: 90.0,
                    sy: 60.0,
                    sz: 6.0,
                };
                let put = |geom: &Geometry, name: &str, at: [f64; 3]| {
                    let part = geom.part()?;
                    let top = (0..part.faces.len())
                        .find(|&i| nurbix_brep::naming::face_middle(&part.faces[i]).z > 5.99)?;
                    let at = Vec3::new(at[0], at[1], at[2]);
                    let p = Placed::on(find(name).ok()?, None, &part, top, at, None).ok()?;
                    Some(Geometry::FaceEdit {
                        base: Arc::new(Operand {
                            geom: geom.clone(),
                            xf: nurbix_brep::Xform::IDENTITY,
                        }),
                        edit: FaceEdit::Placed(Arc::new(p)),
                    })
                };
                for (name, at) in [
                    ("standoff", [12.0, 12.0, 6.0]),
                    ("keyhole", [75.0, 35.0, 6.0]),
                ] {
                    geom = put(&geom, name, at).unwrap_or(geom);
                }
                let id = app.add(geom, [0.0; 3]);
                refresh_cache(&app.bodies, &mut app.cache);
                let part = app.cache.get(id).and_then(|c| c.part.clone());
                let top = part.and_then(|p| {
                    (0..p.faces.len()).find(|&i| {
                        let m = nurbix_brep::naming::face_middle(&p.faces[i]);
                        (m.z - 6.0).abs() < 1e-6 && p.faces[i].loops.len() > 1
                    })
                });
                app.selected_face = top.map(|f| (id, f));
                app.face_hit = Some(Vec3::new(42.0, 30.0, 6.0));
                app.camera.set_view(-60.0, 40.0);
                app.fit_view();
                app.open_own();
                app.own_pick("o-ring-groove");
            }
            (_, Some(kind @ ("standoff" | "keyhole" | "o-ring-groove"))) => {
                app.own_sample(kind);
                app.open_own_making();
                app.fit_view();
            }
            (_, Some("rules")) => {
                // the toleranced plate with a hole too near its side, a rod beside it
                let plate = app.add(
                    Geometry::Box {
                        sx: 60.0,
                        sy: 40.0,
                        sz: 8.0,
                    },
                    [0.0; 3],
                );
                let hole = app.add(Geometry::Cylinder { r: 5.0, h: 20.0 }, [54.0, 20.0, -5.0]);
                app.combine(plate, hole, BoolOp::Subtract);
                if let Some(b) = app.bodies.last_mut() {
                    b.name = "Plate".into();
                    b.density = 2.7e-3;
                }
                let rod = app.add(Geometry::Cylinder { r: 4.0, h: 30.0 }, [20.0, 47.0, 0.0]);
                if let Some(b) = app.bodies.iter_mut().find(|b| b.id == rod) {
                    b.name = "Rod".into();
                }
                let rule = |name: &str, holds: &str, advice: &str| crate::rules::Rule {
                    name: name.into(),
                    holds: holds.into(),
                    advice: advice.into(),
                    mild: false,
                };
                app.settings.rules = vec![
                    rule("Walls", "wall(\"Plate\") >= 2", "Move the hole in"),
                    rule("Weight", "mass(\"Plate\") <= 60", ""),
                    rule(
                        "Room for the rod",
                        "gap(\"Plate\", \"Rod\") >= 5",
                        "Move the rod out",
                    ),
                    rule("Screw", "hole(\"Plate\") >= 9", ""),
                ];
                app.rules.open = true;
                app.selected = app.bodies.iter().find(|b| b.name == "Plate").map(|b| b.id);
                app.camera.set_view(-60.0, 40.0);
                app.fit_view();
            }
            (_, Some(kind @ ("family" | "family-table"))) => {
                app.hex_bolt();
                app.family.open = kind == "family-table";
                app.camera.set_view(-60.0, 20.0);
                app.fit_view();
            }
            (_, Some("references")) => {
                // a block, a plane 30 above XY with a disc sketched on it, a plane turned 45°
                // about X and an axis
                use nurbix_nurbs::Vec3;
                app.add(
                    Geometry::Box {
                        sx: 40.0,
                        sy: 30.0,
                        sz: 10.0,
                    },
                    [0.0; 3],
                );
                let (z, x) = (Vec3::new(0.0, 0.0, 1.0), Vec3::new(1.0, 0.0, 0.0));
                let made = [
                    ("Plane 1", RefKind::offset_plane(Vec3::ZERO, z, x, 30.0)),
                    ("Plane 2", RefKind::turned_plane(z, x, Vec3::ZERO, x, 45.0)),
                    (
                        "Axis 1",
                        RefKind::axis_through(
                            Vec3::new(40.0, 0.0, 0.0),
                            Vec3::new(40.0, 30.0, 0.0),
                        ),
                    ),
                ];
                for (name, kind) in made {
                    if let Some(kind) = kind {
                        app.settings.references.push(RefGeom {
                            id: crate::place::new_id(&app.settings.references),
                            from: None,
                            name: name.into(),
                            kind,
                            visible: true,
                        });
                    }
                }
                if let Some(plane) = app.settings.references[0].kind.sketch_plane() {
                    let mut d = SketchData::new(plane);
                    let c = d.sk.add_point(20.0, 15.0);
                    d.sk.add_circle(c, 8.0);
                    app.sketch = Some(SketchSession::new(
                        d,
                        None,
                        SketchOp::Extrude { depth: 5.0 },
                    ));
                    app.finish_sketch();
                }
                app.selected = None;
                app.camera.target = Vec3::new(20.0, 15.0, 15.0);
                app.camera.dist = 160.0;
                app.camera.set_view(-55.0, 25.0);
            }
            // the same box rounded by arcs and with the faces' curvature running on
            (_, Some("fillet_smooth")) => {
                for (k, smooth) in [false, true].into_iter().enumerate() {
                    let at = [44.0 * k as f64, 0.0, 0.0];
                    let id = app.add(
                        Geometry::Box {
                            sx: 30.0,
                            sy: 30.0,
                            sz: 20.0,
                        },
                        at,
                    );
                    app.selected_edge = None;
                    (0..12).for_each(|e| app.toggle_edge(id, e));
                    app.apply_round(crate::model::Rounding {
                        smooth,
                        chain: true,
                        ..crate::model::Rounding::of(8.0, false)
                    });
                }
                app.zebra = true;
                app.fit_view();
            }
            (_, Some("zebra")) => {
                app.add(Geometry::Sphere { r: 20.0 }, [0.0; 3]);
                app.add(
                    Geometry::Torus {
                        major: 30.0,
                        minor: 8.0,
                    },
                    [70.0, 0.0, 0.0],
                );
                app.zebra = true;
                app.fit_view();
            }
            (_, Some("mixedcorner")) => {
                let base = app.add(
                    Geometry::Box {
                        sx: 20.0,
                        sy: 20.0,
                        sz: 8.0,
                    },
                    [0.0; 3],
                );
                let tower = app.add(
                    Geometry::Box {
                        sx: 8.0,
                        sy: 8.0,
                        sz: 8.0,
                    },
                    [4.0, 4.0, 8.0],
                );
                app.apply_boolean(base, tower, BoolOp::Union);
                let id = app.selected.unwrap_or(base);
                app.selected_corner = Some((id, [12.0, 4.0, 8.0]));
                app.apply_corner(1.5);
                app.selected = None;
                app.selected_corner = None;
                app.camera.target = nurbix_nurbs::Vec3::new(12.0, 4.0, 8.0);
                app.camera.dist = 14.0;
                app.camera.set_view(-60.0, 35.0);
            }
            (_, Some("drawing")) => {
                // a plate with a hole and the Drawing window of its tolerance values
                let plate = app.add(
                    Geometry::Box {
                        sx: 60.0,
                        sy: 40.0,
                        sz: 10.0,
                    },
                    [0.0; 3],
                );
                let hole = app.add(Geometry::Cylinder { r: 6.0, h: 30.0 }, [30.0, 20.0, -10.0]);
                app.apply_boolean(plate, hole, BoolOp::Subtract);
                app.selected = None;
                app.drawing_open = true;
                // a section through the hole, a filled title block, one dimension moved
                let d = &mut app.settings.drawing.sheets[0];
                use nurbix_mesh::drawing::{Drawn, Section, Shown};
                d.views
                    .push(Shown::new("A", Drawn::Section(Section::default())));
                d.title.title = "Plate".into();
                d.title.drawn_by = "Nurbix".into();
                d.title.number = "NX-001".into();
                d.edits.push(nurbix_mesh::drawing::Edit {
                    view: "Front".into(),
                    key: "H60#0".into(),
                    hidden: false,
                    shift: -8.0,
                });
                app.camera.target = nurbix_nurbs::Vec3::new(30.0, 20.0, 5.0);
                app.camera.dist = 140.0;
                app.camera.set_view(-50.0, 30.0);
            }
            (_, Some(name @ ("drawing-check" | "drawing-print"))) => {
                // a plate with holes, one callout and one place hidden, looked over
                let mut plate = app.add(
                    Geometry::Box {
                        sx: 60.0,
                        sy: 40.0,
                        sz: 10.0,
                    },
                    [0.0; 3],
                );
                for (x, y, r) in [(15.0, 12.0, 4.0), (45.0, 12.0, 4.0), (30.0, 28.0, 6.0)] {
                    let hole = app.add(Geometry::Cylinder { r, h: 30.0 }, [x, y, -10.0]);
                    app.apply_boolean(plate, hole, BoolOp::Subtract);
                    plate = app.bodies.last().map_or(plate, |b| b.id);
                }
                app.selected = None;
                app.drawing_open = true;
                let d = &mut app.settings.drawing.sheets[0];
                d.title.title = "Plate".into();
                for key in ["C2× Ø8 THRU#0", "V28#0"] {
                    d.edits.push(nurbix_mesh::drawing::Edit {
                        view: "Top".into(),
                        key: key.into(),
                        hidden: true,
                        shift: 0.0,
                    });
                }
                match name {
                    "drawing-check" => app.check_drawing(),
                    _ => app.open_print(),
                }
            }
            (_, Some("drawing-aligned")) => {
                // a block with two cross holes, one on an arm 30° off: an aligned section
                let mut block = app.add(
                    Geometry::Box {
                        sx: 40.0,
                        sy: 30.0,
                        sz: 40.0,
                    },
                    [0.0; 3],
                );
                let th = 30f64.to_radians();
                for (x, z) in [
                    (20.0, 8.0),
                    (20.0 + 12.0 * th.sin(), 20.0 + 12.0 * th.cos()),
                ] {
                    let hole = app.add(Geometry::Cylinder { r: 3.0, h: 40.0 }, [x, 35.0, z]);
                    if let Some(b) = app.bodies.iter_mut().find(|b| b.id == hole) {
                        b.rot = [90.0, 0.0, 0.0];
                    }
                    app.apply_boolean(block, hole, BoolOp::Subtract);
                    block = app.bodies.last().map_or(block, |b| b.id);
                }
                app.selected = None;
                app.drawing_open = true;
                use nurbix_mesh::drawing::{Drawn, Section, Shown};
                let cut = Section {
                    at: Some(20.0),
                    bend: Some([20.0, 30.0]),
                    ..Section::default()
                };
                app.settings.drawing.sheets[0]
                    .views
                    .push(Shown::new("A", Drawn::Section(cut)));
            }
            (_, Some("drawing-sheets")) => {
                // a plate with a boss and holes: a sheet of the whole, open beside it one of
                // sections and details taken from the first
                use nurbix_mesh::drawing::{Detail, Drawn, Section, Shown, Side};
                let plate = app.add(
                    Geometry::Box {
                        sx: 120.0,
                        sy: 70.0,
                        sz: 14.0,
                    },
                    [0.0; 3],
                );
                let boss = app.add(Geometry::Cylinder { r: 20.0, h: 30.0 }, [60.0, 35.0, 10.0]);
                app.apply_boolean(plate, boss, BoolOp::Union);
                for (x, y, r) in [
                    (60.0, 35.0, 11.0),
                    (15.0, 15.0, 4.5),
                    (105.0, 15.0, 4.5),
                    (15.0, 55.0, 4.5),
                    (105.0, 55.0, 4.5),
                ] {
                    let part = app.bodies.last().map_or(plate, |b| b.id);
                    let hole = app.add(Geometry::Cylinder { r, h: 80.0 }, [x, y, -10.0]);
                    app.apply_boolean(part, hole, BoolOp::Subtract);
                }
                app.selected = None;
                app.drawing_open = true;
                let d = &mut app.settings.drawing;
                d.sheets[0].title.title = "Flange".into();
                d.sheets[0].title.number = "NX-014".into();
                let k = d.add_sheet(0);
                d.sheets[k].name = "Sections".into();
                for drawn in [
                    Drawn::Section(Section {
                        of: Side::Top,
                        horizontal: true,
                        ..Section::default()
                    }),
                    Drawn::Section(Section {
                        of: Side::Top,
                        at: Some(15.0),
                        ..Section::default()
                    }),
                    Drawn::Detail(Detail {
                        of: "Section A-A".into(),
                        centre: [0.62, 0.35],
                        radius: 0.13,
                        ..Detail::default()
                    }),
                    Drawn::Detail(Detail {
                        of: "Top".into(),
                        centre: [0.125, 0.21],
                        radius: 0.1,
                        ..Detail::default()
                    }),
                ] {
                    let letter = d.free_letter();
                    d.sheets[k].views.push(Shown::new(&letter, drawn));
                }
                app.drawing_preview.at = k;
            }
            (_, Some("tolerances")) => app.demo_tolerances(false),
            (_, Some("tolerances-face")) => app.demo_tolerances(true),
            // (the callouts of the model on its drawing)
            // a box with its lid shut, and open in dash and two dots
            (_, Some("drawing-positions")) => {
                use nurbix_mesh::drawing::Other;
                use nurbix_nurbs::Vec3;
                let cube = |sx: f64, sy: f64, sz: f64| Geometry::Box { sx, sy, sz };
                let outer = app.add(cube(90.0, 60.0, 35.0), [0.0; 3]);
                let inner = app.add(cube(82.0, 52.0, 40.0), [4.0, 4.0, 4.0]);
                app.apply_boolean(outer, inner, BoolOp::Subtract);
                let base = app.bodies.last().map_or(outer, |b| b.id);
                let lid = app.add(cube(90.0, 60.0, 5.0), [0.0, 0.0, 35.0]);
                let knob = app.add(Geometry::Cylinder { r: 6.0, h: 12.0 }, [45.0, 12.0, 38.0]);
                app.apply_boolean(lid, knob, BoolOp::Union);
                let of = |id: u64| app.bodies.iter().position(|b| b.id == id);
                let at = (of(base), app.bodies.len().checked_sub(1));
                if let (Some(b), Some(l)) = at {
                    app.bodies[b].name = "Box".into();
                    app.bodies[l].name = "Lid".into();
                    let axis = (Vec3::new(0.0, 60.0, 35.0), Vec3::new(1.0, 0.0, 0.0));
                    let hung = hinge_mated(&app.bodies[l], axis, &app.bodies[b], axis);
                    let (body, shut) = (hung.id, hung.mates[0].gap);
                    app.bodies[l] = hung;
                    solve_mates(&mut app.bodies);
                    let sheet = &mut app.settings.drawing.sheets[0];
                    sheet.title.title = "Box with a lid".into();
                    sheet.others.push(Other {
                        body,
                        mate: 0,
                        value: shut - 110.0,
                    });
                }
                app.selected = None;
                app.drawing_open = true;
            }
            // a plate of holes: their table, and the sheet's revisions
            (_, Some("drawing-tables")) => {
                use nurbix_mesh::drawing::{Revision, Side};
                let plate = app.add(
                    Geometry::Box {
                        sx: 140.0,
                        sy: 90.0,
                        sz: 14.0,
                    },
                    [0.0; 3],
                );
                for (x, y, r, z) in [
                    (12.0, 12.0, 4.5, -10.0),
                    (128.0, 12.0, 4.5, -10.0),
                    (12.0, 78.0, 4.5, -10.0),
                    (128.0, 78.0, 4.5, -10.0),
                    (45.0, 45.0, 11.0, -10.0),
                    (45.0, 45.0, 16.0, 8.0),
                    (80.0, 30.0, 3.0, 4.0),
                    (80.0, 60.0, 3.0, 4.0),
                    (105.0, 30.0, 3.0, 4.0),
                    (105.0, 60.0, 3.0, 4.0),
                ] {
                    let part = app.bodies.last().map_or(plate, |b| b.id);
                    let hole = app.add(Geometry::Cylinder { r, h: 80.0 }, [x, y, z]);
                    app.apply_boolean(part, hole, BoolOp::Subtract);
                }
                app.selected = None;
                app.drawing_open = true;
                let sheet = &mut app.settings.drawing.sheets[0];
                sheet.title.title = "Mounting plate".into();
                sheet.title.drawn_by = "Nurbix".into();
                sheet.hole_table = Some(Side::Top.name().into());
                for (mark, what, date) in [
                    ("A", "First issue", "2026-11-02"),
                    ("B", "Holes of 6 made deeper", "2026-12-14"),
                ] {
                    sheet.revisions.push(Revision {
                        mark: mark.into(),
                        what: what.into(),
                        date: date.into(),
                        by: "Nurbix".into(),
                    });
                }
            }
            // a flanged bush: a half section, and its front view opened round a hole
            (_, Some("drawing-open")) => {
                use nurbix_mesh::drawing::{Drawn, Half, Opening, Section, Shown, Side};
                let flange = app.add(Geometry::Cylinder { r: 50.0, h: 12.0 }, [0.0; 3]);
                let hub = app.add(Geometry::Cylinder { r: 28.0, h: 55.0 }, [0.0; 3]);
                app.apply_boolean(flange, hub, BoolOp::Union);
                for (x, y, r, z) in [
                    (0.0, 0.0, 15.0, -10.0),
                    (0.0, 0.0, 20.0, 40.0),
                    (39.0, 0.0, 4.5, -10.0),
                    (-39.0, 0.0, 4.5, -10.0),
                    (0.0, 39.0, 4.5, -10.0),
                    (0.0, -39.0, 4.5, -10.0),
                ] {
                    let part = app.bodies.last().map_or(flange, |b| b.id);
                    let hole = app.add(Geometry::Cylinder { r, h: 80.0 }, [x, y, z]);
                    app.apply_boolean(part, hole, BoolOp::Subtract);
                }
                app.selected = None;
                app.drawing_open = true;
                let sheet = &mut app.settings.drawing.sheets[0];
                sheet.title.title = "Flanged bush".into();
                sheet.views = vec![
                    Shown {
                        open: vec![Opening {
                            outline: vec![
                                [0.03, -0.05],
                                [0.17, -0.04],
                                [0.19, 0.14],
                                [0.15, 0.3],
                                [0.06, 0.29],
                                [0.02, 0.13],
                            ],
                            depth: Some(0.0),
                        }],
                        ..Shown::side(Side::Front)
                    },
                    Shown::side(Side::Top),
                    Shown::side(Side::Isometric),
                    Shown::new(
                        "A",
                        Drawn::Section(Section {
                            of: Side::Top,
                            horizontal: true,
                            half: Some(Half {
                                at: None,
                                past: true,
                            }),
                            ..Section::default()
                        }),
                    ),
                ];
            }
            (_, Some("drawing-tolerances")) => {
                app.demo_tolerances(false);
                app.close_tolerances();
                app.drawing_open = true;
            }
            (_, Some("drawing-dims")) => {
                // a slotted, countersunk block dimensioned by hand on its own faces and edges
                use crate::holding::{held, target, Piece};
                use nurbix_mesh::drawing::placed::{Held, Look, Placed};
                use nurbix_mesh::drawing::{Drawn, Section, Shown, Side};
                let mut part = app.add(
                    Geometry::Box {
                        sx: 90.0,
                        sy: 50.0,
                        sz: 25.0,
                    },
                    [0.0; 3],
                );
                for (tool, at) in [
                    (Geometry::Cylinder { r: 8.0, h: 60.0 }, [30.0, 25.0, -10.0]),
                    (Geometry::Cylinder { r: 4.0, h: 60.0 }, [72.0, 25.0, -10.0]),
                ] {
                    let tool = app.add(tool, at);
                    app.apply_boolean(part, tool, BoolOp::Subtract);
                    part = app.bodies.last().map_or(part, |b| b.id);
                }
                app.selected = None;
                app.drawing_open = true;
                refresh_cache(&app.bodies, &mut app.cache);
                let solid = app.cache.get(part).and_then(|c| c.part.clone());
                let sheet = &mut app.settings.drawing.sheets[0];
                sheet.bare = true;
                sheet.views = vec![
                    Shown::side(Side::Front),
                    Shown::side(Side::Top),
                    Shown::new(
                        "A",
                        Drawn::Section(Section {
                            of: Side::Top,
                            horizontal: true,
                            ..Section::default()
                        }),
                    ),
                    Shown::side(Side::Isometric),
                ];
                if let Some(solid) = solid {
                    let (edges, x) = (solid.edges(), nurbix_brep::Xform::IDENTITY);
                    let face = |fits: &dyn Fn(&Held) -> bool| {
                        let i = (0..solid.faces.len()).find(|i| {
                            held(&solid, &edges, &x, Piece::Face(*i)).is_some_and(|h| fits(&h))
                        })?;
                        target(part, &solid, Piece::Face(i))
                    };
                    let flat = |k: usize, at: f64| {
                        move |h: &Held| match h {
                            Held::Plane { rim, .. } => {
                                rim.iter().all(|p| ([p.x, p.y, p.z][k] - at).abs() < 1e-6)
                            }
                            _ => false,
                        }
                    };
                    let hole = |r: f64| move |h: &Held| matches!(h, Held::Cylinder { radius, .. } if (radius - r).abs() < 1e-6);
                    let (left, right) = (face(&flat(0, 0.0)), face(&flat(0, 90.0)));
                    let (front, bottom) = (face(&flat(1, 0.0)), face(&flat(2, 0.0)));
                    let (back, top) = (face(&flat(1, 50.0)), face(&flat(2, 25.0)));
                    let (large, small) = (face(&hole(8.0)), face(&hole(4.0)));
                    let mut add = |view: &str, of: [Option<_>; 2], place, d: Placed| {
                        sheet.placed.push(Placed {
                            view: view.into(),
                            of: of.into_iter().flatten().collect(),
                            place,
                            ..d
                        });
                    };
                    let limits = |up, low| Placed {
                        limits: Some([up, low]),
                        ..Placed::default()
                    };
                    let look = |look| Placed {
                        look,
                        ..Placed::default()
                    };
                    add("Front", [left, right], [0.0, -14.0, 0.0], limits(0.1, -0.1));
                    add(
                        "Front",
                        [bottom, top],
                        [0.0, -14.0, 0.0],
                        limits(0.0, -0.05),
                    );
                    add("Top", [left, large], [1.0, 12.0, 0.0], look(Look::Basic));
                    add("Top", [large, small], [1.0, 12.0, 0.0], look(Look::Basic));
                    add(
                        "Top",
                        [front, back],
                        [1.0, 14.0, 0.0],
                        look(Look::Reference),
                    );
                    add("Top", [large, None], [215.0, 14.0, 0.0], {
                        Placed {
                            after: " H7".into(),
                            limits: Some([0.018, 0.0]),
                            ..Placed::default()
                        }
                    });
                    add(
                        "Section A-A",
                        [small, None],
                        [1.0, 9.0, 0.0],
                        Placed::default(),
                    );
                    // true lengths on the isometric view
                    for (of, place) in [
                        ([left, right], [0.0, -9.0, 0.0]),
                        ([bottom, top], [1.0, 9.0, 0.0]),
                        ([large, small], [1.0, 14.0, 0.0]),
                        ([large, None], [215.0, 14.0, 0.0]),
                    ] {
                        add("Isometric", of, place, Placed::default());
                    }
                }
                app.drawing_preview.pick_placed("Top", 5);
            }
            (_, Some("drawing-more")) => {
                // a long bar with two holes: a stepped section through both, a broken view,
                // an auxiliary view, ordinate dimensions, a roughness and a weld symbol
                use nurbix_mesh::drawing::{
                    Broken, DimStyle, Drawn, Removal, Section, Shown, Symbol, SymbolKind, WeldKind,
                };
                let mut bar = app.add(
                    Geometry::Box {
                        sx: 160.0,
                        sy: 30.0,
                        sz: 12.0,
                    },
                    [0.0; 3],
                );
                for x in [30.0, 120.0] {
                    let hole = app.add(Geometry::Cylinder { r: 5.0, h: 30.0 }, [x, 15.0, -10.0]);
                    app.apply_boolean(bar, hole, BoolOp::Subtract);
                    // (the result is a new body, the last)
                    bar = app.bodies.last().map_or(bar, |b| b.id);
                }
                app.selected = None;
                app.drawing_open = true;
                let d = &mut app.settings.drawing.sheets[0];
                let k = std::f64::consts::FRAC_1_SQRT_2;
                for (letter, drawn) in [
                    (
                        "A",
                        Drawn::Section(Section {
                            horizontal: true,
                            at: Some(4.0),
                            step: Some([80.0, 8.0]),
                            ..Section::default()
                        }),
                    ),
                    (
                        "C",
                        Drawn::Auxiliary {
                            dir: [0.0, k, -k],
                            up: None,
                        },
                    ),
                    (
                        "D",
                        Drawn::Broken(Broken {
                            from: 0.35,
                            to: 0.6,
                            ..Broken::default()
                        }),
                    ),
                ] {
                    d.views.push(Shown::new(letter, drawn));
                }
                d.dim_style = DimStyle::Ordinate;
                d.symbols = vec![
                    Symbol {
                        view: "Front".into(),
                        at: [0.3, 1.0],
                        kind: SymbolKind::Roughness {
                            ra: 1.6,
                            removal: Removal::Required,
                        },
                    },
                    Symbol {
                        view: "Top".into(),
                        at: [0.9, 1.0],
                        kind: SymbolKind::Weld {
                            kind: WeldKind::Fillet,
                            size: 4.0,
                            other_side: false,
                            all_around: true,
                        },
                    },
                ];
                d.title.title = "Bar".into();
            }
            (_, Some("sheet-metal")) => {
                // a channel with a stepped flange on a third edge, and its flat pattern
                use nurbix_brep::sheet::{Bend, Flange, SheetMetal};
                let mut s = SheetMetal::default();
                s.flanges.push(Flange {
                    edge: 1,
                    bends: vec![
                        Bend {
                            angle: 90.0,
                            length: 12.0,
                        },
                        Bend {
                            angle: -90.0,
                            length: 8.0,
                        },
                    ],
                    inset: [8.0, 8.0],
                });
                let id = app.add(Geometry::SheetMetal(s), [0.0; 3]);
                app.flat_pattern(id, None);
                app.selected = Some(id);
                app.camera.target = nurbix_nurbs::Vec3::new(50.0, -20.0, 5.0);
                app.camera.dist = 300.0;
                app.camera.set_view(-55.0, 35.0);
            }
            (_, Some("flat-pattern")) => app.demo_flat(),
            (_, Some("solid-to-sheet")) => app.demo_walls(false),
            (_, Some(d @ ("sheet-form" | "sheet-form-made"))) => app.demo_punch(d),
            (
                _,
                Some(
                    d @ ("frame-lines" | "frame-members" | "frame-joints" | "frame-made" | "truss"),
                ),
            ) => {
                app.demo_members(d);
            }
            (_, Some(d @ ("gussets" | "feet" | "welds" | "welded"))) => app.demo_fittings(d),
            (_, Some(d @ ("cutting-plan" | "cut-table"))) => {
                app.demo_fittings("stand");
                if d == "cutting-plan" {
                    app.open_cutting();
                } else {
                    app.settings.drawing.sheets[0].cut_table = true;
                    app.drawing_open = true;
                }
            }
            (_, Some(d @ ("sheet-loft" | "sheet-loft-made" | "sheet-loft-flat"))) => {
                app.demo_lofted(d);
            }
            (_, Some(d @ ("sheet-wall" | "sheet-step" | "sheet-tabs" | "sheet-tabs-made"))) => {
                app.demo_bends(d);
            }
            (_, Some("solid-to-sheet-made")) => app.demo_walls(true),
            (_, Some(d @ ("flat-drawing" | "flat-table"))) => {
                app.demo_flat();
                app.settings.drawing.sheets[0].bend_table = d == "flat-table";
                app.bodies[0].visible = false;
                app.drawing_open = true;
            }
            (_, Some("sheet-sketch")) => app.demo_sheet_sketch(),
            (_, Some("plastic")) => {
                // an open box with walls of 2, a lip round its rim and two ribbed bosses inside
                use nurbix_brep::plastic::{boss, lip, Boss, Lip};
                use nurbix_brep::primitives::box_part;
                let outer = box_part(60.0, 40.0, 20.0);
                let cavity = box_part(56.0, 36.0, 20.0).transformed(
                    &nurbix_brep::Xform::translation(nurbix_nurbs::Vec3::new(2.0, 2.0, 2.0)),
                );
                let mut part =
                    nurbix_brep::boolean(&outer, &cavity, nurbix_mesh::csg::BoolOp::Subtract)
                        .expect("shelled");
                let rim = part
                    .faces
                    .iter()
                    .position(|f| f.loops.len() == 2 && f.loops[0].coedges[0].edge.start.z > 19.9);
                if let Some(rim) = rim {
                    let spec = Lip {
                        width: 1.0,
                        height: 1.5,
                        groove: false,
                        gap: 0.0,
                        outside: false,
                    };
                    if let Ok(p) = lip(&part, rim, &spec) {
                        part = p;
                    }
                }
                for x in [12.0, 48.0] {
                    let b = Boss {
                        at: nurbix_nurbs::Vec3::new(x, 20.0, 2.0),
                        dir: nurbix_nurbs::Vec3::new(0.0, 0.0, 1.0),
                        diameter: 6.0,
                        height: 12.0,
                        draft: 1.0,
                        hole_diameter: 2.5,
                        hole_depth: 0.0,
                        ribs: 4,
                        rib_thickness: 1.0,
                        rib_length: 3.0,
                        rib_offset: 3.0,
                    };
                    if let Ok(p) = boss(&part, &b) {
                        part = p;
                    }
                }
                let id = app.add(Geometry::Brep(Arc::new(part)), [0.0; 3]);
                app.selected = Some(id);
                app.camera.target = nurbix_nurbs::Vec3::new(30.0, 20.0, 8.0);
                app.camera.dist = 120.0;
                app.camera.set_view(-35.0, 40.0);
            }
            (_, Some("thread")) => {
                // an M10 shaft threaded 15 from its top end
                let id = app.add(Geometry::Cylinder { r: 5.0, h: 30.0 }, [0.0; 3]);
                let top = app
                    .bodies
                    .iter()
                    .find(|b| b.id == id)
                    .and_then(|b| b.geom.part())
                    .and_then(|p| {
                        p.edges().iter().position(|e| {
                            matches!(e.curve, nurbix_brep::Curve::Circle { .. }) && e.start.z > 29.0
                        })
                    });
                if let Some(ei) = top {
                    app.selected_edge = Some((id, ei));
                    app.apply_thread();
                }
                if let Some(b) = app.bodies.iter_mut().find(|b| b.visible) {
                    for t in crate::thread::threads_mut(&mut b.geom) {
                        t.length = 15.0;
                    }
                    b.rev = b.rev.wrapping_add(1);
                    app.selected = Some(b.id);
                }
                app.camera.target = nurbix_nurbs::Vec3::new(0.0, 0.0, 18.0);
                app.camera.dist = 60.0;
                app.camera.set_view(-50.0, 15.0);
            }
            (_, Some(d)) if d == "net" || d == "net-ui" => app.demo_net(d == "net-ui"),
            (_, Some(d)) if d.starts_with("freeform") => app.demo_freeform(d),
            (_, Some(d)) if d == "heal" || d == "heal-ui" => app.demo_heal(d == "heal-ui"),
            (_, Some(d)) if d.starts_with("trim-both") => app.demo_trim(d.ends_with("-ui")),
            (_, Some("surface-tools")) => app.demo_surface_tools(),
            (_, Some("fill")) => app.demo_fill(),
            (_, Some("intersect")) => app.demo_intersect(),
            (_, Some("face-edits")) => app.demo_face_edits(),
            (_, Some("bom")) => {
                app.demo_mates();
                app.bom_open = true;
            }
            (_, Some("pipe")) => app.demo_pipe(),
            (_, Some("sweep")) => app.demo_sweep(),
            (_, Some("sweep_edges")) => app.demo_sweep_edges(),
            (_, Some("helix")) => app.demo_helix(),
            (_, Some("qa")) => app.demo_qa(),
            (_, Some("fillet")) => {
                let id = app.add(
                    Geometry::Box {
                        sx: 40.0,
                        sy: 30.0,
                        sz: 20.0,
                    },
                    [0.0; 3],
                );
                // (axis of the edge, fixed coordinates it must have, chamfer?, size)
                type Pred<'a> = &'a dyn Fn(nurbix_nurbs::Vec3) -> bool;
                let on =
                    |p: nurbix_nurbs::Vec3,
                     q: nurbix_nurbs::Vec3,
                     f: &dyn Fn(nurbix_nurbs::Vec3) -> bool| f(p) && f(q);
                let steps: [(Pred, bool, f64); 3] = [
                    (
                        &|v| v.y.abs() < 1e-6 && (v.z - 20.0).abs() < 1e-6,
                        false,
                        4.0,
                    ),
                    (
                        &|v| (v.x - 40.0).abs() < 1e-6 && (v.z - 20.0).abs() < 1e-6,
                        false,
                        4.0,
                    ),
                    (&|v| v.x.abs() < 1e-6 && v.y.abs() < 1e-6, true, 3.0),
                ];
                for (pred, chamfer, size) in steps {
                    let part = app
                        .bodies
                        .iter()
                        .find(|x| x.id == id)
                        .and_then(|x| x.geom.part());
                    let Some(part) = part else { break };
                    let found = part.edges().iter().position(|e| on(e.start, e.end, pred));
                    if let Some(ei) = found {
                        app.selected_edge = Some((id, ei));
                        app.apply_round(crate::model::Rounding::of(size, chamfer));
                    }
                }
                app.selected_edge = None;
                app.fit_view();
            }
            // a slab with a pocket: every edge of its top face in one fillet, the tool open or
            // (`fillet_many_done`) the step made
            (_, Some(s @ ("fillet_many" | "fillet_many_done"))) => {
                app.demo_pocket();
                let id = app.bodies.iter().find(|b| b.visible).map(|b| b.id);
                let id = id.unwrap_or_default();
                let part = app.part_of(id);
                let up = part.iter().flat_map(|p| p.faces.iter().enumerate());
                let up = up.filter_map(|(k, f)| match &f.surface {
                    nurbix_brep::Surface::Plane(fr) => {
                        let up = fr.z.z * if f.same_sense { 1.0 } else { -1.0 };
                        (up > 0.99).then_some((k, fr.o.z))
                    }
                    _ => None,
                });
                let top = up.max_by(|a, b| a.1.total_cmp(&b.1));
                app.selected_face = top.map(|(k, _)| (id, k));
                app.run_cmd(super::palette::Cmd::Fillet);
                app.round = app.round.map(|(c, _)| (c, 0.4));
                if s == "fillet_many_done" {
                    app.apply_round(crate::model::Rounding {
                        chain: true,
                        ..crate::model::Rounding::of(0.4, false)
                    });
                    app.round = None;
                    app.selected_edge = None;
                }
                app.fit_view();
            }
            (_, Some("pocket")) => app.demo_pocket(),
            (_, Some("restfinish")) => {
                app.demo_boolean();
                app.cam.finish_open = true;
                app.cam.finish.tool_diameter = 8.0;
                app.cam.finish.stepover = 1.0;
                app.finish_generate();
                app.cam.finish_rest = true;
                app.cam.finish.tool_diameter = 3.0;
                app.cam.finish.stepover = 0.5;
                app.finish_generate();
            }
            (_, Some("finish25")) => {
                app.demo_pocket();
                app.cam.open = true;
                app.cam.op = cam::CamOp::Finish;
                app.cam.params.tool_diameter = 6.0;
                app.cam.params.stepdown = 4.0;
                app.cam_generate();
            }
            (_, Some("rest")) => {
                app.demo_pocket();
                app.cam.open = true;
                app.cam.params.tool_diameter = 10.0;
                app.cam.params.stepdown = 4.0;
                app.cam_generate();
                app.cam.op = cam::CamOp::Rest;
                app.cam.params.tool_diameter = 4.0;
                app.cam.params.stepdown = 2.0;
                app.cam_generate();
            }
            (_, Some("measure")) => {
                app.demo_boolean();
                app.measure_mode = true;
                app.measure = vec![
                    nurbix_nurbs::Vec3::new(0.0, 0.0, 20.0),
                    nurbix_nurbs::Vec3::new(40.0, 40.0, 20.0),
                ];
            }
            (_, Some("section")) => {
                app.demo_boolean();
                app.section = Some((1, 20.0, false));
            }
            (_, Some("lod")) => {
                // 30 x 30 spheres seen low along the rows: the near ones large, the far ones
                // a few pixels, those behind the camera's sides out of view
                for j in 0..30 {
                    let id = app.add(Geometry::Sphere { r: 2.0 }, [0.0, 6.0 * j as f64, 0.0]);
                    app.selected = Some(id);
                    app.apply_pattern(PatternDialog {
                        count: 30,
                        offset: [6.0, 0.0, 0.0],
                        ..Default::default()
                    });
                }
                app.selected = None;
                app.camera.target = nurbix_nurbs::Vec3::new(20.0, 40.0, 0.0);
                app.camera.dist = 45.0;
                app.camera.set_view(-60.0, 12.0);
            }
            (_, Some("pattern")) => {
                let id = app.add(Geometry::Cone { r: 1.5, h: 5.0 }, [8.0, 0.0, 0.0]);
                app.selected = Some(id);
                app.apply_pattern(PatternDialog {
                    circular: true,
                    count: 8,
                    angle: 360.0,
                    ..Default::default()
                });
                let id = app.add(
                    Geometry::Box {
                        sx: 3.0,
                        sy: 1.0,
                        sz: 1.0,
                    },
                    [-1.5, -0.5, 0.0],
                );
                app.selected = Some(id);
                app.apply_pattern(PatternDialog {
                    count: 5,
                    offset: [0.0, 0.0, 1.5],
                    ..Default::default()
                });
                app.selected = None;
                app.fit_view();
            }
            (_, Some(d)) => app.demo_sketch(d == "sketch-ui"),
            (Some(path), _) if path.extension().is_some_and(|e| e == "nbx") => {
                app.open_project_path(&path)
            }
            (Some(path), _) if app.shot.is_none() && std::env::var("NURBIX_SHELL").is_err() => {
                app.import_later(&path)
            }
            (Some(path), _) => {
                app.import_path(&path);
                // NURBIX_SHELL=thickness hollows the first body (for screenshots)
                if let Some(t) = std::env::var("NURBIX_SHELL")
                    .ok()
                    .and_then(|v| v.parse::<f64>().ok())
                {
                    app.selected = app.bodies.first().map(|b| b.id);
                    // NURBIX_SHELL_OPEN=face leaves that face of it open
                    app.selected_face = std::env::var("NURBIX_SHELL_OPEN")
                        .ok()
                        .and_then(|v| v.parse::<usize>().ok())
                        .zip(app.selected)
                        .map(|(f, id)| (id, f));
                    app.apply_shell(t);
                    app.selected = None;
                }
            }
            // a start with nothing asked for is an empty model under the welcome card;
            // screenshots without a demo show the sample scene
            (None, None) if app.shot.is_some() => {
                app.demo_scene();
                app.selected = Some(2);
            }
            (None, None) => {}
        }
    }

    /// Build a dimensioned plate-with-hole sketch for screenshots; `ui` keeps the editor open.
    pub(super) fn demo_sketch(&mut self, ui: bool) {
        use nurbix_solver::Constraint as K;
        let mut d = SketchData::new(SketchPlane::Xy);
        let sk = &mut d.sk;
        let p = [
            sk.add_point(0.2, -0.1),
            sk.add_point(7.0, 0.3),
            sk.add_point(7.3, 4.0),
            sk.add_point(-0.2, 4.4),
        ];
        for i in 0..4 {
            sk.add_line(p[i], p[(i + 1) % 4]);
        }
        sk.add_constraint(K::Fixed(p[0], [0.0, 0.0]));
        sk.add_constraint(K::Horizontal(p[0], p[1]));
        sk.add_constraint(K::Vertical(p[1], p[2]));
        sk.add_constraint(K::Horizontal(p[2], p[3]));
        sk.add_constraint(K::Vertical(p[3], p[0]));
        sk.add_constraint(K::HorizontalDistance(p[0], p[1], 80.0));
        sk.add_constraint(K::VerticalDistance(p[1], p[2], 50.0));
        let c = sk.add_point(30.0, 25.0);
        let hole = sk.add_circle(c, 8.0);
        sk.add_constraint(K::Radius(hole, 8.0));
        sk.add_constraint(K::HorizontalDistance(p[0], c, 30.0));
        sk.add_constraint(K::VerticalDistance(p[0], c, 25.0));
        let c2 = sk.add_point(60.0, 25.0);
        let h2 = sk.add_circle(c2, 5.0);
        sk.add_constraint(K::EqualRadius(hole, h2));
        sk.add_constraint(K::Horizontal(c, c2));
        sk.add_constraint(K::HorizontalDistance(c, c2, 30.0));
        // a construction centre line through both holes: no part of the profile
        let (e0, e1) = (sk.add_point(-6.0, 25.0), sk.add_point(86.0, 25.0));
        let axis = sk.add_line(e0, e1);
        sk.set_construction(nurbix_solver::Geo::Line(axis), true);
        sk.add_constraint(K::PointOnLine(c, axis));
        sk.add_constraint(K::PointOnLine(c2, axis));
        let _ = sk.solve();
        let mut session = SketchSession::new(d, None, SketchOp::Extrude { depth: 12.0 });
        if ui {
            session.set_status();
            self.sketch = Some(session);
        } else {
            self.sketch = Some(session);
            self.finish_sketch();
            self.fit_view();
        }
    }

    /// Sheet metal on a sketched base, on the front (XZ) plane: a plate 90 × 60 whose top
    /// right corner is rounded (r 15), with a hole; flanges on its bottom, left and right
    /// edges, corner reliefs where they meet, and the flat pattern beside it.
    pub(super) fn demo_sheet_sketch(&mut self) {
        let mut d = SketchData::new(SketchPlane::Xz);
        let sk = &mut d.sk;
        let p = [
            sk.add_point(0.0, 0.0),
            sk.add_point(90.0, 0.0),
            sk.add_point(90.0, 45.0),
            sk.add_point(75.0, 60.0),
            sk.add_point(0.0, 60.0),
        ];
        let centre = sk.add_point(75.0, 45.0);
        sk.add_line(p[0], p[1]);
        sk.add_line(p[1], p[2]);
        sk.add_arc(centre, p[2], p[3]);
        sk.add_line(p[3], p[4]);
        sk.add_line(p[4], p[0]);
        let c = sk.add_point(30.0, 30.0);
        sk.add_circle(c, 8.0);
        let before = self.bodies.len();
        self.sketch = Some(SketchSession::new(
            d,
            None,
            SketchOp::Extrude { depth: 2.0 },
        ));
        self.finish_sketch();
        let Some(id) = self.bodies.get(before).map(|b| b.id) else {
            return;
        };
        self.selected = Some(id);
        self.sheet_from_sketch();
        let Some(id) = self.selected else {
            return;
        };
        if let Some(Geometry::SheetMetal(s)) = self
            .bodies
            .iter_mut()
            .find(|b| b.id == id)
            .map(|b| &mut b.geom)
        {
            use nurbix_brep::sheet::{Bend, Flange};
            s.relief = 2.0;
            // the straight edges with a flange: the bottom, the right side, the left side
            let edges: Vec<usize> = s
                .edges()
                .iter()
                .enumerate()
                .filter(|(_, l)| l.is_some())
                .map(|(e, _)| e)
                .collect();
            for &e in [edges[0], edges[1], edges[edges.len() - 1]].iter() {
                s.flanges.push(Flange {
                    edge: e,
                    bends: vec![Bend {
                        angle: 90.0,
                        length: 15.0,
                    }],
                    inset: [0.0; 2],
                });
            }
        }
        if let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) {
            b.rev = b.rev.wrapping_add(1);
        }
        self.flat_pattern(id, None);
        self.selected = Some(id);
        self.fit_view();
    }

    /// The floor of a tray with the window open that punches louvers in it; or with every kind of
    /// form in it, laid flat beside it.
    fn demo_punch(&mut self, what: &str) {
        use nurbix_brep::forming::{FormKind as K, Formed};
        use nurbix_nurbs::Vec3;
        let sheet = nurbix_brep::sheet::SheetMetal {
            width: 160.0,
            length: 110.0,
            ..Default::default()
        };
        let id = self.add(Geometry::SheetMetal(sheet), [0.0; 3]);
        self.rename(id, "Cover".into());
        self.fit_view();
        let forms: &[(K, [f64; 2], f64, [usize; 2])] = match what {
            "sheet-form" => &[(K::Louver, [80.0, 55.0], 0.0, [2, 4])],
            _ => &[
                (K::Louver, [48.0, 55.0], 0.0, [1, 4]),
                (K::Bead, [110.0, 86.0], 0.0, [1, 1]),
                (K::Dimple, [98.0, 58.0], 0.0, [1, 1]),
                (K::Collar, [130.0, 58.0], 0.0, [1, 1]),
                (K::Bridge, [112.0, 25.0], 90.0, [1, 2]),
            ],
        };
        for (kind, at, turned, count) in forms {
            refresh_cache(&self.bodies, &mut self.cache);
            let Some(part) = self.part_of(id) else { return };
            // (the outside of the floor)
            let of = |f: &nurbix_brep::Face| nurbix_brep::naming::face_middle(f).z.abs() < 1e-6;
            let Some(face) = (0..part.faces.len()).find(|i| of(&part.faces[*i])) else {
                return;
            };
            self.selected = Some(id);
            self.selected_face = Some((id, face));
            self.open_punch();
            let Some(mut d) = self.punch.take() else {
                return;
            };
            d.how = Formed {
                at: Vec3::new(at[0], at[1], 0.0),
                turned: *turned,
                count: *count,
                ..Formed::sized(*kind, 1.5)
            };
            match what {
                "sheet-form" => self.punch = Some(d),
                _ => self.apply_punch(d),
            }
        }
        refresh_cache(&self.bodies, &mut self.cache);
        if what == "sheet-form-made" {
            self.selected_face = None;
            self.flat_of_selected();
            refresh_cache(&self.bodies, &mut self.cache);
        }
        self.fit_view();
    }

    /// A machine stand in square tube and slotted rails: its lines in their window, the window
    /// of its members, the members made; or a roof truss of angles and tubes.
    fn demo_members(&mut self, what: &str) {
        use crate::frames::{Along, FrameGroup, Which};
        use crate::skeleton::{Cage, Skeleton, Truss, TrussKind};
        self.open_skeleton();
        if let Some(d) = &mut self.skeleton {
            d.what = match what {
                "truss" => Skeleton::Truss(Truss {
                    kind: TrussKind::Pratt,
                    span: 6000.0,
                    height: 400.0,
                    rise: 900.0,
                    panels: 6.0,
                }),
                _ => Skeleton::Cage(Cage {
                    size: [1200.0, 600.0, 900.0],
                    bays: [2.0, 1.0, 2.0],
                    floor: false,
                    braces: what == "frame-made",
                    ..Cage::default()
                }),
            };
        }
        if what == "frame-lines" {
            self.camera.target = nurbix_nurbs::Vec3::new(600.0, 300.0, 400.0);
            self.camera.dist = 2600.0;
            return;
        }
        if let Some(d) = self.skeleton.take() {
            self.apply_skeleton(d);
        }
        refresh_cache(&self.bodies, &mut self.cache);
        self.open_frame();
        let size = |g: &mut FrameGroup, name: &str| {
            if let Some(s) = nurbix_brep::profiles::find(name) {
                (g.size, g.is.shape) = (s.name.clone(), s.shape.clone());
            }
        };
        if let Some(d) = &mut self.framing {
            let first = d.what.groups[0].clone();
            let groups: &[(&str, Which)] = match what {
                "truss" => &[("CHS 48.3x3.2", Which::All), ("SHS 80x80x4", Which::All)],
                "frame-made" => &[
                    ("SHS 50x50x3", Which::All),
                    ("CHS 33.7x2.6", Which::Slanted),
                ],
                _ => &[("SHS 50x50x3", Which::All), ("RHS 60x40x3", Which::Level)],
            };
            d.what.groups = (groups.iter())
                .map(|(name, which)| {
                    let mut g = first.clone();
                    size(&mut g, name);
                    g.which = *which;
                    g
                })
                .collect();
            if what == "truss" {
                // its three chords, the lines that come first
                let chord = |k| Along::Edge(0, nurbix_brep::EdgeRef::index(k));
                d.what.groups[1].lines = (0..3).map(chord).collect();
            }
            d.at = 1;
            (d.joints, d.knot) = (what == "frame-joints", 1);
        }
        self.fit_view();
        if matches!(what, "frame-members" | "frame-joints") {
            return;
        }
        if let Some(d) = self.framing.take() {
            self.apply_frame(d);
        }
        refresh_cache(&self.bodies, &mut self.cache);
        self.fit_view();
    }

    /// A stand of square tube with the window open that puts gussets in its corners, feet under
    /// its posts or welds it, or with all three made.
    fn demo_fittings(&mut self, what: &str) {
        use crate::skeleton::{Cage, Skeleton};
        use nurbix_nurbs::Vec3;
        self.open_skeleton();
        if let Some(mut d) = self.skeleton.take() {
            d.what = Skeleton::Cage(Cage {
                size: [900.0, 500.0, 700.0],
                bays: [1.0, 1.0, 2.0],
                floor: false,
                ..Cage::default()
            });
            self.apply_skeleton(d);
        }
        refresh_cache(&self.bodies, &mut self.cache);
        self.open_frame();
        if let Some(mut d) = self.framing.take() {
            if let Some(s) = nurbix_brep::profiles::find("SHS 50x50x3") {
                let g = &mut d.what.groups[0];
                (g.size, g.is.shape) = (s.name.clone(), s.shape.clone());
            }
            d.what.back = 6.0;
            self.apply_frame(d);
        }
        refresh_cache(&self.bodies, &mut self.cache);
        let Some(id) = self.selected else { return };
        let Some(part) = self.cache.get(id).and_then(|c| c.part.clone()) else {
            return;
        };
        if matches!(what, "gussets" | "welded") {
            self.open_gussets();
            // under the rails at the top
            let all = nurbix_brep::plates::corners(&part, None, 0.0);
            let low = |c: &nurbix_brep::plates::Found| {
                let up = c.is.ways[0].z + c.is.ways[1].z;
                up < -0.5 && c.is.at.z > 600.0
            };
            if let Some(c) = all.iter().find(|c| low(c)) {
                let at = c.is.nearest(Vec3::default());
                self.fit_at(id, c.faces[0], at);
            }
            if let Some(mut d) = self.fitting.take() {
                self.fit_alike(&mut d);
                match what {
                    "gussets" => self.fitting = Some(d),
                    _ => self.apply_fitting(d),
                }
            }
        }
        if matches!(what, "feet" | "welded") {
            self.open_end_plates();
            let foot = (0..part.faces.len()).find(|f| {
                let face = &part.faces[*f];
                let low = (face.loops[0].coedges.iter()).all(|c| c.edge.start.z < 6.1);
                low && matches!(face.surface, nurbix_brep::Surface::Plane(_))
            });
            if let Some(f) = foot {
                self.fit_at(id, f, Vec3::default());
            }
            if let Some(mut d) = self.fitting.take() {
                self.fit_alike(&mut d);
                match what {
                    "feet" => self.fitting = Some(d),
                    _ => self.apply_fitting(d),
                }
            }
        }
        if matches!(what, "welds" | "welded") {
            refresh_cache(&self.bodies, &mut self.cache);
            (self.selected, self.selected_face) = (None, None);
            self.open_weld();
            if what == "welded" {
                if let Some(d) = self.fitting.take() {
                    self.apply_fitting(d);
                }
            }
        }
        refresh_cache(&self.bodies, &mut self.cache);
        self.fit_view();
    }

    /// Two vessels and a pump joined by a flanged pipe with a branch ("pipes"), the window on
    /// it ("pipes-window"), or a hydraulic tube bent from one piece ("pipes-bent").
    fn demo_pipes(&mut self, what: &str) {
        use crate::piping::{opening, Course, End, Line, PipeSize, Pipes, Stop};
        use nurbix_brep::piping::{self, sizes};
        use nurbix_nurbs::Vec3;
        self.work.inline = true;
        let vessel = |app: &mut Self, r: f64, h: f64, at: [f64; 3], name: &str| {
            let id = app.add(Geometry::Cylinder { r, h }, at);
            app.rename(id, tr(name).into());
        };
        // a nozzle: a short pipe with its flange, standing on z = 0
        let nozzle = |app: &mut Self, size: &str, at: [f64; 3], rot: [f64; 3], name: &str| {
            let Some(s) = sizes::size(size) else { return 0 };
            let spec = piping::Spec {
                od: s.od,
                wall: s.walls[0].1,
                size: Some(s),
                corner: piping::Corner::Elbow(s.elbow(false).unwrap_or(s.od)),
                flange: s.flange("PN 16"),
            };
            let leg = piping::Leg {
                path: vec![Vec3::ZERO, Vec3::new(0.0, 0.0, 110.0)],
                spec: 0,
                ends: [piping::End::Plain, piping::End::Flange { gasket: false }],
            };
            let specs = [spec];
            let Ok(laid) = piping::lay(&[leg], &specs, &Default::default()) else {
                return 0;
            };
            let parts = laid
                .pieces
                .iter()
                .filter_map(|p| piping::solid(p, &specs).ok());
            let parts: Vec<nurbix_brep::Part> = parts.collect();
            let all: Vec<&nurbix_brep::Part> = parts.iter().collect();
            let id = app.add(Geometry::Brep(Arc::new(nurbix_brep::joined(&all))), at);
            app.rename(id, tr(name).into());
            if let Some(b) = app.bodies.iter_mut().find(|b| b.id == id) {
                b.rot = rot;
            }
            id
        };
        let bent = what.contains("bent");
        let mut ids = Vec::new();
        if bent {
            for (at, name) in [([0.0; 3], "Pump"), ([260.0, 180.0, 60.0], "Valve")] {
                let id = self.add(
                    Geometry::Box {
                        sx: 80.0,
                        sy: 60.0,
                        sz: 50.0,
                    },
                    at,
                );
                self.rename(id, tr(name).into());
                let hole = nurbix_brep::primitives::cylinder_part(5.0, 30.0);
                let base = self
                    .bodies
                    .iter()
                    .find(|b| b.id == id)
                    .map(|b| b.geom.clone());
                let Some(base) = base.and_then(|g| crate::model::build(&g).part.clone()) else {
                    return;
                };
                let hole = hole.transformed(&nurbix_brep::Xform::translation(Vec3::new(
                    40.0, 30.0, 25.0,
                )));
                let cut = nurbix_brep::boolean(&base, &hole, nurbix_mesh::csg::BoolOp::Subtract);
                if let (Ok(p), Some(b)) = (cut, self.bodies.iter_mut().find(|b| b.id == id)) {
                    b.geom = Geometry::Brep(Arc::new(p));
                }
                ids.push(id);
            }
        } else {
            vessel(self, 220.0, 700.0, [0.0, 0.0, 0.0], "Vessel");
            vessel(self, 160.0, 420.0, [1250.0, 500.0, 0.0], "Filter");
            ids.push(nozzle(self, "DN 80", [0.0, 0.0, 700.0], [0.0; 3], "Nozzle"));
            ids.push(nozzle(
                self,
                "DN 80",
                [1250.0, 500.0, 420.0],
                [0.0; 3],
                "Nozzle",
            ));
        }
        refresh_cache(&self.bodies, &mut self.cache);
        let size = sizes::size(if bent { "10 mm" } else { "DN 80" });
        let Some(size) = size else { return };
        let mut run = Pipes::new(PipeSize::of(&size));
        let mut from = Vec::new();
        let mut stops = Vec::new();
        for id in ids {
            let Some(part) = self.world_part(id) else {
                return;
            };
            let open = |k: &usize| opening(&part, *k).is_some_and(|o| o.way.z > 0.5 && o.d < 90.0);
            let Some(edge) = (0..part.edges().len()).find(open) else {
                return;
            };
            let Some(b) = self.bodies.iter().find(|b| b.id == id) else {
                return;
            };
            stops.push(Stop::Opening(
                from.len(),
                nurbix_brep::EdgeRef::of(&part, edge),
            ));
            from.push(crate::derived::Source::new(b, nurbix_brep::Xform::IDENTITY));
        }
        let through = |stops, size, ends| Line {
            course: Course::Through {
                stops,
                square: true,
            },
            size,
            ends,
        };
        let ends = if bent {
            [End::Plain; 2]
        } else {
            [End::Flange; 2]
        };
        if bent {
            stops.insert(1, Stop::At([40.0, 120.0, 140.0]));
            run.sizes[0].radius = 25.0;
        }
        run.lines = vec![through(stops, 0, ends)];
        if let Some(s) = sizes::size("DN 50").filter(|_| !bent) {
            run.sizes.push(PipeSize::of(&s));
            let branch = vec![
                Stop::On([700.0, 0.0, 1100.0]),
                Stop::At([700.0, -450.0, 500.0]),
            ];
            run.lines.push(through(branch, 1, [End::Plain, End::Blind]));
        }
        let name = tr("Pipe run");
        let make = crate::derived::Make::Pipes(Box::new(run));
        let id = self.add(Geometry::Linked { from, make }, [0.0; 3]);
        self.rename(id, format!("{name} {id}"));
        refresh_cache(&self.bodies, &mut self.cache);
        self.selected = Some(id);
        if what.contains("window") {
            self.open_pipes_of(id);
        }
        self.fit_view();
        self.work.inline = false;
    }

    /// A hydraulic hose from a pump to a valve higher up, hanging through a clip ("hose"), the
    /// window on it ("hose-window"), too short for its bends ("hose-tight-window"), or the window
    /// with nothing laid yet ("hose-bare").
    fn demo_hose(&mut self, what: &str) {
        use crate::hosing::{Grip, Hose, HoseEnd};
        use crate::piping::{opening, Stop};
        use nurbix_brep::{boolean, primitives::cylinder_part, Part, Xform};
        use nurbix_mesh::csg::BoolOp;
        use nurbix_nurbs::Vec3;
        self.work.inline = true;
        let at = |x: f64, y: f64, z: f64| Xform::translation(Vec3::new(x, y, z));
        let block = |x: f64, y: f64, z: f64| nurbix_brep::primitives::box_part(x, y, z);
        // a block with a threaded stub on its top
        let with_stub = |size: [f64; 3]| -> Option<Part> {
            let [x, y, z] = size;
            let stub = cylinder_part(11.0, 30.0).transformed(&at(0.5 * x, 0.5 * y, z - 6.0));
            let bore = cylinder_part(6.0, 60.0).transformed(&at(0.5 * x, 0.5 * y, z - 30.0));
            let p = boolean(&block(x, y, z), &stub, BoolOp::Union).ok()?;
            boolean(&p, &bore, BoolOp::Subtract).ok()
        };
        let clip = || -> Option<Part> {
            let ring = cylinder_part(18.0, 14.0);
            let foot = block(36.0, 40.0, 14.0).transformed(&at(-18.0, -40.0, 0.0));
            let hole = cylinder_part(11.5, 30.0).transformed(&at(0.0, 0.0, -8.0));
            let p = boolean(&ring, &foot, BoolOp::Union).ok()?;
            boolean(&p, &hole, BoolOp::Subtract).ok()
        };
        let parts = [
            (
                "Pump",
                with_stub([120.0, 90.0, 80.0]),
                [0.0, 0.0, 0.0],
                [0.0; 3],
            ),
            (
                "Valve",
                with_stub([80.0, 70.0, 60.0]),
                [560.0, 10.0, 260.0],
                [0.0; 3],
            ),
            ("Hose clip", clip(), [330.0, 45.0, 655.0], [90.0, 0.0, 90.0]),
        ];
        let mut from = Vec::new();
        let mut stops = Vec::new();
        for (name, part, pos, rot) in parts {
            let Some(part) = part else { return };
            let id = self.add(Geometry::Brep(Arc::new(part)), pos);
            self.rename(id, tr(name).into());
            if let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) {
                b.rot = rot;
            }
            refresh_cache(&self.bodies, &mut self.cache);
            let Some(part) = self.world_part(id) else {
                return;
            };
            let all = (0..part.edges().len()).filter_map(|k| Some((k, opening(&part, k)?)));
            let want = if name == "Hose clip" { 23.0 } else { 22.0 };
            let Some((edge, _)) = all.into_iter().find(|o| (o.1.d - want).abs() < 1e-6) else {
                return;
            };
            stops.push(Stop::Opening(
                from.len(),
                nurbix_brep::EdgeRef::of(&part, edge),
            ));
            let Some(b) = self.bodies.iter().find(|b| b.id == id) else {
                return;
            };
            from.push(crate::derived::Source::new(b, Xform::IDENTITY));
        }
        if what.contains("bare") {
            self.open_hose();
            self.fit_view();
            self.work.inline = false;
            return;
        }
        let Some(size) = nurbix_brep::hose::hose_size("2SN DN 12") else {
            return;
        };
        let mut hose = Hose::of(size);
        stops.swap(1, 2);
        hose.stops = stops;
        hose.ends = [HoseEnd::usual(Grip::Nut, hose.id); 2];
        hose.droop = Some(120.0);
        if what.contains("tight") {
            hose.stops.remove(1);
            hose.length = Some(1010.0);
        }
        let name = tr("Hose");
        let make = crate::derived::Make::Hose(Box::new(hose));
        let id = self.add(Geometry::Linked { from, make }, [0.0; 3]);
        self.rename(id, format!("{name} {id}"));
        refresh_cache(&self.bodies, &mut self.cache);
        self.selected = Some(id);
        if what.contains("window") {
            self.open_hose_of(id);
        }
        self.fit_view();
        self.work.inline = false;
    }

    /// Things of different looks on a floor plate: knurled and brushed metal, glass, wood, cloth,
    /// a lamp and a picture stuck on ("looks"); rendered ("looks-render"), or the window on them
    /// ("looks-window", "looks-faces", "looks-picture").
    fn demo_looks(&mut self, what: &str) {
        use crate::look::{Looks, Paint, Ready, Sticker};
        use crate::model::FaceRef;
        use nurbix_brep::primitives::{box_part, cylinder_part};
        use nurbix_brep::{boolean, Xform};
        use nurbix_mesh::csg::BoolOp;
        use nurbix_nurbs::Vec3;
        self.work.inline = true;
        let at = |x: f64, y: f64, z: f64| Xform::translation(Vec3::new(x, y, z));
        let cup = |r: f64, h: f64, wall: f64| {
            let inner = cylinder_part(r - wall, h).transformed(&at(0.0, 0.0, wall));
            boolean(&cylinder_part(r, h), &inner, BoolOp::Subtract).ok()
        };
        // a knob on a shaft: three steps
        let knob = || {
            let mid = cylinder_part(22.0, 30.0).transformed(&at(0.0, 0.0, 10.0));
            let top = cylinder_part(12.0, 20.0).transformed(&at(0.0, 0.0, 35.0));
            let two = boolean(&cylinder_part(30.0, 12.0), &mid, BoolOp::Union).ok()?;
            boolean(&two, &top, BoolOp::Union).ok()
        };
        let things = [
            (
                "Floor plate",
                Some(box_part(420.0, 260.0, 6.0)),
                [0.0, 0.0, -6.0],
                "Tread plate",
            ),
            (
                "Glass",
                cup(32.0, 80.0, 4.0),
                [70.0, 190.0, 0.0],
                "Clear glass",
            ),
            (
                "Knob",
                knob(),
                [175.0, 70.0, 0.0],
                "Brushed stainless steel",
            ),
            (
                "Wooden block",
                Some(box_part(90.0, 60.0, 50.0)),
                [20.0, 30.0, 0.0],
                "Oak",
            ),
            (
                "Box",
                Some(box_part(110.0, 50.0, 80.0)),
                [140.0, 165.0, 0.0],
                "Satin plastic",
            ),
            (
                "Lamp",
                Some(cylinder_part(14.0, 24.0)),
                [330.0, 60.0, 0.0],
                "Amber light",
            ),
            (
                "Cover",
                Some(box_part(80.0, 80.0, 24.0)),
                [300.0, 150.0, 0.0],
                "Carbon fibre",
            ),
            (
                "Pin",
                Some(cylinder_part(10.0, 60.0)),
                [265.0, 50.0, 0.0],
                "Copper",
            ),
        ];
        for (name, part, pos, look) in things {
            let (Some(part), Some(look)) = (part, Ready::named(look)) else {
                return;
            };
            let paint = |on: Vec<FaceRef>, r: &Ready| Paint {
                on,
                name: r.name.into(),
                finish: r.finish(),
            };
            let mut looks = Looks::default();
            looks.paints.push(paint(Vec::new(), look));
            let id = self.add(Geometry::Brep(Arc::new(part)), pos);
            refresh_cache(&self.bodies, &mut self.cache);
            let Some(part) = self.cache.get(id).and_then(|b| b.part.clone()) else {
                return;
            };
            let face_at = |p: Vec3| {
                let near =
                    |i: &usize| (nurbix_brep::naming::face_middle(&part.faces[*i]) - p).length();
                let i = (0..part.faces.len()).min_by(|a, b| near(a).total_cmp(&near(b)))?;
                FaceRef::of(&part, i)
            };
            if name == "Knob" {
                let knurl = Ready::named("Knurled steel").zip(face_at(Vec3::new(0.0, 0.0, 26.0)));
                let brass = Ready::named("Brass").zip(face_at(Vec3::new(0.0, 0.0, 55.0)));
                for (r, f) in knurl.into_iter().chain(brass) {
                    looks.paints.push(paint(vec![f], r));
                }
            }
            if name == "Box" {
                let front = Vec3::new(55.0, 0.0, 40.0);
                if let (Ok(picture), Some(on)) = (demo_label(), face_at(front)) {
                    looks.stickers.push(Sticker {
                        picture,
                        on,
                        at: [front.x, front.y, front.z],
                        facing: [0.0, -1.0, 0.0],
                        width: 84.0,
                        turn: 0.0,
                        strength: 1.0,
                        beyond: false,
                    });
                }
            }
            if let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) {
                b.name = tr(name).into();
                b.color = match name {
                    "Box" => [0.82, 0.84, 0.86],
                    _ => b.color,
                };
                b.looks = Arc::new(looks);
            }
        }
        self.selected = None;
        self.show_grid = false;
        self.fit_view();
        if what.contains("render") {
            let mut setup = crate::studio::Setup {
                size: [960, 640],
                samples: 32,
                ..Default::default()
            };
            use nurbix_mesh::light::Studio;
            match what {
                "looks-render-soft" => setup.lit(Studio::Softboxes),
                "looks-render-dark" => {
                    setup.lit(Studio::Dark);
                    setup.blur = 0.5;
                }
                "looks-render-clear" => {
                    setup.lit(Studio::White);
                    setup.behind = crate::studio::Behind::Nothing;
                }
                _ => {}
            }
            self.settings.render = Some(setup);
            self.render.open = true;
            self.render_start();
        }
        let named = |s: &Self, name: &str| {
            let b = s.bodies.iter().find(|b| b.name == tr(name))?;
            Some(b.id)
        };
        let show = |s: &mut Self, body: Option<u64>, group: usize| {
            s.selected = body;
            s.open_looks();
            if let Some(t) = &mut s.look_tool {
                t.group = group;
            }
        };
        if what.contains("window") {
            let knob = named(self, "Knob");
            show(self, knob, 0);
        }
        if what.contains("faces") {
            let knob = named(self, "Knob");
            show(self, knob, 0);
            let Some(part) = knob.and_then(|id| self.cache.get(id)?.part.clone()) else {
                return;
            };
            let top = |i: &usize| nurbix_brep::naming::face_middle(&part.faces[*i]).z;
            let most = (0..part.faces.len()).max_by(|a, b| top(a).total_cmp(&top(b)));
            if let (Some(id), Some(f)) = (knob, most) {
                self.look_click(Some((id, f, Vec3::new(1e6, 0.0, 0.0))), false);
            }
        }
        if what.contains("picture") {
            let of = named(self, "Box");
            show(self, of, 1);
            if let Some(t) = &mut self.look_tool {
                t.picked = Some(super::looks::Layer::Sticker(0));
            }
        }
        self.work.inline = false;
    }

    /// The wiring of a small machine: a control box, two motors, a switch and a lamp on a base
    /// plate ("harness"), the window on it at the connectors, the bundles or the wires
    /// ("harness-window", "harness-lines", "harness-wires"), its board drawing
    /// ("harness-board"), or the window with nothing laid yet ("harness-bare").
    fn demo_harness(&mut self, what: &str) {
        use crate::harness::{usual_od, Around, Cover, Harness, Plug, Seat, Spot, Wire};
        use nurbix_brep::{primitives::box_part, Xform};
        self.work.inline = true;
        let bodies = [
            ("Base plate", [900.0, 420.0, 10.0], [0.0, 0.0, -10.0]),
            ("Control box", [180.0, 120.0, 140.0], [20.0, 150.0, 0.0]),
            ("Motor", [90.0, 90.0, 90.0], [760.0, 280.0, 0.0]),
            ("Motor", [90.0, 90.0, 90.0], [760.0, 40.0, 0.0]),
            ("Limit switch", [40.0, 25.0, 50.0], [430.0, 370.0, 0.0]),
            ("Lamp", [50.0, 50.0, 60.0], [420.0, 20.0, 0.0]),
        ];
        let mut from = Vec::new();
        for (name, [x, y, z], pos) in bodies {
            let id = self.add(Geometry::Brep(Arc::new(box_part(x, y, z))), pos);
            self.rename(id, tr(name).into());
            let Some(b) = self.bodies.iter().find(|b| b.id == id) else {
                return;
            };
            from.push(crate::derived::Source::new(b, Xform::IDENTITY));
        }
        refresh_cache(&self.bodies, &mut self.cache);
        if what.contains("bare") {
            self.open_harness();
            self.fit_view();
            self.work.inline = false;
            return;
        }
        let seats = [
            ("X1", "SK-12F", 12, 1, [180.0, 60.0, 40.0], [1.0, 0.0, 0.0]),
            ("M1", "SK-4M", 4, 2, [0.0, 45.0, 30.0], [-1.0, 0.0, 0.0]),
            ("M2", "SK-4M", 4, 3, [0.0, 45.0, 30.0], [-1.0, 0.0, 0.0]),
            ("S1", "SK-2M", 2, 4, [20.0, 0.0, 25.0], [0.0, -1.0, 0.0]),
            ("H1", "SK-2M", 2, 5, [25.0, 50.0, 25.0], [0.0, 1.0, 0.0]),
        ];
        let plug = |(name, part, pins, from, at, way): (&str, &str, usize, usize, _, _)| Plug {
            part: part.into(),
            ..Plug::new(name.into(), pins, Seat::On { from, at, way })
        };
        let mut h = Harness {
            plugs: seats.into_iter().map(plug).collect(),
            ..Harness::default()
        };
        let mut around = Around::default();
        for (k, s) in from.iter().enumerate() {
            around.places.insert(k, s.of.xf);
        }
        if h.lay_all(&around).is_err() {
            return;
        }
        // (one of them led round by a point)
        if let Some(l) = h.lines.get_mut(0) {
            l.spots.insert(1, Spot::At([420.0, 200.0, 40.0]));
            (l.cover, l.thick) = (Cover::Sleeve, Cover::Sleeve.usual());
        }
        let wires = [
            (1, "1", 1, "1", 2.5, "BN"),
            (2, "2", 1, "2", 2.5, "BK"),
            (3, "3", 1, "3", 2.5, "GY"),
            (4, "4", 1, "4", 2.5, "GNYE"),
            (5, "5", 2, "1", 1.5, "BN"),
            (6, "6", 2, "2", 1.5, "BK"),
            (7, "7", 2, "3", 1.5, "GY"),
            (8, "8", 2, "4", 1.5, "GNYE"),
            (9, "9", 3, "1", 0.5, "BU"),
            (10, "10", 3, "2", 0.5, "RD"),
            (11, "11", 4, "1", 0.75, "WH"),
            (12, "12", 4, "2", 0.75, "VT"),
        ];
        h.wires = (wires.into_iter())
            .map(|(k, pin, to, other, size, colour)| Wire {
                name: format!("W{k}"),
                ends: [(0, pin.into()), (to, other.into())],
                size,
                od: usual_od(size),
                colour: colour.into(),
            })
            .collect();
        let name = tr("Cable harness");
        let make = crate::derived::Make::Harness(Box::new(h));
        let id = self.add(Geometry::Linked { from, make }, [0.0; 3]);
        self.rename(id, format!("{name} {id}"));
        refresh_cache(&self.bodies, &mut self.cache);
        self.selected = Some(id);
        let tabs = [("window", 0), ("lines", 1), ("wires", 2)];
        for (_, k) in tabs.iter().filter(|t| what.contains(t.0)) {
            self.open_harness_of(id);
            self.harness_tab(*k);
        }
        if what.contains("board") {
            self.open_board_of(id);
        }
        self.fit_view();
        self.work.inline = false;
    }

    /// A bracket filled with a gyroid, its top left open ("lattice"), the window on it
    /// ("lattice-window"), or a block of struts that grow thicker downward ("lattice-struts").
    fn demo_lattice(&mut self, what: &str) {
        self.work.inline = true;
        let block = Geometry::Box {
            sx: 60.0,
            sy: 40.0,
            sz: 24.0,
        };
        let id = self.add(block, [0.0; 3]);
        refresh_cache(&self.bodies, &mut self.cache);
        self.selected = Some(id);
        let part = self.cache.get(id).and_then(|c| c.part.clone());
        let top = part.and_then(|p| {
            let all = (0..p.faces.len()).filter_map(|i| crate::model::FaceRef::of(&p, i));
            all.max_by(|a, b| a.at[2].total_cmp(&b.at[2]))
        });
        self.open_infill();
        let struts = what.contains("struts");
        self.show_infill(|how| {
            use nurbix_mesh::lattice::Cell;
            (how.size, how.thick) = (12.0, 1.2);
            match struts {
                true => {
                    (how.cell, how.skin, how.round) = (Cell::Octet, 0.0, 0.2);
                    how.grows = Some((2, true, 2.4));
                }
                false => how.open.extend(top),
            }
        });
        if !what.contains("window") {
            if let Some(d) = self.infill.take() {
                self.apply_infill(d);
            }
        }
        self.fit_view();
        self.work.inline = false;
    }

    fn demo_lofted(&mut self, what: &str) {
        use nurbix_brep::{wire::wire_part, Curve as C, Edge, Frame};
        use nurbix_nurbs::Vec3;
        let c = [[-60.0, -45.0], [60.0, -45.0], [60.0, 45.0], [-60.0, 45.0]];
        let line = |i: usize| {
            let [p, q] = [c[i], c[(i + 1) % 4]].map(|p| Vec3::new(p[0], p[1], 0.0));
            Edge::new(C::Line { o: p, dir: q - p }, p, q, true)
        };
        let frame = Frame {
            o: Vec3::new(10.0, 0.0, 80.0),
            ..Frame::world()
        };
        let p = frame.at(28.0, 0.0, 0.0);
        let round = Edge::new(
            C::Circle {
                frame,
                radius: 28.0,
            },
            p,
            p,
            true,
        );
        for (edges, name) in [((0..4).map(line).collect(), "Mouth"), (vec![round], "Pipe")] {
            let id = self.add(
                Geometry::Brep(Arc::new(wire_part(edges, "curves"))),
                [0.0; 3],
            );
            self.rename(id, name.into());
        }
        self.selected = None;
        self.fit_view();
        self.open_lofted();
        self.show_lofted(nurbix_brep::loft_sheet::LoftedSheet {
            radius: 6.0,
            gap: 2.0,
            ..Default::default()
        });
        if what == "sheet-loft" {
            return;
        }
        if let Some(d) = self.lofted.take() {
            self.apply_lofted(d);
        }
        refresh_cache(&self.bodies, &mut self.cache);
        if what == "sheet-loft-flat" {
            self.flat_of_selected();
            for b in &mut self.bodies {
                if let Geometry::Linked {
                    make: crate::derived::Make::Flat(how),
                    ..
                } = &mut b.geom
                {
                    how.strokes = 5;
                    b.rev += 1;
                }
            }
            refresh_cache(&self.bodies, &mut self.cache);
        }
        self.fit_view();
    }

    /// A plate with the window open that puts a wall on its edges, steps it, or gives it tabs
    /// that go through a second plate.
    fn demo_bends(&mut self, what: &str) {
        use super::bends::Kind;
        let plate = |sx, sy, sz| Geometry::Box { sx, sy, sz };
        let tabs = what.starts_with("sheet-tabs");
        let (geom, at) = match tabs {
            true => (plate(90.0, 1.5, 50.0), [15.0, 30.0, 0.0]),
            false => (plate(120.0, 70.0, 1.5), [0.0; 3]),
        };
        let id = self.add(geom, at);
        self.rename(id, "Plate".into());
        let into = tabs.then(|| {
            let id = self.add(plate(120.0, 60.0, 2.0), [0.0, 0.0, -2.0]);
            self.rename(id, "Base".into());
            id
        });
        refresh_cache(&self.bodies, &mut self.cache);
        let Some(part) = self.part_of(id) else { return };
        let of = |on: &dyn Fn(nurbix_nurbs::Vec3) -> bool| -> Vec<usize> {
            let edges = part.edges();
            let both = |i: &usize| on(edges[*i].start) && on(edges[*i].end);
            (0..edges.len()).filter(both).collect()
        };
        let edges = match what {
            "sheet-wall" => [
                of(&|p| p.z > 1.4 && p.x > 119.0),
                of(&|p| p.z > 1.4 && p.y < 0.1),
            ]
            .concat(),
            "sheet-step" => of(&|p| p.z > 1.4 && p.x > 119.0),
            _ => of(&|p| p.z < 0.1 && p.y < 0.1),
        };
        let rev = self.bodies.iter().find(|b| b.id == id).map_or(0, |b| b.rev);
        self.selected = Some(id);
        self.selected_edge = edges.last().map(|e| (id, *e));
        self.edge_set = Some((id, rev, edges));
        self.fit_view();
        self.open_bends(match what {
            "sheet-wall" => Kind::Wall,
            "sheet-step" => Kind::Bend,
            _ => Kind::Tabs,
        });
        let Some(mut d) = self.bends.take() else {
            return;
        };
        d.show(what == "sheet-step", into);
        match what {
            "sheet-tabs-made" => self.apply_bends(d),
            _ => self.bends = Some(d),
        }
    }

    /// The block of a desk console, the window open that makes it sheet metal; or that made.
    fn demo_walls(&mut self, made: bool) {
        use nurbix_brep::Xform;
        use nurbix_nurbs::Vec3;
        let of = |geom, xf| Arc::new(crate::model::Operand { geom, xf });
        let cut = |a, b, xf| Geometry::Boolean {
            a: of(a, Xform::IDENTITY),
            b: of(b, xf),
            op: nurbix_mesh::csg::BoolOp::Subtract,
        };
        let block = |sx, sy, sz| Geometry::Box { sx, sy, sz };
        let tilt = Xform::rotation_about(Vec3::new(1.0, 0.0, 0.0), 25f64.to_radians());
        let front = tilt.then(&Xform::translation(Vec3::new(-10.0, 0.0, 25.0)));
        let geom = cut(block(160.0, 100.0, 60.0), block(180.0, 160.0, 80.0), front);
        let hole = Geometry::Cylinder { r: 8.0, h: 80.0 };
        let at = Xform::translation(Vec3::new(120.0, 50.0, -10.0));
        let id = self.add(cut(geom, hole, at), [0.0; 3]);
        self.rename(id, "Console".into());
        self.selected = Some(id);
        self.fit_view();
        self.open_walls();
        let Some(d) = self.walls.take() else { return };
        if made {
            if let Some(edit) = d.edit() {
                self.commit_face_edit(id, edit);
            }
        } else {
            self.walls = Some(d);
        }
    }

    /// A drilled bracket of sheet metal and its flat pattern, that selected.
    fn demo_flat(&mut self) {
        use nurbix_brep::sheet::{Bend, Flange, SheetMetal};
        let one = |angle: f64, length: f64| Bend { angle, length };
        let flange = |edge: usize, bends: Vec<Bend>, inset: [f64; 2]| Flange { edge, bends, inset };
        let sheet = SheetMetal {
            flanges: vec![
                flange(0, vec![one(90.0, 25.0)], [0.0; 2]),
                flange(1, vec![one(90.0, 12.0), one(-90.0, 14.0)], [8.0; 2]),
                flange(2, vec![one(-90.0, 18.0)], [10.0, 30.0]),
            ],
            ..SheetMetal::default()
        };
        let mut geom = Geometry::SheetMetal(sheet);
        let up = nurbix_brep::Xform::IDENTITY;
        let lying = nurbix_brep::Xform::rotation_about(
            nurbix_nurbs::Vec3::new(1.0, 0.0, 0.0),
            std::f64::consts::FRAC_PI_2,
        );
        let holes = [
            (up, [30.0, 30.0, -5.0], 6.0, 20.0),
            (up, [70.0, 20.0, -5.0], 3.0, 20.0),
            (up, [70.0, 42.0, -5.0], 3.0, 20.0),
            (lying, [25.0, 10.0, 17.0], 4.0, 30.0),
            (lying, [75.0, 10.0, 17.0], 4.0, 30.0),
            // across the bend
            (lying, [50.0, 10.0, 3.0], 5.0, 30.0),
        ];
        for (turn, at, r, h) in holes {
            let t = nurbix_nurbs::Vec3::new(at[0], at[1], at[2]);
            geom = Geometry::Boolean {
                a: Arc::new(crate::model::Operand {
                    geom,
                    xf: nurbix_brep::Xform::IDENTITY,
                }),
                b: Arc::new(crate::model::Operand {
                    geom: Geometry::Cylinder { r, h },
                    xf: turn.then(&nurbix_brep::Xform::translation(t)),
                }),
                op: nurbix_mesh::csg::BoolOp::Subtract,
            };
        }
        let id = self.add(geom, [0.0; 3]);
        self.rename(id, "Bracket".into());
        self.selected = Some(id);
        self.flat_of_selected();
        self.selected = self.bodies.last().map(|b| b.id);
        self.fit_view();
    }

    /// Quality-assurance scene: every edit command applied through the same code the menus use.
    /// A plate with a block stood on it (face mate with a gap and twist) and a pin on an axis
    /// mate with an offset; the block is selected so the mate rows show in Properties.
    pub(super) fn demo_mates(&mut self) {
        use nurbix_nurbs::Vec3;
        let plate = self.add(
            Geometry::Box {
                sx: 80.0,
                sy: 60.0,
                sz: 10.0,
            },
            [0.0; 3],
        );
        let block = self.add(
            Geometry::Box {
                sx: 20.0,
                sy: 20.0,
                sz: 20.0,
            },
            [100.0, 40.0, 30.0],
        );
        let pin = self.add(Geometry::Cylinder { r: 4.0, h: 30.0 }, [-50.0, 10.0, 0.0]);
        let get = |a: &Self, id: u64| a.bodies.iter().find(|b| b.id == id).cloned().unwrap();
        // block bottom (z = 0, facing down) onto the plate top (z = 10, facing up)
        let (pl, bl) = (get(self, plate), get(self, block));
        let top = (
            pl.world_xform().point(Vec3::new(40.0, 30.0, 10.0)),
            Vec3::new(0.0, 0.0, 1.0),
        );
        let bottom = (
            bl.world_xform().point(Vec3::new(10.0, 10.0, 0.0)),
            Vec3::new(0.0, 0.0, -1.0),
        );
        let mut mate = bl.mate_to(MateKind::Face, bottom, &pl, top);
        let placed = bl.mated_to(bottom.0, bottom.1, top.0, top.1);
        mate.gap = 5.0;
        mate.twist = Some(mate.twist_of(&placed, &pl) + 30.0);
        if let Some(b) = self.bodies.iter_mut().find(|b| b.id == block) {
            b.mates = vec![mate];
        }
        // pin axis (through its base centre) beside the block's axis, 25 apart
        let (bl, pi) = (get(self, block), get(self, pin));
        let ax = Vec3::new(0.0, 0.0, 1.0);
        let mut m = pi.mate_to(
            MateKind::Axis,
            (pi.world_xform().point(Vec3::ZERO), ax),
            &bl,
            (bl.world_xform().point(Vec3::new(10.0, 10.0, 0.0)), ax),
        );
        m.gap = 25.0;
        m.twist = Some(45.0);
        if let Some(b) = self.bodies.iter_mut().find(|b| b.id == pin) {
            b.mates = vec![m];
        }
        solve_mates(&mut self.bodies);
        self.selected = Some(block);
        self.fit_view();
    }

    pub(super) fn demo_qa(&mut self) {
        use nurbix_nurbs::Vec3;
        let cube = |app: &mut Self, x: f64| {
            app.add(
                Geometry::Box {
                    sx: 20.0,
                    sy: 20.0,
                    sz: 20.0,
                },
                [x, 0.0, 0.0],
            )
        };
        let part_of = |app: &Self, id: u64| {
            app.bodies
                .iter()
                .find(|b| b.id == id)
                .and_then(|b| b.geom.part())
        };
        // A: variable-radius fillet on a top edge
        let a = cube(self, 0.0);
        if let Some(part) = part_of(self, a) {
            if let Some(ei) = part.edges().iter().position(|e| {
                e.start.z == 20.0 && e.end.z == 20.0 && e.start.y == 0.0 && e.end.y == 0.0
            }) {
                self.selected_edge = Some((a, ei));
                self.apply_round(crate::model::Rounding {
                    size_end: Some(6.0),
                    ..crate::model::Rounding::of(1.0, false)
                });
            }
        }
        // B: corner blend
        let b = cube(self, 40.0);
        self.selected_corner = Some((b, [20.0, 20.0, 20.0]));
        self.apply_corner(6.0);
        // C: shell with the top face open
        let c = cube(self, 80.0);
        self.selected = Some(c);
        if let Some(part) = part_of(self, c) {
            if let Some(fi) = part.faces.iter().position(|f| {
                matches!(&f.surface, nurbix_brep::Surface::Plane(fr)
                    if (fr.z * if f.same_sense { 1.0 } else { -1.0 }).z > 0.99)
            }) {
                self.selected_face = Some((c, fi));
            }
        }
        self.apply_shell(2.0);
        // D: cylinder with a rounded rim
        let d = self.add(Geometry::Cylinder { r: 10.0, h: 20.0 }, [130.0, 10.0, 0.0]);
        if let Some(part) = part_of(self, d) {
            if let Some(ei) = part.edges().iter().position(|e| {
                matches!(e.curve, nurbix_brep::Curve::Circle { .. })
                    && (e.start.z - 20.0).abs() < 1e-9
            }) {
                self.selected_edge = Some((d, ei));
                self.apply_round(crate::model::Rounding::of(3.0, false));
            }
        }
        // E: plate with a bore, mouth rounded
        let plate = self.add(
            Geometry::Box {
                sx: 40.0,
                sy: 40.0,
                sz: 10.0,
            },
            [170.0, 0.0, 0.0],
        );
        let bore = self.add(Geometry::Cylinder { r: 8.0, h: 14.0 }, [190.0, 20.0, -2.0]);
        self.combine(plate, bore, BoolOp::Subtract);
        // the result is a new body
        let plate = self.bodies.last().map_or(plate, |b| b.id);
        if let Some(part) = part_of(self, plate) {
            if let Some(ei) = part.edges().iter().position(|e| {
                matches!(e.curve, nurbix_brep::Curve::Circle { .. })
                    && (e.start.z - 10.0).abs() < 1e-6
            }) {
                self.selected_edge = Some((plate, ei));
                self.apply_round(crate::model::Rounding::of(2.0, false));
            }
        }
        // F: rectangular pocket in a block; round the pocket's floor corner
        let block = self.add(
            Geometry::Box {
                sx: 40.0,
                sy: 40.0,
                sz: 20.0,
            },
            [0.0, 60.0, 0.0],
        );
        let tool = self.add(
            Geometry::Box {
                sx: 16.0,
                sy: 16.0,
                sz: 12.0,
            },
            [12.0, 72.0, 12.0],
        );
        self.combine(block, tool, BoolOp::Subtract);
        let pocketed = self.bodies.last().map_or(block, |b| b.id);
        self.selected_corner = Some((pocketed, [12.0, 72.0, 12.0]));
        self.apply_corner(3.0);
        eprintln!("qa pocket corner: {}", self.status);
        // G: a lofted body has ruled NURBS faces: rounding it must fail politely
        let lofted = self.add(
            Geometry::Box {
                sx: 10.0,
                sy: 10.0,
                sz: 10.0,
            },
            [60.0, 60.0, 0.0],
        );
        let _ = lofted;
        let _ = Vec3::ZERO;
        self.selected = None;
        self.selected_edge = None;
        self.selected_face = None;
        self.selected_corner = None;
        self.fit_view();
    }

    /// A round-wire spring: a circle of radius 2 at distance 20 from the axis, 4 turns.
    /// A four-bar linkage ("linkage"): a frame, a crank that turns all the way round, a coupler
    /// and a rocker, hinged on one another; with "linkage-study" a motion study of the crank.
    fn demo_joints(&mut self) {
        let app = self;
        // a plate with two arms hinged on it, the second geared to the first (20 teeth
        // driving 40) and a rack driven by the first (a pinion of radius 10)
        use nurbix_nurbs::Vec3;
        let bar = |sx: f64| Geometry::Box {
            sx,
            sy: 6.0,
            sz: 4.0,
        };
        let plate = app.add(
            Geometry::Box {
                sx: 120.0,
                sy: 70.0,
                sz: 5.0,
            },
            [0.0; 3],
        );
        let a = app.add(bar(40.0), [27.0, 37.0, 5.0]);
        let b = app.add(bar(28.0), [77.0, 37.0, 5.0]);
        let rack = app.add(
            Geometry::Box {
                sx: 70.0,
                sy: 6.0,
                sz: 6.0,
            },
            [20.0, 8.0, 5.0],
        );
        let z = Vec3::new(0.0, 0.0, 1.0);
        let find = |app: &NurbixApp, id: u64| app.bodies.iter().position(|b| b.id == id);
        if let (Some(pi), Some(ai), Some(bi), Some(ri)) = (
            find(app, plate),
            find(app, a),
            find(app, b),
            find(app, rack),
        ) {
            let plate_b = app.bodies[pi].clone();
            for (i, p) in [
                (ai, Vec3::new(30.0, 40.0, 5.0)),
                (bi, Vec3::new(80.0, 40.0, 5.0)),
            ] {
                app.bodies[i] = hinge_mated(&app.bodies[i], (p, z), &plate_b, (p, z));
            }
            let x = Vec3::new(1.0, 0.0, 0.0);
            let rp = Vec3::new(20.0, 11.0, 8.0);
            app.bodies[ri] = slider_mated(&app.bodies[ri], (rp, x), &plate_b, (rp, x));
            let lead = app.bodies[ai].mates[0].gap;
            let gb = app.bodies[bi].mates[0].gap;
            app.bodies[bi].mates[0].follow = Some(Follow {
                kind: Coupling::Gear,
                body: a,
                mate: 0,
                a: 20.0,
                b: 40.0,
                offset: gb + 0.5 * lead,
            });
            let slide = app.bodies[ri].mates[0].gap;
            app.bodies[ri].mates[0].follow = Some(Follow {
                kind: Coupling::RackPinion,
                body: a,
                mate: 0,
                a: 10.0,
                b: 0.0,
                offset: slide - 10.0 * lead.to_radians(),
            });
            app.bodies[ai].mates[0].limits = Some([lead, lead + 360.0]);
            app.bodies[ai].mates[0].gap = lead + 75.0;
            solve_mates(&mut app.bodies);
            app.selected = Some(b);
        }
        app.fit_view();
    }

    fn demo_linkage(&mut self) -> u64 {
        use crate::model::{hinge_mated, Mate};
        // a flat bar of `long` with a hole at each end, its first hole at the origin
        let bar = |app: &mut Self, name: &str, long: f64, z: f64, color: [f32; 3]| {
            let mut d = SketchData::new(SketchPlane::Xy);
            let (a, b) = (d.sk.add_point(0.0, 0.0), d.sk.add_point(long, 0.0));
            let r = 9.0;
            let p = [[0.0, r], [0.0, -r], [long, -r], [long, r]];
            let p = p.map(|p| d.sk.add_point(p[0], p[1]));
            d.sk.add_arc(a, p[0], p[1]);
            d.sk.add_line(p[1], p[2]);
            d.sk.add_arc(b, p[2], p[3]);
            d.sk.add_line(p[3], p[0]);
            d.sk.add_circle(a, 4.0);
            d.sk.add_circle(b, 4.0);
            let (data, op) = (Arc::new(d), SketchOp::Extrude { depth: 6.0 });
            let id = app.add(Geometry::Sketch { data, op }, [0.0, 0.0, z]);
            if let Some(b) = app.bodies.last_mut() {
                (b.name, b.color) = (name.into(), color);
            }
            id
        };
        let frame = bar(self, tr("Frame"), 100.0, 0.0, [0.45, 0.48, 0.52]);
        let crank = bar(self, tr("Crank"), 30.0, 7.0, [0.85, 0.45, 0.25]);
        let rocker = bar(self, tr("Rocker"), 60.0, 7.0, [0.30, 0.60, 0.50]);
        let coupler = bar(self, tr("Coupler"), 90.0, 14.0, [0.35, 0.50, 0.80]);
        // roughly where they go: the hinges put them together
        for (id, x, y, turn) in [
            (crank, 0.0, 0.0, 70.0),
            (rocker, 100.0, 0.0, 95.0),
            (coupler, 10.0, 28.0, 20.0),
        ] {
            if let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) {
                (b.pos[0], b.pos[1], b.rot[2]) = (x, y, turn);
            }
        }
        let up = Vec3::new(0.0, 0.0, 1.0);
        for (id, x, to, to_x) in [
            (crank, 0.0, frame, 0.0),
            (rocker, 0.0, frame, 100.0),
            (coupler, 0.0, crank, 30.0),
            (coupler, 90.0, rocker, 60.0),
        ] {
            let get = |a: &Self, id: u64| a.bodies.iter().position(|b| b.id == id);
            let (Some(i), Some(k)) = (get(self, id), get(self, to)) else {
                continue;
            };
            let (own, other) = (self.bodies[i].clone(), self.bodies[k].clone());
            let p = own.world_xform().point(Vec3::new(x, 0.0, 0.0));
            // (its own height along the axis is kept)
            let mut q = other.world_xform().point(Vec3::new(to_x, 0.0, 0.0));
            q.z = p.z;
            let made = hinge_mated(&own, (p, up), &other, (q, up));
            let mate: Option<Mate> = made.mates.last().cloned();
            if let Some(mate) = mate {
                crate::mating::give(&mut self.bodies, i, mate, Some(made));
            }
        }
        if let Some(m) = self.bodies.iter_mut().find(|b| b.id == crank) {
            let m = &mut m.mates[0];
            m.limits = Some([m.gap, m.gap + 360.0]);
        }
        self.camera.set_view(-90.0, 62.0);
        self.selected = Some(crank);
        self.fit_view();
        crank
    }

    /// A collar on a slider mate along a rail lying on a base plate; the collar is selected so
    /// its Slide row shows in Properties.
    pub(super) fn demo_slider(&mut self) {
        use nurbix_nurbs::Vec3;
        let base = self.add(
            Geometry::Box {
                sx: 120.0,
                sy: 40.0,
                sz: 6.0,
            },
            [-10.0, -20.0, -6.0],
        );
        // the rail: a cylinder turned to lie along X, on the base
        let rail = self.add(Geometry::Cylinder { r: 4.0, h: 100.0 }, [0.0, 0.0, 10.0]);
        if let Some(b) = self.bodies.iter_mut().find(|b| b.id == rail) {
            b.rot = [0.0, 90.0, 0.0];
        }
        let collar = self.add(Geometry::Cylinder { r: 9.0, h: 14.0 }, [30.0, 25.0, 40.0]);
        let get = |a: &Self, id: u64| a.bodies.iter().find(|b| b.id == id).cloned();
        if let (Some(r), Some(c)) = (get(self, rail), get(self, collar)) {
            let axis = |b: &Body| {
                let w = b.world_xform();
                (w.point(Vec3::ZERO), w.dir(Vec3::new(0.0, 0.0, 1.0)))
            };
            let mut slid = slider_mated(&c, axis(&c), &r, axis(&r));
            if let Some(m) = slid.mates.first_mut() {
                m.gap = 35.0;
            }
            if let Some(b) = self.bodies.iter_mut().find(|b| b.id == collar) {
                *b = slid;
            }
        }
        // the collar may travel 0 to 40 along the shaft
        if let Some(m) = self
            .bodies
            .iter_mut()
            .find(|b| b.id == collar)
            .and_then(|b| b.mates.first_mut())
        {
            m.limits = Some([0.0, 40.0]);
        }
        solve_mates(&mut self.bodies);
        let _ = base;
        self.selected = Some(collar);
        self.fit_view();
    }

    /// Tangent chains rounded in one go: the top and foot outline of a boss on a plate, the rim
    /// of a pocket (bevelled), and the top of a box whose vertical edges are rounded.
    /// Two shafts, one with a keyway milled into its side and one with a key standing on it,
    /// their rims (straight sides and the curves where the round ends meet the shaft) rounded
    /// R2 as tangent chains, with zebra stripes over the fillets.
    pub(super) fn demo_keyway(&mut self) {
        use nurbix_brep::{Frame, Loop2, Profile, Seg2};
        use std::f64::consts::PI;
        let (r, half) = (4.0, 15.0);
        let stadium = Profile {
            outer: Loop2 {
                segs: vec![
                    Seg2::Line {
                        a: [-r, -half],
                        b: [-r, half],
                    },
                    Seg2::Arc {
                        center: [0.0, half],
                        r,
                        a0: PI,
                        a1: 0.0,
                    },
                    Seg2::Line {
                        a: [r, half],
                        b: [r, -half],
                    },
                    Seg2::Arc {
                        center: [0.0, -half],
                        r,
                        a0: 0.0,
                        a1: -PI,
                    },
                ],
            },
            holes: Vec::new(),
        };
        let plane = Frame::new(
            Vec3::new(14.0, 0.0, 30.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
        );
        for (k, key) in [false, true].into_iter().enumerate() {
            let shaft = nurbix_brep::primitives::cylinder_part(20.0, 60.0);
            let depth = if key { 10.0 } else { 20.0 };
            let op = if key { BoolOp::Union } else { BoolOp::Subtract };
            let Some(part) = nurbix_brep::extrude(&stadium, &plane, depth)
                .ok()
                .and_then(|tool| nurbix_brep::boolean(&shaft, &tool, op).ok())
            else {
                continue;
            };
            // a straight side of the rim, on the shaft
            let rim = part.edges().iter().position(|e| {
                [e.start, e.end]
                    .iter()
                    .all(|p| (p.y - 4.0).abs() < 1e-9 && (p.x.hypot(p.y) - 20.0).abs() < 0.1)
            });
            let id = self.add(Geometry::Brep(Arc::new(part)), [0.0, 70.0 * k as f64, 0.0]);
            if let Some(ei) = rim {
                self.selected_edge = Some((id, ei));
                self.apply_round(crate::model::Rounding {
                    chain: true,
                    ..crate::model::Rounding::of(2.0, false)
                });
                eprintln!("keyway demo: {}", self.status);
            }
        }
        self.selected_edge = None;
        self.zebra = true;
        self.fit_view();
    }

    pub(super) fn demo_chain(&mut self) {
        use nurbix_brep::{Frame, Profile};
        let up = Vec3::new(0.0, 0.0, 1.0);
        let ex = Vec3::new(1.0, 0.0, 0.0);
        let rr = Profile::rounded_rectangle(30.0, 18.0, 5.0);
        let plate = nurbix_brep::primitives::box_part(50.0, 38.0, 6.0);
        let part = nurbix_brep::extrude(&rr, &Frame::new(Vec3::new(10.0, 10.0, 6.0), up, ex), 12.0)
            .ok()
            .and_then(|boss| nurbix_brep::boolean(&plate, &boss, BoolOp::Union).ok());
        let block = nurbix_brep::primitives::box_part(50.0, 38.0, 16.0);
        let pocket =
            nurbix_brep::extrude(&rr, &Frame::new(Vec3::new(10.0, 10.0, 6.0), up, ex), 12.0)
                .ok()
                .and_then(|cut| nurbix_brep::boolean(&block, &cut, BoolOp::Subtract).ok());
        let round = |app: &mut Self,
                     id: u64,
                     pick: &dyn Fn(Vec3, Vec3) -> bool,
                     size: f64,
                     chamfer: bool| {
            let Some(part) = app
                .bodies
                .iter()
                .find(|b| b.id == id)
                .and_then(|b| b.geom.part())
            else {
                return;
            };
            if let Some(ei) = part.edges().iter().position(|e| pick(e.start, e.end)) {
                app.selected_edge = Some((id, ei));
                app.apply_round(crate::model::Rounding {
                    chain: true,
                    ..crate::model::Rounding::of(size, chamfer)
                });
                eprintln!("chain demo: {}", app.status);
            }
        };
        let front = |z: f64| {
            move |a: Vec3, b: Vec3| {
                [a, b]
                    .iter()
                    .all(|p| (p.z - z).abs() < 1e-6 && (p.y - 10.0).abs() < 1e-6)
            }
        };
        if let Some(part) = part {
            let id = self.add(Geometry::Brep(Arc::new(part)), [0.0; 3]);
            round(self, id, &front(18.0), 3.0, false);
            round(self, id, &front(6.0), 2.0, false);
        }
        if let Some(part) = pocket {
            let id = self.add(Geometry::Brep(Arc::new(part)), [60.0, 0.0, 0.0]);
            round(self, id, &front(16.0), 2.0, true);
        }
        let id = self.add(
            Geometry::Box {
                sx: 40.0,
                sy: 30.0,
                sz: 20.0,
            },
            [120.0, 0.0, 0.0],
        );
        for (x, y) in [(0.0, 0.0), (40.0, 0.0), (40.0, 30.0), (0.0, 30.0)] {
            let vertical = move |a: Vec3, b: Vec3| {
                [a, b]
                    .iter()
                    .all(|p| (p.x - x).abs() < 1e-6 && (p.y - y).abs() < 1e-6)
            };
            let Some(part) = self
                .bodies
                .iter()
                .find(|b| b.id == id)
                .and_then(|b| b.geom.part())
            else {
                break;
            };
            if let Some(ei) = part.edges().iter().position(|e| vertical(e.start, e.end)) {
                self.selected_edge = Some((id, ei));
                self.apply_round(crate::model::Rounding::of(8.0, false));
            }
        }
        round(
            self,
            id,
            &|a: Vec3, b: Vec3| {
                [a, b]
                    .iter()
                    .all(|p| (p.z - 20.0).abs() < 1e-6 && p.y.abs() < 1e-6)
            },
            3.0,
            false,
        );
        self.selected_edge = None;
        self.fit_view();
    }

    pub(super) fn demo_helix(&mut self) {
        let mut d = SketchData::new(SketchPlane::Xy);
        let c = d.sk.add_point(20.0, 0.0);
        d.sk.add_circle(c, 2.0);
        let mut session = SketchSession::new(
            d,
            None,
            SketchOp::Helix {
                pitch: 7.0,
                turns: 4.0,
            },
        );
        session.set_status();
        self.sketch = Some(session);
        self.finish_sketch();
        self.fit_view();
    }

    /// A sketched block, a surface through two of its upper edges made 3 thick and drilled,
    /// and the block's mirror image: then the sketch is made wider, and all of it follows.
    /// With `mirror`, the Mirror window open on the block's face.
    /// A step with a hole through its low floor, a boss on the floor up to the level of the
    /// top beside it and a bar to both sides of the wall; then floor and top are made higher
    /// and all three go along. `open`: the boss's sketch opened.
    fn demo_on_face(&mut self, open: bool) {
        use crate::hole::{Fit, HoleKind, HoleSpec, SIZES};
        use crate::seat::{face_ref, on_face, End};
        use nurbix_nurbs::Vec3;
        let step = |low: f64, high: f64| {
            let op = |sx: f64, sz: f64| {
                Arc::new(Operand {
                    geom: Geometry::Box { sx, sy: 40.0, sz },
                    xf: nurbix_brep::Xform::IDENTITY,
                })
            };
            Geometry::Boolean {
                a: op(80.0, low),
                b: op(22.0, high),
                op: BoolOp::Union,
            }
        };
        let world = nurbix_brep::Xform::IDENTITY;
        let mut body = self.add(step(10.0, 24.0), [0.0; 3]);
        refresh_cache(&self.bodies, &mut self.cache);
        let Some(part) = self.cache.get(body).and_then(|c| c.part.clone()) else {
            return;
        };
        let flat = |z: f64| {
            (0..part.faces.len()).find(|&i| {
                on_face(&part, i, &world)
                    .is_some_and(|on| on.normal[2] > 0.9 && (on.origin[2] - z).abs() < 1e-6)
            })
        };
        let (Some(floor), Some(top)) = (flat(10.0), flat(24.0)) else {
            return;
        };
        let m8 = SIZES.iter().position(|s| s.name == "M8").unwrap_or(0);
        let hole = HoleSpec::standard(HoleKind::Counterbore, m8, Fit::Normal, None, 60.0);
        let (up, x) = (Vec3::new(0.0, 0.0, 1.0), Vec3::new(1.0, 0.0, 0.0));
        let mut drill = hole.sketch(Vec3::new(66.0, 20.0, 10.0), up, x);
        drill.on = on_face(&part, floor, &world);
        let mut boss = SketchData::new(SketchPlane::Custom {
            origin: [42.0, 20.0, 10.0],
            normal: [0.0, 0.0, 1.0],
            x: [1.0, 0.0, 0.0],
        });
        let c = boss.sk.add_point(0.0, 0.0);
        boss.sk.add_circle(c, 7.0);
        boss.on = on_face(&part, floor, &world);
        boss.end = face_ref(&part, top).map_or(End::Blind, End::UpTo);
        for (data, op, join) in [
            (drill, crate::hole::OP, BoolOp::Subtract),
            (boss, SketchOp::Extrude { depth: 5.0 }, BoolOp::Union),
        ] {
            let data = Arc::new(data);
            let tool = self.add(Geometry::Sketch { data, op }, [0.0; 3]);
            self.combine(body, tool, join);
            body = self.bodies.last().map_or(body, |b| b.id);
        }
        // floor and top higher
        let rev = self.rev();
        if let Some(b) = self.bodies.iter_mut().find(|b| b.id == body) {
            // (under the hole and the boss)
            let mut g = &mut b.geom;
            for _ in 0..2 {
                if let Geometry::Boolean { a, .. } = g {
                    g = &mut Arc::make_mut(a).geom;
                }
            }
            *g = step(20.0, 45.0);
            b.rev = rev;
            if open {
                if let Some(t) = crate::seat::tool_now(&b.geom, 1) {
                    let mut s = SketchSession::new(t.data, Some(body), t.op);
                    s.tool_index = Some(1);
                    s.levels = t.levels;
                    s.join = Join::Boss;
                    self.sketch = Some(s);
                }
            }
        }
        refresh_cache(&self.bodies, &mut self.cache);
        self.selected = Some(body);
        self.camera.set_view(-55.0, 30.0);
        self.fit_view();
    }

    /// A round pipe end, a square flange face and what goes between them, and a bend through
    /// three sections. `open`: the first with its window open on it.
    /// Pipe flanges joined by bolts, all of them components of one part ("components"), one
    /// joint open for editing in place ("components-open").
    fn demo_components(&mut self, demo: &str) {
        use crate::fastener::{Fastener, FastenerKind};
        let n = 12;
        let pipe = |app: &mut Self, up: bool| {
            // a flange with its holes, and the pipe on it
            let s = if up { 1.0 } else { -1.0 };
            let mut d = SketchData::new(SketchPlane::Xy);
            let c = d.sk.add_point(0.0, 0.0);
            d.sk.add_circle(c, 60.0);
            d.sk.add_circle(c, 26.0);
            for k in 0..n {
                let a = k as f64 * std::f64::consts::TAU / n as f64;
                let p = d.sk.add_point(47.0 * a.cos(), 47.0 * a.sin());
                d.sk.add_circle(p, 4.5);
            }
            let op = SketchOp::Extrude { depth: 12.0 * s };
            let data = Arc::new(d);
            let flange = app.add(Geometry::Sketch { data, op }, [0.0; 3]);
            let mut d = SketchData::new(SketchPlane::Xy);
            let c = d.sk.add_point(0.0, 0.0);
            d.sk.add_circle(c, 32.0);
            d.sk.add_circle(c, 26.0);
            let op = SketchOp::Extrude { depth: 60.0 * s };
            let data = Arc::new(d);
            let tube = app.add(Geometry::Sketch { data, op }, [0.0; 3]);
            app.combine(flange, tube, BoolOp::Union);
            let id = app.bodies.last().map_or(0, |b| b.id);
            app.bodies.retain(|b| b.id != flange && b.id != tube);
            if let Some(b) = app.bodies.last_mut() {
                b.name = if up {
                    tr("Upper pipe")
                } else {
                    tr("Lower pipe")
                }
                .into();
                b.color = [0.55, 0.62, 0.70];
            }
            id
        };
        let (upper, lower) = (pipe(self, true), pipe(self, false));
        let part = |app: &mut Self, kind, z: f64, turn: f64, color: [f32; 3]| {
            let fastener = Fastener::new(kind, "M8", 35.0);
            let id = app.add(Geometry::Fastener(fastener), [47.0, 0.0, z]);
            if let Some(b) = app.bodies.last_mut() {
                (b.color, b.rot[0]) = (color, turn);
            }
            id
        };
        let bolt = part(self, FastenerKind::HexBolt, 12.0, 0.0, [0.82, 0.68, 0.34]);
        let nut = part(self, FastenerKind::HexNut, -12.0, 180.0, [0.40, 0.42, 0.46]);
        self.pick_bodies(&[bolt, nut]);
        self.make_component();
        let set = self.bodies.assembly.comps.last().map_or(0, |c| c.id);
        self.rename_component(set, tr("Bolt set"));
        self.selected = Some(bolt);
        self.apply_pattern(super::PatternDialog {
            circular: true,
            count: n,
            axis: [0.0, 0.0, 1.0],
            angle: 360.0,
            ..Default::default()
        });
        let all: Vec<u64> = self.bodies.iter().map(|b| b.id).collect();
        self.pick_bodies(&all);
        self.make_component();
        let joint = self
            .bodies
            .iter()
            .find(|b| b.id == upper)
            .and_then(|b| b.member);
        let joint = joint.map_or(0, |m| m.comp);
        self.rename_component(joint, tr("Flange joint"));
        for k in 1..3 {
            let step = Vec3::new(150.0 * k as f64, 0.0, 0.0);
            self.insert_like(joint, nurbix_brep::Xform::translation(step));
        }
        self.settle_components();
        if demo == "components-open" {
            self.open_component(Some(joint));
            self.settle_components();
            self.pick_bodies(&[lower]);
        } else {
            self.pick_bodies(&self.whole_unit(upper));
            // one bolt made longer: all of them are
            if let Some(b) = self.bodies.iter_mut().find(|b| b.id == bolt) {
                if let Geometry::Fastener(f) = &mut b.geom {
                    f.length = 45.0;
                }
                self.next_rev += 1;
                b.rev = self.next_rev;
            }
            self.settle_components();
        }
        refresh_cache(&self.bodies, &mut self.cache);
        self.camera.set_view(-62.0, 26.0);
        self.fit_view();
    }

    /// A mouse's body lofted through three sections and led by its outlines from above and from
    /// the side, a mark laid onto it, and a ring lofted closed round it. `open`: the loft
    /// opened to be changed.
    fn demo_curves(&mut self, open: bool) {
        use crate::derived::{Curve, Make, Source, Wires};
        use nurbix_brep::sections::LoftHow;
        use nurbix_brep::{EdgeRef, Xform};
        let flat = |app: &mut Self, plane: SketchPlane, w: f64, h: f64| {
            let mut d = SketchData::new(plane);
            // half an ellipse over its base
            let c = d.sk.add_point(0.0, 0.0);
            let ends = [d.sk.add_point(-w, 0.0), d.sk.add_point(w, 0.0)];
            let mut through = vec![ends[1]];
            for k in 1..8 {
                let a = std::f64::consts::PI * k as f64 / 8.0;
                through.push(d.sk.add_point(w * a.cos(), h * a.sin()));
            }
            through.push(ends[0]);
            d.sk.add_line(ends[0], ends[1]);
            d.sk.add_spline(through);
            let _ = c;
            let (data, op) = (Arc::new(d), SketchOp::Flat);
            app.add(Geometry::Sketch { data, op }, [0.0; 3])
        };
        let through = |app: &mut Self, points: Vec<[f64; 3]>, closed: bool| {
            let make = Make::Wires(Wires::Through {
                points,
                closed,
                ends: [None; 2],
            });
            let from = Vec::new();
            app.add(Geometry::Linked { from, make }, [0.0; 3])
        };
        // (across the length, X)
        let across = |x: f64| SketchPlane::Custom {
            origin: [x, 0.0, 0.0],
            normal: [1.0, 0.0, 0.0],
            x: [0.0, 1.0, 0.0],
        };
        let sizes = [(-50.0, 24.0, 14.0), (0.0, 27.0, 34.0), (50.0, 28.0, 16.0)];
        let mut ids: Vec<u64> = sizes
            .iter()
            .map(|(x, w, h)| flat(self, across(*x), *w, *h))
            .collect();
        for side in [1.0, -1.0] {
            let p = [
                (-50.0, 24.0),
                (-25.0, 29.5),
                (0.0, 27.0),
                (25.0, 26.0),
                (50.0, 28.0),
            ];
            let points = p.map(|(x, y)| [x, side * y, 0.0]).to_vec();
            ids.push(through(self, points, false));
        }
        let top = [
            (-50.0, 14.0),
            (-28.0, 32.0),
            (0.0, 34.0),
            (28.0, 25.0),
            (50.0, 16.0),
        ];
        ids.push(through(self, top.map(|(x, z)| [x, 0.0, z]).to_vec(), false));
        refresh_cache(&self.bodies, &mut self.cache);
        let source = |app: &Self, id: u64| {
            let b = app.bodies.iter().find(|b| b.id == id).expect("made above");
            Source::new(b, Xform::IDENTITY)
        };
        let from: Vec<Source> = ids.iter().map(|id| source(self, *id)).collect();
        let face = |k: usize| FaceRef::of(&from[k].part().expect("flat"), 0).expect("a face");
        let make = Make::Loft {
            faces: (0..3).map(|k| (k, face(k))).collect(),
            how: LoftHow::default(),
            guides: (3..6)
                .map(|from| Curve::Edge {
                    from,
                    edge: EdgeRef::index(0),
                })
                .collect(),
        };
        let mouse = self.add(Geometry::Linked { from, make }, [0.0; 3]);
        let mark = [[24.0, 0.0], [32.0, 7.0], [40.0, 0.0], [32.0, -7.0]];
        let mark = through(self, mark.map(|p| [p[0], p[1], 60.0]).to_vec(), true);
        refresh_cache(&self.bodies, &mut self.cache);
        let make = Make::Wires(Wires::Project {
            curves: vec![Curve::Edge {
                from: 0,
                edge: EdgeRef::index(0),
            }],
            onto: 1,
            dir: None,
            all: false,
        });
        let from = vec![source(self, mark), source(self, mouse)];
        self.add(Geometry::Linked { from, make }, [0.0; 3]);
        // the ring: ellipses round the mouse
        let rounds: Vec<Source> = (0..10)
            .map(|k| {
                let a = std::f64::consts::TAU * k as f64 / 10.0;
                let (s, c) = a.sin_cos();
                let mut d = SketchData::new(SketchPlane::Custom {
                    origin: [90.0 * c, 62.0 * s, 5.0],
                    normal: [-90.0 * s, 62.0 * c, 0.0],
                    x: [0.0, 0.0, 1.0],
                });
                let o = d.sk.add_point(0.0, 0.0);
                d.sk.add_circle(o, if k % 2 == 0 { 7.0 } else { 4.5 });
                let (data, op) = (Arc::new(d), SketchOp::Flat);
                let id = self.add(Geometry::Sketch { data, op }, [0.0; 3]);
                ids.push(id);
                source(self, id)
            })
            .collect();
        let face = |s: &Source| FaceRef::of(&s.part().expect("flat"), 0).expect("a face");
        let make = Make::Loft {
            faces: rounds.iter().map(face).enumerate().collect(),
            how: LoftHow {
                ring: true,
                ..Default::default()
            },
            guides: Vec::new(),
        };
        self.add(Geometry::Linked { from: rounds, make }, [0.0; 3]);
        for b in self.bodies.iter_mut() {
            // (the guides stay in sight, what they are of is used up)
            b.visible = !(ids[..3].contains(&b.id) || ids[6..].contains(&b.id) || b.id == mark);
        }
        refresh_cache(&self.bodies, &mut self.cache);
        self.camera.set_view(-52.0, 32.0);
        self.fit_view();
        self.loft_wanted = open.then_some(mouse);
    }

    fn demo_loft_sections(&mut self, open: bool) {
        let at = |o: [f64; 3], n: [f64; 3]| SketchPlane::Custom {
            origin: o,
            normal: n,
            x: [0.0, 1.0, 0.0],
        };
        let flat = |app: &mut Self, plane, round: Option<f64>, size: f64| {
            let mut d = SketchData::new(plane);
            for s in [size, size * 0.8] {
                match round {
                    Some(k) => {
                        let c = d.sk.add_point(0.0, 0.0);
                        d.sk.add_circle(c, s * k);
                    }
                    None => {
                        let p = [[-s, -s], [s, -s], [s, s], [-s, s]]
                            .map(|p| d.sk.add_point(p[0], p[1]));
                        for i in 0..4 {
                            d.sk.add_line(p[i], p[(i + 1) % 4]);
                        }
                    }
                }
            }
            let (data, op) = (Arc::new(d), SketchOp::Flat);
            app.add(Geometry::Sketch { data, op }, [0.0; 3])
        };
        let up = [0.0, 0.0, 1.0];
        for (sections, square) in [
            (
                vec![
                    (at([0.0; 3], up), None, 20.0),
                    (at([0.0, 0.0, 45.0], up), Some(1.0), 11.0),
                ],
                [None, Some(1.0)],
            ),
            (
                vec![
                    (at([70.0, 0.0, 0.0], up), Some(1.0), 16.0),
                    (at([90.0, 0.0, 45.0], [0.7, 0.0, 0.7]), None, 9.0),
                    (at([135.0, 0.0, 60.0], [1.0, 0.0, 0.0]), Some(1.0), 12.0),
                ],
                [Some(1.0), Some(1.0)],
            ),
        ] {
            for (plane, round, size) in sections {
                flat(self, plane, round, size);
            }
            refresh_cache(&self.bodies, &mut self.cache);
            self.selected_face = None;
            self.open_loft();
            if let Some(mut d) = self.loft_dialog.take() {
                d.set_square(square);
                self.apply_loft(d);
            }
            refresh_cache(&self.bodies, &mut self.cache);
        }
        self.camera.set_view(-60.0, 24.0);
        self.fit_view();
        self.loft_wanted = self.selected.filter(|_| open);
    }

    /// A block, a plane a parameter's distance over its top and a body sketched on the plane,
    /// and one sketched on the block's side; then the block is made larger. `open`: the plane
    /// opened to be changed.
    fn demo_on_plane(&mut self, open: bool) {
        use crate::place::{Base, Face, PlaneOf, Recipe, Size};
        let block = |x: f64, z: f64| Geometry::Box {
            sx: x,
            sy: 40.0,
            sz: z,
        };
        self.settings.parameters = vec![("gap".into(), "12".into())];
        let base = self.add(block(60.0, 10.0), [0.0; 3]);
        refresh_cache(&self.bodies, &mut self.cache);
        let face = |n: usize| {
            let b = self.bodies.iter().find(|b| b.id == base)?;
            let part = self.cache.get(base)?.part.as_ref()?;
            (0..part.faces.len())
                .filter_map(|i| Face::of(b, part, i))
                .find(|f| f.on.normal[n] > 0.9)
        };
        let (Some(top), Some(side)) = (face(2), face(0)) else {
            return;
        };
        let up = [[0.0, 0.0, 10.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]];
        let size = Size {
            value: 0.0,
            expr: "gap".into(),
        };
        let mut from = Recipe::Offset(PlaneOf::Face(top, up), size);
        let vars = [("gap".to_string(), 12.0)].into();
        let Some(kind) = from.first(&self.bodies, &self.cache, &[], &vars) else {
            return;
        };
        let Some(plane) = kind.sketch_plane() else {
            return;
        };
        self.settings.references.push(RefGeom {
            id: 1,
            name: "Plane 1".into(),
            kind,
            visible: true,
            from: Some(from),
        });
        let was = crate::place::flat(&plane);
        let out = SketchPlane::Custom {
            origin: [60.0, 0.0, 0.0],
            normal: [1.0, 0.0, 0.0],
            x: [0.0, 1.0, 0.0],
        };
        for (plane, at, r, base) in [
            (plane, [30.0, 20.0], 14.0, Base::Plane { id: 1, was }),
            (out, [20.0, 5.0], 4.0, Base::Face(side)),
        ] {
            let mut d = SketchData::new(plane);
            let c = d.sk.add_point(at[0], at[1]);
            d.sk.add_circle(c, r);
            d.base = Some(base);
            let op = SketchOp::Extrude { depth: 8.0 };
            let data = Arc::new(d);
            self.add(Geometry::Sketch { data, op }, [0.0; 3]);
        }
        let rev = self.rev();
        if let Some(b) = self.bodies.iter_mut().find(|b| b.id == base) {
            (b.geom, b.rev) = (block(75.0, 22.0), rev);
        }
        refresh_cache(&self.bodies, &mut self.cache);
        self.follow_places();
        refresh_cache(&self.bodies, &mut self.cache);
        self.selected = self.bodies.last().map(|b| b.id);
        self.camera.set_view(-50.0, 28.0);
        self.fit_view();
        if open {
            self.change_reference(1);
        }
    }

    fn demo_linked(&mut self, mirror: bool) {
        use nurbix_nurbs::Vec3;
        let block = |w: f64| {
            let mut d = SketchData::new(SketchPlane::Xy);
            let p =
                [[0.0, 0.0], [w, 0.0], [w, 24.0], [0.0, 24.0]].map(|p| d.sk.add_point(p[0], p[1]));
            for i in 0..4 {
                d.sk.add_line(p[i], p[(i + 1) % 4]);
            }
            Geometry::Sketch {
                data: Arc::new(d),
                op: SketchOp::Extrude { depth: 10.0 },
            }
        };
        let base = self.add(block(30.0), [0.0; 3]);
        refresh_cache(&self.bodies, &mut self.cache);
        for y in [0.0, 24.0] {
            if let Some(e) = self.edge_nearest(base, Vec3::new(15.0, y, 10.0)) {
                self.pick_curve(base, e);
            }
        }
        self.surface_cmd(super::palette::Cmd::SurfSkin);
        let skin = self.bodies.last().map_or(0, |b| b.id);
        self.commit_face_edit(skin, crate::model::FaceEdit::Thicken { d: 3.0 });
        let pin = self.add(Geometry::Cylinder { r: 4.0, h: 40.0 }, [12.0, 12.0, -5.0]);
        self.apply_boolean(skin, pin, BoolOp::Subtract);
        let plate = self.bodies.last().map_or(0, |b| b.id);
        if let Some(b) = self.bodies.iter_mut().find(|b| b.id == plate) {
            b.pos = [0.0, 0.0, 14.0];
        }
        self.selected = Some(base);
        self.mirror_selected([0.0, 1.0, 0.0]);
        // the first dimension changed
        let rev = self.rev();
        if let Some(b) = self.bodies.iter_mut().find(|b| b.id == base) {
            b.geom = block(55.0);
            b.rev = rev;
        }
        let next = &mut self.next_rev;
        crate::derived::relink(&mut self.bodies, |_| {
            *next += 1;
            *next
        });
        refresh_cache(&self.bodies, &mut self.cache);
        self.selected = Some(plate);
        self.camera.set_view(-50.0, 30.0);
        self.fit_view();
        if mirror {
            self.selected = Some(base);
            self.open_mirror();
        }
    }

    /// Sweeps along model edges picked together, as Ctrl+click picks them: a round bar laid
    /// round the top of a plate (closed, every corner mitred) and a square bar along three
    /// edges of a block that bend out of one plane.
    pub(super) fn demo_sweep_edges(&mut self) {
        let plate = nurbix_brep::primitives::box_part(60.0, 40.0, 10.0);
        let top: Vec<usize> = plate
            .edges()
            .iter()
            .enumerate()
            .filter(|(_, e)| (e.start.z - 10.0).abs() < 1e-9 && (e.end.z - 10.0).abs() < 1e-9)
            .map(|(i, _)| i)
            .collect();
        let block = nurbix_brep::primitives::box_part(30.0, 30.0, 30.0);
        let on = |e: &nurbix_brep::Edge, f: &dyn Fn(Vec3) -> bool| f(e.start) && f(e.end);
        let near = |a: f64, b: f64| (a - b).abs() < 1e-9;
        let bend: Vec<usize> = block
            .edges()
            .iter()
            .enumerate()
            .filter(|(_, e)| {
                on(e, &|p| near(p.y, 0.0) && near(p.z, 0.0))
                    || on(e, &|p| near(p.x, 30.0) && near(p.y, 0.0))
                    || on(e, &|p| near(p.x, 30.0) && near(p.z, 30.0))
            })
            .map(|(i, _)| i)
            .collect();
        self.sweep_demo_edges(block, [0.0, 70.0, 0.0], &bend, false);
        self.sweep_demo_edges(plate, [0.0; 3], &top, true);
        self.edge_mode = true;
        self.fit_view();
    }

    /// Add `part` at `offset` and sweep a round (or square) bar along its edges `picks`, joined
    /// in order; the edges stay picked.
    pub(super) fn sweep_demo_edges(
        &mut self,
        part: nurbix_brep::Part,
        offset: [f64; 3],
        picks: &[usize],
        round: bool,
    ) {
        use crate::sketcher::{edge_path, order_edges};
        let edges = part.edges();
        let ends: Vec<_> = edges.iter().map(|e| (e.start, e.end)).collect();
        let id = self.add(Geometry::Brep(Arc::new(part.clone())), offset);
        let Ok((order, closed)) = order_edges(&ends, picks, 1e-6) else {
            return;
        };
        let to_world = nurbix_brep::Xform::translation(Vec3::new(offset[0], offset[1], offset[2]));
        let path = edge_path(&edges, &order, closed, &to_world, 0.02);
        let mut d = SketchData::new(SketchPlane::Xy);
        let s = [path.points[0].x, path.points[0].y];
        let sk = &mut d.sk;
        if round {
            let c = sk.add_point(s[0], s[1]);
            sk.add_circle(c, 2.0);
        } else {
            let q = [(-2.0, -2.0), (2.0, -2.0), (2.0, 2.0), (-2.0, 2.0)]
                .map(|(x, y)| sk.add_point(s[0] + x, s[1] + y));
            for i in 0..4 {
                sk.add_line(q[i], q[(i + 1) % 4]);
            }
        }
        d.edge_path = path.points.iter().map(|p| [p.x, p.y, p.z]).collect();
        d.edge_corners = path.corners;
        let mut session = SketchSession::new(
            d,
            None,
            SketchOp::Sweep {
                twist: 0.0,
                scale: 1.0,
                rise: 0.0,
            },
        );
        session.set_status();
        self.sketch = Some(session);
        self.finish_sketch();
        eprintln!("sweep_edges demo: {}", self.status);
        let rev = self.bodies.iter().find(|b| b.id == id).map_or(0, |b| b.rev);
        self.selected_edge = picks.last().map(|&e| (id, e));
        self.edge_set = Some((id, rev, picks.to_vec()));
    }

    pub(super) fn demo_sweep(&mut self) {
        let mut d = SketchData::new(SketchPlane::Xy);
        let sk = &mut d.sk;
        let p = [
            sk.add_point(0.0, 0.0),
            sk.add_point(60.0, 0.0),
            sk.add_point(90.0, 30.0),
            sk.add_point(90.0, 80.0),
        ];
        let c = sk.add_point(60.0, 30.0);
        sk.add_line(p[0], p[1]);
        sk.add_arc(c, p[1], p[2]);
        sk.add_line(p[2], p[3]);
        let q = [
            sk.add_point(-8.0, -5.0),
            sk.add_point(8.0, -5.0),
            sk.add_point(8.0, 5.0),
            sk.add_point(-8.0, 5.0),
        ];
        for i in 0..4 {
            sk.add_line(q[i], q[(i + 1) % 4]);
        }
        let hc = sk.add_point(0.0, 0.0);
        sk.add_circle(hc, 3.0);
        let mut session = SketchSession::new(
            d,
            None,
            SketchOp::Sweep {
                twist: 60.0,
                scale: 0.7,
                rise: 0.0,
            },
        );
        session.set_status();
        self.sketch = Some(session);
        self.finish_sketch();
        self.fit_view();
    }

    /// A hollow pipe along a line–arc–line path.
    pub(super) fn demo_pipe(&mut self) {
        let mut d = SketchData::new(SketchPlane::Xy);
        let sk = &mut d.sk;
        let p = [
            sk.add_point(0.0, 0.0),
            sk.add_point(60.0, 0.0),
            sk.add_point(100.0, 40.0),
            sk.add_point(100.0, 100.0),
        ];
        let c = sk.add_point(60.0, 40.0);
        sk.add_line(p[0], p[1]);
        sk.add_arc(c, p[1], p[2]);
        sk.add_line(p[2], p[3]);
        let mut session = SketchSession::new(
            d,
            None,
            SketchOp::Pipe {
                radius: 8.0,
                wall: 2.0,
            },
        );
        session.set_status();
        self.sketch = Some(session);
        self.finish_sketch();
        self.fit_view();
    }

    /// A twisted, tapered tower next to an open container, both from sketches.
    pub(super) fn demo_loft(&mut self) {
        let square = |x0: f64, y0: f64, w: f64, h: f64| {
            let mut d = SketchData::new(SketchPlane::Xy);
            let p = [
                d.sk.add_point(x0, y0),
                d.sk.add_point(x0 + w, y0),
                d.sk.add_point(x0 + w, y0 + h),
                d.sk.add_point(x0, y0 + h),
            ];
            for i in 0..4 {
                d.sk.add_line(p[i], p[(i + 1) % 4]);
            }
            d
        };
        for (d, op) in [
            (
                square(-15.0, -15.0, 30.0, 30.0),
                SketchOp::Loft {
                    depth: 60.0,
                    scale: 0.4,
                    twist: 90.0,
                },
            ),
            (
                square(25.0, -20.0, 50.0, 40.0),
                SketchOp::Shell {
                    depth: 25.0,
                    wall: 3.0,
                    floor: 4.0,
                },
            ),
        ] {
            let mut session = SketchSession::new(d, None, op);
            session.set_status();
            self.sketch = Some(session);
            self.finish_sketch();
        }
        self.fit_view();
    }

    /// Text in a sketch (the built-in font) extruded into letters.
    pub(super) fn demo_text(&mut self) {
        let mut d = SketchData::new(SketchPlane::Xy);
        if let Ok(data) = crate::text::font_data(&crate::text::fonts()[0]) {
            if let Ok(contours) = crate::text::outlines(&data, 0, "Nurbix 8", 20.0, [0.0, 0.0]) {
                crate::text::add_to_sketch(&mut d.sk, &contours, 1e-6);
            }
        }
        let mut session = SketchSession::new(d, None, SketchOp::Extrude { depth: 4.0 });
        session.set_status();
        self.sketch = Some(session);
        self.finish_sketch();
        self.fit_view();
    }

    /// A vase: a profile of lines and arcs revolved about the Y axis.
    pub(super) fn demo_revolve(&mut self) {
        let mut d = SketchData::new(SketchPlane::Xy);
        let sk = &mut d.sk;
        let p0 = sk.add_point(0.0, 0.0);
        let p1 = sk.add_point(30.0, 0.0);
        let p2 = sk.add_point(30.0, 8.0);
        let top = sk.add_point(18.0, 100.0);
        let rim = sk.add_point(0.0, 100.0);
        sk.add_line(p0, p1);
        sk.add_line(p1, p2);
        // belly: arc centred at (-20, 54) through (30,8)… approximated with centre and end points
        let ctr = sk.add_point(-10.0, 54.0);
        let end = sk.add_point(26.0, 92.0);
        sk.add_arc(ctr, p2, end);
        sk.add_line(end, top);
        sk.add_line(top, rim);
        sk.add_line(rim, p0);
        let mut session = SketchSession::new(
            d,
            None,
            SketchOp::Revolve {
                axis: nurbix_brep::ProfileAxis::Y,
                angle: 360.0,
            },
        );
        session.set_status();
        self.sketch = Some(session);
        self.finish_sketch();
        self.fit_view();
    }

    /// A block with a square-cornered pocket and a round one cut from a sketch on its top.
    /// A plate with four through holes Ø6 and two blind holes Ø4 8 deep, the drilling
    /// dialog open on them.
    pub(super) fn demo_drill(&mut self) {
        let mut id = self.add(
            Geometry::Box {
                sx: 60.0,
                sy: 40.0,
                sz: 20.0,
            },
            [0.0; 3],
        );
        // (centres, radius, cut depth): through, then blind
        let through = [(10.0, 10.0), (50.0, 10.0), (10.0, 30.0), (50.0, 30.0)];
        let blind = [(30.0, 20.0), (22.0, 12.0)];
        for (centres, r, depth) in [(&through[..], 3.0, -25.0), (&blind[..], 2.0, -8.0)] {
            refresh_cache(&self.bodies, &mut self.cache);
            let Some(body) = self.bodies.iter().find(|b| b.id == id).cloned() else {
                return;
            };
            let top = self.cache.get(id).and_then(|b| {
                (0..b.face_ranges.len())
                    .find(|&f| {
                        matches!(face_plane(&body, b, f),
                            Some(crate::sketch::SketchPlane::Custom { normal, origin, .. })
                                if normal[2] > 0.9 && origin[2] > 19.0)
                    })
                    .and_then(|f| face_plane(&body, b, f))
            });
            let Some(plane) = top else { return };
            let mut d = SketchData::new(plane);
            for &(x, y) in centres {
                let c = d.sk.add_point(x, y);
                d.sk.add_circle(c, r);
            }
            self.sketch = Some(
                SketchSession::new(d, None, SketchOp::Extrude { depth }).on_target(id, Join::Cut),
            );
            self.finish_sketch();
            id = self.bodies.last().map(|b| b.id).unwrap_or(id);
        }
        self.selected = Some(id);
        self.fit_view();
        self.cam.drill_open = true;
        self.drill_find();
    }

    /// A welded 400 × 300 frame of 40 × 40 × 3 tube on XY, with its cut list.
    pub(super) fn demo_weldment(&mut self) {
        let mut d = SketchData::new(crate::sketch::SketchPlane::Xy);
        let p = [
            d.sk.add_point(0.0, 0.0),
            d.sk.add_point(400.0, 0.0),
            d.sk.add_point(400.0, 300.0),
            d.sk.add_point(0.0, 300.0),
        ];
        for i in 0..4 {
            d.sk.add_line(p[i], p[(i + 1) % 4]);
        }
        self.sketch = Some(SketchSession::new(
            d,
            None,
            SketchOp::Weldment { section: 0 },
        ));
        self.finish_sketch();
        self.selected = self.bodies.last().map(|b| b.id);
        self.fit_view();
    }

    pub(super) fn demo_pocket(&mut self) {
        let id = self.add(
            Geometry::Box {
                sx: 60.0,
                sy: 40.0,
                sz: 20.0,
            },
            [0.0; 3],
        );
        refresh_cache(&self.bodies, &mut self.cache);
        let body = self.bodies.iter().find(|b| b.id == id).cloned().unwrap();
        let top = self.cache.get(id).and_then(|b| (0..b.face_ranges.len()).find(|&f| matches!(face_plane(&body, b, f), Some(crate::sketch::SketchPlane::Custom { normal, .. }) if normal[2] > 0.9)).and_then(|f| face_plane(&body, b, f)));
        if let Some(plane) = top {
            let mut d = SketchData::new(plane);
            let sk = &mut d.sk;
            let p = [
                sk.add_point(8.0, 8.0),
                sk.add_point(30.0, 8.0),
                sk.add_point(30.0, 32.0),
                sk.add_point(8.0, 32.0),
            ];
            for i in 0..4 {
                sk.add_line(p[i], p[(i + 1) % 4]);
            }
            let c = sk.add_point(45.0, 20.0);
            sk.add_circle(c, 7.0);
            self.sketch = Some(
                SketchSession::new(d, None, SketchOp::Extrude { depth: -8.0 })
                    .on_target(id, Join::Cut),
            );
            self.finish_sketch();
        }
        self.selected = self.bodies.last().map(|b| b.id);
        self.fit_view();
    }

    pub(super) fn demo_boolean(&mut self) {
        let block = self.add(
            Geometry::Box {
                sx: 40.0,
                sy: 40.0,
                sz: 20.0,
            },
            [0.0; 3],
        );
        let bore = self.add(Geometry::Cylinder { r: 8.0, h: 30.0 }, [20.0, 20.0, -5.0]);
        let ball = self.add(Geometry::Sphere { r: 14.0 }, [20.0, 20.0, 20.0]);
        let tube = self.add(Geometry::Cylinder { r: 5.0, h: 50.0 }, [5.0, 20.0, 10.0]);
        if let Some(t) = self.bodies.iter_mut().find(|b| b.id == tube) {
            t.rot = [0.0, 90.0, 0.0];
            t.pos = [-5.0, 12.0, 10.0];
        }
        self.apply_boolean(block, bore, BoolOp::Subtract);
        let r1 = self.selected.unwrap_or(block);
        self.apply_boolean(r1, ball, BoolOp::Subtract);
        let r2 = self.selected.unwrap_or(r1);
        self.apply_boolean(r2, tube, BoolOp::Subtract);
        self.fit_view();
    }

    pub(super) fn demo_scene(&mut self) {
        self.add(
            Geometry::Box {
                sx: 3.0,
                sy: 3.0,
                sz: 2.0,
            },
            [-6.0, -1.5, 0.0],
        );
        self.add(Geometry::Cylinder { r: 1.2, h: 3.0 }, [-1.0, 0.0, 0.0]);
        self.add(Geometry::Sphere { r: 1.5 }, [3.5, 0.0, 1.5]);
        self.add(
            Geometry::Torus {
                major: 2.0,
                minor: 0.6,
            },
            [8.0, 0.0, 0.6],
        );
        self.add(Geometry::Cone { r: 1.4, h: 3.0 }, [3.5, 5.0, 0.0]);
        self.selected = None;
        self.undo.clear();
        self.fit_view();
    }

    /// A bearing plate toleranced on its faces, the Dimensions and tolerances panel open: with
    /// a callout being set, or a face picked.
    fn demo_tolerances(&mut self, picked_face: bool) {
        use crate::callout::{self, Callout, Says, Size};
        use nurbix_mesh::drawing::gdt::{Characteristic as C, Frame, Kin, Material};
        use nurbix_mesh::drawing::Removal;
        let mut part = self.add(
            Geometry::Box {
                sx: 90.0,
                sy: 60.0,
                sz: 14.0,
            },
            [0.0; 3],
        );
        let mut cut = |app: &mut Self, r: f64, h: f64, at: [f64; 3], op| {
            let tool = app.add(Geometry::Cylinder { r, h }, at);
            app.apply_boolean(part, tool, op);
            part = app.bodies.last().map_or(part, |b| b.id);
        };
        cut(self, 20.0, 40.0, [45.0, 30.0, 0.0], BoolOp::Union);
        cut(self, 12.0, 60.0, [45.0, 30.0, -10.0], BoolOp::Subtract);
        for at in [[12.0, 12.0], [78.0, 12.0], [12.0, 48.0], [78.0, 48.0]] {
            cut(self, 4.5, 40.0, [at[0], at[1], -10.0], BoolOp::Subtract);
        }
        self.selected = None;
        refresh_cache(&self.bodies, &mut self.cache);
        let Some(built) = self.cache.get(part).cloned() else {
            return;
        };
        let Some(solid) = built.part.clone() else {
            return;
        };
        let flat = |n: [f64; 3], at: f64| {
            (0..solid.faces.len()).find(|i| match &solid.faces[*i].surface {
                nurbix_brep::Surface::Plane(f) => {
                    let n = Vec3::new(n[0], n[1], n[2]);
                    let m = nurbix_brep::naming::face_middle(&solid.faces[*i]);
                    f.z.cross(n).length() < 1e-6 && (m.dot(n) - at).abs() < 1e-6
                }
                _ => false,
            })
        };
        let round = |r: f64| -> Vec<usize> {
            (0..solid.faces.len())
                .filter(|i| {
                    callout::kin(&solid, *i) == Kin::Cylinder
                        && matches!(&solid.faces[*i].surface,
                            nurbix_brep::Surface::Cylinder { radius, .. } if (radius - r).abs() < 1e-6)
                })
                .collect()
        };
        let frame = |what, zone, round, material, datums: &[(&str, Material)]| {
            Says::Frame(Frame {
                what,
                zone,
                round,
                material,
                datums: datums.iter().map(|(d, m)| (d.to_string(), *m)).collect(),
            })
        };
        let any = Material::Any;
        let sized = |after: &str, limits| {
            Says::Size(Size {
                after: after.into(),
                limits,
                ..Size::default()
            })
        };
        let one = |f: Option<usize>| f.into_iter().collect::<Vec<_>>();
        let (under, top) = (flat([0.0, 0.0, 1.0], 0.0), flat([0.0, 0.0, 1.0], 40.0));
        let (left, right) = (flat([1.0, 0.0, 0.0], 0.0), flat([1.0, 0.0, 0.0], 90.0));
        let (bore, bolts) = (round(12.0), round(4.5));
        let mut all: Vec<Callout> = Vec::new();
        let mut give = |on: Vec<usize>, to: Option<usize>, says| {
            let c = Callout {
                on: on.iter().filter_map(|f| FaceRef::of(&solid, *f)).collect(),
                to: to.and_then(|f| FaceRef::of(&solid, f)),
                says,
                dir: Vec3::ZERO,
                up: Vec3::ZERO,
                place: [0.0; 3],
            };
            callout::settle(&built, &mut all, c)
        };
        let m = Material::Maximum;
        give(one(under), None, Says::Datum("A".into()));
        give(one(under), None, frame(C::Flatness, 0.05, false, any, &[]));
        give(bore.clone(), None, sized(" H7", None));
        let square = frame(C::Perpendicularity, 0.03, true, any, &[("A", any)]);
        give(bore.clone(), None, square);
        give(bore, None, Says::Datum("B".into()));
        give(bolts.clone(), None, sized("", Some([0.2, 0.0])));
        let place = frame(C::Position, 0.2, true, m, &[("A", any), ("B", m)]);
        let bolt = give(bolts, None, place);
        let along = frame(C::Parallelism, 0.05, false, any, &[("A", any)]);
        give(one(top), None, along);
        give(one(top), None, Says::Finish(1.6, Removal::Required));
        give(one(left), right, sized("", Some([0.1, -0.1])));
        give(one(under), top, sized("", None));
        give(Vec::new(), None, Says::Note("ISO 2768-mK".into()));
        if let Some(b) = self.bodies.iter_mut().find(|b| b.id == part) {
            b.callouts = all;
        }
        self.camera.set_view(-52.0, 34.0);
        self.selected = Some(part);
        self.open_tolerances();
        if picked_face {
            if let Some(f) = right {
                self.pick_for_tolerance(part, f, false);
            }
        } else if let Some(t) = &mut self.tol_tool {
            t.picked = Some(bolt);
        }
        self.fit_view();
    }
}

/// The demo's shaft with what driven tools make: a keyway, two flats on its collar, a hole
/// across and three in its end.
fn milled(shaft: nurbix_brep::Part) -> Result<nurbix_brep::Part, String> {
    use nurbix_brep::primitives::{box_part, cylinder_part};
    use nurbix_brep::Xform;
    let to = |x: f64, y: f64, z: f64| Xform::translation(Vec3::new(x, y, z));
    // (Z laid along X)
    let lying = Xform {
        r: [[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]],
        ..Xform::IDENTITY
    };
    let mut cuts = vec![
        box_part(14.0, 8.0, 10.0).transformed(&to(74.0, -4.0, 9.0)),
        cylinder_part(4.0, 10.0).transformed(&to(74.0, 0.0, 9.0)),
        cylinder_part(4.0, 10.0).transformed(&to(88.0, 0.0, 9.0)),
        box_part(12.0, 40.0, 10.0).transformed(&to(54.0, -20.0, 15.0)),
        box_part(12.0, 40.0, 10.0).transformed(&to(54.0, -20.0, -25.0)),
        cylinder_part(3.0, 40.0).transformed(&to(40.0, 0.0, -20.0)),
    ];
    for k in 0..3 {
        let (s, c) = (f64::from(k) * std::f64::consts::TAU / 3.0).sin_cos();
        let hole = cylinder_part(1.25, 12.0).transformed(&lying);
        cuts.push(hole.transformed(&to(92.0, 8.8 * c, 8.8 * s)));
    }
    cuts.iter().try_fold(shaft, |p, c| {
        nurbix_brep::boolean(&p, c, nurbix_mesh::csg::BoolOp::Subtract).map_err(|e| e.to_string())
    })
}

/// A label with the program's own sign, a frame and a warning stripe.
fn demo_label() -> Result<crate::look::Pic, String> {
    let sign = image::load_from_memory(include_bytes!("../../../../assets/icons/nurbix-256.png"))
        .map_err(|e| e.to_string())?
        .to_rgba8();
    let mut out = image::RgbaImage::from_fn(900, 480, |x, y| {
        let rim = x.min(899 - x).min(y.min(479 - y));
        let stripe = y > 360 && rim > 24 && (x + y) % 80 < 40;
        image::Rgba(match rim {
            0..=5 => [0, 0, 0, 0],
            6..=16 => [30, 34, 40, 255],
            _ if stripe => [30, 34, 40, 255],
            _ if y > 360 && rim > 24 => [250, 196, 20, 255],
            _ => [248, 248, 244, 255],
        })
    });
    image::imageops::overlay(&mut out, &sign, 322, 60);
    let mut file = std::io::Cursor::new(Vec::new());
    out.write_to(&mut file, image::ImageFormat::Png)
        .map_err(|e| e.to_string())?;
    crate::look::Pic::new(file.into_inner())
}

impl NurbixApp {
    /// A film of a box taken apart, or ("film-motion") of a crank drive at work, in the middle.
    fn demo_film(&mut self, what: &str) {
        use crate::film::{Scene, Way, What};
        let scene = |what, way, seconds| Scene { what, way, seconds };
        if what == "film-motion" {
            self.demo_linkage();
            self.moving_demo();
            self.moving.open = false;
            let scenes = vec![scene(What::Moves, Way::Round(90.0), 6.0)];
            return self.film_demo(scenes, 2.5);
        }
        self.demo_apart(false);
        self.toggle_explode();
        self.show_grid = false;
        let scenes = vec![
            scene(What::Apart, Way::Round(60.0), 4.0),
            scene(What::Stands, Way::Round(180.0), 4.0),
            scene(What::Together, Way::Round(120.0), 4.0),
        ];
        self.film_demo(scenes, 3.4);
    }

    /// Three scans of a bearing block, each from one side and as the scanner had it, beside the
    /// block ("scans"); laid together and onto it ("scans-laid"); made a mesh of ("scans-mesh").
    fn demo_scans(&mut self, what: &str) {
        let part = crate::scans::tests::block();
        let id = self.add(Geometry::Brep(std::sync::Arc::new(part.clone())), [0.0; 3]);
        self.selected = Some(id);
        refresh_cache(&self.bodies, &mut self.cache);
        let views = crate::scans::tests::views(&part, 60_000, 0.02);
        if what == "scans" {
            self.scans_put(views);
            self.fit_view();
            return;
        }
        let laid = crate::scans::gather(&views);
        let (mesh, _) =
            nurbix_brep::tessellate_part(&part, &nurbix_brep::TessParams::for_part(&part));
        let body = crate::scans::sampled(&mesh, 100_000);
        self.scans_put(crate::scans::onto(&laid, &body, false).unwrap_or(laid));
        if let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) {
            b.visible = false;
        }
        if what == "scans-mesh" {
            self.scans_mesh();
        }
        self.fit_view();
    }

    /// The mesh of a scanned bearing block, askew as the scanner had it, and the faces found of
    /// it ("scan-faces"); made a solid ("scan-faces-solid"), and its small
    /// roundings with it ("scan-faces-round"); a freeform body over that of a mug ("scan-freeform").
    fn demo_regions(&mut self, what: &str) {
        let mesh = match what {
            "scan-freeform" => {
                let Ok(mut mug) = super::freeform::mug().and_then(|c| c.quick(200_000)) else {
                    return;
                };
                mug.weld(1e-6);
                mug.compute_normals();
                crate::regions::tests::scan_of(&mug, 0.6)
            }
            // (a cover with small rounds along its upright edges and round its bosses)
            "scan-faces-round" => {
                let Some(mut cover) = rounded_cover() else {
                    return;
                };
                cover.weld(1e-6);
                crate::regions::tests::scan_of(&cover, 0.6)
            }
            _ => crate::regions::tests::scanned(0.5),
        };
        let id = self.add(Geometry::Mesh(std::sync::Arc::new(mesh)), [0.0; 3]);
        if let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) {
            b.name = crate::i18n::tr("Scan").into();
        }
        self.selected = Some(id);
        refresh_cache(&self.bodies, &mut self.cache);
        self.open_regions();
        let was = std::mem::replace(&mut self.work.inline, true);
        match what {
            "scan-freeform" => self.regions_drape(),
            _ => self.regions_find(),
        }
        if what != "scan-faces" && what != "scan-freeform" {
            self.regions_solid();
        }
        if what == "scan-faces-round" {
            self.regions_round();
        }
        self.work.inline = was;
        self.fit_view();
    }

    /// What was done to a plate being recorded ("macro-rec"), the macro it gave ("macro"), and
    /// many files at once ("macro-files").
    fn demo_macros(&mut self, which: &str) {
        let plate = |x: f64, y: f64| Geometry::Box {
            sx: x,
            sy: y,
            sz: 12.0,
        };
        let first = self.add(plate(80.0, 60.0), [-60.0, 0.0, 0.0]);
        self.bodies[0].name = tr("Plate").into();
        self.macros.demo_record(&self.bodies);
        refresh_cache(&self.bodies, &mut self.cache);
        for size in [8.0, 1.5] {
            // (its upright corners, then the edge round its top)
            let part = self.cache.get(first).and_then(|c| c.part.clone());
            let Some(part) = part else { return };
            let wanted = |e: &nurbix_brep::Edge| match size > 2.0 {
                true => (e.start.z - e.end.z).abs() > 1.0,
                false => e.start.z > 5.9 && e.end.z > 5.9,
            };
            let edges = part.edges();
            let all: Vec<usize> = (0..edges.len()).filter(|i| wanted(&edges[*i])).collect();
            self.selected = Some(first);
            self.edge_mode = true;
            self.selected_edge = all.first().map(|e| (first, *e));
            let rev = self.bodies[0].rev;
            self.edge_set = Some((first, rev, all));
            self.apply_round(crate::model::Rounding::of(size, size < 2.0));
            refresh_cache(&self.bodies, &mut self.cache);
        }
        let before = self.bodies.clone();
        let drill = self.add(Geometry::Cylinder { r: 9.0, h: 40.0 }, [-20.0, 30.0, -20.0]);
        self.push_undo(before);
        self.apply_boolean(first, drill, BoolOp::Subtract);
        self.edge_mode = false;
        self.edge_set = None;
        self.selected_edge = None;
        self.pick_bodies(&[]);
        if which == "macro-rec" {
            self.fit_view();
            return;
        }
        let mut m = self.macros.demo_stop(&self.bodies, tr("Plate").into());
        let spot = |m: &crate::macros::Macro, step: usize| {
            let (at, field, _) = m.steps[step].acts[0].values().into_iter().next()?;
            Some(crate::macros::Spot {
                step,
                act: 0,
                at,
                field,
            })
        };
        for step in [0, 2] {
            if let Some(s) = spot(&m, step) {
                m.ask(s, true);
            }
        }
        let other = self.add(plate(110.0, 80.0), [60.0, 0.0, 0.0]);
        self.selected = Some(other);
        refresh_cache(&self.bodies, &mut self.cache);
        self.fit_view();
        let files = match which {
            "macro-files" => ["flange.step", "cover.step", "base plate.nbx"]
                .map(std::path::PathBuf::from)
                .to_vec(),
            _ => Vec::new(),
        };
        self.macros.demo_macro(m, files);
        if which == "macro-played" {
            self.play_macro(std::path::Path::new("demo.nbmacro"));
        }
    }

    /// A project in a folder several people share, with their comments ("team"), open at
    /// somebody else ("team-held") or saved by them meanwhile ("team-newer"), sent for review
    /// ("team-review"), a comment being written ("team-draft"), the question before saving ("team-ask").
    fn demo_team(&mut self, what: &str) {
        let dir = std::env::temp_dir().join(format!("nurbix-team-demo-{}", std::process::id()));
        if std::fs::create_dir_all(&dir).is_err() {
            return;
        }
        self.open_sample(super::samples::sample("rounded-box").unwrap_or(0));
        self.demo_comments(&dir.join("housing.nbx"), what);
    }
}

/// The mesh of a low cover with two bosses, its edges rounded by 1.5 and 1.
fn rounded_cover() -> Option<nurbix_mesh::TriMesh> {
    use nurbix_brep::primitives::{box_part, cylinder_part};
    use nurbix_brep::{boolean, fillet, Xform};
    use nurbix_mesh::csg::BoolOp;
    use nurbix_nurbs::Vec3;
    let at = |x: f64, y: f64, z: f64| Xform::translation(Vec3::new(x, y, z));
    let mut part = box_part(70.0, 46.0, 14.0);
    for x in [20.0, 50.0] {
        let boss = cylinder_part(9.0, 24.0).transformed(&at(x, 23.0, 0.0));
        part = boolean(&part, &boss, BoolOp::Union).ok()?;
        let bore = cylinder_part(4.5, 40.0).transformed(&at(x, 23.0, -5.0));
        part = boolean(&part, &bore, BoolOp::Subtract).ok()?;
    }
    let edges = part.edges();
    let upright = |i: &usize| {
        let d = edges[*i].end - edges[*i].start;
        d.z.abs() > 5.0 && d.x.abs() + d.y.abs() < 1e-9 && {
            let p = edges[*i].start;
            (p.x - 35.0).abs() > 34.0 && (p.y - 23.0).abs() > 22.0
        }
    };
    let corners: Vec<usize> = (0..edges.len()).filter(upright).collect();
    let part = fillet::fillet_edges(&part, &corners, 1.5).ok()?;
    let feet: Vec<usize> = (part.edges().iter().enumerate())
        .filter(|(_, e)| {
            let round = matches!(e.curve, nurbix_brep::geom::Curve::Circle { radius, .. } if (radius - 9.0).abs() < 1e-6);
            round && (e.start.z - 14.0).abs() < 1e-6
        })
        .map(|(i, _)| i)
        .collect();
    let part = fillet::fillet_edges(&part, &feet, 1.0).ok()?;
    let fine = nurbix_brep::TessParams {
        deflection: 0.01,
        ..nurbix_brep::TessParams::for_part(&part)
    };
    Some(nurbix_brep::tessellate_part(&part, &fine).0)
}
