//! Lessons: short pieces of work done in the program itself, a card saying what to do next, the
//! ribbon's button for it ringed. A step is over when the model or the window it asks for is as
//! it says, whatever way that was done; one that cannot be told is gone on from by hand.

use super::leave::Go;
use super::palette::Cmd;
use super::NurbixApp;
use crate::i18n::{tf, tr};
use crate::model::Geometry;
use crate::ui::icons::{self, Icon};
use eframe::egui::{self, vec2, Rect, RichText};

/// Where a step's button is.
#[derive(Clone, Copy, PartialEq)]
pub(super) enum At {
    Nowhere,
    /// A command's button in the ribbon.
    Do(Cmd),
    /// A button of the sketch's ribbon, by its name.
    Draw(&'static str),
}

struct Step {
    text: &'static str,
    at: At,
    done: Option<fn(&NurbixApp, &Mark) -> bool>,
}

/// What a lesson starts from.
enum From {
    Nothing,
    Project(&'static str),
}

pub(super) struct Lesson {
    /// What it is kept as among those done.
    key: &'static str,
    pub name: &'static str,
    pub what: &'static str,
    pub icon: Icon,
    pub minutes: u32,
    from: From,
    steps: &'static [Step],
}

/// How things stood when the step began.
#[derive(Clone, Default)]
struct Mark {
    bodies: usize,
    sizes: usize,
    equal: usize,
    rounds: Vec<f64>,
    holes: usize,
    camera: [f64; 7],
    places: Vec<[f64; 3]>,
}

impl Mark {
    fn of(app: &NurbixApp) -> Mark {
        let (sizes, equal) = app.sketch.as_ref().map_or((0, 0), |s| {
            let sk = &s.data.sk;
            let all = sk.constraints().len();
            let sizes = (0..all).filter(|&i| sk.is_dimension(i)).count();
            (sizes, all - sizes)
        });
        let c = &app.camera;
        Mark {
            bodies: app.bodies.len(),
            sizes,
            equal,
            rounds: steps_of(app, |g| match g {
                Geometry::Fillet { size, .. } => Some(*size),
                _ => None,
            }),
            holes: steps_of(app, |g| match g {
                Geometry::Sketch { data, .. } => data.hole.is_some().then_some(1.0),
                _ => None,
            })
            .len(),
            camera: [
                c.target.x, c.target.y, c.target.z, c.yaw, c.pitch, c.dist, c.roll,
            ],
            places: app.bodies.iter().map(|b| b.pos).collect(),
        }
    }
}

/// What `of` finds in the steps the bodies are made of.
fn steps_of(app: &NurbixApp, of: impl Fn(&Geometry) -> Option<f64>) -> Vec<f64> {
    let mut out = Vec::new();
    let mut stack: Vec<&Geometry> = app.bodies.iter().map(|b| &b.geom).collect();
    while let Some(g) = stack.pop() {
        out.extend(of(g));
        stack.extend(crate::derived::operands(g).into_iter().map(|o| &o.geom));
    }
    out
}

fn rounded(app: &NurbixApp, wanted: bool) -> bool {
    let is = |g: &Geometry| match g {
        Geometry::Fillet { chamfer, .. } => (*chamfer == wanted).then_some(1.0),
        _ => None,
    };
    !steps_of(app, is).is_empty()
}

fn study(app: &NurbixApp, held: bool) -> bool {
    let acts = app.settings.strength.iter().flat_map(|s| &s.acts);
    acts.into_iter().any(|a| a.what.holds() == held)
}

const PLATE: &str = include_str!("../../../../assets/samples/plate.nbx");
const BRACKET: &str = include_str!("../../../../assets/samples/ribbed-bracket.nbx");
const REDUCER: &str = include_str!("../../../../assets/samples/gear-reducer.nbx");

pub(super) const LESSONS: &[Lesson] = &[
    Lesson {
        key: "plate",
        name: "A plate with two holes",
        what: "a sketch with sizes, turned into a solid",
        icon: Icon::Sketch,
        minutes: 5,
        from: From::Nothing,
        steps: &[
            Step {
                text: "A part begins with a drawing on a plane. Press Sketch and choose XY (top).",
                at: At::Do(Cmd::SketchXy),
                done: Some(|a, _| a.sketch.is_some()),
            },
            Step {
                text: "Choose Rectangle and click two opposite corners. Its size does not matter yet.",
                at: At::Draw("Rectangle"),
                done: Some(|a, _| a.sketch.as_ref().is_some_and(|s| s.data.sk.num_lines() >= 4)),
            },
            Step {
                text: "Press Esc, click the bottom line, then press D (Dimension): type 80 where its length appears and press Enter. Give a side line 50 the same way.",
                at: At::Draw("Dimension"),
                done: Some(|a, m| Mark::of(a).sizes >= m.sizes + 2),
            },
            Step {
                text: "Choose Circle: click where its middle is, then again for its size. Draw two inside the rectangle.",
                at: At::Draw("Circle"),
                done: Some(|a, _| a.sketch.as_ref().is_some_and(|s| s.data.sk.num_circles() >= 2)),
            },
            Step {
                text: "Press Esc, click a circle and press D: type its radius, 8. Then click that circle, the other with Shift, and press Equal (the = sign), so that they stay the same size.",
                at: At::Draw("Dimension"),
                done: Some(|a, m| {
                    let now = Mark::of(a);
                    now.sizes + now.equal >= m.sizes + m.equal + 2
                }),
            },
            Step {
                text: "In the panel on the right leave Extrude, set Depth to 12 and press Finish sketch.",
                at: At::Draw("Finish"),
                done: Some(|a, _| a.sketch.is_none() && !a.bodies.is_empty()),
            },
            Step {
                text: "Your first part. Turn it round with the mouse and zoom with the wheel: the line at the lower right of the view says which button does what.",
                at: At::Nowhere,
                done: Some(|a, m| {
                    let now = Mark::of(a).camera;
                    now.iter().zip(&m.camera).any(|(p, q)| (p - q).abs() > 1e-3)
                }),
            },
            Step {
                text: "A size is changed the same way it was given: with the plate selected, Edit sketch… in Properties opens the drawing again. Save the part with Ctrl+S.",
                at: At::Do(Cmd::Save),
                done: Some(|a, _| a.path.is_some() && !a.dirty),
            },
        ],
    },
    Lesson {
        key: "rounds",
        name: "Rounds, holes and second thoughts",
        what: "finishing a part, and changing it afterwards",
        icon: Icon::Fillet,
        minutes: 4,
        from: From::Project(PLATE),
        steps: &[
            Step {
                text: "Press E to pick edges and click an upright edge at a corner of the plate.",
                at: At::Nowhere,
                done: Some(|a, _| a.selected_edge.is_some()),
            },
            Step {
                text: "Press Fillet, set the radius to 6, click the other three upright edges too, and apply.",
                at: At::Do(Cmd::Fillet),
                done: Some(|a, _| rounded(a, false)),
            },
            Step {
                text: "Now pick an edge of the top, press Chamfer, set the distance to 1 and apply.",
                at: At::Do(Cmd::Chamfer),
                done: Some(|a, _| rounded(a, true)),
            },
            Step {
                text: "Press F2 and click the top face, then press Hole: choose a type and a size such as M6, and make it.",
                at: At::Do(Cmd::Hole),
                done: Some(|a, m| Mark::of(a).holes > m.holes),
            },
            Step {
                text: "Every step stays editable. With the plate selected, change the fillet's radius under Edit features in Properties: the part is made again from there.",
                at: At::Nowhere,
                done: Some(|a, m| Mark::of(a).rounds != m.rounds),
            },
            Step {
                text: "Changed your mind? Press Ctrl+Z.",
                at: At::Do(Cmd::Undo),
                done: Some(|a, _| !a.redo.is_empty()),
            },
        ],
    },
    Lesson {
        key: "mates",
        name: "Two parts that hold together",
        what: "an assembly: parts placed on each other by mates",
        icon: Icon::Mate,
        minutes: 4,
        from: From::Nothing,
        steps: &[
            Step {
                text: "Press Box: it will be the base. Make it flatter in Properties if you like.",
                at: At::Do(Cmd::AddBox),
                done: Some(|a, _| !a.bodies.is_empty()),
            },
            Step {
                text: "Press Cylinder: it will stand on the base.",
                at: At::Do(Cmd::AddCylinder),
                done: Some(|a, m| a.bodies.len() > m.bodies),
            },
            Step {
                text: "Press Mate and click the top face of the box. The body picked first stays where it is.",
                at: At::Do(Cmd::Mate),
                done: Some(|a, _| a.mate_tool.as_ref().is_some_and(|t| t.anchored())),
            },
            Step {
                text: "Click a flat end of the cylinder (turn the view to see the one below), then choose Face to face in the panel.",
                at: At::Nowhere,
                done: Some(|a, _| a.bodies.iter().any(|b| !b.mates.is_empty())),
            },
            Step {
                text: "Now move the box: select it and change its place in Properties. The cylinder goes with it.",
                at: At::Nowhere,
                done: Some(|a, m| {
                    let now: Vec<[f64; 3]> = a.bodies.iter().map(|b| b.pos).collect();
                    now.len() == m.places.len() && now != m.places
                }),
            },
            Step {
                text: "Do they run into each other anywhere? Press Interference to find out.",
                at: At::Do(Cmd::Interference),
                done: Some(|a, _| a.interference_open),
            },
        ],
    },
    Lesson {
        key: "drawing",
        name: "A drawing for the workshop",
        what: "views, sizes and a title block, saved as PDF",
        icon: Icon::Drawing,
        minutes: 3,
        from: From::Project(PLATE),
        steps: &[
            Step {
                text: "Press Drawing: the sheet opens with the views and the sizes already on it.",
                at: At::Do(Cmd::ExportDrawing),
                done: Some(|a, _| a.drawing_open),
            },
            Step {
                text: "In the panel press + Add a view and choose Section view: the plate cut through its middle.",
                at: At::Nowhere,
                done: Some(|a, _| {
                    use nurbix_mesh::drawing::Drawn;
                    let views = a.settings.drawing.sheets.iter().flat_map(|s| &s.views);
                    views.into_iter().any(|v| matches!(v.drawn, Drawn::Section(_)))
                }),
            },
            Step {
                text: "Fill in the Title of the title block, further down in the panel.",
                at: At::Nowhere,
                done: Some(|a, _| {
                    let sheets = &a.settings.drawing.sheets;
                    sheets.iter().any(|s| !s.title.title.trim().is_empty())
                }),
            },
            Step {
                text: "A dimension can be dragged where it reads best, a view too. Then press Export PDF / SVG / DXF / DWG… and save the sheet.",
                at: At::Nowhere,
                done: Some(|a, _| a.lesson_saw == Some("drawing")),
            },
        ],
    },
    Lesson {
        key: "strength",
        name: "Will it hold?",
        what: "a load on a bracket: stress, movement and safety",
        icon: Icon::Fea,
        minutes: 4,
        from: From::Project(BRACKET),
        steps: &[
            Step {
                text: "Select the bracket and press Strength.",
                at: At::Do(Cmd::Fea),
                done: Some(|a, _| a.fea.open),
            },
            Step {
                text: "Press F2, turn the view and click the bracket's upright back, then + Hold ▸ Fixed: it is bolted to a wall there.",
                at: At::Nowhere,
                done: Some(|a, _| study(a, true)),
            },
            Step {
                text: "Click the top of the shelf and choose + Load ▸ Force. It pulls down with 1000 N; change it if you like.",
                at: At::Nowhere,
                done: Some(|a, _| study(a, false)),
            },
            Step {
                text: "Press Work out.",
                at: At::Nowhere,
                done: Some(|a, _| a.fea.shown.is_some()),
            },
            Step {
                text: "The colours say where it is stressed most, and the safety how many times this load it bears before it yields. A thicker rib or another material changes both: press Work out again after a change.",
                at: At::Nowhere,
                done: None,
            },
        ],
    },
    Lesson {
        key: "milling",
        name: "From the part to the machine",
        what: "a machining job for the plate, simulated and saved as G-code",
        icon: Icon::Roughing,
        minutes: 4,
        from: From::Project(PLATE),
        steps: &[
            Step {
                text: "Press Machining job: the plate lies in its block of material.",
                at: At::Do(Cmd::MachiningJob),
                done: Some(|a, _| a.jobs.open),
            },
            Step {
                text: "Press Suggest operations: tools and cuts for its faces, walls and holes are chosen for you.",
                at: At::Nowhere,
                done: Some(|a, _| {
                    let job = a.settings.machining.as_ref();
                    job.is_some_and(|j| j.setups.iter().any(|s| !s.ops.is_empty()))
                }),
            },
            Step {
                text: "Press Work out: the paths are made and the cutting is simulated. Below you read the time and any warning.",
                at: At::Nowhere,
                done: Some(|a, _| a.jobs.outcome.is_some()),
            },
            Step {
                text: "Press the play button to watch the tool cut. For your machine choose its control in the panel and press Save G-code… Check a program in the machine's own software before it cuts.",
                at: At::Nowhere,
                done: None,
            },
        ],
    },
    Lesson {
        key: "reducer",
        name: "Look round a gear reducer",
        what: "a whole machine in one project: gears, motion, strength, tolerances, drawings",
        icon: Icon::Gear,
        minutes: 6,
        from: From::Project(REDUCER),
        steps: &[
            Step {
                text: "68 parts, made in Nurbix from an empty project: gears, shafts, bearings, seals, screws and the housing. Turn it round and zoom in.",
                at: At::Nowhere,
                done: Some(|a, m| {
                    let now = Mark::of(a).camera;
                    now.iter().zip(&m.camera).any(|(p, q)| (p - q).abs() > 1e-3)
                }),
            },
            Step {
                text: "Press Section view to look inside, and move the cut with its slider.",
                at: At::Do(Cmd::Section),
                done: Some(|a, _| a.section.is_some()),
            },
            Step {
                text: "Press Simulate motion, then Work out: a motor turns the input shaft, a load holds the output. The curves give the speeds, the torques and the force at the teeth.",
                at: At::Do(Cmd::Moving),
                done: Some(|a, _| a.moving.worked_out()),
            },
            Step {
                text: "Press Strength, then Work out: the output shaft under the forces of the teeth, and how long it lasts.",
                at: At::Do(Cmd::Fea),
                done: Some(|a, _| a.fea.shown.is_some()),
            },
            Step {
                text: "Press Tolerances: the play left at the input bearings once every part is made within its tolerances.",
                at: At::Do(Cmd::Chain),
                done: Some(|a, _| a.chains.open),
            },
            Step {
                text: "Press Drawing for its three sheets: the assembly with its parts list, the output shaft and a lid.",
                at: At::Do(Cmd::ExportDrawing),
                done: Some(|a, _| a.drawing_open),
            },
            Step {
                text: "On the CAM tab, Machining job has a lid ready for milling and Turning the input shaft for the lathe. Change anything you like: it is a copy, your own files are not touched.",
                at: At::Do(Cmd::Turning),
                done: None,
            },
        ],
    },
];

/// The lesson being done.
pub(super) struct Running {
    lesson: usize,
    /// The step it is at; past the last when it is over.
    step: usize,
    mark: Mark,
    /// The step was so when it began (gone back to): only the button goes on.
    already: bool,
    /// The view was still being fitted to the model: that is no turn of the user's.
    fitting: bool,
}

/// The lessons done, by their keys.
fn done() -> Vec<String> {
    let kept = crate::prefs::get("lessons");
    let list = kept.as_ref().and_then(|v| v.as_array());
    let text = |v: &serde_json::Value| v.as_str().map(str::to_string);
    list.map_or(Vec::new(), |l| l.iter().filter_map(text).collect())
}

/// Whether each lesson was done.
pub(super) fn all_done() -> Vec<bool> {
    let done = done();
    LESSONS
        .iter()
        .map(|l| done.iter().any(|d| d == l.key))
        .collect()
}

fn keep_done(key: &str) {
    let mut all = done();
    if !all.iter().any(|k| k == key) {
        all.push(key.into());
        crate::prefs::set("lessons", serde_json::json!(all));
    }
}

enum Press {
    Back,
    On,
    Close,
    Next(usize),
}

impl NurbixApp {
    /// Begin lesson `k`, its project in place of the model.
    pub(super) fn begin_lesson(&mut self, k: usize) {
        let Some(l) = LESSONS.get(k) else {
            return;
        };
        match l.from {
            From::Nothing => self.start_new(),
            From::Project(text) => {
                if !self.load_project_text(text, None) {
                    return;
                }
            }
        }
        self.drawing_open = false;
        self.lesson = Some(Running {
            lesson: k,
            step: 0,
            mark: Mark::default(),
            already: false,
            fitting: true,
        });
        self.lesson_step(0, false);
        self.status = tf!("Lesson: {}", tr(l.name));
    }

    /// Go to step `step`; `back` when it was done before.
    fn lesson_step(&mut self, step: usize, back: bool) {
        let mark = Mark::of(self);
        self.lesson_saw = None;
        let Some(lesson) = self.lesson.as_ref().map(|r| r.lesson) else {
            return;
        };
        let Lesson { key, steps, .. } = &LESSONS[lesson];
        let (at, done) = steps
            .get(step)
            .map_or((At::Nowhere, None), |s| (s.at, s.done));
        let already = back && done.is_some_and(|d| d(self, &mark));
        self.lesson = Some(Running {
            lesson,
            step,
            mark,
            already,
            fitting: self.fit_pending,
        });
        if let At::Do(c) = at {
            if let Some(tab) = super::ribbon::tab_of(c) {
                self.ribbon_tab = tab;
            }
        }
        if step >= steps.len() && self.shot.is_none() {
            keep_done(key);
            self.lessons_done = None;
        }
    }

    /// The button the lesson asks for.
    pub(super) fn lesson_at(&self) -> At {
        let step = |r: &Running| LESSONS[r.lesson].steps.get(r.step);
        self.lesson
            .as_ref()
            .and_then(step)
            .map_or(At::Nowhere, |s| s.at)
    }

    /// Goes on when what the step asks for is so, and draws its card in the view `room`.
    pub(super) fn lesson_ui(&mut self, ctx: &egui::Context, room: Rect) {
        if self.fit_pending || self.lesson.as_ref().is_some_and(|r| r.fitting) {
            let (now, fitting) = (Mark::of(self).camera, self.fit_pending);
            if let Some(run) = &mut self.lesson {
                (run.mark.camera, run.fitting) = (now, fitting);
            }
        }
        let Some(run) = &self.lesson else {
            return;
        };
        let (l, lesson, step) = (&LESSONS[run.lesson], run.lesson, run.step);
        let now = l.steps.get(step);
        if let Some(done) = now.and_then(|s| s.done) {
            let so = done(self, &run.mark);
            // (not in the middle of typing a value or of a drag)
            let busy = ctx.memory(|m| m.focused().is_some()) || ctx.input(|i| i.pointer.any_down());
            if so && !run.already && !busy {
                self.lesson_step(step + 1, false);
                ctx.request_repaint();
                return;
            }
            if !so && run.already {
                if let Some(run) = &mut self.lesson {
                    run.already = false;
                }
            }
        }
        if let Some(sk) = &mut self.sketch {
            sk.shown_button = match now.map(|s| s.at) {
                Some(At::Draw(name)) => Some(name),
                _ => None,
            };
        }
        let pal = crate::ui::palette(ctx);
        let mut press = None;
        // (a sheet has its views at the top, and at the lower left the most room)
        let (name, pivot, at) = if self.drawing_open {
            let at = room.left_bottom() + vec2(14.0, -14.0);
            ("lesson-sheet", egui::Align2::LEFT_BOTTOM, at)
        } else if self.fea_drawn().is_some() {
            // beside the colours of the outcome
            let at = room.left_top() + vec2(180.0, 42.0);
            ("lesson-outcome", egui::Align2::LEFT_TOP, at)
        } else {
            let at = room.left_top() + vec2(14.0, 42.0);
            ("lesson", egui::Align2::LEFT_TOP, at)
        };
        egui::Window::new(name)
            .title_bar(false)
            .resizable(false)
            .pivot(pivot)
            .default_pos(at)
            .constrain_to(room)
            .frame(
                egui::Frame::new()
                    .fill(pal.panel)
                    .stroke(egui::Stroke::new(1.0, pal.accent))
                    .corner_radius(12.0)
                    .inner_margin(14.0),
            )
            .show(ctx, |ui| {
                ui.set_width(330.0f32.min(room.width() - 60.0));
                ui.horizontal(|ui| {
                    let (r, _) = ui.allocate_exact_size(vec2(18.0, 18.0), egui::Sense::hover());
                    icons::paint(ui.painter(), r, l.icon, pal.accent);
                    ui.label(RichText::new(tr(l.name)).strong().color(pal.text));
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        let r = icons::button(ui, Icon::Cross, None, 16.0, false, true);
                        if r.on_hover_text(tr("Leave the lesson")).clicked() {
                            press = Some(Press::Close);
                        }
                        let at = (step + 1).min(l.steps.len());
                        ui.weak(format!("{at} / {}", l.steps.len()));
                    });
                });
                // how far it is
                let (bar, _) =
                    ui.allocate_exact_size(vec2(ui.available_width(), 3.0), egui::Sense::hover());
                ui.painter().rect_filled(bar, 1.5, pal.border);
                let share = step as f32 / l.steps.len() as f32;
                let far = Rect::from_min_size(bar.min, vec2(bar.width() * share, bar.height()));
                ui.painter().rect_filled(far, 1.5, pal.accent);
                ui.add_space(8.0);
                let text = match now {
                    Some(s) => tr(s.text).to_string(),
                    None => tr("Done. Everything you made is yours to keep: save it with Ctrl+S.")
                        .to_string(),
                };
                ui.add(egui::Label::new(RichText::new(text).size(14.0).color(pal.text)).wrap());
                ui.add_space(8.0);
                ui.horizontal(|ui| match now {
                    Some(s) => {
                        let back = egui::Button::new(tr("Step back"));
                        if ui.add_enabled(step > 0, back).clicked() {
                            press = Some(Press::Back);
                        }
                        let by_hand =
                            s.done.is_none() || self.lesson.as_ref().is_some_and(|r| r.already);
                        let name = if by_hand { "Go on" } else { "Skip this step" };
                        if ui.button(tr(name)).clicked() {
                            press = Some(Press::On);
                        }
                    }
                    None => {
                        if let Some(next) = LESSONS.get(lesson + 1) {
                            if ui.button(tf!("Next: {}", tr(next.name))).clicked() {
                                press = Some(Press::Next(lesson + 1));
                            }
                        }
                        if ui.button(tr("Close")).clicked() {
                            press = Some(Press::Close);
                        }
                    }
                });
            });
        match press {
            Some(Press::Back) => self.lesson_step(step - 1, true),
            Some(Press::On) => self.lesson_step(step + 1, false),
            Some(Press::Close) => {
                self.lesson = None;
                if let Some(sk) = &mut self.sketch {
                    sk.shown_button = None;
                }
            }
            Some(Press::Next(k)) => self.leave(Go::Lesson(k)),
            None => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_lesson_has_its_turkish_and_its_project_opens() {
        let keys: std::collections::HashSet<&str> =
            crate::i18n::turkish::PAIRS.iter().map(|p| p.0).collect();
        for l in LESSONS {
            for t in [l.name, l.what]
                .into_iter()
                .chain(l.steps.iter().map(|s| s.text))
            {
                assert!(keys.contains(t), "{t}");
            }
            if let From::Project(text) = l.from {
                let (bodies, _) = crate::doc::load_project(text, 1).unwrap();
                assert!(!bodies.is_empty(), "{}", l.name);
            }
        }
    }

    #[test]
    fn every_button_a_lesson_rings_is_on_the_ribbon() {
        for l in LESSONS {
            for s in l.steps {
                match s.at {
                    // (Undo and Save stand beside the tabs)
                    At::Do(Cmd::Undo | Cmd::Save) | At::Nowhere => {}
                    At::Do(c) => assert!(super::super::ribbon::tab_of(c).is_some(), "{}", s.text),
                    At::Draw(name) => {
                        assert!(crate::sketcher::has_button(name), "{name}");
                    }
                }
            }
        }
    }
}
