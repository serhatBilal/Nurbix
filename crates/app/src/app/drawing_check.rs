//! Looking a drawing over: what it lacks, says twice or shows badly, listed in the Drawing
//! window and shown on the sheet.

use super::drawing::{draws, sheets_of, Preview};
use super::sheet_pmi::standing;
use super::NurbixApp;
use crate::i18n::{tf, tr};
use crate::model::{Body, BuiltCache};
use eframe::egui;
use nurbix_mesh::drawing::{check, Checked, Drawing, Field, Finding, What};

/// What was found when the drawing was looked over last.
pub(super) struct Checkup {
    pub found: Vec<Finding>,
    /// The one shown on the sheet.
    picked: Option<usize>,
    /// The drawing and the model it was found in.
    of: (Drawing, String),
}

/// The drawing of `bodies` looked over; `cache` must be up to date.
pub(crate) fn findings(bodies: &[Body], cache: &BuiltCache, drawing: &Drawing) -> Vec<Finding> {
    let made = sheets_of(bodies, cache, drawing, None, "");
    let sheets: Vec<Option<Checked>> = (0..drawing.sheets.len())
        .map(|k| {
            let m = made.iter().find(|m| m.at == k)?;
            let setup = &drawing.sheets[k];
            let built = |b: &&Body| cache.get(b.id);
            let there = |b: &&Body| {
                draws(setup, b) && built(b).is_some_and(|c| !c.mesh.triangles.is_empty())
            };
            Some(Checked {
                part: (m.ann.gdt)
                    .then(|| bodies.iter().find(there))
                    .flatten()
                    .map(|b| b.id),
                setup,
                views: &m.views,
                ann: &m.ann,
                sheet: &m.sheet,
            })
        })
        .collect();
    let mut found = check(&sheets);
    // what was given to the model's faces and stands on no view
    let lost = standing(bodies, cache, drawing).into_iter();
    let lost = lost.filter(|s| s.sheet.is_none()).map(|s| Finding {
        sheet: 0,
        what: What::Unshown { text: s.text },
        at: Vec::new(),
    });
    found.splice(0..0, lost);
    found
}

/// A finding in words.
pub(crate) fn said(w: &What) -> String {
    match w {
        What::Nothing => tr("nothing is drawn on it").into(),
        What::Overfull => tr("the views do not fit the paper at this scale").into(),
        What::Crowded(n) => {
            let what = match n {
                1 => tr("the dimensions of steps"),
                2 => tr("the dimensions of steps and the places of holes"),
                _ => tr("all dimensions but the overall sizes"),
            };
            tf!(
                "there is no room for {}: take a larger sheet, or put views on a sheet of their own",
                what
            )
        }
        What::Outside { view } => tf!("{} runs over the edge of the sheet", tr(view)),
        What::OnBlock { view } => tf!("{} lies over the title block or a table", tr(view)),
        What::Views { a, b } => tf!("{} and {} lie over each other", tr(a), tr(b)),
        What::Texts { a, b } => tf!("“{}” and “{}” are written over each other", a, b),
        What::Crossed { text } => tf!("an edge runs through “{}”", text),
        What::Unsized { what, count: 1 } => tf!("no size is given for {}", what),
        What::Unsized { what, count } => {
            tf!("no size is given for {} ({} places)", what, count)
        }
        What::Unplaced { what, count: 1 } => tf!("it is not said where the hole {} is", what),
        What::Unplaced { what, count } => {
            tf!("it is not said where {} of the holes {} are", count, what)
        }
        What::Levels { count: 1 } => tr("a flat face has no dimension to it").into(),
        What::Levels { count } => tf!("{} flat faces have no dimension to them", count),
        What::Twice { what } => tf!("{} is given twice", what),
        What::TwiceOn { other, count } => tf!(
            "{} of the sizes are given on sheet {} already",
            count,
            other + 1
        ),
        What::Fields(all) => {
            let name = |f: &Field| match f {
                Field::DrawnBy => tr("Drawn by"),
                Field::Date => tr("Date"),
                Field::Material => tr("Material"),
                Field::Number => tr("Drawing no."),
            };
            let all: Vec<&str> = all.iter().map(name).collect();
            tf!("empty in the title block: {}", all.join(", "))
        }
        What::Empty { view } => tf!("nothing shows in {}", tr(view)),
        What::Shut { view } => tf!(
            "{} could not be opened: a body of triangles is in the way, or the outline crosses itself",
            tr(view)
        ),
        What::Stuck(n) => tf!("the mates do not let position {} be reached", n),
        What::Lost { count: 1 } => {
            tr("a dimension placed by hand has lost its edge or its view").into()
        }
        What::Lost { count } => tf!(
            "{} dimensions placed by hand have lost their edges or their views",
            count
        ),
        What::Unmarked { items } => match &items[..] {
            [item] => tf!("part {} of the parts list has no balloon", item),
            _ => {
                let all: Vec<String> = items.iter().map(usize::to_string).collect();
                tf!("parts {} of the parts list have no balloon", all.join(", "))
            }
        },
        What::Unshown { text } => {
            tf!("given to the model's faces, but no view shows it: {}", text)
        }
    }
}

/// The findings a line each, the sheets numbered when there are `many`.
pub(crate) fn listed(found: &[Finding], many: bool) -> Vec<String> {
    let line = |f: &Finding| match many {
        true => format!("{}: {}", tf!("Sheet {}", f.sheet + 1), said(&f.what)),
        false => said(&f.what),
    };
    found.iter().map(line).collect()
}

/// What the findings hold for: the drawing, and the bodies as they are.
fn stamp(bodies: &[Body], drawing: &Drawing) -> (Drawing, String) {
    let all: Vec<_> = (bodies.iter())
        .map(|b| (b.id, b.rev, b.visible, b.world_xform(), &b.card, &b.mates))
        .collect();
    (
        drawing.clone(),
        format!("{all:?} {:?}", super::sheet_pmi::given_to(bodies)),
    )
}

impl NurbixApp {
    /// Look the drawing over in the background; the Drawing window lists what is found.
    pub(super) fn check_drawing(&mut self) {
        self.drawing_open = true;
        self.when_built(|app| {
            let (bodies, cache) = app.model_copy();
            let drawing = app.settings.drawing.clone();
            app.run_task(tr("Check drawing").into(), &[], move || {
                let found = findings(&bodies, &cache, &drawing);
                let of = stamp(&bodies, &drawing);
                Box::new(move |app| {
                    app.status = match found.len() {
                        0 => tr("The drawing was looked over: nothing found").into(),
                        1 => tr("The drawing was looked over: one thing found").into(),
                        n => tf!("The drawing was looked over: {} things found", n),
                    };
                    app.drawing_check = Some(Checkup {
                        found,
                        picked: None,
                        of,
                    });
                })
            });
        });
    }

    /// Whether the drawing or the model changed since they were looked over.
    pub(super) fn check_is_old(&self) -> bool {
        let of = |c: &Checkup| c.of != stamp(&self.bodies, &self.settings.drawing);
        self.drawing_check.as_ref().is_some_and(of)
    }
}

/// What was asked of the list of what was found.
pub(super) enum Asked {
    Nothing,
    /// Look again.
    Again,
    Close,
}

/// The list of what was found; a click shows one on its sheet.
pub(super) fn found_ui(
    ui: &mut egui::Ui,
    c: &mut Checkup,
    old: bool,
    p: &mut Preview,
    drawing: &mut Drawing,
) -> Asked {
    let mut asked = Asked::Nothing;
    if !crate::ui::section(ui, tr("Check")) {
        return asked;
    }
    if old {
        ui.horizontal_wrapped(|ui| {
            ui.weak(tr("The drawing has changed since."));
            if ui.button(tr("Check again")).clicked() {
                asked = Asked::Again;
            }
        });
    }
    if c.found.is_empty() {
        ui.label(tr("Nothing found."));
    }
    let many = c.of.0.sheets.len() > 1;
    let pal = crate::ui::palette(ui.ctx());
    for (i, line) in listed(&c.found, many).into_iter().enumerate() {
        let f = &c.found[i];
        let on = c.picked == Some(i);
        ui.horizontal_top(|ui| {
            let (rect, _) = ui.allocate_exact_size(egui::vec2(8.0, 26.0), egui::Sense::hover());
            // (full: to be put right; a ring: to be looked at)
            match f.what.grave() {
                true => ui.painter().circle_filled(rect.center(), 3.5, pal.warn),
                false => {
                    let line = egui::Stroke::new(1.5, pal.text_dim);
                    ui.painter().circle_stroke(rect.center(), 3.0, line)
                }
            };
            let text = egui::RichText::new(line);
            let what = egui::Button::selectable(on, text).wrap();
            if ui.add(what).clicked() {
                c.picked = (!on).then_some(i);
                p.at = f.sheet;
            }
        });
        // where the next larger paper helps, it is a click away
        let room = matches!(f.what, What::Crowded(_) | What::Overfull);
        let Some(s) = drawing.sheets.get_mut(f.sheet).filter(|_| room && !old) else {
            continue;
        };
        if let Some(paper) = s.format.paper.larger() {
            ui.horizontal(|ui| {
                ui.add_space(18.0);
                if ui.small_button(tf!("Take {}", paper.name())).clicked() {
                    s.format.paper = paper;
                    asked = Asked::Again;
                }
            });
        }
    }
    if ui.small_button(tr("Close the list")).clicked() {
        asked = Asked::Close;
    }
    asked
}

/// The places of the finding that is shown, on the sheet `at`.
pub(super) fn marks(c: Option<&Checkup>, at: usize) -> Vec<[f64; 4]> {
    let f = c.and_then(|c| c.found.get(c.picked?));
    f.filter(|f| f.sheet == at)
        .map(|f| f.at.clone())
        .unwrap_or_default()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mcp::Session;
    use nurbix_mesh::drawing::placed::{Held, Placed, Target};
    use nurbix_mesh::drawing::{Drawn, Edit, Paper, Shown, Side};
    use serde_json::{json, Value};

    fn call(s: &mut Session, name: &str, args: Value) -> String {
        let line = json!({"jsonrpc": "2.0", "id": 1, "method": "tools/call",
            "params": {"name": name, "arguments": args}});
        let v: Value = serde_json::from_str(&s.handle(&line.to_string()).unwrap()).unwrap();
        assert_ne!(v["result"]["isError"], true, "{name}: {v}");
        v["result"]["content"][0]["text"].to_string()
    }

    /// A plate 60 × 40 × 10 with holes of radius `r` along z at `at`.
    fn plate(r: f64, at: &[[f64; 2]]) -> Session {
        let mut s = Session::default();
        let shape = json!({"shape": "box", "name": "plate", "size": [60.0, 40.0, 10.0], "at": [0.0, 0.0, 0.0]});
        call(&mut s, "create", shape);
        for [x, y] in at {
            let hole = json!({"shape": "cylinder", "name": "hole", "size": [r, 30.0], "at": [x, y, -10.0]});
            call(&mut s, "create", hole);
            let cut = json!({"a": "plate", "b": "hole", "op": "subtract"});
            call(&mut s, "boolean", cut);
        }
        let t = &mut s.settings.drawing.sheets[0].title;
        (t.drawn_by, t.date) = ("me".into(), "today".into());
        (t.material, t.number) = ("steel".into(), "1".into());
        s
    }

    fn look(s: &Session) -> Vec<What> {
        let all = findings(&s.bodies, &s.cache, &s.settings.drawing);
        // what is shown is on the sheet
        for b in all.iter().flat_map(|f| &f.at) {
            assert!(b[0] <= b[2] && b[1] <= b[3], "{b:?}");
        }
        all.into_iter().map(|f| f.what).collect()
    }

    fn edit(view: &str, key: &str, hidden: bool, shift: f64) -> Edit {
        Edit {
            view: view.into(),
            key: key.into(),
            hidden,
            shift,
        }
    }

    #[test]
    fn a_drawing_that_says_all_once_is_right() {
        let mut s = plate(4.0, &[[15.0, 12.0], [45.0, 12.0]]);
        assert_eq!(look(&s), []);
        // as chains and from one line, too, and with the holes in a table
        use nurbix_mesh::drawing::DimStyle;
        for style in [DimStyle::Chain, DimStyle::Ordinate] {
            s.settings.drawing.sheets[0].dim_style = style;
            assert_eq!(look(&s), [], "{style:?}");
        }
        s.settings.drawing.sheets[0].hole_table = Some(String::new());
        assert_eq!(look(&s), []);
        s.settings.drawing.sheets[0].title.date.clear();
        assert_eq!(look(&s), [What::Fields(vec![Field::Date])]);
        assert!(!look(&s)[0].grave());
    }

    #[test]
    fn what_is_hidden_by_hand_is_missed() {
        let mut s = plate(4.0, &[[15.0, 12.0], [45.0, 12.0]]);
        let hide = |s: &mut Session, view: &str, key: &str| {
            s.settings.drawing.sheets[0].edits = vec![edit(view, key, true, 0.0)];
            look(s)
        };
        let what = || "Ø8 THRU".to_string();
        let size = What::Unsized {
            what: what(),
            count: 2,
        };
        assert_eq!(hide(&mut s, "Top", "C2× Ø8 THRU#0"), [size]);
        let place = |count: usize| What::Unplaced {
            what: what(),
            count,
        };
        assert_eq!(hide(&mut s, "Top", "H45#0"), [place(1)]);
        assert_eq!(hide(&mut s, "Top", "V12#0"), [place(2)]);
        // the overall height: its two faces
        assert_eq!(hide(&mut s, "Front", "V10#0"), [What::Levels { count: 2 }]);
    }

    #[test]
    fn a_hole_in_the_middle_needs_no_place() {
        let mut s = plate(4.0, &[[30.0, 20.0]]);
        let sheet = &mut s.settings.drawing.sheets[0];
        sheet.edits = vec![
            edit("Top", "H30#0", true, 0.0),
            edit("Top", "V20#0", true, 0.0),
        ];
        assert_eq!(look(&s), []);
    }

    #[test]
    fn a_size_given_again_is_found() {
        let mut s = plate(4.0, &[[15.0, 12.0]]);
        // the edge along x at the front, which the overall length gives already
        let part = s.cache.get(s.bodies[0].id).unwrap().part.clone().unwrap();
        let find = |s: &Session, e: usize| {
            use crate::holding::{find, target, Piece};
            let t: Target = target(s.bodies[0].id, &part, Piece::Edge(e))?;
            let h = find(&s.bodies, &s.cache, &t)?;
            Some((t, h))
        };
        let long = (0..40).find_map(|e| {
            let (t, h) = find(&s, e)?;
            match h {
                Held::Line(a, b) if ((b - a).x.abs() - 60.0).abs() < 1e-9 => Some(t),
                _ => None,
            }
        });
        let own = Placed {
            view: "Front".into(),
            of: vec![long.unwrap()],
            place: [0.0, 12.0, 0.0],
            ..Placed::default()
        };
        s.settings.drawing.sheets[0].placed = vec![own.clone()];
        let twice = What::Twice { what: "60".into() };
        assert_eq!(look(&s), [twice]);
        // the program's own hidden, it is given once; left out, the rest is missing
        s.settings.drawing.sheets[0].edits = vec![edit("Front", "H60#0", true, 0.0)];
        assert_eq!(look(&s), []);
        s.settings.drawing.sheets[0].bare = true;
        let all = look(&s);
        assert!(all.iter().all(What::grave) && all.len() == 3, "{all:?}");
        // one whose edge is gone, and one on a view that is not there
        s.settings.drawing.sheets[0].bare = false;
        s.settings.drawing.sheets[0].placed[0].view = "Back".into();
        assert_eq!(
            look(&s),
            [What::Lost { count: 1 }, What::Levels { count: 1 }]
        );
        // a second sheet of the same part repeats what the first says
        s.settings.drawing.sheets[0].placed.clear();
        s.settings.drawing.sheets[0].edits.clear();
        let again = s.settings.drawing.sheets[0].clone();
        s.settings.drawing.sheets.push(again);
        let all = findings(&s.bodies, &s.cache, &s.settings.drawing);
        assert_eq!(all.len(), 1, "{all:?}");
        let What::TwiceOn { other: 0, count } = all[0].what else {
            panic!("{all:?}");
        };
        assert!(all[0].sheet == 1 && count == all[0].at.len() && count > 4);
        // unless it is another part's
        call(
            &mut s,
            "create",
            json!({"shape": "box", "name": "other", "size": [30.0, 40.0, 10.0], "at": [100.0, 0.0, 0.0]}),
        );
        s.settings.drawing.sheets[0].bodies = Some(vec![s.bodies[0].id]);
        s.settings.drawing.sheets[1].bodies = Some(vec![s.bodies[1].id]);
        assert_eq!(look(&s), []);
    }

    #[test]
    fn what_lies_badly_is_found() {
        let mut s = plate(4.0, &[[15.0, 12.0]]);
        let sheet = &mut s.settings.drawing.sheets[0];
        sheet.offsets = vec![("Front".into(), [-400.0, 0.0])];
        let view = || "Front".to_string();
        assert_eq!(look(&s), [What::Outside { view: view() }]);
        // over the top view: views and what is written about them
        s.settings.drawing.sheets[0].offsets.clear();
        let made = sheets_of(&s.bodies, &s.cache, &s.settings.drawing, None, "");
        let at = |n: &str| {
            let f = made[0].sheet.frames.iter().find(|f| f.name == n);
            f.unwrap().min
        };
        let (front, top) = (at("Front"), at("Top"));
        let to = [top[0] - front[0] + 3.0, top[1] - front[1] + 3.0];
        s.settings.drawing.sheets[0].offsets = vec![(view(), to)];
        let all = look(&s);
        let (a, b) = (view(), "Top".to_string());
        assert!(all.contains(&What::Views { a, b }), "{all:?}");
        assert!(
            all.iter().any(|w| matches!(w, What::Texts { .. })),
            "{all:?}"
        );
        // a dimension whose text stands on the view's left edge
        s.settings.drawing.sheets[0].offsets.clear();
        s.settings.drawing.sheets[0].edits = vec![edit("Front", "V10#0", false, 9.0 + 2.0)];
        let all = look(&s);
        let through = What::Crossed { text: "10".into() };
        assert!(all.contains(&through), "{all:?}");
        // at a scale the paper is too small for, the next paper up may do
        s.settings.drawing.sheets[0].edits.clear();
        s.settings.drawing.sheets[0].format.scale = Some(5.0);
        assert!(look(&s).contains(&What::Overfull));
        assert_eq!(Paper::A3.larger(), Some(Paper::A2));
        assert_eq!((Paper::A0.larger(), Paper::AnsiE.larger()), (None, None));
        // a section beside the part shows nothing, and so does a sheet of nothing
        s.settings.drawing.sheets[0].format.scale = None;
        let cut = Drawn::Section(nurbix_mesh::drawing::Section {
            at: Some(400.0),
            ..Default::default()
        });
        s.settings.drawing.sheets[0]
            .views
            .push(Shown::new("A", cut));
        let all = look(&s);
        assert!(
            all.iter().any(|w| matches!(w, What::Empty { .. })),
            "{all:?}"
        );
        s.settings.drawing.sheets[0].bodies = Some(vec![]);
        assert_eq!(look(&s), [What::Nothing]);
    }

    #[test]
    fn a_crowded_sheet_says_what_it_left_out() {
        // three rows of holes, each of a size of its own
        let mut s = plate(1.0, &[]);
        for k in 0..9 {
            let at = [6.0 + 5.7 * k as f64, 8.0 + (k * 7 % 25) as f64];
            let r = 1.0 + 0.1 * k as f64;
            let hole = json!({"shape": "cylinder", "name": "hole", "size": [r, 30.0], "at": [at[0], at[1], -10.0]});
            call(&mut s, "create", hole);
            let cut = json!({"a": "plate", "b": "hole", "op": "subtract"});
            call(&mut s, "boolean", cut);
        }
        s.settings.drawing.sheets[0].format.paper = Paper::A4;
        let all = look(&s);
        assert!(all.iter().any(|w| matches!(w, What::Crowded(_))), "{all:?}");
        // where there is room all of it stands, more than a view usually has
        s.settings.drawing.sheets[0].format.paper = Paper::A1;
        assert_eq!(look(&s), []);
    }

    #[test]
    fn curves_beside_a_part_make_no_assembly() {
        let mut s = plate(4.0, &[[15.0, 12.0]]);
        let two = json!({"shape": "box", "name": "second", "size": [5.0, 5.0, 5.0], "at": [100.0, 0.0, 0.0]});
        call(&mut s, "create", two);
        let ann = |s: &Session| {
            let made = sheets_of(&s.bodies, &s.cache, &s.settings.drawing, None, "");
            made.into_iter().next().unwrap().ann
        };
        let of = ann(&s);
        assert!(!of.gdt && of.parts.len() == 2 && of.features.is_empty());
        // its parts list has the parts on the sheet alone
        let ids = [s.bodies[0].id, s.bodies[1].id];
        let third = json!({"shape": "box", "name": "third", "size": [5.0, 5.0, 5.0], "at": [200.0, 0.0, 0.0]});
        call(&mut s, "create", third);
        s.settings.drawing.sheets[0].bodies = Some(ids.into());
        let names: Vec<String> = ann(&s).parts.into_iter().map(|p| p.name).collect();
        assert_eq!(names, ["plate", "second"]);
        assert!(!look(&s).iter().any(What::grave));
        s.settings.drawing.sheets[0].views = vec![Shown::side(Side::Isometric)];
        assert_eq!(look(&s), []);
        // a curve beside the plate is on its sheet, and the plate still has its dimensions
        let mut s = plate(4.0, &[[15.0, 12.0]]);
        let run = json!({"name": "guide", "through": [[80.0, 0.0, 0.0], [90.0, 10.0, 0.0], [100.0, 0.0, 0.0]]});
        call(&mut s, "curve", run);
        assert_eq!(s.bodies.len(), 2);
        let of = ann(&s);
        assert!(of.gdt && of.parts.is_empty() && !of.features.is_empty());
        assert!(!look(&s).iter().any(|w| matches!(w, What::Unsized { .. })));
    }
}
