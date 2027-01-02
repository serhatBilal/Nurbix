//! Templates: what a new model starts from. A few come with the program (the paper, the views
//! and the general tolerances its drawings begin with); any project can be kept as one, with its
//! bodies, parameters, title block, tools and rules, in `templates` beside the preferences. One
//! of them can be what every new model starts from.

use super::leave::Go;
use super::NurbixApp;
use crate::doc::Settings;
use crate::i18n::{tf, tr};
use eframe::egui;
use nurbix_mesh::drawing::{Drawing, Drawn, Format, Paper, Section, Setup, Shown, Side};
use std::path::PathBuf;

/// One that comes with the program, or a file of the user's.
#[derive(Clone, Debug, PartialEq)]
pub(super) enum Template {
    Ours(usize),
    File(PathBuf),
}

/// (name, what it sets up)
pub(super) const OURS: [(&str, &str); 4] = [
    (
        "Machined part",
        "A3, first angle, three views and a picture, ISO 2768-mK",
    ),
    (
        "Turned part",
        "A4, a side view with its diameters and a picture, ISO 2768-mK",
    ),
    (
        "Machine assembly",
        "A2, front and top, a section and a picture with balloons and the parts list",
    ),
    (
        "Part, ASME",
        "ANSI B, third angle, three views and a picture, ISO 2768-mK",
    ),
];

/// What `OURS[k]` sets up.
fn settings_of(k: usize) -> Settings {
    let sides = |all: &[Side]| -> Vec<Shown> { all.iter().map(|s| Shown::side(*s)).collect() };
    let paper = |paper: Paper| Format {
        paper,
        ..Format::default()
    };
    let sheet = match k {
        1 => Setup {
            format: paper(Paper::A4),
            views: sides(&[Side::Front, Side::Isometric]),
            ..Setup::default()
        },
        2 => {
            let mut views = sides(&[Side::Front, Side::Top, Side::Isometric]);
            views.insert(2, Shown::new("A", Drawn::Section(Section::default())));
            Setup {
                format: paper(Paper::A2),
                views,
                ..Setup::default()
            }
        }
        3 => Setup {
            format: Format {
                third_angle: true,
                ..paper(Paper::AnsiB)
            },
            views: sides(&[Side::Front, Side::Top, Side::Right, Side::Isometric]),
            ..Setup::default()
        },
        _ => Setup::default(),
    };
    Settings {
        drawing: Drawing {
            sheets: vec![sheet],
            ..Drawing::default()
        },
        ..Settings::default()
    }
}

/// The folder of the user's templates.
fn folder() -> Option<PathBuf> {
    Some(crate::prefs::path()?.parent()?.join("templates"))
}

/// The user's templates by name.
pub(super) fn own() -> Vec<PathBuf> {
    let Some(read) = folder().and_then(|d| std::fs::read_dir(d).ok()) else {
        return Vec::new();
    };
    let mut all: Vec<PathBuf> = read
        .filter_map(|e| Some(e.ok()?.path()))
        .filter(|p| p.extension().is_some_and(|e| e == "nbx"))
        .collect();
    all.sort_by_key(|p| p.file_name().map(|n| n.to_string_lossy().to_lowercase()));
    all
}

pub(super) fn name_of(t: &Template) -> String {
    match t {
        Template::Ours(k) => tr(OURS.get(*k).map_or("", |o| o.0)).into(),
        Template::File(p) => p
            .file_stem()
            .map_or_else(String::new, |n| n.to_string_lossy().into_owned()),
    }
}

/// `name` as a file is called: without what no file system takes.
fn file_name(name: &str) -> String {
    let bad = |c: char| c.is_control() || "/\\:*?\"<>|".contains(c);
    let clean: String = name
        .trim()
        .chars()
        .map(|c| if bad(c) { '-' } else { c })
        .collect();
    clean.trim_matches([' ', '.']).chars().take(80).collect()
}

/// What every new model starts from, when that was chosen.
pub(super) fn usual() -> Option<Template> {
    let v = crate::prefs::get("template")?;
    if let Some(k) = v.as_u64() {
        return (k < OURS.len() as u64).then_some(Template::Ours(k as usize));
    }
    let p = PathBuf::from(v.as_str()?);
    p.exists().then_some(Template::File(p))
}

fn keep_usual(t: Option<&Template>) {
    let v = match t {
        None => serde_json::Value::Null,
        Some(Template::Ours(k)) => serde_json::json!(k),
        Some(Template::File(p)) => serde_json::json!(p.display().to_string()),
    };
    crate::prefs::set("template", v);
}

/// The window's state.
#[derive(Default)]
pub(super) struct TemplatesState {
    pub open: bool,
    name: String,
    /// The one asked about before it is deleted.
    drop: Option<PathBuf>,
}

impl NurbixApp {
    /// An empty model, or what new models start from (one step back is the model before it, if
    /// there was one).
    pub(super) fn start_new(&mut self) {
        let (before, was) = (self.bodies.clone(), self.param_state());
        // (nothing of the old project stays, and saving asks where: its file is not written
        // over)
        self.bodies.clear();
        self.settings = Default::default();
        self.param_values.clear();
        self.path = None;
        self.selected = None;
        self.sketch = None;
        self.upload_pending = true;
        // (demos and tests start alike whatever is chosen)
        let usual = usual().filter(|_| self.autosave.is_some());
        if let Some(t) = usual {
            let text = match &t {
                Template::Ours(k) => {
                    self.settings = settings_of(*k);
                    None
                }
                Template::File(p) => std::fs::read_to_string(p).ok(),
            };
            let read = text.map(|t| crate::doc::load_project(&t, self.next_rev + 1));
            if let Some(Ok((bodies, settings))) = read {
                self.next_rev += bodies.len() as u64 + 2;
                self.next_id = self.next_id.max(bodies.last_id() + 1);
                self.bodies = bodies;
                self.macros.restarted(&self.bodies);
                self.settings = settings;
            }
            self.status = tf!("New model from the template: {}", name_of(&t));
        }
        if !before.is_empty() {
            self.push_undo_with(before, was);
        }
        self.dirty = false;
    }

    /// A new model from `t`.
    pub(super) fn open_template(&mut self, t: &Template) {
        match t {
            Template::Ours(k) => {
                self.start_new();
                self.settings = settings_of(*k);
            }
            Template::File(p) => match std::fs::read_to_string(p) {
                Ok(text) => {
                    if !self.load_project_text(&text, None) {
                        return;
                    }
                }
                Err(e) => {
                    self.status = tf!("Open failed: {}", e);
                    return;
                }
            },
        }
        self.status = tf!("New model from the template: {}", name_of(t));
    }

    /// The project kept as the template `name`.
    fn keep_template(&mut self, name: &str) -> Result<PathBuf, String> {
        let file = file_name(name);
        if file.is_empty() {
            return Err(tr("A template needs a name").into());
        }
        let dir = folder().ok_or("no folder for the preferences")?;
        std::fs::create_dir_all(&dir).map_err(|e| e.to_string())?;
        let path = dir.join(format!("{file}.nbx"));
        let text = crate::doc::save_project(&self.bodies, &self.settings);
        crate::autosave::write_whole(&path, &text).map_err(|e| e.to_string())?;
        Ok(path)
    }

    /// File ▸ New from template: ours, the user's, and the window that keeps them.
    pub(super) fn templates_menu(&mut self, ui: &mut egui::Ui) {
        for (k, (name, what)) in OURS.iter().enumerate() {
            if ui.button(tr(name)).on_hover_text(tr(what)).clicked() {
                ui.close();
                self.leave(Go::Template(Template::Ours(k)));
            }
        }
        let own = own();
        if !own.is_empty() {
            ui.separator();
        }
        for p in own {
            let t = Template::File(p);
            if ui.button(name_of(&t)).clicked() {
                ui.close();
                self.leave(Go::Template(t));
            }
        }
    }

    pub(super) fn templates_ui(&mut self, ctx: &egui::Context) {
        if !self.templates.open {
            return;
        }
        let mut open = true;
        let (mut keep, mut chosen, mut drop) = (false, None, None);
        let usual = usual();
        let own = own();
        let state = &mut self.templates;
        crate::ui::task_window(tr("Templates"))
            .floating(420.0, 440.0)
            .open(&mut open)
            .show(ctx, |ui| {
                ui.label(tr("Keep this project as a template: its bodies, parameters, drawing sheets, title block, machining jobs and rules."));
                ui.horizontal(|ui| {
                    let field = egui::TextEdit::singleline(&mut state.name)
                        .hint_text(tr("Name"))
                        .desired_width(220.0);
                    let r = ui.add(field);
                    let enter = r.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
                    let named = !file_name(&state.name).is_empty();
                    let button = egui::Button::new(tr("Keep it"));
                    keep = ui.add_enabled(named, button).clicked() || (enter && named);
                });
                ui.add_space(8.0);
                ui.strong(tr("New models start from"));
                let mut choice = |ui: &mut egui::Ui, t: Option<Template>, name: String| {
                    let r = ui.radio(usual == t, name);
                    if r.clicked() {
                        chosen = Some(t);
                    }
                    r
                };
                choice(ui, None, tr("An empty model").into());
                for (k, (name, what)) in OURS.iter().enumerate() {
                    choice(ui, Some(Template::Ours(k)), tr(name).into()).on_hover_text(tr(what));
                }
                for p in &own {
                    ui.horizontal(|ui| {
                        let t = Template::File(p.clone());
                        choice(ui, Some(t.clone()), name_of(&t));
                        let asked = state.drop.as_ref() == Some(p);
                        let name = if asked { tr("Delete it?") } else { tr("Delete") };
                        if ui.small_button(name).clicked() {
                            if asked {
                                drop = Some(p.clone());
                            } else {
                                state.drop = Some(p.clone());
                            }
                        }
                    });
                }
            });
        self.templates.open = open;
        if let Some(t) = chosen {
            keep_usual(t.as_ref());
        }
        if let Some(p) = drop {
            self.templates.drop = None;
            self.status = match std::fs::remove_file(&p) {
                Ok(()) => tf!("Template deleted: {}", name_of(&Template::File(p))),
                Err(e) => tf!("Could not delete it: {}", e),
            };
        }
        if keep {
            let name = self.templates.name.clone();
            self.status = match self.keep_template(&name) {
                Ok(p) => {
                    self.templates.name.clear();
                    tf!("Template kept: {}", name_of(&Template::File(p)))
                }
                Err(e) => tf!("Save failed: {}", e),
            };
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_template_of_ours_has_its_turkish_and_a_sheet_that_is_read_back() {
        let keys: std::collections::HashSet<&str> =
            crate::i18n::turkish::PAIRS.iter().map(|p| p.0).collect();
        for (k, (name, what)) in OURS.iter().enumerate() {
            assert!(keys.contains(name) && keys.contains(what), "{name}");
            let s = settings_of(k);
            let none: Vec<crate::model::Body> = Vec::new();
            let text = crate::doc::save_project(&none, &s);
            let (bodies, back) = crate::doc::load_project(&text, 1).unwrap();
            assert!(bodies.is_empty());
            assert_eq!(back.drawing, s.drawing, "{name}");
        }
    }

    #[test]
    fn a_template_is_called_what_a_file_may_be() {
        assert_eq!(file_name("  Bracket A/B: 2 "), "Bracket A-B- 2");
        assert_eq!(file_name("../.."), "-");
        assert_eq!(file_name(" . "), "");
    }
}
