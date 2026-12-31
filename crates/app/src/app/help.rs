//! Help: the user guide inside the program (docs/guide/en.md and tr.md built in, in the
//! interface's language, by section, searchable, readable without a network), the keyboard shortcuts, and a problem report to copy or mail
//! (version, system, graphics adapter, where the log is; nothing is sent by itself).

use super::palette::{self, Cmd, COMMANDS};
use super::NurbixApp;
use crate::i18n::{tf, tr};
use crate::keys::Keys;
use eframe::egui::{self, text::LayoutJob, Color32, FontId, TextFormat};

/// The user guide in English and in Turkish (the same sections in both).
const GUIDE_EN: &str = include_str!("../../../../docs/guide/en.md");
const GUIDE_TR: &str = include_str!("../../../../docs/guide/tr.md");

/// The guide in the interface's language.
fn guide() -> &'static str {
    match crate::i18n::lang() {
        crate::i18n::Lang::Tr => GUIDE_TR,
        crate::i18n::Lang::En => GUIDE_EN,
    }
}

/// The guide's sections: (heading, body), the text before the first `## ` heading first;
/// a heading with nothing under it is left out.
pub fn sections(text: &str) -> Vec<(String, String)> {
    let mut out: Vec<(String, String)> = Vec::new();
    let mut title = String::new();
    let mut body = String::new();
    for line in text.lines() {
        if let Some(h) = line.strip_prefix("## ") {
            if !body.trim().is_empty() || !title.is_empty() {
                out.push((title.clone(), body.trim().to_string()));
            }
            title = h.trim().to_string();
            body.clear();
        } else if let Some(h) = line.strip_prefix("# ") {
            // the document's title names the first section
            if title.is_empty() && body.trim().is_empty() {
                title = h.trim().to_string();
            } else {
                body.push_str(line);
                body.push('\n');
            }
        } else {
            body.push_str(line);
            body.push('\n');
        }
    }
    if !body.trim().is_empty() || !title.is_empty() {
        out.push((title, body.trim().to_string()));
    }
    out.retain(|s| !s.1.is_empty());
    out
}

/// Lower case with Turkish dotted and dotless i alike, for searching.
fn fold(s: &str) -> String {
    s.chars()
        .flat_map(|c| match c {
            'İ' | 'I' | 'ı' => vec!['i'],
            c => c.to_lowercase().collect(),
        })
        .collect()
}

/// What the mouse does and the keys that cannot be changed: (where, keys, what they do).
pub const FIXED: &[(&str, &str, &str)] = &[
    ("Everywhere", "Ctrl+K", "Search commands"),
    (
        "Model",
        "Ctrl+click",
        "Add a body to the selection, or take it out",
    ),
    (
        "Model",
        "Ctrl+drag",
        "Select with a box: rightwards what is in it, leftwards what it touches",
    ),
    (
        "Model",
        "Ctrl+C, Ctrl+X, Ctrl+V",
        "Copy, cut and paste bodies, also between projects",
    ),
    ("Model", "Ctrl+C", "Copy the measurement (while measuring)"),
    ("View", "Left drag", "Orbit"),
    ("View", "Middle / right drag, Shift+left drag", "Pan"),
    ("View", "Wheel", "Zoom"),
    ("Sketch", "Enter / right click", "Finish the spline"),
    ("Sketch", "Escape", "Drop what is being drawn"),
    ("Sketch", "Del", "Delete the selection"),
];

/// A line of the list of shortcuts: something keys can be given to.
struct Row {
    /// The name its keys are kept under.
    id: String,
    /// The menu it is in, or the sketcher.
    group: String,
    name: String,
    first: Option<Keys>,
    /// Its keys work in the model, in a sketch.
    model: bool,
    sketch: bool,
    /// The command, not of the sketcher's tools.
    cmd: Option<Cmd>,
}

impl Row {
    fn keys(&self) -> Option<Keys> {
        crate::keys::of(&self.id, self.first)
    }

    /// The buttons of a 3D mouse that run it.
    fn buttons(&self) -> Vec<u8> {
        let all = 1..=200u8;
        let Some(c) = self.cmd else { return Vec::new() };
        // (those it comes with are of interest where there is such a mouse)
        let there = crate::puck::found();
        all.filter(|n| there || crate::puck::given(*n).is_some())
            .filter(|n| palette::cmd_of_button(*n) == Some(c))
            .collect()
    }

    /// Whether its buttons are others than it comes with.
    fn other_buttons(&self) -> bool {
        self.cmd.is_some_and(|c| {
            (1..=200u8).any(|n| {
                crate::puck::given(n).is_some()
                    && (palette::first_of_button(n) == Some(c)
                        || palette::cmd_of_button(n) == Some(c))
            })
        })
    }

    /// The keys and buttons as shown.
    fn shown(&self) -> String {
        let keys = self.keys().map(Keys::shown);
        let button = |n: u8| tf!("3D mouse {}", crate::puck::button_name(n));
        let all: Vec<String> = keys
            .into_iter()
            .chain(self.buttons().into_iter().map(button))
            .collect();
        all.join(", ")
    }
}

/// Everything keys can be given to: the commands of the menus, then the sketcher's tools.
fn rows() -> Vec<Row> {
    let mut out: Vec<Row> = COMMANDS
        .iter()
        .map(|&(c, path, _)| {
            let path = crate::i18n::tr_path(path);
            let (group, name) = path.split_once(" > ").unwrap_or(("", &path));
            Row {
                id: palette::key_id(c),
                group: group.into(),
                name: name.replace(" > ", " ▸ "),
                first: palette::first_keys(c),
                model: true,
                sketch: matches!(c, Cmd::Undo | Cmd::Redo),
                cmd: Some(c),
            }
        })
        .collect();
    // (the menus as they stand in the menu bar, each with its commands together)
    let menus = [
        "File", "Edit", "Create", "Modify", "Assembly", "CAM", "Analysis", "Plugins", "View",
    ];
    out.sort_by_key(|r| {
        menus
            .iter()
            .position(|m| tr(m) == r.group)
            .unwrap_or(menus.len())
    });
    out.extend(
        crate::sketcher::shortcuts()
            .into_iter()
            .map(|(id, name, first)| Row {
                id,
                group: tr("Sketch").into(),
                name: tr(name).into(),
                first,
                model: false,
                sketch: true,
                cmd: None,
            }),
    );
    out
}

/// The line that has the keys `k` already, where they would be `to`'s as well.
fn holder<'a>(rows: &'a [Row], to: &Row, k: Keys) -> Option<&'a Row> {
    rows.iter().find(|r| {
        r.id != to.id && r.keys() == Some(k) && ((r.model && to.model) || (r.sketch && to.sketch))
    })
}

/// A line of the guide laid out: **bold** in the strong colour, `code` in monospace.
fn line_job(text: &str, size: f32, color: Color32, strong: Color32, code_bg: Color32) -> LayoutJob {
    let mut job = LayoutJob::default();
    let normal = TextFormat::simple(FontId::proportional(size), color);
    let bold = TextFormat::simple(FontId::proportional(size), strong);
    let code = TextFormat {
        background: code_bg,
        ..TextFormat::simple(FontId::monospace(size - 1.0), strong)
    };
    let mut rest = text;
    while !rest.is_empty() {
        let next_bold = rest.find("**");
        let next_code = rest.find('`');
        match (next_bold, next_code) {
            (Some(b), c) if c.is_none_or(|c| b < c) => {
                job.append(&rest[..b], 0.0, normal.clone());
                let after = &rest[b + 2..];
                match after.find("**") {
                    Some(e) => {
                        job.append(&after[..e], 0.0, bold.clone());
                        rest = &after[e + 2..];
                    }
                    None => {
                        job.append(after, 0.0, normal.clone());
                        rest = "";
                    }
                }
            }
            (_, Some(c)) => {
                job.append(&rest[..c], 0.0, normal.clone());
                let after = &rest[c + 1..];
                match after.find('`') {
                    Some(e) => {
                        job.append(&after[..e], 0.0, code.clone());
                        rest = &after[e + 1..];
                    }
                    None => {
                        job.append(after, 0.0, normal.clone());
                        rest = "";
                    }
                }
            }
            _ => {
                job.append(rest, 0.0, normal.clone());
                rest = "";
            }
        }
    }
    job.wrap.max_width = f32::INFINITY;
    job
}

/// What the Help windows keep between frames.
#[derive(Default)]
pub(super) struct HelpState {
    pub guide_open: bool,
    pub shortcuts_open: bool,
    pub report_open: bool,
    query: String,
    section: usize,
    report: String,
    /// The list of shortcuts: what is looked for, whether what has no keys is shown too, the
    /// line whose new keys are waited for, and what came of the last change.
    find: String,
    all: bool,
    waiting: Option<String>,
    note: String,
}

/// A heading in the list of shortcuts.
fn heading(ui: &mut egui::Ui, text: &str) {
    let pal = crate::ui::palette(ui.ctx());
    ui.add_space(8.0);
    ui.label(egui::RichText::new(text).strong().color(pal.accent));
}

impl NurbixApp {
    /// The problem report's text: what to say, then the facts about this copy and system.
    fn report_text(&self) -> String {
        let log = crate::crash::dir()
            .map(|d| d.join("nurbix.log").display().to_string())
            .unwrap_or_default();
        format!(
            "{}\n\n\n{}\n\n\n---\n{}\n{}: {}\n{}: {}\n{}: {}",
            tr("What happened? What did you expect?"),
            tr("Steps to make it happen again:"),
            crate::crash::about_system(),
            tr("Graphics"),
            self.gpu_info,
            tr("Language"),
            crate::i18n::lang().code(),
            tr("Log"),
            log
        )
    }

    /// The Help windows.
    pub(super) fn help_ui(&mut self, ctx: &egui::Context) {
        self.guide_ui(ctx);
        self.shortcuts_ui(ctx);
        self.report_ui(ctx);
    }

    fn guide_ui(&mut self, ctx: &egui::Context) {
        if !self.help.guide_open {
            return;
        }
        let pal = crate::ui::palette(ctx);
        let secs = sections(guide());
        let mut open = true;
        egui::Window::new(tr("User guide"))
            .open(&mut open)
            .default_size([820.0, 560.0])
            .collapsible(false)
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    ui.label(tr("Search"));
                    ui.add(
                        egui::TextEdit::singleline(&mut self.help.query)
                            .desired_width(240.0)
                            .hint_text(tr("a word in the guide")),
                    );
                });
                let q = fold(self.help.query.trim());
                let shown: Vec<usize> = (0..secs.len())
                    .filter(|&i| {
                        q.is_empty()
                            || fold(&secs[i].0).contains(&q)
                            || fold(&secs[i].1).contains(&q)
                    })
                    .collect();
                if !shown.contains(&self.help.section) {
                    if let Some(&first) = shown.first() {
                        self.help.section = first;
                    }
                }
                ui.separator();
                ui.horizontal_top(|ui| {
                    egui::ScrollArea::vertical()
                        .id_salt("guide-sections")
                        .max_width(230.0)
                        .show(ui, |ui| {
                            ui.set_width(220.0);
                            ui.vertical(|ui| {
                                for &i in &shown {
                                    let title = if secs[i].0.is_empty() {
                                        "Nurbix"
                                    } else {
                                        &secs[i].0
                                    };
                                    if ui.selectable_label(self.help.section == i, title).clicked()
                                    {
                                        self.help.section = i;
                                    }
                                }
                                if shown.is_empty() {
                                    ui.weak(tr("Nothing found"));
                                }
                            });
                        });
                    ui.separator();
                    egui::ScrollArea::vertical()
                        .id_salt("guide-text")
                        .show(ui, |ui| {
                            ui.vertical(|ui| {
                                let Some((title, body)) = secs.get(self.help.section) else {
                                    return;
                                };
                                ui.heading(title);
                                ui.add_space(4.0);
                                let mut in_code = false;
                                for line in body.lines() {
                                    if line.trim_start().starts_with("```") {
                                        in_code = !in_code;
                                        continue;
                                    }
                                    if in_code {
                                        ui.monospace(line);
                                        continue;
                                    }
                                    if line.trim().is_empty() {
                                        ui.add_space(6.0);
                                        continue;
                                    }
                                    let (text, bullet) = match line.trim_start().strip_prefix("- ")
                                    {
                                        Some(t) => (t, true),
                                        None => (line, false),
                                    };
                                    let (text, size) = match text.strip_prefix("### ") {
                                        Some(t) => (t, 15.0),
                                        None => (text, 13.5),
                                    };
                                    let job =
                                        line_job(text, size, pal.text_dim, pal.text, pal.surface);
                                    ui.horizontal_top(|ui| {
                                        if bullet {
                                            ui.label("•");
                                        }
                                        ui.add(egui::Label::new(job).wrap());
                                    });
                                }
                            });
                        });
                });
            });
        self.help.guide_open = open;
    }

    /// The keys pressed while a line of the list waits for new ones.
    fn take_keys(&mut self, ctx: &egui::Context) {
        let Some(id) = self.help.waiting.clone() else {
            return;
        };
        let (keys, clipboard) = ctx.input_mut(|i| {
            let mut keys = None;
            let mut clipboard = false;
            i.events.retain(|e| match e {
                egui::Event::Key {
                    key,
                    pressed: true,
                    modifiers,
                    ..
                } => {
                    keys = Some(Keys::new(*key, *modifiers));
                    false
                }
                egui::Event::Copy | egui::Event::Cut | egui::Event::Paste(_) => {
                    clipboard = true;
                    false
                }
                egui::Event::Text(_) => false,
                _ => true,
            });
            (keys, clipboard)
        });
        if clipboard {
            self.help.note = tr("these keys copy, cut and paste").into();
            return;
        }
        if let Some(&n) = crate::puck::take_pressed().first() {
            self.take_button(&id, n);
            return;
        }
        let Some(k) = keys else { return };
        if k == Keys::plain(egui::Key::Escape) {
            self.help.waiting = None;
            return;
        }
        if let Some(why) = k.taken_by_the_program() {
            self.help.note = tf!("{}: {}", k.shown(), tr(why));
            return;
        }
        let rows = rows();
        self.help.waiting = None;
        let Some(to) = rows.iter().find(|r| r.id == id) else {
            return;
        };
        self.help.note = match holder(&rows, to, k) {
            Some(had) => {
                crate::keys::give(&had.id, had.first, None);
                tf!("{} was taken from “{}”", k.shown(), had.name)
            }
            None => String::new(),
        };
        crate::keys::give(&to.id, to.first, Some(k));
    }

    /// Button `n` of a 3D mouse pressed while the line `id` waits for keys.
    fn take_button(&mut self, id: &str, n: u8) {
        let rows = rows();
        let Some(c) = rows.iter().find(|r| r.id == id).and_then(|r| r.cmd) else {
            self.help.note = tr("the buttons of a 3D mouse run the commands of the menus").into();
            return;
        };
        self.help.waiting = None;
        let had = palette::cmd_of_button(n).filter(|h| *h != c);
        let had = had.and_then(|h| rows.iter().find(|r| r.cmd == Some(h)));
        let name = tf!("3D mouse {}", crate::puck::button_name(n));
        self.help.note = had.map_or(String::new(), |h| {
            tf!("{} was taken from “{}”", name, h.name)
        });
        let own = palette::first_of_button(n) == Some(c);
        crate::puck::give(n, (!own).then_some(id));
    }

    fn shortcuts_ui(&mut self, ctx: &egui::Context) {
        if !self.help.shortcuts_open {
            self.help.waiting = None;
            crate::keys::set_waiting(false);
            return;
        }
        self.take_keys(ctx);
        let mut open = true;
        crate::ui::task_window(tr("Keyboard shortcuts"))
            .open(&mut open)
            .floating(560.0, 600.0)
            .show(ctx, |ui| self.shortcuts_list(ui));
        self.help.shortcuts_open = open;
        crate::keys::set_waiting(open && self.help.waiting.is_some());
    }

    fn shortcuts_list(&mut self, ui: &mut egui::Ui) {
        let pal = crate::ui::palette(ui.ctx());
        let h = &mut self.help;
        ui.horizontal(|ui| {
            ui.add(
                egui::TextEdit::singleline(&mut h.find)
                    .hint_text(tr("Search commands"))
                    .desired_width(220.0),
            );
            ui.checkbox(&mut h.all, tr("Those without keys too"));
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                let back = egui::Button::new(tr("Reset all"));
                if ui
                    .add_enabled(crate::keys::any_changed() || crate::puck::any_given(), back)
                    .on_hover_text(tr("every command has the keys it came with again"))
                    .clicked()
                {
                    crate::keys::reset();
                    crate::puck::reset_buttons();
                    h.note.clear();
                    h.waiting = None;
                }
            });
        });
        ui.weak(tr("Click a command's keys, then press the new ones."));
        if !h.note.is_empty() {
            ui.colored_label(pal.warn, &h.note);
        }
        ui.separator();
        let find = fold(h.find.trim());
        let hit = |texts: [&str; 3]| {
            let hay = fold(&texts.join(" "));
            find.split_whitespace().all(|w| hay.contains(w))
        };
        egui::ScrollArea::vertical()
            .auto_shrink([false, false])
            .show(ui, |ui| {
                let mut group = String::new();
                let mut any = false;
                for r in rows() {
                    let shown = r.shown();
                    let changed = crate::keys::changed(&r.id) || r.other_buttons();
                    let waits = h.waiting.as_deref() == Some(&r.id);
                    let has = !shown.is_empty() || changed || waits;
                    if !(has || h.all || !find.is_empty()) || !hit([&r.group, &r.name, &shown]) {
                        continue;
                    }
                    any = true;
                    if r.group != group {
                        group = r.group.clone();
                        heading(ui, &group);
                    }
                    ui.horizontal(|ui| {
                        let text = if waits {
                            tr("press the keys…").into()
                        } else if shown.is_empty() {
                            "–".into()
                        } else {
                            shown.clone()
                        };
                        let button = egui::Button::new(egui::RichText::new(text).monospace())
                            .selected(waits)
                            .min_size(egui::vec2(150.0, 22.0));
                        let button = ui
                            .add(button)
                            .on_hover_text(tr("click, then press the new keys (Esc: keep them)"));
                        if button.clicked() {
                            h.waiting = (!waits).then(|| r.id.clone());
                            h.note.clear();
                        }
                        let room = (ui.available_width() - 92.0).max(80.0);
                        ui.allocate_ui_with_layout(
                            egui::vec2(room, 22.0),
                            egui::Layout::left_to_right(egui::Align::Center),
                            |ui| {
                                ui.set_min_width(room);
                                ui.add(egui::Label::new(&r.name).truncate());
                            },
                        );
                        if !shown.is_empty()
                            && ui
                                .small_button("×")
                                .on_hover_text(tr("no keys for this command"))
                                .clicked()
                        {
                            crate::keys::give(&r.id, r.first, None);
                            for n in r.buttons() {
                                crate::puck::give(n, Some(""));
                            }
                        }
                        if changed
                            && ui
                                .small_button("↺")
                                .on_hover_text(tr("the keys it came with"))
                                .clicked()
                        {
                            let all = rows();
                            let had = r.first.and_then(|k| holder(&all, &r, k));
                            if let Some(had) = had {
                                h.note = tf!(
                                    "{} was taken from “{}”",
                                    r.first.map_or(String::new(), Keys::shown),
                                    had.name
                                );
                                crate::keys::give(&had.id, had.first, None);
                            }
                            crate::keys::give(&r.id, r.first, r.first);
                            for n in 1..=200 {
                                if palette::first_of_button(n) == r.cmd
                                    || palette::cmd_of_button(n) == r.cmd
                                {
                                    crate::puck::give(n, None);
                                }
                            }
                        }
                    });
                }
                let mut said = false;
                for &(where_, keys, what) in FIXED {
                    if !hit([tr(where_), tr(what), tr(keys)]) {
                        continue;
                    }
                    any = true;
                    if !said {
                        said = true;
                        heading(ui, tr("Mouse and fixed keys"));
                    }
                    ui.horizontal_wrapped(|ui| {
                        ui.label(egui::RichText::new(tr(keys)).monospace().color(pal.text));
                        ui.weak(format!("{}: {}", tr(where_), tr(what)));
                    });
                }
                if !any {
                    ui.weak(tr("No command matches."));
                }
            });
    }

    fn report_ui(&mut self, ctx: &egui::Context) {
        if !self.help.report_open {
            return;
        }
        if self.help.report.is_empty() {
            self.help.report = self.report_text();
        }
        let pal = crate::ui::palette(ctx);
        let mut open = true;
        egui::Window::new(tr("Report a problem"))
            .open(&mut open)
            .collapsible(false)
            .default_width(520.0)
            .show(ctx, |ui| {
                ui.label(
                    egui::RichText::new(tr(
                        "Describe what happened; the lines under the dashes tell which copy and system it was. Nothing is sent by itself: copy the text (and attach the log, or a crash report, if there is one).",
                    ))
                    .color(pal.text_dim),
                );
                ui.add(
                    egui::TextEdit::multiline(&mut self.help.report)
                        .desired_rows(12)
                        .desired_width(f32::INFINITY),
                );
                ui.horizontal(|ui| {
                    if ui.button(tr("Copy")).clicked() {
                        ui.ctx().copy_text(self.help.report.clone());
                        self.status = tr("Report copied").into();
                    }
                    if let Some(dir) = crate::crash::dir() {
                        if ui.button(tr("Show the log")).clicked() {
                            crate::crash::reveal(&dir.join("nurbix.log"));
                        }
                    }
                    // (the page opens with the report in its form: nothing goes out before it
                    // is sent there)
                    if ui
                        .button(tr("Open the form on GitHub"))
                        .on_hover_text(tr(
                            "Opens the browser with this report filled in; you send it there yourself, and everyone can read it",
                        ))
                        .clicked()
                    {
                        ui.ctx().copy_text(self.help.report.clone());
                        let (url, whole) = issue_link(&self.help.report, &self.gpu_info);
                        self.status = if !crate::links::open(&url) {
                            tr("The browser could not be opened; the report is copied").into()
                        } else if whole {
                            tr("The form opens in the browser").into()
                        } else {
                            tr("The form opens in the browser; the report is copied: paste it there")
                                .into()
                        };
                    }
                    if let Some(to) = crate::links::SUPPORT_EMAIL {
                        if ui.button(tf!("E-mail to {}", to)).clicked() {
                            crate::links::open(&mail_link(to, &self.help.report));
                        }
                    }
                    if ui.button(tr("Start again")).clicked() {
                        self.help.report = self.report_text();
                    }
                });
            });
        self.help.report_open = open;
    }
}

/// `s` as it stands in a link.
fn enc(s: &str) -> String {
    s.bytes()
        .map(|b| match b {
            b'A'..=b'Z' | b'a'..=b'z' | b'0'..=b'9' | b'-' | b'_' | b'.' | b'~' => {
                (b as char).to_string()
            }
            _ => format!("%{b:02X}"),
        })
        .collect()
}

/// The page of a new issue, its form (`.github/ISSUE_TEMPLATE/bug_report.yml`) filled in from
/// `report`: the version and the system in fields of their own, and what is written above the
/// dashes, if the link does not get too long for Windows to open with it (whether it does not).
pub fn issue_link(report: &str, graphics: &str) -> (String, bool) {
    let said = report.split("\n---\n").next().unwrap_or_default().trim();
    let os = std::env::consts::OS;
    let system = format!("{os} {}, {graphics}", std::env::consts::ARCH);
    let mut url = format!(
        "{}?template=bug_report.yml&version={}&system={}",
        crate::links::ISSUE,
        enc(&crate::cli::version()),
        enc(&system),
    );
    let what = format!("&what={}", enc(said));
    let whole = url.len() + what.len() < 2000;
    if whole {
        url += &what;
    }
    (url, whole)
}

/// A `mailto:` link with the report as its body.
pub fn mail_link(to: &str, body: &str) -> String {
    format!(
        "mailto:{to}?subject={}&body={}",
        enc(&format!("Nurbix {}", env!("CARGO_PKG_VERSION"))),
        enc(body)
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_built_in_guide_is_split_into_its_sections() {
        let (en, tr) = (sections(GUIDE_EN), sections(GUIDE_TR));
        assert!(en.len() > 10, "{}", en.len());
        // the two languages keep the same sections, so a change in one is not forgotten in the other
        assert_eq!(
            en.len(),
            tr.len(),
            "sections: {} in English, {} in Turkish",
            en.len(),
            tr.len()
        );
        for ((te, be), (tt, bt)) in en.iter().zip(&tr) {
            let lines = |b: &str| b.lines().filter(|l| !l.trim().is_empty()).count() as f64;
            let r = lines(bt) / lines(be).max(1.0);
            assert!(
                (0.7..=1.4).contains(&r),
                "'{te}' / '{tt}': {} and {} lines",
                lines(be),
                lines(bt)
            );
        }
        assert!(en.iter().chain(&tr).all(|s| !s.1.contains("\n## ")));
        let toy = sections("# Title\nintro\n## A\none\n## Empty\n## B\ntwo\n");
        assert_eq!(
            toy,
            vec![
                ("Title".into(), "intro".into()),
                ("A".into(), "one".into()),
                ("B".into(), "two".into())
            ]
        );
        assert_eq!(fold("KILAVUZ İzmir"), "kilavuz izmir");
    }

    #[test]
    fn every_shortcut_line_has_its_turkish() {
        let keys: std::collections::HashSet<&str> =
            crate::i18n::turkish::PAIRS.iter().map(|p| p.0).collect();
        let mut missing: Vec<&str> = Vec::new();
        for &(where_, k, what) in FIXED {
            for t in [where_, k, what] {
                if !keys.contains(t) && !missing.contains(&t) {
                    missing.push(t);
                }
            }
        }
        assert!(missing.is_empty(), "no Turkish for {missing:?}");
    }

    #[test]
    fn no_two_commands_come_with_the_same_keys() {
        let rows = rows();
        let mut ids: Vec<&str> = rows.iter().map(|r| r.id.as_str()).collect();
        let n = ids.len();
        ids.sort_unstable();
        ids.dedup();
        assert_eq!(ids.len(), n, "a name kept under twice");
        for r in &rows {
            let Some(k) = r.first else { continue };
            assert!(k.taken_by_the_program().is_none(), "{}", r.name);
            let twice = rows.iter().find(|o| {
                o.id != r.id
                    && o.first == Some(k)
                    && ((o.model && r.model) || (o.sketch && r.sketch))
            });
            assert!(
                twice.is_none(),
                "{} is also {}'s",
                k.text(),
                twice.unwrap().name
            );
        }
        // the keys known from before run what they ran
        for (k, c) in [
            ("Ctrl+Z", Cmd::Undo),
            ("Ctrl+Shift+Z", Cmd::Redo),
            ("Ctrl+Y", Cmd::Redo),
            ("Del", Cmd::Delete),
            ("Ctrl+D", Cmd::Duplicate),
            ("T", Cmd::Move),
            ("0", Cmd::Isometric),
            ("F2", Cmd::SelectFaces),
        ] {
            assert_eq!(
                palette::cmd_of_keys(Keys::parse(k).unwrap()),
                Some(c),
                "{k}"
            );
        }
    }

    #[test]
    fn an_issue_link_fills_the_form() {
        let report = "It broke & fell\n\n---\nNurbix 1 on linux\nLog: /home/me/nurbix.log";
        let (url, whole) = issue_link(report, "Some GPU (Vulkan)");
        assert!(whole && crate::links::allowed(&url));
        assert!(url.ends_with("&what=It%20broke%20%26%20fell"), "{url}");
        assert!(url.contains("&system=") && url.contains("Some%20GPU"));
        // (the log's place, with the user's name in it, stays out of a public page)
        assert!(!url.contains("home"), "{url}");
        let (url, whole) = issue_link(&"word ".repeat(1000), "GPU");
        assert!(!whole && url.len() < 2000 && !url.contains("what="));
        // the fields are those of the form
        let form = include_str!("../../../../.github/ISSUE_TEMPLATE/bug_report.yml");
        for id in ["what", "version", "system"] {
            assert!(form.contains(&format!("id: {id}\n")), "{id}");
        }
    }

    #[test]
    fn a_mail_link_carries_the_report() {
        let l = mail_link("help@example.com", "a b\nç");
        assert!(l.starts_with("mailto:help@example.com?subject=Nurbix%20"));
        assert!(l.ends_with("&body=a%20b%0A%C3%A7"));
    }
}
