//! Help: the user guide inside the program (docs/guide/en.md and tr.md built in, in the
//! interface's language, by section, searchable, readable without a network), the keyboard shortcuts, and a problem report to copy or mail
//! (version, system, graphics adapter, where the log is; nothing is sent by itself).

use super::NurbixApp;
use crate::i18n::{tf, tr};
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

/// The keyboard shortcuts: (where, keys, what).
pub const SHORTCUTS: &[(&str, &str, &str)] = &[
    ("Everywhere", "Ctrl+K", "Search commands"),
    ("Everywhere", "Ctrl+O", "Open project"),
    ("Everywhere", "Ctrl+S", "Save"),
    ("Everywhere", "Ctrl+Z", "Undo"),
    ("Everywhere", "Ctrl+Shift+Z / Ctrl+Y", "Redo"),
    ("Model", "Del", "Delete the selected body"),
    ("Model", "Ctrl+D", "Duplicate the selected body"),
    ("Model", "F2", "Pick faces"),
    ("Model", "E", "Pick edges"),
    ("Model", "M", "Measure"),
    (
        "Model",
        "T",
        "Move or rotate the selected bodies (Ctrl: no steps)",
    ),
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
    ("Model", "Ctrl+C", "Copy the measurement (while measuring)"),
    ("View", "F", "Fit all"),
    ("View", "0", "Isometric view"),
    ("View", "1", "Front view"),
    ("View", "3", "Right view"),
    ("View", "7", "Top view"),
    ("View", "Left drag", "Orbit"),
    ("View", "Middle / right drag, Shift+left drag", "Pan"),
    ("View", "Wheel", "Zoom"),
    ("Sketch", "Enter / right click", "Finish the spline"),
    ("Sketch", "Escape", "Drop what is being drawn"),
    ("Sketch", "Del", "Delete the selection"),
    ("Sketch", "Ctrl+Z / Ctrl+Y", "Undo / redo in the sketch"),
];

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

    fn shortcuts_ui(&mut self, ctx: &egui::Context) {
        if !self.help.shortcuts_open {
            return;
        }
        let pal = crate::ui::palette(ctx);
        let mut open = true;
        egui::Window::new(tr("Keyboard shortcuts"))
            .open(&mut open)
            .collapsible(false)
            .resizable(false)
            .show(ctx, |ui| {
                let mut group = "";
                let tall = ui.ctx().content_rect().height() * 0.75;
                egui::ScrollArea::vertical()
                    .max_height(tall)
                    .show(ui, |ui| {
                        egui::Grid::new("shortcuts")
                            .num_columns(2)
                            .spacing([24.0, 6.0])
                            .show(ui, |ui| {
                                for &(where_, keys, what) in SHORTCUTS {
                                    if where_ != group {
                                        group = where_;
                                        ui.label(
                                            egui::RichText::new(tr(where_))
                                                .strong()
                                                .color(pal.accent),
                                        );
                                        ui.end_row();
                                    }
                                    ui.label(
                                        egui::RichText::new(tr(keys)).monospace().color(pal.text),
                                    );
                                    ui.label(tr(what));
                                    ui.end_row();
                                }
                            });
                    });
            });
        self.help.shortcuts_open = open;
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
        for &(where_, k, what) in SHORTCUTS {
            for t in [where_, k, what] {
                if !keys.contains(t) && !missing.contains(&t) {
                    missing.push(t);
                }
            }
        }
        assert!(missing.is_empty(), "no Turkish for {missing:?}");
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
