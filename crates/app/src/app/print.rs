//! File ▸ Print drawing: which printer, which sheets, on what paper.

use super::drawing::{sheets_of, Made};
use super::NurbixApp;
use crate::i18n::{tf, tr};
use crate::printing::{hand_over, media, Order, Printers, Service};
use eframe::egui;
use nurbix_mesh::drawing::{to_pdf_pages, Paper, Sheet};
use std::sync::mpsc::{Receiver, TryRecvError};

/// The window, while it is open.
pub(super) struct PrintWindow {
    /// The printers, once the system has told them.
    asked: Option<Receiver<Option<Printers>>>,
    printers: Vec<String>,
    /// The one chosen (its place in `printers`).
    to: usize,
    copies: u32,
    /// Every sheet; else the open one.
    all: bool,
    /// Paper other than the sheets' own.
    paper: Option<Paper>,
}

impl PrintWindow {
    fn new() -> Self {
        let (tx, rx) = std::sync::mpsc::channel();
        // (a print service may take its time to answer)
        std::thread::spawn(move || tx.send(Service::default().printers()));
        PrintWindow {
            asked: Some(rx),
            printers: Vec::new(),
            to: 0,
            copies: 1,
            all: true,
            paper: None,
        }
    }

    /// Take the printers when they are told: the one used last time chosen, else the usual one.
    fn poll(&mut self) {
        let Some(rx) = &self.asked else { return };
        let found = match rx.try_recv() {
            Err(TryRecvError::Empty) => return,
            Err(TryRecvError::Disconnected) => None,
            Ok(f) => f,
        };
        self.asked = None;
        let found = found.unwrap_or_default();
        let last = crate::prefs::get("printer");
        let last = last.as_ref().and_then(|v| v.as_str()).map(String::from);
        let place = |n: &Option<String>| found.names.iter().position(|p| Some(p) == n.as_ref());
        self.to = place(&last).or(place(&found.usual)).unwrap_or(0);
        self.printers = found.names;
    }
}

impl NurbixApp {
    pub(super) fn open_print(&mut self) {
        self.print = Some(PrintWindow::new());
    }

    pub(super) fn print_ui(&mut self, ctx: &egui::Context) {
        let Some(w) = &mut self.print else { return };
        w.poll();
        let many = self.settings.drawing.sheets.len() > 1;
        let (mut open, mut go, mut close) = (true, false, false);
        egui::Window::new(tr("Print drawing"))
            .id(egui::Id::unique("print"))
            .open(&mut open)
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::CENTER_CENTER, egui::Vec2::ZERO)
            .show(ctx, |ui| {
                ui.set_width(320.0);
                if w.asked.is_some() {
                    ui.horizontal(|ui| {
                        ui.spinner();
                        ui.label(tr("Looking for printers…"));
                    });
                    ctx.request_repaint_after(std::time::Duration::from_millis(100));
                } else if w.printers.is_empty() {
                    ui.label(tr(if cfg!(windows) {
                        "It goes to the usual printer through the program for PDF files."
                    } else {
                        "No printer is set up on this computer: the drawing is shown by the program for PDF files, to be printed from there."
                    }));
                } else {
                    printer_ui(ui, w);
                }
                if many {
                    ui.horizontal(|ui| {
                        ui.radio_value(&mut w.all, true, tr("every sheet"));
                        ui.radio_value(&mut w.all, false, tr("the open sheet"));
                    });
                }
                ui.add_space(8.0);
                ui.horizontal(|ui| {
                    let shown = w.asked.is_none() && w.printers.is_empty() && !cfg!(windows);
                    let what = tr(if shown { "Show the PDF" } else { "Print" });
                    go = ui
                        .add_enabled(w.asked.is_none(), egui::Button::new(what))
                        .clicked();
                    close = ui.button(tr("Cancel")).clicked();
                });
            });
        if go {
            self.print_now();
        }
        if go || close || !open {
            self.print = None;
        }
    }

    /// Print as the window has it.
    fn print_now(&mut self) {
        let Some(w) = &self.print else { return };
        let to = w.printers.get(w.to).cloned();
        if let Some(p) = &to {
            crate::prefs::set("printer", serde_json::json!(p));
        }
        let (copies, paper) = (w.copies, w.paper);
        let only = (!w.all).then_some(self.drawing_preview.at);
        self.when_built(move |app| {
            let (bodies, cache) = app.model_copy();
            let (drawing, title) = (app.settings.drawing.clone(), app.drawing_title());
            app.run_task(tr("Print drawing").into(), &[], move || {
                let made = sheets_of(&bodies, &cache, &drawing, only, &title);
                let own = |m: &Made| drawing.sheets[m.at].format.paper;
                let sheets: Vec<(Paper, Sheet)> =
                    made.into_iter().map(|m| (own(&m), m.sheet)).collect();
                let said = match to {
                    _ if sheets.is_empty() => tr("Nothing to draw").into(),
                    None => {
                        let all: Vec<Sheet> = sheets.into_iter().map(|s| s.1).collect();
                        hand_over(&title, &to_pdf_pages(&all, &title))
                            .unwrap_or_else(|e| tf!("Printing failed: {}", e))
                    }
                    Some(printer) => sent(sheets, &title, &printer, copies, paper),
                };
                Box::new(move |app| app.status = said)
            });
        });
    }
}

fn printer_ui(ui: &mut egui::Ui, w: &mut PrintWindow) {
    egui::Grid::new("print").num_columns(2).show(ui, |ui| {
        ui.label(tr("Printer"));
        egui::ComboBox::from_id_salt("print-printer")
            .selected_text(w.printers.get(w.to).map_or("", |n| n))
            .width(200.0)
            .truncate()
            .show_ui(ui, |ui| {
                for (i, n) in w.printers.iter().enumerate() {
                    ui.selectable_value(&mut w.to, i, n);
                }
            });
        ui.end_row();
        ui.label(tr("Paper"));
        egui::ComboBox::from_id_salt("print-paper")
            .selected_text(w.paper.map_or(tr("as drawn"), |p| p.name()))
            .width(200.0)
            .show_ui(ui, |ui| {
                ui.selectable_value(&mut w.paper, None, tr("as drawn"));
                for p in Paper::ALL {
                    ui.selectable_value(&mut w.paper, Some(p), p.name());
                }
            });
        ui.end_row();
        ui.label(tr("Copies"));
        ui.add(egui::DragValue::new(&mut w.copies).range(1..=99));
        ui.end_row();
    });
    if w.paper.is_some() {
        ui.weak(tr(
            "Sheets of another size are made to fit: sizes cannot be measured on them.",
        ));
    }
}

/// Send the sheets to `printer`, those next to one another on the same paper together.
fn sent(
    sheets: Vec<(Paper, Sheet)>,
    title: &str,
    printer: &str,
    copies: u32,
    paper: Option<Paper>,
) -> String {
    let count = sheets.len();
    let mut groups: Vec<(Paper, Vec<Sheet>)> = Vec::new();
    for (p, s) in sheets {
        match groups.last_mut() {
            Some((q, g)) if *q == p => g.push(s),
            _ => groups.push((p, vec![s])),
        }
    }
    for (own, sheets) in groups {
        let on = paper.unwrap_or(own);
        let order = Order {
            printer: printer.into(),
            copies,
            paper: media(on.name()).into(),
            fit: on != own,
            title: title.into(),
        };
        if let Err(e) = Service::default().send(&order, &to_pdf_pages(&sheets, title)) {
            return tf!("Printing failed: {}", e);
        }
    }
    tf!("{} sheets sent to {}", count, printer)
}
