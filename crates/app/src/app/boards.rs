//! The board drawing of a cable harness: its bundles spread out flat and as long as they are,
//! with the tables of its wires and connectors, to look at and to write to a file.

use super::drawing::{files_of, look_at, sheet_path, DrawingFormat, Zoom};
use super::NurbixApp;
use crate::i18n::{tf, tr};
use eframe::egui;
use nurbix_mesh::drawing::{board_sheets, Board, Format, Paper, Sheet, TitleBlock};

pub(super) struct BoardWindow {
    title: String,
    board: Board,
    format: Format,
    /// The first sheet as large as it takes to have the harness in its true size.
    full: bool,
    at: usize,
    zoom: Option<Zoom>,
    sheets: Vec<Sheet>,
    /// What the sheets were laid out for.
    of: Option<(Format, bool)>,
}

impl NurbixApp {
    pub(super) fn open_board(&mut self, title: String, board: Board) {
        // (the paper chosen before stays)
        let (format, full) = match &self.board {
            Some(w) => (w.format, w.full),
            None => (Format::default(), false),
        };
        self.board = Some(BoardWindow {
            title,
            board,
            format,
            full,
            at: 0,
            zoom: None,
            sheets: Vec::new(),
            of: None,
        });
    }

    pub(super) fn board_ui(&mut self, ctx: &egui::Context) {
        let Some(mut w) = self.board.take() else {
            return;
        };
        if w.of != Some((w.format, w.full)) {
            // (who draws and when is the same as on the model's drawing, the rest is its own)
            let of = self.settings.drawing.sheets.first().map(|s| &s.title);
            let fields = of.map_or(TitleBlock::default(), |t| TitleBlock {
                drawn_by: t.drawn_by.clone(),
                date: t.date.clone(),
                ..TitleBlock::default()
            });
            w.sheets = board_sheets(&w.board, w.format, w.full, &fields, &w.title);
            w.of = Some((w.format, w.full));
            w.at = w.at.min(w.sheets.len().saturating_sub(1));
            w.zoom = None;
        }
        let (mut open, mut save) = (true, false);
        crate::ui::task_window(tr("Board drawing"))
            .open(&mut open)
            .floating(980.0, 720.0)
            .show(ctx, |ui| {
                ui.horizontal_wrapped(|ui| {
                    ui.label(tr("Paper"));
                    crate::ui::list(ui, "board-paper", 84.0)
                        .selected_text(w.format.paper.name())
                        .show_ui(ui, |ui| {
                            for p in Paper::ALL {
                                ui.selectable_value(&mut w.format.paper, p, p.name());
                            }
                        });
                    ui.checkbox(&mut w.format.portrait, tr("upright"));
                    let tip = tr("The first sheet as large as it takes: printed in full size, the harness can be laid on it.");
                    ui.checkbox(&mut w.full, tr("in full size"))
                        .on_hover_text(tip);
                    if w.sheets.len() > 1 {
                        ui.separator();
                        for k in 0..w.sheets.len() {
                            let picked = w.at == k;
                            if ui.selectable_label(picked, format!("{}", k + 1)).clicked() && !picked
                            {
                                (w.at, w.zoom) = (k, None);
                            }
                        }
                    }
                    ui.separator();
                    save = ui.button(tr("Export…")).clicked();
                });
                let Some(sheet) = w.sheets.get(w.at) else {
                    return;
                };
                if sheet.overfull {
                    let warn = crate::ui::palette(ui.ctx()).warn;
                    ui.colored_label(warn, tr("It does not fit this paper: take a larger one."));
                }
                look_at(ui, sheet, &mut w.zoom);
            });
        if save {
            if let Some(said) = w.save() {
                self.status = said;
            }
        }
        if open {
            self.board = Some(w);
        }
    }
}

impl BoardWindow {
    /// Writes the sheets to a file that is asked for; formats of one sheet get a file each.
    fn save(&self) -> Option<String> {
        let path = rfd::FileDialog::new()
            .add_filter(tr("PDF drawing"), &["pdf"])
            .add_filter(tr("SVG drawing"), &["svg"])
            .add_filter(tr("DXF drawing"), &["dxf"])
            .add_filter(tr("DWG drawing"), &["dwg"])
            .set_file_name("board.pdf")
            .save_file()?;
        let files = files_of(&self.sheets, &self.title, DrawingFormat::of_path(&path));
        for (k, bytes) in files.iter().enumerate() {
            let to = match k {
                0 => path.clone(),
                k => sheet_path(&path, k + 1),
            };
            if let Err(e) = std::fs::write(&to, bytes) {
                return Some(tf!("Could not save: {}", e));
            }
        }
        Some(tf!("Drawing written to {}", path.display()))
    }
}
