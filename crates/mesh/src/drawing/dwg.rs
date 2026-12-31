//! The sheet as a DWG file (R2000): its lines on layers by their kind, with their widths and
//! dash patterns, the arcs whole, a dashed curve one polyline, the texts in Arial.

use super::{cad_text, pdf, runs, Kind, Sheet, CAPITALS};
use nurbix_dwg::{write_dwg, Item, Layer, Page};

const LAYERS: [(Option<Kind>, Layer); 6] = [
    (Some(Kind::Visible), layer("VISIBLE", 7, 50, &[])),
    (Some(Kind::Hidden), layer("HIDDEN", 8, 25, &[1.5, -1.0])),
    (Some(Kind::Thin), layer("THIN", 7, 18, &[])),
    (
        Some(Kind::Center),
        layer("CENTER", 7, 18, &[6.0, -1.0, 0.6, -1.0]),
    ),
    (
        Some(Kind::Phantom),
        layer("PHANTOM", 7, 18, &[6.0, -1.0, 0.6, -1.0, 0.6, -1.0]),
    ),
    (None, layer("TEXT", 7, 18, &[])),
];
/// Where the arrowheads and the texts go.
const THIN: usize = 2;
const TEXT: usize = 5;

const fn layer(name: &'static str, color: u8, width: u16, dashes: &'static [f64]) -> Layer {
    Layer {
        name,
        color,
        width,
        dashes,
    }
}

/// The sheet as the bytes of a DWG file, written `seconds` after the start of 1970.
pub fn to_dwg(sheet: &Sheet, seconds: u64) -> Vec<u8> {
    let mut items = Vec::new();
    for (on, (kind, _)) in LAYERS.iter().enumerate() {
        let Some(kind) = *kind else { continue };
        items.extend(runs(sheet, kind).into_iter().map(|(_, p)| match p[..] {
            [a, b] => (on, Item::Line { a, b }),
            _ => (on, Item::Path(p)),
        }));
        for a in sheet.arcs.iter().filter(|a| a.kind == kind) {
            let (c, r) = (a.c, a.r);
            items.push(match a.full() {
                true => (on, Item::Circle { c, r }),
                false => (
                    on,
                    Item::Arc {
                        c,
                        r,
                        a0: a.a0,
                        a1: a.a1,
                    },
                ),
            });
        }
    }
    items.extend(sheet.solids.iter().map(|t| (THIN, Item::Fill(*t))));
    items.extend(sheet.texts.iter().map(|t| {
        let text = Item::Text {
            at: t.at,
            height: CAPITALS * t.height,
            angle: t.angle.to_radians(),
            centred: t.centred.then(|| pdf::text_width(&t.text, t.height)),
            text: cad_text(&t.text),
        };
        (TEXT, text)
    }));
    // (the Julian day begins at noon, that of these files at midnight)
    let day = (seconds / 86_400) as i32 + 2_440_588;
    write_dwg(&Page {
        size: [sheet.width, sheet.height],
        layers: LAYERS.iter().map(|(_, l)| l.clone()).collect(),
        items,
        when: [day, (seconds % 86_400) as i32 * 1000],
    })
}
