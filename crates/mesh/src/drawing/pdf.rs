//! The sheet as a one page PDF (1.4): its lines with ISO weights and dashes, the filled
//! arrowheads, and the texts in Helvetica (one of the fonts every reader has, so none is
//! embedded) with its WinAnsi encoding, which holds Ø ° ± ×. Placed by Helvetica's own widths,
//! so centred texts sit where the sheet puts them.

use super::{Kind, Sheet};
use std::fmt::Write as _;

/// Points per millimetre.
const PT: f64 = 72.0 / 25.4;

/// Helvetica's advance widths (thousandths of the font size) of the printable ASCII
/// characters, space to tilde.
const ASCII: [u16; 95] = [
    278, 278, 355, 556, 556, 889, 667, 191, 333, 333, 389, 584, 278, 333, 278,
    278, // ' '..'/'
    556, 556, 556, 556, 556, 556, 556, 556, 556, 556, 278, 278, 584, 584, 584,
    556, // '0'..'?'
    1015, 667, 667, 722, 722, 667, 611, 778, 722, 278, 500, 667, 556, 833, 722,
    778, // '@'..'O'
    667, 778, 722, 667, 611, 722, 667, 944, 667, 667, 611, 278, 278, 278, 469,
    556, // 'P'..'_'
    333, 556, 556, 500, 556, 556, 278, 556, 556, 222, 222, 500, 222, 833, 556,
    556, // '`'..'o'
    556, 556, 333, 500, 278, 556, 500, 722, 500, 500, 500, 334, 260, 334, 584, // 'p'..'~'
];

/// The WinAnsi code of `c`, if it has one (a near one for a few that have none).
fn win_ansi(c: char) -> Option<u8> {
    Some(match c {
        ' '..='~' => c as u8,
        '\u{a0}'..='\u{ff}' => c as u32 as u8,
        '\u{2212}' | '\u{2010}' | '\u{2011}' => b'-',
        '\u{2044}' => b'/',
        '\u{2013}' => 0x96,
        '\u{2014}' => 0x97,
        '\u{2026}' => 0x85,
        '\u{2022}' => 0x95,
        '\u{2018}' => 0x91,
        '\u{2019}' => 0x92,
        '\u{201c}' => 0x93,
        '\u{201d}' => 0x94,
        '\u{20ac}' => 0x80,
        _ => return None,
    })
}

/// The width of WinAnsi code `b` in thousandths of the font size.
fn width(b: u8) -> f64 {
    f64::from(match b {
        32..=126 => ASCII[(b - 32) as usize],
        0xb0 => 400,                      // °
        0xb1 | 0xd7 => 584,               // ± ×
        0xd8 | 0xf8 => 778,               // Ø ø
        0x85 => 1000,                     // …
        0x96 => 556,                      // –
        0x97 => 1000,                     // —
        0xb2 | 0xb3 | 0xb9 => 333,        // ² ³ ¹
        0xc0..=0xc5 | 0xc8..=0xcb => 667, // accented capitals
        _ => 556,
    })
}

/// The width of `text` in a font `height` high.
pub(super) fn text_width(text: &str, height: f64) -> f64 {
    pdf_string(text).1 / 1000.0 * height
}

/// `text` as a PDF string of WinAnsi codes, and its width in thousandths of the font size.
fn pdf_string(text: &str) -> (String, f64) {
    let mut s = String::from("(");
    let mut w = 0.0;
    for c in text.chars() {
        let b = win_ansi(c).unwrap_or(b'?');
        w += width(b);
        match b {
            b'(' | b')' | b'\\' => {
                s.push('\\');
                s.push(b as char);
            }
            32..=126 => s.push(b as char),
            _ => {
                let _ = write!(s, "\\{b:03o}");
            }
        }
    }
    s.push(')');
    (s, w)
}

/// The page's drawing instructions.
fn content(sheet: &Sheet) -> String {
    let mut s = String::new();
    let p = |v: f64| v * PT;
    // (kind, width mm, grey, dash pattern mm, round caps)
    let styles: [(Kind, f64, f64, &[f64], bool); 5] = [
        (Kind::Thin, 0.18, 0.2, &[], false),
        (Kind::Hidden, 0.25, 0.33, &[1.5, 1.0], false),
        (Kind::Center, 0.18, 0.2, &[6.0, 1.0, 0.6, 1.0], false),
        (
            Kind::Phantom,
            0.18,
            0.2,
            &[6.0, 1.0, 0.6, 1.0, 0.6, 1.0],
            false,
        ),
        (Kind::Visible, 0.5, 0.0, &[], true),
    ];
    for (kind, w, grey, dash, round) in styles {
        if !sheet.lines.iter().any(|l| l.kind == kind) && !sheet.arcs.iter().any(|a| a.kind == kind)
        {
            continue;
        }
        let dash: Vec<String> = dash.iter().map(|d| format!("{:.2}", p(*d))).collect();
        let _ = writeln!(
            s,
            "{:.3} w {} J [{}] 0 d {grey} G",
            p(w),
            u8::from(round),
            dash.join(" ")
        );
        for (_, pts) in super::runs(sheet, kind) {
            for (i, q) in pts.iter().enumerate() {
                let gap = if i > 0 { " " } else { "" };
                let how = if i > 0 { "l" } else { "m" };
                let _ = write!(s, "{gap}{:.2} {:.2} {how}", p(q[0]), p(q[1]));
            }
            s.push('\n');
        }
        // arcs as cubic Béziers of at most a quarter turn each
        for a in sheet.arcs.iter().filter(|a| a.kind == kind) {
            let n = ((a.a1 - a.a0) / std::f64::consts::FRAC_PI_2)
                .ceil()
                .max(1.0) as usize;
            let step = (a.a1 - a.a0) / n as f64;
            let k = 4.0 / 3.0 * (step / 4.0).tan() * a.r;
            let start = a.point(a.a0);
            let _ = write!(s, "{:.2} {:.2} m", p(start[0]), p(start[1]));
            for i in 0..n {
                let (t0, t1) = (a.a0 + step * i as f64, a.a0 + step * (i + 1) as f64);
                let (p0, p3) = (a.point(t0), a.point(t1));
                let c1 = [p0[0] - k * t0.sin(), p0[1] + k * t0.cos()];
                let c2 = [p3[0] + k * t1.sin(), p3[1] - k * t1.cos()];
                let _ = write!(
                    s,
                    " {:.2} {:.2} {:.2} {:.2} {:.2} {:.2} c",
                    p(c1[0]),
                    p(c1[1]),
                    p(c2[0]),
                    p(c2[1]),
                    p(p3[0]),
                    p(p3[1])
                );
            }
            s.push('\n');
        }
        s.push_str("S\n");
    }
    if !sheet.solids.is_empty() {
        s.push_str("0.13 g\n");
        for t in &sheet.solids {
            let _ = writeln!(
                s,
                "{:.2} {:.2} m {:.2} {:.2} l {:.2} {:.2} l h f",
                p(t[0][0]),
                p(t[0][1]),
                p(t[1][0]),
                p(t[1][1]),
                p(t[2][0]),
                p(t[2][1])
            );
        }
    }
    s.push_str("0 g\n");
    for t in &sheet.texts {
        let size = p(t.height);
        let (text, w) = pdf_string(&t.text);
        let (sin, cos) = t.angle.to_radians().sin_cos();
        // a centred text starts half its width back along its own direction
        let back = if t.centred {
            w / 1000.0 * size / 2.0
        } else {
            0.0
        };
        let (x, y) = (p(t.at[0]) - back * cos, p(t.at[1]) - back * sin);
        let _ = writeln!(
            s,
            "BT /F1 {size:.2} Tf {cos:.6} {sin:.6} {:.6} {cos:.6} {x:.2} {y:.2} Tm {text} Tj ET",
            -sin
        );
    }
    s
}

/// The sheet as a PDF file titled `title`.
pub fn to_pdf(sheet: &Sheet, title: &str) -> Vec<u8> {
    to_pdf_pages(std::slice::from_ref(sheet), title)
}

/// The sheets as the pages of one PDF file titled `title`, each of its own size.
pub fn to_pdf_pages(sheets: &[Sheet], title: &str) -> Vec<u8> {
    let (title, _) = pdf_string(title);
    // 1 the catalogue, 2 the pages, 3 the font, 4 the title, then each page and its content
    let page = |i: usize| 5 + 2 * i;
    let kids: String = (0..sheets.len())
        .map(|i| format!("{} 0 R ", page(i)))
        .collect();
    let mut objects: Vec<Vec<u8>> = vec![
        b"<< /Type /Catalog /Pages 2 0 R >>".to_vec(),
        format!(
            "<< /Type /Pages /Kids [{}] /Count {} >>",
            kids.trim_end(),
            sheets.len()
        )
        .into_bytes(),
        b"<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica /Encoding /WinAnsiEncoding >>"
            .to_vec(),
        format!("<< /Title {title} /Producer (Nurbix) >>").into_bytes(),
    ];
    for (i, sheet) in sheets.iter().enumerate() {
        let stream = miniz_oxide::deflate::compress_to_vec_zlib(content(sheet).as_bytes(), 6);
        objects.push(
            format!(
                "<< /Type /Page /Parent 2 0 R /MediaBox [0 0 {:.2} {:.2}] \
                 /Resources << /Font << /F1 3 0 R >> >> /Contents {} 0 R >>",
                sheet.width * PT,
                sheet.height * PT,
                page(i) + 1
            )
            .into_bytes(),
        );
        let mut o = format!(
            "<< /Length {} /Filter /FlateDecode >>\nstream\n",
            stream.len()
        )
        .into_bytes();
        o.extend_from_slice(&stream);
        o.extend_from_slice(b"\nendstream");
        objects.push(o);
    }
    let mut out = b"%PDF-1.4\n%\xe2\xe3\xcf\xd3\n".to_vec();
    let mut at = Vec::new();
    for (i, o) in objects.iter().enumerate() {
        at.push(out.len());
        out.extend_from_slice(format!("{} 0 obj\n", i + 1).as_bytes());
        out.extend_from_slice(o);
        out.extend_from_slice(b"\nendobj\n");
    }
    let xref = out.len();
    let mut tail = format!("xref\n0 {}\n0000000000 65535 f \n", objects.len() + 1);
    for a in at {
        let _ = writeln!(tail, "{a:010} 00000 n ");
    }
    let _ = write!(
        tail,
        "trailer\n<< /Size {} /Root 1 0 R /Info 4 0 R >>\nstartxref\n{xref}\n%%EOF\n",
        objects.len() + 1
    );
    out.extend_from_slice(tail.as_bytes());
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drawing::{Line, Text};

    #[test]
    fn a_sheet_becomes_a_page_with_its_lines_and_texts() {
        let sheet = Sheet {
            width: 420.0,
            height: 297.0,
            lines: vec![
                Line {
                    a: [10.0, 10.0],
                    b: [410.0, 10.0],
                    kind: Kind::Visible,
                },
                Line {
                    a: [10.0, 20.0],
                    b: [100.0, 20.0],
                    kind: Kind::Hidden,
                },
            ],
            texts: vec![Text {
                at: [50.0, 50.0],
                height: 3.5,
                text: "Ø8 (THRU) ±0.1 45°".into(),
                centred: true,
                angle: 90.0,
            }],
            solids: vec![[[0.0, 0.0], [3.0, 1.0], [3.0, -1.0]]],
            scale: 1.0,
            ..Sheet::default()
        };
        let pdf = to_pdf(&sheet, "block");
        assert!(pdf.starts_with(b"%PDF-1.4"));
        assert!(pdf.ends_with(b"%%EOF\n"));
        let find = |needle: &[u8], from: usize| {
            pdf[from..]
                .windows(needle.len())
                .position(|w| w == needle)
                .map(|i| i + from)
        };
        let ascii = |a: usize, n: usize| String::from_utf8_lossy(&pdf[a..a + n]).into_owned();
        assert!(find(b"/MediaBox [0 0 1190.55 841.89]", 0).is_some());
        assert!(find(b"/BaseFont /Helvetica", 0).is_some());
        // the xref points at each object, by byte
        let sx = find(b"startxref\n", 0).unwrap() + 10;
        let xref: usize = ascii(sx, pdf.len() - sx)
            .lines()
            .next()
            .unwrap()
            .parse()
            .unwrap();
        assert!(pdf[xref..].starts_with(b"xref"));
        let table = ascii(xref, sx - 10 - xref);
        for (i, line) in table.lines().skip(3).take(6).enumerate() {
            let at: usize = line[..10].parse().unwrap();
            assert!(
                pdf[at..].starts_with(format!("{} 0 obj", i + 1).as_bytes()),
                "{line}"
            );
        }
        // the content, unpacked: a dashed group, the arrowhead, the text turned and escaped
        let l = find(b"/Length ", 0).unwrap() + 8;
        let len: usize = ascii(l, 12).split(' ').next().unwrap().parse().unwrap();
        let start = find(b"stream\n", l).unwrap() + 7;
        let raw = miniz_oxide::inflate::decompress_to_vec_zlib(&pdf[start..start + len]).unwrap();
        let c = String::from_utf8(raw).unwrap();
        assert!(c.contains("[4.25 2.83] 0 d"), "{c}");
        assert!(c.contains("l h f"));
        assert!(c.contains("(\\3308 \\(THRU\\) \\2610.1 45\\260) Tj"), "{c}");
        assert!(c.contains("0.000000 1.000000 -1.000000 0.000000"), "{c}");
        // centred: the text starts half its width below its point (turned 90°)
        let (_, w) = pdf_string("Ø8 (THRU) ±0.1 45°");
        let y = 50.0 * PT - w / 1000.0 * 3.5 * PT / 2.0;
        assert!(c.contains(&format!("{:.2} {y:.2} Tm", 50.0 * PT)), "{c}");
    }
}
