//! Text in sketches: the outlines of a TrueType / OpenType font's glyphs as sketch geometry
//! (straight pieces as lines, curved runs as splines through points of the curves), to extrude,
//! revolve or cut like any outline (engraving: a text sketch on a face, cut).
//!
//! The fonts are the interface's own (Ubuntu Light, always there) and the fonts installed on
//! the system (`.ttf`, `.otf`, `.ttc` in the usual font folders), each by its family and style
//! name. The text stays geometry once placed: its letters are edited as lines and splines.

use nurbix_solver::{Pt, Sketch};
use std::collections::HashMap;
use std::path::PathBuf;
use std::sync::{Arc, Mutex, OnceLock};

/// A font to pick: its name and where its data is.
#[derive(Clone, Debug)]
pub struct FontChoice {
    pub name: String,
    /// The file, or `None` for the interface's own font.
    pub path: Option<PathBuf>,
    /// The face in a collection (`.ttc`).
    pub index: u32,
}

/// The interface's own font (Ubuntu Light, from egui).
fn builtin() -> Arc<Vec<u8>> {
    static DATA: OnceLock<Arc<Vec<u8>>> = OnceLock::new();
    DATA.get_or_init(|| {
        let defs = eframe::egui::FontDefinitions::default();
        let bytes = defs
            .font_data
            .get("Ubuntu-Light")
            .map(|d| (*d.font).as_ref().to_vec())
            .unwrap_or_default();
        Arc::new(bytes)
    })
    .clone()
}

/// The folders fonts are installed in.
fn font_dirs() -> Vec<PathBuf> {
    let mut dirs = Vec::new();
    let home = std::env::var_os("HOME").map(PathBuf::from);
    if cfg!(windows) {
        if let Some(w) = std::env::var_os("WINDIR") {
            dirs.push(PathBuf::from(w).join("Fonts"));
        }
        if let Some(l) = std::env::var_os("LOCALAPPDATA") {
            dirs.push(
                PathBuf::from(l)
                    .join("Microsoft")
                    .join("Windows")
                    .join("Fonts"),
            );
        }
    } else if cfg!(target_os = "macos") {
        dirs.push(PathBuf::from("/System/Library/Fonts"));
        dirs.push(PathBuf::from("/Library/Fonts"));
        if let Some(h) = &home {
            dirs.push(h.join("Library").join("Fonts"));
        }
    } else {
        dirs.push(PathBuf::from("/usr/share/fonts"));
        dirs.push(PathBuf::from("/usr/local/share/fonts"));
        if let Some(h) = &home {
            dirs.push(h.join(".local").join("share").join("fonts"));
            dirs.push(h.join(".fonts"));
        }
    }
    dirs
}

/// The family and style of face `index` of the font `data`.
fn face_name(data: &[u8], index: u32) -> Option<String> {
    let face = ttf_parser::Face::parse(data, index).ok()?;
    let get = |id: u16| {
        face.names()
            .into_iter()
            .filter(|n| n.name_id == id)
            .find_map(|n| n.to_string())
    };
    let family = get(ttf_parser::name_id::TYPOGRAPHIC_FAMILY)
        .or_else(|| get(ttf_parser::name_id::FAMILY))?;
    let style = get(ttf_parser::name_id::TYPOGRAPHIC_SUBFAMILY)
        .or_else(|| get(ttf_parser::name_id::SUBFAMILY))
        .unwrap_or_default();
    Some(if style.is_empty() || style == "Regular" {
        family
    } else {
        format!("{family} {style}")
    })
}

/// The fonts to choose from: the interface's own first, then the system's by name (found
/// once).
pub fn fonts() -> &'static [FontChoice] {
    static FONTS: OnceLock<Vec<FontChoice>> = OnceLock::new();
    FONTS.get_or_init(|| {
        let mut found: Vec<FontChoice> = Vec::new();
        let mut stack = font_dirs();
        let mut seen = 0usize;
        while let Some(dir) = stack.pop() {
            let Ok(entries) = std::fs::read_dir(&dir) else {
                continue;
            };
            for e in entries.flatten() {
                let path = e.path();
                if path.is_dir() {
                    stack.push(path);
                    continue;
                }
                let ext = path
                    .extension()
                    .and_then(|x| x.to_str())
                    .map(|x| x.to_ascii_lowercase());
                if !matches!(ext.as_deref(), Some("ttf" | "otf" | "ttc")) {
                    continue;
                }
                seen += 1;
                if seen > 5000 {
                    break;
                }
                let Ok(data) = std::fs::read(&path) else {
                    continue;
                };
                let faces = ttf_parser::fonts_in_collection(&data).unwrap_or(1).min(32);
                for index in 0..faces {
                    if let Some(name) = face_name(&data, index) {
                        found.push(FontChoice {
                            name,
                            path: Some(path.clone()),
                            index,
                        });
                    }
                }
            }
        }
        found.sort_by_key(|a| a.name.to_lowercase());
        found.dedup_by(|a, b| a.name == b.name);
        let mut all = vec![FontChoice {
            name: "Ubuntu Light (built in)".into(),
            path: None,
            index: 0,
        }];
        all.extend(found);
        all
    })
}

/// The data of font `f`.
pub fn font_data(f: &FontChoice) -> Result<Arc<Vec<u8>>, String> {
    match &f.path {
        None => Ok(builtin()),
        Some(p) => std::fs::read(p)
            .map(Arc::new)
            .map_err(|e| format!("{}: {e}", p.display())),
    }
}

/// A piece of a glyph outline.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Piece {
    Line([f64; 2], [f64; 2]),
    Quad([f64; 2], [f64; 2], [f64; 2]),
    Cubic([f64; 2], [f64; 2], [f64; 2], [f64; 2]),
}

impl Piece {
    fn start(&self) -> [f64; 2] {
        match *self {
            Piece::Line(a, _) | Piece::Quad(a, _, _) | Piece::Cubic(a, _, _, _) => a,
        }
    }

    fn end(&self) -> [f64; 2] {
        match *self {
            Piece::Line(_, b) | Piece::Quad(_, _, b) | Piece::Cubic(_, _, _, b) => b,
        }
    }

    fn at(&self, t: f64) -> [f64; 2] {
        let s = 1.0 - t;
        let mix = |w: &[(f64, [f64; 2])]| {
            w.iter().fold([0.0; 2], |acc, (k, p)| {
                [acc[0] + k * p[0], acc[1] + k * p[1]]
            })
        };
        match *self {
            Piece::Line(a, b) => mix(&[(s, a), (t, b)]),
            Piece::Quad(a, c, b) => mix(&[(s * s, a), (2.0 * s * t, c), (t * t, b)]),
            Piece::Cubic(a, c, d, b) => mix(&[
                (s * s * s, a),
                (3.0 * s * s * t, c),
                (3.0 * s * t * t, d),
                (t * t * t, b),
            ]),
        }
    }

    /// The direction it leaves its start, and arrives at its end.
    fn tangents(&self) -> ([f64; 2], [f64; 2]) {
        let d = |p: [f64; 2], q: [f64; 2]| [q[0] - p[0], q[1] - p[1]];
        let first_other = |pts: &[[f64; 2]], from: [f64; 2]| {
            pts.iter()
                .copied()
                .find(|p| (p[0] - from[0]).hypot(p[1] - from[1]) > 1e-12)
                .unwrap_or(from)
        };
        let (a, b) = (self.start(), self.end());
        match *self {
            Piece::Line(..) => (d(a, b), d(a, b)),
            Piece::Quad(_, c, _) => (d(a, first_other(&[c, b], a)), d(first_other(&[c, a], b), b)),
            Piece::Cubic(_, c, e, _) => (
                d(a, first_other(&[c, e, b], a)),
                d(first_other(&[e, c, a], b), b),
            ),
        }
    }
}

/// A closed outline of a glyph.
pub type Contour = Vec<Piece>;

struct Builder {
    contours: Vec<Contour>,
    cur: Contour,
    start: [f64; 2],
    last: [f64; 2],
    /// font units to sketch units, and where the glyph's origin is
    scale: f64,
    origin: [f64; 2],
}

impl Builder {
    fn p(&self, x: f32, y: f32) -> [f64; 2] {
        [
            self.origin[0] + f64::from(x) * self.scale,
            self.origin[1] + f64::from(y) * self.scale,
        ]
    }

    fn close_contour(&mut self) {
        if (self.last[0] - self.start[0]).hypot(self.last[1] - self.start[1]) > 1e-12 {
            self.cur.push(Piece::Line(self.last, self.start));
        }
        if !self.cur.is_empty() {
            self.contours.push(std::mem::take(&mut self.cur));
        }
    }
}

impl ttf_parser::OutlineBuilder for Builder {
    fn move_to(&mut self, x: f32, y: f32) {
        self.close_contour();
        self.start = self.p(x, y);
        self.last = self.start;
    }

    fn line_to(&mut self, x: f32, y: f32) {
        let b = self.p(x, y);
        if (b[0] - self.last[0]).hypot(b[1] - self.last[1]) > 1e-12 {
            self.cur.push(Piece::Line(self.last, b));
        }
        self.last = b;
    }

    fn quad_to(&mut self, x1: f32, y1: f32, x: f32, y: f32) {
        let (c, b) = (self.p(x1, y1), self.p(x, y));
        self.cur.push(Piece::Quad(self.last, c, b));
        self.last = b;
    }

    fn curve_to(&mut self, x1: f32, y1: f32, x2: f32, y2: f32, x: f32, y: f32) {
        let (c, d, b) = (self.p(x1, y1), self.p(x2, y2), self.p(x, y));
        self.cur.push(Piece::Cubic(self.last, c, d, b));
        self.last = b;
    }

    fn close(&mut self) {
        self.close_contour();
    }
}

/// The outlines of `text` in face `index` of the font `data`, the em `height` tall, the first
/// line's baseline starting at `at`; lines below each other by the font's line spacing.
pub fn outlines(
    data: &[u8],
    index: u32,
    text: &str,
    height: f64,
    at: [f64; 2],
) -> Result<Vec<Contour>, String> {
    let face = ttf_parser::Face::parse(data, index).map_err(|e| format!("font: {e}"))?;
    if !(height > 0.0 && height.is_finite()) {
        return Err("the text height must be positive".into());
    }
    let scale = height / f64::from(face.units_per_em().max(1));
    let spacing = f64::from(
        i32::from(face.ascender()) - i32::from(face.descender()) + i32::from(face.line_gap()),
    ) * scale;
    let mut b = Builder {
        contours: Vec::new(),
        cur: Vec::new(),
        start: [0.0; 2],
        last: [0.0; 2],
        scale,
        origin: at,
    };
    for (row, line) in text.lines().enumerate() {
        let mut pen = at[0];
        for ch in line.chars() {
            let Some(g) = face.glyph_index(ch).or_else(|| face.glyph_index('?')) else {
                continue;
            };
            b.origin = [pen, at[1] - row as f64 * spacing];
            if face.outline_glyph(g, &mut b).is_some() {
                b.close_contour();
            }
            pen += f64::from(face.glyph_hor_advance(g).unwrap_or(0)) * scale;
        }
    }
    Ok(b.contours)
}

/// A letter filled with triangles, and how far on the next one stands, both at a height of 1.
type Letter = (Arc<Vec<[[f64; 2]; 3]>>, f64);

fn letter(ch: char) -> Letter {
    static DONE: OnceLock<Mutex<HashMap<char, Letter>>> = OnceLock::new();
    let done = DONE.get_or_init(Mutex::default);
    let known = |m: &HashMap<char, Letter>| m.get(&ch).cloned();
    if let Some(l) = done.lock().ok().and_then(|m| known(&m)) {
        return l;
    }
    let data = builtin();
    let contours = outlines(&data, 0, &ch.to_string(), 1.0, [0.0; 2]).unwrap_or_default();
    let loops: Vec<Vec<[f64; 2]>> = contours
        .iter()
        .map(|c| {
            let mut pts: Vec<[f64; 2]> = Vec::new();
            for p in c {
                let n = if matches!(p, Piece::Line(..)) { 1 } else { 4 };
                pts.extend((0..n).map(|k| p.at(k as f64 / n as f64)));
            }
            pts.dedup_by(|a, b| (a[0] - b[0]).hypot(a[1] - b[1]) < 1e-9);
            pts
        })
        .collect();
    let on = ttf_parser::Face::parse(&data, 0)
        .ok()
        .and_then(|f| {
            let g = f.glyph_index(ch).or_else(|| f.glyph_index('?'))?;
            Some(f64::from(f.glyph_hor_advance(g)?) / f64::from(f.units_per_em().max(1)))
        })
        .unwrap_or(0.5);
    let l = (
        Arc::new(nurbix_mesh::skeleton::fill(&loops).unwrap_or_default()),
        on,
    );
    if let Ok(mut m) = done.lock() {
        m.insert(ch, l.clone());
    }
    l
}

/// One line of `text` in the interface's font, `height` high from the origin on, filled with
/// triangles; and how long it is.
pub fn filled(text: &str, height: f64) -> (Vec<[[f64; 2]; 3]>, f64) {
    let (mut out, mut x) = (Vec::new(), 0.0);
    for ch in text.chars() {
        let (tris, on) = letter(ch);
        out.extend(
            tris.iter()
                .map(|t| t.map(|p| [x + p[0] * height, p[1] * height])),
        );
        x += on * height;
    }
    (out, x)
}

/// The contours as sketch geometry: straight pieces as lines, runs of curves that turn
/// smoothly into each other as splines through points of them (four to a piece); a contour that
/// is one smooth run goes in as two halves. Returns the lines and splines made.
pub fn add_to_sketch(sk: &mut Sketch, contours: &[Contour], tol: f64) -> (usize, usize) {
    let mut grid: HashMap<(i64, i64), Pt> = HashMap::new();
    let mut point = |sk: &mut Sketch, p: [f64; 2]| -> Pt {
        let key = ((p[0] / tol).round() as i64, (p[1] / tol).round() as i64);
        *grid.entry(key).or_insert_with(|| sk.add_point(p[0], p[1]))
    };
    let (mut lines, mut splines) = (0, 0);
    let angle = |u: [f64; 2], v: [f64; 2]| {
        let c = u[0] * v[1] - u[1] * v[0];
        c.atan2(u[0] * v[0] + u[1] * v[1]).abs()
    };
    for contour in contours {
        let n = contour.len();
        if n == 0 {
            continue;
        }
        // where a run starts: after a line, at a line, or at a corner between curves
        let corner = |i: usize| {
            let (prev, cur) = (&contour[(i + n - 1) % n], &contour[i]);
            matches!(prev, Piece::Line(..))
                || matches!(cur, Piece::Line(..))
                || angle(prev.tangents().1, cur.tangents().0) > 12f64.to_radians()
        };
        let starts: Vec<usize> = (0..n).filter(|&i| corner(i)).collect();
        // runs as lists of pieces, in order round the contour
        let runs: Vec<Vec<Piece>> = if starts.is_empty() {
            // one smooth closed run: two halves
            let m = n.div_ceil(2);
            let mut out = vec![contour[..m].to_vec()];
            if m < n {
                out.push(contour[m..].to_vec());
            }
            out
        } else {
            starts
                .iter()
                .enumerate()
                .map(|(k, &s)| {
                    let e = starts[(k + 1) % starts.len()];
                    let mut run = Vec::new();
                    let mut i = s;
                    loop {
                        run.push(contour[i]);
                        i = (i + 1) % n;
                        if i == e || matches!(contour[(i + n - 1) % n], Piece::Line(..)) {
                            break;
                        }
                    }
                    run
                })
                .collect()
        };
        for run in runs {
            if let [Piece::Line(a, b)] = run.as_slice() {
                let (pa, pb) = (point(sk, *a), point(sk, *b));
                if pa != pb {
                    sk.add_line(pa, pb);
                    lines += 1;
                }
                continue;
            }
            let mut pts = vec![point(sk, run[0].start())];
            for piece in &run {
                for k in 1..=4 {
                    let p = point(sk, piece.at(f64::from(k) / 4.0));
                    if pts.last() != Some(&p) {
                        pts.push(p);
                    }
                }
            }
            if pts.len() >= 2 && pts.first() != pts.last() {
                sk.add_spline(pts);
                splines += 1;
            } else if pts.len() >= 3 {
                // closed on itself (a run all round): split it
                let m = pts.len() / 2;
                sk.add_spline(pts[..=m].to_vec());
                sk.add_spline(pts[m..].to_vec());
                splines += 2;
            }
        }
    }
    (lines, splines)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sketch::{profiles, SketchData, SketchPlane};

    fn built_in() -> Arc<Vec<u8>> {
        font_data(&fonts()[0]).unwrap()
    }

    #[test]
    fn the_built_in_font_is_always_there() {
        assert!(fonts()[0].path.is_none());
        assert!(ttf_parser::Face::parse(&built_in(), 0).is_ok());
    }

    #[test]
    fn letters_become_regions_with_their_holes() {
        let data = built_in();
        // "O" one region with a hole, "l" one without, "8" one with two
        for (text, holes) in [("O", 1), ("l", 0), ("8", 2)] {
            let cs = outlines(&data, 0, text, 10.0, [0.0, 0.0]).unwrap();
            let mut d = SketchData::new(SketchPlane::Xy);
            let (lines, splines) = add_to_sketch(&mut d.sk, &cs, 1e-6);
            assert!(lines + splines > 0, "{text}");
            let (regions, open) = profiles(&d.sk);
            assert_eq!((regions.len(), open), (1, 0), "{text}");
            assert_eq!(regions[0].holes.len(), holes, "{text}");
        }
    }

    #[test]
    fn text_is_placed_at_its_height_and_lines_go_down() {
        let data = built_in();
        let one = outlines(&data, 0, "H", 10.0, [5.0, 2.0]).unwrap();
        let ys: Vec<f64> = one.iter().flatten().map(|p| p.start()[1]).collect();
        let (lo, hi) = ys
            .iter()
            .fold((f64::MAX, f64::MIN), |(l, h), y| (l.min(*y), h.max(*y)));
        // an H stands on the baseline and is under the em tall
        assert!((lo - 2.0).abs() < 1e-9, "{lo}");
        assert!(hi > 2.0 + 5.0 && hi < 2.0 + 10.0, "{hi}");
        let xs: Vec<f64> = one.iter().flatten().map(|p| p.start()[0]).collect();
        assert!(xs.iter().all(|x| *x >= 5.0), "{xs:?}");
        // a second line sits below the first
        let two = outlines(&data, 0, "H\nH", 10.0, [5.0, 2.0]).unwrap();
        assert_eq!(two.len(), 2 * one.len());
        let low = two
            .iter()
            .flatten()
            .map(|p| p.start()[1])
            .fold(f64::MAX, f64::min);
        assert!(low < 2.0 - 5.0, "{low}");
        // nothing to draw: no contours, and a bad height is refused
        assert!(outlines(&data, 0, " ", 10.0, [0.0; 2]).unwrap().is_empty());
        assert!(outlines(&data, 0, "H", 0.0, [0.0; 2]).is_err());
    }
}
