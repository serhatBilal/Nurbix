//! Lengths as the interface shows and takes them. The model is always in millimetres; the
//! program can show and take inches instead (Settings ▸ Units). A length field takes a number
//! in the units shown, a number with its unit (`12mm`, `1/2in`, `1 1/4"`), or an expression
//! (`3*4 + 0.5in`). CAM, FEA and drawings stay in millimetres, as their labels say.

use eframe::egui;
use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, Ordering};

const INCH: f64 = 25.4;

static INCHES: AtomicBool = AtomicBool::new(false);

/// Whether lengths are shown in inches.
pub fn inches() -> bool {
    INCHES.load(Ordering::Relaxed)
}

pub fn set_inches(on: bool) {
    INCHES.store(on, Ordering::Relaxed);
}

/// The choice kept in the preferences, put in force (at start).
pub fn load() {
    set_inches(crate::prefs::get("units").is_some_and(|v| v.as_str() == Some("in")));
}

/// Put in force and kept for the next start.
pub fn choose(inch: bool) {
    set_inches(inch);
    crate::prefs::set("units", serde_json::json!(if inch { "in" } else { "mm" }));
}

/// The units' name behind a number.
pub fn name() -> &'static str {
    if inches() {
        "in"
    } else {
        "mm"
    }
}

/// Millimetres in one unit shown.
pub fn factor() -> f64 {
    if inches() {
        INCH
    } else {
        1.0
    }
}

/// `v` to `digits` significant digits, no trailing zeros, thousands apart by thin spaces and
/// no "-0"; very large and very small numbers as powers of ten.
pub fn number(v: f64, digits: usize) -> String {
    if !v.is_finite() {
        return "–".into();
    }
    if v == 0.0 {
        return "0".into();
    }
    let size = v.abs().log10().floor() as i32;
    if !(-5..=9).contains(&size) {
        let e = format!("{:.*e}", digits.saturating_sub(1), v);
        let (m, p) = e.split_once('e').unwrap_or((&e, "0"));
        let m = if m.contains('.') {
            m.trim_end_matches('0').trim_end_matches('.')
        } else {
            m
        };
        return format!("{m}×10^{p}");
    }
    let places = (digits as i32 - 1 - size).max(0) as usize;
    let text = format!("{v:.places$}");
    let text = if text.contains('.') {
        text.trim_end_matches('0').trim_end_matches('.')
    } else {
        &text
    };
    let (sign, text) = match text.strip_prefix('-') {
        Some(t) => ("-", t),
        None => ("", text),
    };
    if text == "0" {
        return "0".into();
    }
    let (whole, rest) = text.split_once('.').unwrap_or((text, ""));
    let mut out = String::from(sign);
    for (k, c) in whole.chars().enumerate() {
        // (four digits read well together)
        if k > 0 && (whole.len() - k).is_multiple_of(3) && whole.len() > 4 {
            out.push('\u{2009}');
        }
        out.push(c);
    }
    if !rest.is_empty() {
        out.push('.');
        out.push_str(rest);
    }
    out
}

/// A coordinate or size, to a thousandth of a millimetre, without its unit.
pub fn place(mm: f64) -> String {
    let step = if inches() { 1e4 } else { 1e3 };
    let v = (mm / factor() * step).round() / step;
    number(v, 9)
}

/// A length with its unit.
pub fn length(mm: f64) -> String {
    format!("{} {}", place(mm), name())
}

pub fn area(mm2: f64) -> String {
    format!("{} {}²", number(mm2 / factor().powi(2), 6), name())
}

pub fn volume(mm3: f64) -> String {
    format!("{} {}³", number(mm3 / factor().powi(3), 6), name())
}

/// A mass in grams, as grams or kilograms (pounds with inches).
pub fn mass(g: f64) -> String {
    if inches() {
        format!("{} lb", number(g / 453.592_37, 6))
    } else if g.abs() >= 1000.0 {
        format!("{} kg", number(g / 1000.0, 6))
    } else {
        format!("{} g", number(g, 6))
    }
}

/// A moment of inertia in g·mm².
pub fn inertia(gmm2: f64) -> String {
    if inches() {
        format!("{} lb·in²", number(gmm2 / 453.592_37 / INCH.powi(2), 5))
    } else {
        format!("{} kg·mm²", number(gmm2 / 1000.0, 5))
    }
}

/// A length typed by hand, in millimetres; `None` where it is not one.
pub fn parse(text: &str) -> Option<f64> {
    let text = text.trim().replace('\u{2009}', "");
    // (a decimal comma; between a function's values the comma stays)
    let text = if text.contains('(') {
        text
    } else {
        text.replace(',', ".")
    };
    // one unit at the very end holds for the whole: 1/2in is half an inch, not 1/(2 in)
    for (unit, mm) in UNITS {
        if let Some(rest) = text.strip_suffix(unit) {
            let rest = rest.trim();
            if !rest.is_empty() && !UNITS.iter().any(|(u, _)| has_unit(rest, u)) {
                return Some(plain(rest)? * mm);
            }
            break;
        }
    }
    if !UNITS.iter().any(|(u, _)| has_unit(&text, u)) {
        return Some(plain(&text)? * factor());
    }
    // units inside a sum: every number turned to millimetres where it stands, a number
    // without a unit being a count (3*4mm)
    let mut out = String::new();
    let mut rest = text.as_str();
    while let Some(c) = rest.chars().next() {
        if c.is_ascii_digit() || c == '.' {
            let n = rest
                .find(|c: char| !(c.is_ascii_digit() || c == '.'))
                .unwrap_or(rest.len());
            let (num, tail) = rest.split_at(n);
            let tail = tail.trim_start();
            match UNITS.iter().find(|(u, _)| tail.starts_with(u)) {
                Some((u, mm)) => {
                    out.push_str(&format!("({num}*{mm})"));
                    rest = &tail[u.len()..];
                }
                None => {
                    out.push_str(num);
                    rest = tail;
                }
            }
        } else {
            out.push(c);
            rest = &rest[c.len_utf8()..];
        }
    }
    crate::expr::eval(&out, &HashMap::new()).ok()
}

/// The units a length may carry (longer names first where one begins another).
const UNITS: [(&str, f64); 7] = [
    ("mm", 1.0),
    ("cm", 10.0),
    ("µm", 1e-3),
    ("in", INCH),
    ("\"", INCH),
    ("ft", 12.0 * INCH),
    ("m", 1000.0),
];

/// Whether a number in `text` carries `unit` (so the names of functions do not count).
fn has_unit(text: &str, unit: &str) -> bool {
    text.match_indices(unit).any(|(i, _)| {
        text[..i]
            .trim_end()
            .ends_with(|c: char| c.is_ascii_digit() || c == '.')
    })
}

/// A number or an expression without units; also a mixed fraction ("1 1/4").
fn plain(text: &str) -> Option<f64> {
    if let Some((whole, part)) = text.split_once(' ') {
        if let (Ok(w), Some((a, b))) = (whole.parse::<f64>(), part.trim().split_once('/')) {
            if let (Ok(a), Ok(b)) = (a.trim().parse::<f64>(), b.trim().parse::<f64>()) {
                return Some(w + (a / b).copysign(w)).filter(|v| v.is_finite());
            }
        }
    }
    crate::expr::eval(text, &HashMap::new()).ok()
}

/// A field for a length of the model: shown and taken in the units chosen.
pub fn len(value: &mut f64) -> egui::DragValue<'_> {
    egui::DragValue::new(value)
        .custom_formatter(|v, decimals| {
            let (v, most) = if inches() {
                (v / INCH, 4)
            } else {
                (v, 4.max(*decimals.start()))
            };
            let least = (*decimals.start()).min(2);
            egui::emath::format_with_decimals_in_range(tidy(v), least..=most)
        })
        .custom_parser(parse)
}

/// A field for an angle in degrees, free of the last bits' noise.
pub fn turn(value: &mut f64) -> egui::DragValue<'_> {
    egui::DragValue::new(value).custom_formatter(|v, decimals| {
        egui::emath::format_with_decimals_in_range(tidy(v), decimals)
    })
}

/// `v` without the last bits' noise and without a negative nought.
pub fn tidy(v: f64) -> f64 {
    let t = (v * 1e9).round() / 1e9;
    if t == 0.0 {
        0.0
    } else if v.abs() < 1e6 {
        t
    } else {
        v
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn numbers_read_well() {
        assert_eq!(number(17786.283305, 6), "17\u{2009}786.3");
        assert_eq!(number(20000.0, 6), "20\u{2009}000");
        assert_eq!(number(6425.2232, 6), "6425.22");
        assert_eq!(number(-0.0, 6), "0");
        assert_eq!(number(0.05, 6), "0.05");
        assert_eq!(number(1.5e12, 4), "1.5×10^12");
        assert_eq!(number(1234567.0, 6), "1\u{2009}234\u{2009}567");
        assert_eq!(mass(17.7863), "17.7863 g");
        assert_eq!(mass(2500.0), "2.5 kg");
        assert_eq!(length(36.33974596), "36.34 mm");
    }

    #[test]
    fn lengths_are_taken_with_units_and_sums() {
        let near = |text: &str, mm: f64| {
            let got = parse(text).unwrap_or(f64::NAN);
            assert!((got - mm).abs() < 1e-9, "{text}: {got} for {mm}");
        };
        near("12.5", 12.5);
        near("12,5", 12.5);
        near("12mm", 12.0);
        near("1/2in", 12.7);
        near("1 1/4\"", 31.75);
        near("2 cm", 20.0);
        near("0.1 m", 100.0);
        near("3*4", 12.0);
        near("3*4mm + 1in", 37.4);
        near("sqrt(16)+min(2, 3)", 6.0);
        assert_eq!(parse("abc"), None);
        assert_eq!(parse(""), None);
    }
}
