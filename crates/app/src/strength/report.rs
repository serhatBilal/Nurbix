//! A study told on a page (HTML), to be read, printed or kept as PDF by a browser: what was
//! asked, what acts, what came of it, with pictures. Nothing in it is looked up elsewhere: the
//! pictures are in the page.

use super::picture::{colour, draw, larger, size, Drawn, Scale, Shot};
use super::*;
use crate::i18n::{tr, tr_said};
use std::fmt::Write;
use std::sync::Arc;

/// Where the eye stands for a picture: in front at the right, and the other corners.
const SIDES: [[f64; 3]; 4] = [
    [0.62, -0.62, 0.48],
    [-0.62, -0.62, 0.48],
    [0.62, 0.62, 0.48],
    [-0.62, 0.62, 0.48],
];
const WIDE: [usize; 2] = [1400, 900];
/// The modes a picture is made of.
const MODES: usize = 4;

/// What is asked for: a project's study, worked out.
pub struct Asked<'a> {
    pub project: &'a str,
    pub study: &'a Study,
    pub outcome: &'a Outcome,
    pub bodies: &'a [Body],
    pub cache: &'a BuiltCache,
}

fn esc(s: &str) -> String {
    (s.replace('&', "&amp;").replace('<', "&lt;")).replace('>', "&gt;")
}

fn row(cells: &[String], tag: &str) -> String {
    let cells = cells.iter().map(|c| format!("<{tag}>{}</{tag}>", esc(c)));
    format!("<tr>{}</tr>\n", cells.collect::<String>())
}

/// Rows of a name and a value.
fn pairs(rows: &[(String, String)]) -> String {
    let all =
        (rows.iter()).map(|(k, v)| format!("<tr><th>{}</th><td>{}</td></tr>\n", esc(k), esc(v)));
    format!("<table>\n{}</table>\n", all.collect::<String>())
}

fn table(heads: &[&str], rows: &[Vec<String>]) -> String {
    let heads: Vec<String> = heads.iter().map(|h| tr(h).to_string()).collect();
    let body: String = rows.iter().map(|r| row(r, "td")).collect();
    format!("<table>\n{}{body}</table>\n", row(&heads, "th"))
}

/// What a condition is, in words.
pub fn said(w: &What) -> String {
    let len = |f: &[f64; 3]| short(v3(*f).length());
    match w {
        What::Fixed => tr("Fixed").into(),
        What::Slides { .. } => tr("Sliding").into(),
        What::Held(k) => {
            let on = ["X", "Y", "Z"].into_iter().zip(k).filter(|k| *k.1);
            let on: Vec<&str> = on.map(|k| k.0).collect();
            tf!("Held along {}", on.join(" "))
        }
        What::Force(f) => format!("{} {} N", tr("Force"), len(f)),
        What::Pressure(p) => format!("{} {} MPa", tr("Pressure"), short(*p)),
        What::Torque(t) => format!("{} {} N·m", tr("Torque"), short(*t)),
        What::Bearing(f) => format!("{} {} N", tr("Bearing load"), len(f)),
        What::Temperature(t) => format!("{} °C", short(*t)),
        What::Heat(q) => tf!("{} W in", short(*q)),
        What::Convection(h, t) => {
            let (h, t) = (short(*h), short(*t));
            format!("{} {h} W/(m²·K), {t} °C", tr("Convection"))
        }
        What::Bolt(b) => format!("{} M{} {}", tr("Bolt"), short(b.size), b.class.label()),
        What::Kept => tr("Stays as it is").into(),
    }
}

/// Where a condition is in the world, and the way out of the body there (for a round face its
/// axis).
pub fn spot(
    bodies: &[Body],
    study: &Study,
    a: &Act,
    part_of: &dyn Fn(u64) -> Option<Arc<Part>>,
) -> Option<(Vec3, Vec3)> {
    let of = |id: u64| bodies.iter().find(|b| b.id == id).map(|b| b.world_xform());
    match a.on {
        On::Joint(p) | On::Edge(p) => Some((of(study.body)?.point(v3(p)), Vec3::ZERO)),
        On::Face(f) => {
            let part = part_of(f.body)?;
            let xf = of(f.body)?;
            let k = f.resolve(&part)?;
            let (at, out) = axis_of(&part, k).unwrap_or((v3(f.at), Vec3::ZERO));
            let round = !matches!(part.faces[k].surface, Surface::Plane(_));
            // (at the height of the face, on its axis)
            let at = match round {
                true => at + out * (v3(f.at) - at).dot(out),
                false => v3(f.at),
            };
            Some((xf.point(at), xf.dir(out)))
        }
    }
}

/// The page.
pub fn page(a: &Asked) -> String {
    let (s, o) = (a.study, a.outcome);
    let project = match a.project {
        "" => String::new(),
        p => format!("{p} · "),
    };
    let mut out = format!(
        "<!DOCTYPE html>\n<html><head><meta charset=\"utf-8\"><title>{0}</title>\n<style>\
         body{{font:14px/1.45 system-ui,sans-serif;margin:2em auto;max-width:1000px;padding:0 1em;color:#222}}\
         h1{{margin-bottom:.1em}}h2{{margin:1.6em 0 .4em;border-bottom:1px solid #ccc;padding-bottom:.2em}}\
         table{{border-collapse:collapse;margin:.6em 0 1.2em}}th,td{{border:1px solid #ccc;padding:.3em .7em;\
         text-align:left;vertical-align:top}}th{{background:#f2f4f7;font-weight:600}}\
         figure{{margin:1em 0 1.6em}}figure svg{{width:100%;height:auto;border:1px solid #ddd}}\
         figcaption{{color:#555;margin-top:.3em}}.good,.bad{{font-size:1.15em;font-weight:600;padding:.5em .8em;\
         border-left:6px solid}}.good{{color:#14632a;border-color:#2c9a4b;background:#eef8f0}}\
         .bad{{color:#9a1212;border-color:#d03030;background:#fdf0f0}}.small{{color:#666;font-size:.9em}}\
         @media print{{body{{margin:0;max-width:none}}figure,table{{break-inside:avoid}}h2{{break-after:avoid}}}}\
         </style></head><body>\n<h1>{0}</h1>\n<p class=\"small\">{1}</p>\n",
        esc(&s.name),
        esc(&format!("{project}{} · Nurbix", crate::revisions::today()))
    );
    out += &verdict(s, o);
    asked(&mut out, a);
    acts(&mut out, a);
    outcome(&mut out, a);
    pictures(&mut out, a);
    let end = tr("An estimate for design, not a certified analysis: check important parts by other means (hand calculation, a test, an accredited tool).");
    let _ = writeln!(out, "<p class=\"small\">{}</p>\n</body></html>", esc(end));
    out
}

/// Whether the part bears what is asked of it, first of all.
fn verdict(s: &Study, o: &Outcome) -> String {
    let good = o.borne(s);
    let told = match (o.kind, good) {
        (Kind::Modes | Kind::Heat, _) => return String::new(),
        (Kind::Buckling, true) => "It does not buckle under these loads.",
        (Kind::Buckling, false) => "It buckles below these loads.",
        (_, true) => "It bears these loads.",
        (_, false) => "It does not bear these loads.",
    };
    let class = if good { "good" } else { "bad" };
    format!("<p class=\"{class}\">{}</p>\n", esc(tr(told)))
}

/// The study as it was set.
fn asked(out: &mut String, a: &Asked) {
    let s = a.study;
    let name = |id: u64| {
        a.bodies
            .iter()
            .find(|b| b.id == id)
            .map_or("?", |b| &b.name)
    };
    let mut rows = vec![
        (tr("Body").to_string(), name(s.body).to_string()),
        (tr("Looks for").to_string(), tr(s.kind.label()).to_string()),
        (tr("Taken as").to_string(), tr(s.model.label()).to_string()),
    ];
    if s.model == As::Solid && s.join != Join::Alone {
        rows.push((tr("With others").into(), tr(s.join.label()).into()));
        let all: Vec<&str> = a.outcome.skins.iter().map(|k| name(k.body)).collect();
        rows.push((tr("Bodies").into(), all.join(", ")));
        if s.join == Join::Touching {
            rows.push((tr("Friction").into(), short(s.friction)));
        }
    }
    let _ = write!(out, "<h2>{}</h2>\n{}", esc(tr("Study")), pairs(&rows));
    let m = &s.stuff;
    let mut rows = vec![
        (tr("Material").to_string(), tr(&m.name).to_string()),
        (tr("Stiffness E (MPa)").into(), short(m.young)),
        (tr("Poisson's ratio ν").into(), short(m.poisson)),
        (tr("Density (g/cm³)").into(), short(m.density * 1e9)),
        (tr("Yield strength (MPa)").into(), short(m.yields)),
        (tr("Tensile strength (MPa)").into(), short(m.breaks)),
    ];
    if s.warm.is_some() || s.kind == Kind::Heat {
        rows.push((tr("Growth (millionths a degree)").into(), short(m.grows)));
        rows.push((tr("Conductivity (W/(m·K))").into(), short(m.conducts)));
    }
    let _ = write!(out, "<h2>{}</h2>\n{}", esc(tr("Material")), pairs(&rows));
}

/// What holds and loads the part, with a picture of where.
fn acts(out: &mut String, a: &Asked) {
    let s = a.study;
    let _ = writeln!(out, "<h2>{}</h2>", esc(tr("Supports and loads")));
    let three = |v: &[f64; 3]| v.map(short).join("; ");
    let rows: Vec<Vec<String>> = (s.acts.iter().enumerate())
        .map(|(k, act)| {
            let along = match &act.what {
                What::Force(f) | What::Bearing(f) => three(f),
                _ => String::new(),
            };
            let on = act.on_said(a.bodies, s);
            vec![(k + 1).to_string(), said(&act.what), on, along]
        })
        .collect();
    if !rows.is_empty() {
        *out += &table(&["#", "What", "Where", "X; Y; Z (N)"], &rows);
    }
    let mut whole = Vec::new();
    if s.gravity != [0.0; 3] {
        whole.push((tr("Gravity (m/s²)").to_string(), three(&s.gravity)));
    }
    if let Some(t) = s.spin {
        whole.push((tr("Turning (1/min)").to_string(), short(t.speed)));
    }
    match s.warm {
        Some(Warm::Even(by)) => whole.push((tr("Warmer by (°C)").into(), short(by))),
        Some(Warm::Flow(free)) => whole.push((
            tr("Warmth as it flows, free of stress at (°C)").into(),
            short(free),
        )),
        None => {}
    }
    if !whole.is_empty() {
        *out += &pairs(&whole);
    }
    if s.acts.is_empty() || s.model == As::Beams && a.outcome.skins.is_empty() {
        return;
    }
    let d = draw(&Shot {
        outcome: a.outcome,
        measure: None,
        moved: None,
        from: v3(SIDES[0]),
        size: WIDE,
    });
    *out += &figure(&d, &marks(a, &d), tr("Where they act"));
}

/// The conditions on a picture: arrows for what pushes, squares for the rest, each with its
/// number.
fn marks(a: &Asked, d: &Drawn) -> String {
    let long = 0.12 * size(a.outcome);
    let part_of = |id: u64| a.cache.get(id).and_then(|c| c.part.clone());
    let mut out = String::new();
    for (k, act) in a.study.acts.iter().enumerate() {
        let Some((at, way_out)) = spot(a.bodies, a.study, act, &part_of) else {
            continue;
        };
        let way = match act.what {
            What::Force(f) | What::Bearing(f) => v3(f),
            What::Pressure(p) => way_out * -p,
            What::Torque(t) => way_out * t,
            _ => Vec3::ZERO,
        };
        let colour = match act.what {
            w if w.holds() => "#1f8a3c",
            w if w.is_heat() => "#c33",
            _ => "#d9730d",
        };
        let [x, y] = d.at(at);
        let mut label = [x + 16.0, y - 14.0];
        if way.length() > 0.0 {
            // (a pull stands on the face, a push comes to it)
            let to = way * (long / way.length());
            let (from, to) = match way.dot(way_out) > 0.0 {
                true => (at, at + to),
                false => (at - to, at),
            };
            let (p, q) = (d.at(from), d.at(to));
            let _ = write!(
                out,
                "<line x1=\"{:.1}\" y1=\"{:.1}\" x2=\"{:.1}\" y2=\"{:.1}\" stroke=\"{colour}\" stroke-width=\"5\" marker-end=\"url(#tip)\"/>",
                p[0], p[1], q[0], q[1]
            );
            let free = if way.dot(way_out) > 0.0 { q } else { p };
            label = [free[0] + 14.0, free[1] - 12.0];
        } else {
            let _ = write!(
                out,
                "<rect x=\"{:.1}\" y=\"{:.1}\" width=\"16\" height=\"16\" fill=\"{colour}\" stroke=\"#fff\" stroke-width=\"2\"/>",
                x - 8.0,
                y - 8.0
            );
        }
        out += &tag(label, &(k + 1).to_string());
    }
    out
}

/// A word on a picture, readable over anything.
fn tag([x, y]: [f64; 2], text: &str) -> String {
    format!(
        "<text x=\"{x:.1}\" y=\"{y:.1}\" font-size=\"26\" font-weight=\"600\" fill=\"#111\" stroke=\"#fff\" stroke-width=\"6\" paint-order=\"stroke\">{}</text>",
        esc(text)
    )
}

/// A picture in the page with what is drawn over it.
fn figure(d: &Drawn, over: &str, under: &str) -> String {
    format!(
        "<figure><svg viewBox=\"0 0 {0} {1}\"><defs><marker id=\"tip\" markerWidth=\"5\" markerHeight=\"5\" refX=\"3.4\" refY=\"2.5\" orient=\"auto\">\
         <path d=\"M0 0L5 2.5L0 5z\" fill=\"context-stroke\"/></marker></defs>\
         <image width=\"{0}\" height=\"{1}\" href=\"data:image/png;base64,{2}\"/>{over}</svg><figcaption>{3}</figcaption></figure>\n",
        WIDE[0],
        WIDE[1],
        crate::mcp::base64(&d.png),
        esc(under)
    )
}

/// What came of it, in figures.
fn outcome(out: &mut String, a: &Asked) {
    let (s, o) = (a.study, a.outcome);
    let _ = writeln!(out, "<h2>{}</h2>", esc(tr("Outcome")));
    for n in &o.notes {
        let _ = writeln!(
            out,
            "<p><b>{}</b> {}</p>",
            esc(tr("Note:")),
            esc(&tr_said(n))
        );
    }
    let figures: Vec<(String, String)> = (o.figures.iter())
        .map(|f| (tr(f.name).to_string(), tr_said(&f.value)))
        .collect();
    *out += &pairs(&figures);
    if !o.modes.is_empty() {
        let heads: &[&str] = match o.kind {
            Kind::Buckling => &["#", "times the loads"],
            _ if o.model == As::Solid => &["#", "Hz", "mass X", "Y", "Z"],
            _ => &["#", "Hz"],
        };
        let rows: Vec<Vec<String>> = (o.modes.iter().enumerate())
            .map(|(k, (f, m))| {
                let mut r = vec![(k + 1).to_string(), short(*f)];
                if heads.len() > 2 {
                    r.extend(m.iter().map(|m| tf!("{}%", format!("{:.0}", 100.0 * m))));
                }
                r
            })
            .collect();
        *out += &table(heads, &rows);
    }
    let on = |k: usize| {
        s.acts
            .get(k)
            .map_or(String::new(), |c| c.on_said(a.bodies, s))
    };
    if !o.bolts.is_empty() {
        let rows: Vec<Vec<String>> = (o.bolts.iter())
            .map(|b| {
                let used = tf!("{}%", format!("{:.0}", 100.0 * b.used));
                let round = |v: f64| short(v.round());
                vec![on(b.act), round(b.tight), round(b.loaded), used]
            })
            .collect();
        *out += &table(&["Bolts", "tight (N)", "loaded (N)", "of its yield"], &rows);
    }
    let held = o.held();
    if !held.is_empty() {
        let mut rows: Vec<Vec<String>> = (held.iter())
            .map(|(k, f)| {
                let mut r = vec![on(*k)];
                r.extend(f.map(short));
                r
            })
            .collect();
        let sum: [f64; 3] = std::array::from_fn(|k| held.iter().map(|h| h.1[k]).sum());
        let most = sum.iter().fold(0.0f64, |a, v| a.max(v.abs()));
        let mut last = vec![tr("Together").to_string()];
        last.extend(sum.map(|v| short(if v.abs() < 1e-6 * most { 0.0 } else { v })));
        if rows.len() > 1 {
            rows.push(last);
        }
        *out += &table(&["Forces of the supports (N)", "X", "Y", "Z"], &rows);
    }
    if !o.heat.is_empty() {
        let rows: Vec<Vec<String>> = (o.heat.iter())
            .map(|(k, q)| vec![on(*k), short(*q)])
            .collect();
        *out += &table(&["Heat flowing in (W)", ""], &rows);
    }
    if o.curve.len() > 2 {
        *out += &curve(o);
    }
}

/// The largest stress over the frequencies or the time.
fn curve(o: &Outcome) -> String {
    let swings = o.kind == Kind::Harmonic;
    let (first, last) = (o.curve[0][0], o.curve[o.curve.len() - 1][0]);
    let most = o.curve.iter().map(|c| c[2]).fold(1e-300, f64::max);
    let least = (o.curve.iter().map(|c| c[2]))
        .filter(|v| *v > 0.0)
        .fold(most, f64::min);
    let top = most.log10().ceil();
    let low = least.log10().floor().clamp(top - 6.0, top - 1.0);
    let at = |x: f64, v: f64| {
        let up = match swings {
            true => (v.max(1e-300).log10() - low) / (top - low),
            false => v / most,
        };
        let x = 80.0 + 900.0 * (x - first) / (last - first).max(1e-300);
        [x, 320.0 - 280.0 * up.clamp(0.0, 1.0)]
    };
    let ticks: Vec<f64> = match swings {
        true => (low as i32..=top as i32).map(|d| 10f64.powi(d)).collect(),
        false => vec![0.0, 0.5 * most, most],
    };
    let mut out = String::from("<figure><svg viewBox=\"0 0 1000 360\">");
    for v in ticks {
        let [_, y] = at(first, v);
        let _ = write!(
            out,
            "<line x1=\"80\" x2=\"980\" y1=\"{y:.1}\" y2=\"{y:.1}\" stroke=\"#ddd\"/><text x=\"72\" y=\"{:.1}\" font-size=\"13\" text-anchor=\"end\" fill=\"#555\">{}</text>",
            y + 4.5,
            short(v)
        );
    }
    let unit = if swings { "Hz" } else { "ms" };
    for k in 0..=4 {
        let x = first + (last - first) * f64::from(k) / 4.0;
        let _ = write!(
            out,
            "<text x=\"{:.1}\" y=\"342\" font-size=\"13\" text-anchor=\"{}\" fill=\"#555\">{} {unit}</text>",
            at(x, most)[0],
            if k == 4 { "end" } else { "middle" },
            short(x)
        );
    }
    let path: Vec<String> = (o.curve.iter())
        .map(|c| at(c[0], c[2]))
        .map(|[x, y]| format!("{x:.1},{y:.1}"))
        .collect();
    let _ = writeln!(
        out,
        "<polyline points=\"{}\" fill=\"none\" stroke=\"#2a6fd6\" stroke-width=\"2\"/></svg><figcaption>{}</figcaption></figure>",
        path.join(" "),
        esc(&format!("{} (MPa)", tr("Von Mises stress")))
    );
    out
}

/// The part painted by what was found.
fn pictures(out: &mut String, a: &Asked) {
    let o = a.outcome;
    if o.skins.iter().all(|s| s.tris.is_empty()) {
        return;
    }
    let by = larger(o);
    let bent = |by: f64| match by > 0.0 {
        true => tf!("drawn bent {} times", short(by)),
        false => String::new(),
    };
    if !o.modes.is_empty() {
        for (k, (f, _)) in o.modes.iter().enumerate().take(MODES) {
            let d = draw(&Shot {
                outcome: o,
                measure: None,
                moved: Some((k, by)),
                from: v3(SIDES[0]),
                size: WIDE,
            });
            let told = match o.kind {
                Kind::Buckling => tf!("mode {}: at {} times the loads", k + 1, short(*f)),
                _ => tf!("mode {}: {} Hz", k + 1, short(*f)),
            };
            *out += &figure(&d, "", &told);
        }
        return;
    }
    let wanted = [
        Measure::Stress,
        Measure::Moved,
        Measure::Safety,
        Measure::Yielded,
        Measure::Life,
        Measure::Warmth,
    ];
    for m in wanted {
        let (Some([lo, hi]), Some(scale)) = (o.range(m), Scale::of(o, m)) else {
            continue;
        };
        let worst = if matches!(m, Measure::Safety | Measure::Life) {
            lo
        } else {
            hi
        };
        let moved = (by > 0.0 && m != Measure::Warmth).then_some((o.worst, by));
        // where the worst place is
        let skin = &o.skins[worst.1];
        let at = skin.at[worst.2];
        let at = match moved.and_then(|(n, by)| Some(skin.moves.get(n)?[worst.2] * by)) {
            Some(d) => at + d,
            None => at,
        };
        let shot = |from: [f64; 3], size: [usize; 2]| {
            draw(&Shot {
                outcome: o,
                measure: Some(m),
                moved,
                from: v3(from),
                size,
            })
        };
        // from where that is seen, if from any side
        let small = WIDE.map(|v| v / 4);
        let side = SIDES.iter().find(|s| shot(**s, small).sees(at));
        let d = shot(*side.unwrap_or(&SIDES[0]), WIDE);
        let value = |v: f64| format!("{} {}", short(v), m.unit()).trim_end().to_string();
        let mut over = legend(&scale);
        let [x, y] = d.at(at);
        let _ = write!(
            over,
            "<circle cx=\"{x:.1}\" cy=\"{y:.1}\" r=\"8\" fill=\"#fff\" stroke=\"#000\" stroke-width=\"3\"/>{}",
            tag([x + 16.0, y - 12.0], &value(worst.0))
        );
        let mut told = tr(m.label()).to_string();
        if let Some((_, by)) = moved {
            told += ", ";
            told += &bent(by);
        }
        *out += &figure(&d, &over, &told);
    }
}

/// The colours and what they stand for, at the left of a picture.
fn legend(s: &Scale) -> String {
    let (top, tall) = (60.0, 420.0);
    let mut out = String::new();
    for k in 0..42 {
        let c = colour(1.0 - (f64::from(k) + 0.5) / 42.0).map(|v| (255.0 * v) as u8);
        let _ = write!(
            out,
            "<rect x=\"40\" y=\"{:.1}\" width=\"26\" height=\"10.6\" fill=\"rgb({},{},{})\"/>",
            top + tall * f64::from(k) / 42.0,
            c[0],
            c[1],
            c[2]
        );
    }
    for k in 0..=4 {
        let t = f64::from(k) / 4.0;
        out += &format!(
            "<text x=\"76\" y=\"{:.1}\" font-size=\"22\" fill=\"#222\" stroke=\"#fff\" stroke-width=\"5\" paint-order=\"stroke\">{}</text>",
            top + tall * t + 8.0,
            short(s.value(1.0 - t))
        );
    }
    let unit = s.measure.unit();
    out + &format!("<text x=\"40\" y=\"42\" font-size=\"22\" fill=\"#222\">{unit}</text>")
}
