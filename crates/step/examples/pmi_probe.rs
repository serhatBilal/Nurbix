//! `pmi_probe file.step [out.svg]` — the PMI of a STEP file: the callouts (graphical PMI) with
//! their name, part, colour and how many lines and filled triangles they draw, and the semantic
//! items (dimensions, tolerances, datums, notes) with how many faces and callouts each has
//! (`VERBOSE=1` lists them), and the saved views with the callouts each shows; with `out.svg`,
//! an isometric picture of the callouts over the parts' edges.
use nurbix_nurbs::Vec3;
use nurbix_step::reader::SemanticKind;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let model = nurbix_step::read_step(&std::fs::read_to_string(&a[1]).unwrap()).unwrap();
    let (mut lines, mut fills) = (0, 0);
    for an in &model.annotations {
        lines += an.lines.len();
        fills += an.fills.len();
        if std::env::var_os("VERBOSE").is_some() {
            println!(
                "  {:<32} part {} colour {:?}: {} lines, {} triangles",
                an.name,
                an.part,
                an.color,
                an.lines.len(),
                an.fills.len()
            );
        }
    }
    println!(
        "{} callouts: {lines} lines, {fills} filled triangles",
        model.annotations.len()
    );
    let verbose = std::env::var_os("VERBOSE").is_some();
    for kind in [
        SemanticKind::Datum,
        SemanticKind::DatumTarget,
        SemanticKind::Dimension,
        SemanticKind::Tolerance,
        SemanticKind::Note,
    ] {
        let items: Vec<_> = model.semantic.iter().filter(|s| s.kind == kind).collect();
        if items.is_empty() {
            continue;
        }
        let faced = items.iter().filter(|s| !s.faces.is_empty()).count();
        let marked = items
            .iter()
            .filter(|s| s.faces.is_empty() && !s.marks.is_empty())
            .count();
        let shown = items.iter().filter(|s| !s.callouts.is_empty()).count();
        println!(
            "{kind:?}: {} ({faced} with faces, {marked} with only edges/curves/points, {shown} with callouts)",
            items.len()
        );
        if std::env::var_os("TSV").is_some() {
            for s in &items {
                let callouts: Vec<&str> = s
                    .callouts
                    .iter()
                    .map(|&c| model.annotations[c].name.as_str())
                    .collect();
                println!(
                    "TSV\t{kind:?}\t{}\t{}\t{}",
                    s.text.replace('\n', " / "),
                    s.name,
                    callouts.join("|")
                );
            }
        }
        if verbose {
            for s in items {
                let callouts: Vec<&str> = s
                    .callouts
                    .iter()
                    .map(|&c| model.annotations[c].name.as_str())
                    .collect();
                println!(
                    "  {:<44} {:<28} part {} faces {:?} marks {} callouts {:?}",
                    s.text,
                    s.name,
                    s.part,
                    s.faces,
                    s.marks.len(),
                    callouts
                );
            }
        }
    }
    // saved views: camera and the callouts each shows
    let in_views: std::collections::HashSet<usize> = model
        .views
        .iter()
        .flat_map(|v| v.callouts.iter().copied())
        .collect();
    println!(
        "{} saved views ({} of the callouts shown in one)",
        model.views.len(),
        in_views.len()
    );
    if verbose {
        for v in &model.views {
            let dir = v.target - v.eye;
            println!(
                "  {:<16} part {} {} window {:.1} x {:.1}, sight {:.3?}, up {:.3?}, {} callouts",
                v.name,
                v.part,
                if v.parallel {
                    "parallel"
                } else {
                    "perspective"
                },
                v.window.0,
                v.window.1,
                [
                    dir.x / dir.length(),
                    dir.y / dir.length(),
                    dir.z / dir.length()
                ],
                [v.up.x, v.up.y, v.up.z],
                v.callouts.len()
            );
        }
    }
    let Some(out) = a.get(2) else { return };
    // isometric view: x to the right-down, y to the left-down, z up
    let proj = |p: Vec3| {
        let (c, s) = (30f64.to_radians().cos(), 30f64.to_radians().sin());
        ((p.x - p.y) * c, -(p.z + (p.x + p.y) * s))
    };
    type Seg = ((f64, f64), (f64, f64), &'static str);
    let mut segs: Vec<Seg> = Vec::new();
    for part in &model.parts {
        let diag = part.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
        for e in part.edges() {
            for w in e.polyline(1e-3 * diag).windows(2) {
                segs.push((proj(w[0]), proj(w[1]), "#888"));
            }
        }
    }
    for an in &model.annotations {
        for l in &an.lines {
            for w in l.windows(2) {
                segs.push((proj(w[0]), proj(w[1]), "#c00"));
            }
        }
    }
    let tris: Vec<[(f64, f64); 3]> = model
        .annotations
        .iter()
        .flat_map(|an| an.fills.iter().map(|t| t.map(proj)))
        .collect();
    let pts = segs.iter().flat_map(|s| [s.0, s.1]);
    let (mut lo, mut hi) = ((f64::MAX, f64::MAX), (f64::MIN, f64::MIN));
    for (x, y) in pts {
        lo = (lo.0.min(x), lo.1.min(y));
        hi = (hi.0.max(x), hi.1.max(y));
    }
    let (w, h) = (hi.0 - lo.0, hi.1 - lo.1);
    let k = 1600.0 / w.max(h);
    let at = |(x, y): (f64, f64)| ((x - lo.0) * k + 10.0, (y - lo.1) * k + 10.0);
    let mut svg = format!(
        "<svg xmlns='http://www.w3.org/2000/svg' width='{:.0}' height='{:.0}' style='background:white'>\n",
        w * k + 20.0,
        h * k + 20.0
    );
    for (p, q, c) in &segs {
        let (p, q) = (at(*p), at(*q));
        svg += &format!(
            "<line x1='{:.1}' y1='{:.1}' x2='{:.1}' y2='{:.1}' stroke='{c}' stroke-width='0.6'/>\n",
            p.0, p.1, q.0, q.1
        );
    }
    for t in &tris {
        let t = t.map(at);
        svg += &format!(
            "<polygon points='{:.1},{:.1} {:.1},{:.1} {:.1},{:.1}' fill='#c00'/>\n",
            t[0].0, t[0].1, t[1].0, t[1].1, t[2].0, t[2].1
        );
    }
    svg += "</svg>\n";
    std::fs::write(out, svg).unwrap();
}
