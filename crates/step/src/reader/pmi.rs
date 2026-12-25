//! Semantic PMI (AP242): dimensions, geometric tolerances, datums and notes as a drawing shows
//! them, with the faces they apply to and the callouts presenting them.

use super::{Annotation, Reader};
use crate::part21::{Entity, Param, Record};
use nurbix_nurbs::Vec3;
use std::collections::{HashMap, HashSet};

/// What an item of semantic PMI is.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum SemanticKind {
    Datum,
    DatumTarget,
    #[default]
    Dimension,
    Tolerance,
    Note,
}

/// One item of semantic PMI: a dimension, geometric tolerance, datum, datum target or note.
#[derive(Clone, Debug, Default)]
pub struct Semantic {
    /// The part it belongs to (index into the model's parts).
    pub part: usize,
    pub kind: SemanticKind,
    /// Its name in the file (`Position.1`, `Linear Size.2`, …); may be empty.
    pub name: String,
    /// How a drawing shows it: `Ø35 -0.2/0`, `Position Ø0.75 (M) | A | B | C`, `Datum A`.
    pub text: String,
    /// A dimension's nominal value or a tolerance's zone, in the file's length unit (degrees
    /// for angles).
    pub value: Option<f64>,
    /// A dimension's deviations from its nominal value: (lower, upper).
    pub deviations: Option<(f64, f64)>,
    /// The faces it applies to (indices into the part's faces).
    pub faces: Vec<usize>,
    /// What else it applies to: edges, axes, datum target points, lines and areas, as
    /// polylines in the part's coordinates (one point: a point).
    pub marks: Vec<Vec<Vec3>>,
    /// The callouts presenting it (indices into the model's annotations).
    pub callouts: Vec<usize>,
    /// For an item given on an assembly: the faces it applies to by the occurrence of the
    /// component they are on (empty for an item of a part, whose faces are every occurrence's).
    pub occurrences: Vec<Occurrence>,
}

/// Faces of one component of an assembly an item applies to, with the way to the component.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Occurrence {
    /// The assembly occurrences from the assembly the item is given on down to the component
    /// (ids of `NEXT_ASSEMBLY_USAGE_OCCURRENCE`s).
    pub path: Vec<u64>,
    /// The instances of the model that way leads to (indices into its instances).
    pub instances: Vec<usize>,
    pub part: usize,
    /// Indices into the part's faces.
    pub faces: Vec<usize>,
}

/// An item, and the entities (other than faces) it applies to, drawn once all are read.
type Pending = (Semantic, Vec<u64>);

/// Links between PMI entities, gathered in one pass over the file.
#[derive(Default)]
struct Links {
    /// Shape aspect → the items it identifies (`GEOMETRIC_ITEM_SPECIFIC_USAGE`).
    usage: HashMap<u64, Vec<u64>>,
    /// Shape aspect → the aspects it is made of or derived from.
    members: HashMap<u64, Vec<u64>>,
    /// Datum → its features and targets.
    features: HashMap<u64, Vec<u64>>,
    /// Datum target → the features it sits on.
    target_on: HashMap<u64, Vec<u64>>,
    /// Semantic item → the presentation showing it (`DRAUGHTING_MODEL_ITEM_ASSOCIATION`).
    shown: HashMap<u64, Vec<u64>>,
    /// Dimension → the representation of its value.
    values: HashMap<u64, u64>,
    /// Dimension → its tolerance (`TOLERANCE_VALUE` or `LIMITS_AND_FITS`).
    range: HashMap<u64, u64>,
    /// Geometric tolerance → the form of its zone.
    zone: HashMap<u64, String>,
    /// Geometric tolerance → the length its zone is projected by (a measure).
    projected: HashMap<u64, u64>,
    /// Measure → qualifiers given to it separately (`MEASURE_QUALIFICATION`).
    qualifiers: HashMap<u64, Vec<u64>>,
    /// Semantic text: its property definition, what it is about, the text.
    notes: Vec<(u64, u64, String)>,
    /// Datum target → the representation of its shape (placement and size).
    target_shape: HashMap<u64, u64>,
    /// What may be an item: datums, dimensions, tolerances (by id, as files give them in order).
    items: Vec<u64>,
    /// A shape aspect of an assembly standing for one of a component
    /// (`COMPONENT_PATH_SHAPE_ASPECT`): the way to the component and the component's aspect.
    paths: HashMap<u64, (Vec<u64>, u64)>,
}

/// Whether an entity of this type may be a datum, dimension or geometric tolerance.
fn may_be_item(name: &str) -> bool {
    name == "DATUM"
        || name.ends_with("_TOLERANCE")
        || name.ends_with("_SIZE")
        || name.ends_with("_LOCATION")
        || name.starts_with("DIMENSIONAL_")
}

/// A measure as a drawing writes it.
struct Measure {
    value: f64,
    angle: bool,
    /// Its length unit in the file's (a drawing in inches may annotate a model in millimetres,
    /// and a model written again in millimetres keeps its drawing's inches).
    to_file: f64,
    /// Digits before and after the decimal point a value format qualifier asks for.
    format: Option<(usize, usize)>,
    /// The item's name: `nominal value`, `upper limit`, `lower limit`.
    name: String,
    /// Type qualifiers: `maximum`, `minimum`.
    kinds: Vec<String>,
}

impl Measure {
    fn text(&self) -> String {
        let s = number(self.value, self.format);
        if self.angle {
            format!("{s}°")
        } else {
            s
        }
    }
}

/// A value as written: with the decimals a value format asks for (`NR2 1.3`: three; none before
/// the point gives `.281`), else as few as show it.
fn number(v: f64, format: Option<(usize, usize)>) -> String {
    match format {
        Some((before, after)) => {
            let s = format!("{v:.after$}");
            if before == 0 && v.abs() < 1.0 && after > 0 {
                s.replacen("0.", ".", 1)
            } else {
                s
            }
        }
        None => {
            let s = format!("{v:.6}");
            let s = s.trim_end_matches('0').trim_end_matches('.');
            if s == "-0" {
                "0".into()
            } else {
                s.into()
            }
        }
    }
}

/// A deviation with its sign; a zero one is signed only when written with decimals (`+.000`
/// over `-.000`, but `0`).
fn signed(m: &Measure, upper: bool) -> String {
    let s = m.text();
    let decimals = m.format.is_some_and(|f| f.1 > 0);
    if m.value > 0.0 || (m.value == 0.0 && upper && decimals) {
        format!("+{s}")
    } else if m.value == 0.0 && decimals {
        format!("-{}", s.trim_start_matches('-'))
    } else {
        s
    }
}

/// The digits a `VALUE_FORMAT_TYPE_QUALIFIER` asks for: `NR2 1.3` → (1, 3).
fn value_format(q: &str) -> Option<(usize, usize)> {
    let spec = q.split_whitespace().nth(1)?;
    let (a, b) = spec.split_once('.')?;
    Some((a.parse().ok()?, b.parse().ok()?))
}

/// The symbol a modifier of a tolerance or datum reference adds.
fn modifier(m: &str) -> String {
    match m {
        "MAXIMUM_MATERIAL_REQUIREMENT" | "MAXIMUM_MATERIAL_CONDITION" => "(M)".into(),
        "LEAST_MATERIAL_REQUIREMENT" | "LEAST_MATERIAL_CONDITION" => "(L)".into(),
        "REGARDLESS_OF_FEATURE_SIZE" => "(S)".into(),
        "FREE_STATE" => "(F)".into(),
        "TANGENT_PLANE" => "(T)".into(),
        "STATISTICAL_TOLERANCE" => "(ST)".into(),
        "RECIPROCITY_REQUIREMENT" => "(R)".into(),
        "COMMON_ZONE" => "CZ".into(),
        "ANY_CROSS_SECTION" => "ACS".into(),
        "LINE_ELEMENT" => "LE".into(),
        "MAJOR_DIAMETER" => "MD".into(),
        "MINOR_DIAMETER" => "LD".into(),
        "PITCH_DIAMETER" => "PD".into(),
        "NOT_CONVEX" => "NC".into(),
        "SEPARATE_REQUIREMENT" => "SEP REQT".into(),
        "TRANSLATION" => "(>)".into(),
        "BASIC" => "[BASIC]".into(),
        other => other.to_lowercase().replace('_', " "),
    }
}

/// Geometric tolerance types and how a drawing names them.
const TOLERANCES: [(&str, &str); 15] = [
    ("ANGULARITY_TOLERANCE", "Angularity"),
    ("CIRCULAR_RUNOUT_TOLERANCE", "Circular runout"),
    ("COAXIALITY_TOLERANCE", "Coaxiality"),
    ("CONCENTRICITY_TOLERANCE", "Concentricity"),
    ("CYLINDRICITY_TOLERANCE", "Cylindricity"),
    ("FLATNESS_TOLERANCE", "Flatness"),
    ("LINE_PROFILE_TOLERANCE", "Profile of a line"),
    ("PARALLELISM_TOLERANCE", "Parallelism"),
    ("PERPENDICULARITY_TOLERANCE", "Perpendicularity"),
    ("POSITION_TOLERANCE", "Position"),
    ("ROUNDNESS_TOLERANCE", "Circularity"),
    ("STRAIGHTNESS_TOLERANCE", "Straightness"),
    ("SURFACE_PROFILE_TOLERANCE", "Profile of a surface"),
    ("SYMMETRY_TOLERANCE", "Symmetry"),
    ("TOTAL_RUNOUT_TOLERANCE", "Total runout"),
];

/// Size dimensions (the supertype first: a complex instance keeps the attributes there).
const SIZES: [&str; 4] = [
    "DIMENSIONAL_SIZE",
    "ANGULAR_SIZE",
    "DIMENSIONAL_SIZE_WITH_PATH",
    "DIMENSIONAL_SIZE_WITH_DATUM_FEATURE",
];

/// Location dimensions, likewise.
const LOCATIONS: [&str; 5] = [
    "DIMENSIONAL_LOCATION",
    "ANGULAR_LOCATION",
    "DIMENSIONAL_LOCATION_WITH_PATH",
    "DIRECTED_DIMENSIONAL_LOCATION",
    "DIRECTED_ANGULAR_LOCATION",
];

fn refp(r: &Record, i: usize) -> Option<u64> {
    r.params.get(i).and_then(Param::reference)
}

fn refs(p: Option<&Param>) -> Vec<u64> {
    p.and_then(Param::list)
        .map(|l| l.iter().filter_map(Param::reference).collect())
        .unwrap_or_default()
}

impl Reader<'_> {
    /// The semantic PMI of the model read: datums, datum targets, dimensions, geometric
    /// tolerances and notes, in that order (each in file order). Call after `read_model` and
    /// `read_annotations`.
    pub fn read_semantic(&mut self) -> Vec<Semantic> {
        let links = self.links();
        let file = self.file();
        let mut out: Vec<Pending> = Vec::new();
        for &id in &links.items {
            let e = &file.entities[&id];
            let item = match e.primary_name() {
                "DATUM" => self.datum(id, &links, &mut out),
                _ => self
                    .dimension(id, e, &links)
                    .or_else(|| self.tolerance(id, e, &links)),
            };
            out.extend(item);
        }
        for (pd, about, text) in &links.notes {
            let mut s = Semantic {
                kind: SemanticKind::Note,
                text: text.clone(),
                ..Default::default()
            };
            let of_shape = self.of_shape(*about).or(Some(*about));
            let others = self.place(&mut s, &[*about], of_shape, &[*pd], &links);
            out.push((s, others));
        }
        if out.is_empty() {
            return Vec::new();
        }
        // marks are drawn to a thousandth of the model's size
        let (lo, hi) = self.points.values().fold(
            (
                Vec3::new(f64::MAX, f64::MAX, f64::MAX),
                Vec3::new(f64::MIN, f64::MIN, f64::MIN),
            ),
            |(lo, hi), p| {
                (
                    Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z)),
                    Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z)),
                )
            },
        );
        let defl = if lo.x <= hi.x {
            (hi - lo).length() * 1e-3
        } else {
            1e-3
        };
        let mut items: Vec<Semantic> = out
            .into_iter()
            .map(|(mut s, others)| {
                for o in others {
                    self.marks_of(o, defl, &links, &mut s.marks, 0);
                }
                s
            })
            .collect();
        items.sort_by_key(|s| s.kind);
        items
    }

    /// Draw an entity a semantic item applies to: an edge, a curve, a point, a set of these, or
    /// a datum target's shape.
    fn marks_of(&mut self, id: u64, defl: f64, k: &Links, out: &mut Vec<Vec<Vec3>>, depth: u32) {
        if depth > 8 {
            return;
        }
        let Ok(e) = self.ent(id) else { return };
        match e.primary_name() {
            "EDGE_CURVE" | "ORIENTED_EDGE" => {
                if let Ok(edge) = self.edge(id) {
                    out.push(edge.polyline(defl));
                }
            }
            "VERTEX_POINT" => {
                if let Ok(p) = self.vertex(id) {
                    out.push(vec![p]);
                }
            }
            "CARTESIAN_POINT" => {
                if let Ok(p) = self.point(id) {
                    out.push(vec![p]);
                }
            }
            "GEOMETRIC_CURVE_SET" | "GEOMETRIC_SET" => {
                let r = e.record(e.primary_name()).map(|r| refs(r.params.get(1)));
                for i in r.unwrap_or_default() {
                    self.marks_of(i, defl, k, out, depth + 1);
                }
            }
            "PLACED_DATUM_TARGET_FEATURE" | "DATUM_TARGET" => {
                let shape = e
                    .record(e.primary_name())
                    .and_then(|r| r.params.get(1)?.str())
                    .unwrap_or("")
                    .to_string();
                if let Some(&rep) = k.target_shape.get(&id) {
                    out.extend(self.target_marks(rep, &shape, k));
                }
            }
            _ => {
                // a curve: drawn as graphical PMI draws its curves
                let mut a = Annotation::default();
                self.annotation_geometry(id, None, &mut a, 0);
                out.extend(a.lines);
            }
        }
    }

    /// A datum target's point, line, rectangle or circle, from its placement (`orientation`,
    /// at its centre) and `target length`, `target width` or `target diameter`.
    fn target_marks(&mut self, rep: u64, shape: &str, k: &Links) -> Vec<Vec<Vec3>> {
        let Some(items) = self
            .ent(rep)
            .ok()
            .and_then(|e| e.record(e.primary_name()))
            .map(|r| refs(r.params.get(1)))
        else {
            return Vec::new();
        };
        let (mut frame, mut length, mut width, mut diameter) = (None, None, None, None);
        for i in items {
            if self
                .ent(i)
                .is_ok_and(|e| e.primary_name() == "AXIS2_PLACEMENT_3D")
            {
                frame = self.placement(i).ok();
            } else if let Some(m) = self.measure(i, k) {
                match m.name.as_str() {
                    "target length" => length = Some(m.value),
                    "target width" => width = Some(m.value),
                    "target diameter" => diameter = Some(m.value),
                    _ => {}
                }
            }
        }
        let Some(f) = frame else {
            return Vec::new();
        };
        let at = |x: f64, y: f64| f.at(x, y, 0.0);
        match (shape, length, width, diameter) {
            ("line", Some(l), _, _) => vec![vec![at(-l / 2.0, 0.0), at(l / 2.0, 0.0)]],
            ("rectangle", Some(l), Some(w), _) => {
                let (a, b) = (l / 2.0, w / 2.0);
                vec![vec![at(-a, -b), at(a, -b), at(a, b), at(-a, b), at(-a, -b)]]
            }
            (_, _, _, Some(d)) => {
                let r = d / 2.0;
                vec![(0..=48)
                    .map(|i| {
                        let t = i as f64 / 48.0 * std::f64::consts::TAU;
                        at(r * t.cos(), r * t.sin())
                    })
                    .collect()]
            }
            _ => vec![vec![f.o]],
        }
    }

    fn links(&self) -> Links {
        let file = self.file();
        let mut k = Links::default();
        let mut zones: HashMap<u64, Vec<u64>> = HashMap::new();
        let mut projections = Vec::new();
        let mut texts: HashMap<u64, u64> = HashMap::new();
        let mut text_reps = Vec::new();
        let mut defined: HashMap<u64, u64> = HashMap::new();
        let mut shapes = Vec::new();
        // one pass in no order (no lookups); what is gathered is put in id order after
        for (&id, e) in &file.entities {
            let name = e.primary_name();
            let item = match e {
                Entity::Simple(r) => may_be_item(&r.name),
                Entity::Complex(rs) => rs.iter().any(|r| may_be_item(&r.name)),
            };
            if item {
                k.items.push(id);
            }
            if let Some(r) = e.record("COMPONENT_PATH_SHAPE_ASPECT") {
                // alone it carries the shape aspect's four attributes first
                let at = r.params.len().saturating_sub(2);
                if let (Some(location), Some(aspect)) = (refp(r, at), refp(r, at + 1)) {
                    k.paths.insert(id, (self.occurrence_path(location), aspect));
                }
            }
            let Some(r) = e.record(name) else { continue };
            match name {
                "GEOMETRIC_ITEM_SPECIFIC_USAGE" | "ITEM_IDENTIFIED_REPRESENTATION_USAGE" => {
                    // the item: one, or a set (SET_REPRESENTATION_ITEM((…)) or a plain list)
                    let items = match r.params.get(4) {
                        Some(Param::Ref(i)) => vec![*i],
                        Some(Param::Typed(_, p)) => refs(p.first()),
                        other => refs(other),
                    };
                    if let Some(a) = refp(r, 2) {
                        k.usage.entry(a).or_default().extend(items);
                    }
                }
                "SHAPE_ASPECT_RELATIONSHIP" | "SHAPE_ASPECT_DERIVING_RELATIONSHIP" => {
                    let (Some(a), Some(b)) = (refp(r, 2), refp(r, 3)) else {
                        continue;
                    };
                    // a datum's features and targets name it as the related side
                    if self.ent(b).is_ok_and(|e| e.primary_name() == "DATUM") {
                        k.features.entry(b).or_default().push(a);
                    } else {
                        k.members.entry(a).or_default().push(b);
                    }
                }
                "FEATURE_FOR_DATUM_TARGET_RELATIONSHIP" => {
                    if let (Some(f), Some(t)) = (refp(r, 2), refp(r, 3)) {
                        k.target_on.entry(t).or_default().push(f);
                    }
                }
                "DRAUGHTING_MODEL_ITEM_ASSOCIATION"
                | "DRAUGHTING_MODEL_ITEM_ASSOCIATION_WITH_PLACEHOLDER" => {
                    if let (Some(d), Some(item)) = (refp(r, 2), refp(r, 4)) {
                        k.shown.entry(d).or_default().push(item);
                    }
                }
                "DIMENSIONAL_CHARACTERISTIC_REPRESENTATION" => {
                    if let (Some(d), Some(rep)) = (refp(r, 0), refp(r, 1)) {
                        k.values.insert(d, rep);
                    }
                }
                "PLUS_MINUS_TOLERANCE" => {
                    if let (Some(range), Some(d)) = (refp(r, 0), refp(r, 1)) {
                        k.range.insert(d, range);
                    }
                }
                "TOLERANCE_ZONE" => {
                    let tols = refs(r.params.get(4));
                    let form = refp(r, 5)
                        .and_then(|f| self.rec(f, "TOLERANCE_ZONE_FORM").ok())
                        .and_then(|f| f.params.first()?.str())
                        .unwrap_or("");
                    for &t in &tols {
                        k.zone.insert(t, form.to_string());
                    }
                    zones.insert(id, tols);
                }
                "PROJECTED_ZONE_DEFINITION" => {
                    if let (Some(z), Some(len)) = (refp(r, 0), refp(r, 3)) {
                        projections.push((z, len));
                    }
                }
                "MEASURE_QUALIFICATION" => {
                    if let Some(m) = refp(r, 2) {
                        k.qualifiers
                            .entry(m)
                            .or_default()
                            .extend(refs(r.params.get(3)));
                    }
                }
                "PROPERTY_DEFINITION" => {
                    if let Some(about) = refp(r, 2) {
                        if r.params.first().and_then(Param::str) == Some("semantic text") {
                            texts.insert(id, about);
                        }
                        defined.insert(id, about);
                    }
                }
                "SHAPE_DEFINITION_REPRESENTATION" => {
                    if let (Some(pd), Some(rep)) = (refp(r, 0), refp(r, 1)) {
                        shapes.push((pd, rep));
                    }
                }
                "PROPERTY_DEFINITION_REPRESENTATION" => {
                    if let (Some(pd), Some(rep)) = (refp(r, 0), refp(r, 1)) {
                        text_reps.push((pd, rep));
                    }
                }
                _ => {}
            }
        }
        k.items.sort_unstable();
        for map in [
            &mut k.usage,
            &mut k.members,
            &mut k.features,
            &mut k.target_on,
            &mut k.shown,
            &mut k.qualifiers,
        ] {
            for v in map.values_mut() {
                v.sort_unstable();
            }
        }
        text_reps.sort_unstable();
        for (pd, rep) in shapes {
            let Some(&t) = defined.get(&pd) else { continue };
            let target = self.ent(t).is_ok_and(|e| {
                matches!(
                    e.primary_name(),
                    "PLACED_DATUM_TARGET_FEATURE" | "DATUM_TARGET"
                )
            });
            if target {
                k.target_shape.insert(t, rep);
            }
        }
        for (z, len) in projections {
            for &t in zones.get(&z).into_iter().flatten() {
                k.projected.insert(t, len);
            }
        }
        for (pd, rep) in text_reps {
            let Some(&about) = texts.get(&pd) else {
                continue;
            };
            let Ok(re) = self.ent(rep) else { continue };
            let Some(rr) = re.record(re.primary_name()) else {
                continue;
            };
            let lines: Vec<&str> = refs(rr.params.get(1))
                .into_iter()
                .filter_map(|i| self.rec(i, "DESCRIPTIVE_REPRESENTATION_ITEM").ok())
                .filter_map(|d| d.params.get(1)?.str())
                .map(str::trim)
                .filter(|t| !t.is_empty())
                .collect();
            if !lines.is_empty() {
                // some systems mark new lines with `/n`
                let text = lines.join("\n").replace("/n", "\n");
                let text: Vec<&str> = text.lines().map(str::trim).collect();
                k.notes
                    .push((pd, about, text.join("\n").trim().to_string()));
            }
        }
        k
    }

    /// A measure item or measure with unit: `LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(..), #u)`,
    /// `MEASURE_REPRESENTATION_ITEM('name', .., #u)` or a complex instance of these with
    /// qualifiers.
    fn measure(&self, id: u64, k: &Links) -> Option<Measure> {
        let e = self.ent(id).ok()?;
        let (value, unit) = match e.record("MEASURE_WITH_UNIT") {
            Some(r) => (r.params.first()?, r.params.get(1)),
            None => {
                let r = e.record(e.primary_name())?;
                if e.primary_name() == "MEASURE_REPRESENTATION_ITEM" {
                    (r.params.get(1)?, r.params.get(2))
                } else {
                    (r.params.first()?, r.params.get(1))
                }
            }
        };
        let angle = matches!(value, Param::Typed(t, _) if t.contains("PLANE_ANGLE"))
            || e.has("PLANE_ANGLE_MEASURE_WITH_UNIT");
        let mut v = value.f64()?;
        let mut to_file = 1.0;
        if angle {
            let rad = unit
                .and_then(Param::reference)
                .and_then(|u| self.unit_factor(u, 0))
                .unwrap_or(self.angle_scale);
            v = (v * rad).to_degrees();
        } else if let Some(mm) = unit
            .and_then(Param::reference)
            .and_then(|u| self.unit_factor(u, 0))
        {
            if self.length_scale > 0.0 {
                to_file = mm / self.length_scale;
            }
        }
        let name = e
            .record("REPRESENTATION_ITEM")
            .or_else(|| e.record("MEASURE_REPRESENTATION_ITEM"))
            .and_then(|r| r.params.first()?.str())
            .unwrap_or("")
            .to_string();
        let mut m = Measure {
            value: v,
            angle,
            to_file,
            format: None,
            name,
            kinds: Vec::new(),
        };
        let given = e
            .record("QUALIFIED_REPRESENTATION_ITEM")
            .map(|q| refs(q.params.first()))
            .unwrap_or_default();
        for q in given
            .iter()
            .chain(k.qualifiers.get(&id).into_iter().flatten())
        {
            let Ok(qe) = self.ent(*q) else { continue };
            let Some(qr) = qe.record(qe.primary_name()) else {
                continue;
            };
            let text = qr.params.first().and_then(Param::str).unwrap_or("");
            match qe.primary_name() {
                "VALUE_FORMAT_TYPE_QUALIFIER" => m.format = value_format(text).or(m.format),
                "PRECISION_QUALIFIER" => {
                    if let Some(p) = qr.params.first().and_then(Param::int) {
                        m.format = Some((1, p.max(0) as usize));
                    }
                }
                "TYPE_QUALIFIER" => m.kinds.push(text.to_string()),
                _ => {}
            }
        }
        Some(m)
    }

    /// The product definition shape a shape aspect (or datum system …) belongs to.
    fn of_shape(&self, id: u64) -> Option<u64> {
        let e = self.ent(id).ok()?;
        let r = [
            "SHAPE_ASPECT",
            "DATUM",
            "DATUM_FEATURE",
            "COMPOSITE_SHAPE_ASPECT",
            "COMPOSITE_GROUP_SHAPE_ASPECT",
            "ALL_AROUND_SHAPE_ASPECT",
        ]
        .iter()
        .find_map(|n| e.record(n))
        .or_else(|| e.record(e.primary_name()))?;
        let pds = refp(r, 2)?;
        self.rec(pds, "PRODUCT_DEFINITION_SHAPE").ok()?;
        Some(pds)
    }

    /// The occurrences a `COMPONENT_PATH_SHAPE_ASPECT`'s location names: one
    /// `NEXT_ASSEMBLY_USAGE_OCCURRENCE`, or those of a `MULTI_LEVEL_REFERENCE_DESIGNATOR`
    /// from the top down.
    fn occurrence_path(&self, location: u64) -> Vec<u64> {
        let Ok(e) = self.ent(location) else {
            return Vec::new();
        };
        match e.record("MULTI_LEVEL_REFERENCE_DESIGNATOR") {
            Some(r) => refs(r.params.last()),
            None => vec![location],
        }
    }

    /// What shape aspects identify: the items of their usages and of the aspects they are made
    /// of or derived from, as faces read (STEP face ids, each with the way to its component
    /// when the aspect stood for a component's on an assembly) and the rest (edges, curves,
    /// points).
    fn aspect_items(&self, aspects: &[u64], k: &Links) -> (Vec<(u64, Option<u64>)>, Vec<u64>) {
        let mut seen = HashSet::new();
        // (aspect, the component-path aspect it was reached through)
        let mut stack: Vec<(u64, Option<u64>)> = aspects.iter().rev().map(|a| (*a, None)).collect();
        let (mut faces, mut others): (Vec<(u64, Option<u64>)>, Vec<u64>) = (Vec::new(), Vec::new());
        while let Some((a, via)) = stack.pop() {
            if !seen.insert((a, via)) {
                continue;
            }
            for &item in k.usage.get(&a).into_iter().flatten() {
                if self.face_owner.contains_key(&item) {
                    if !faces.contains(&(item, via)) {
                        faces.push((item, via));
                    }
                } else if !others.contains(&item) {
                    others.push(item);
                }
            }
            if let Some(m) = k.members.get(&a) {
                stack.extend(m.iter().rev().map(|x| (*x, via)));
            }
            if let Some((_, component)) = k.paths.get(&a) {
                stack.push((*component, Some(a)));
            }
        }
        (faces, others)
    }

    /// Give an item its part, faces and callouts: the faces of `aspects`, the part of those
    /// faces (else of `of_shape`'s product), and the callouts showing any of `shown_by`. Gives
    /// the other items the aspects identify (to be drawn as marks).
    fn place(
        &self,
        s: &mut Semantic,
        aspects: &[u64],
        of_shape: Option<u64>,
        shown_by: &[u64],
        k: &Links,
    ) -> Vec<u64> {
        let mut callouts: Vec<usize> = shown_by
            .iter()
            .flat_map(|d| k.shown.get(d).into_iter().flatten())
            .filter_map(|item| self.annotation_of.get(item).copied())
            .collect();
        callouts.sort_unstable();
        callouts.dedup();
        let (face_ids, others) = self.aspect_items(aspects, k);
        let faces: Vec<(usize, usize)> = face_ids
            .iter()
            .flat_map(|(f, _)| self.face_owner.get(f).into_iter().flatten().copied())
            .collect();
        // given on an assembly: the faces by the way to their component
        for (f, via) in &face_ids {
            let Some((path, _)) = via.and_then(|v| k.paths.get(&v)) else {
                continue;
            };
            for &(part, face) in self.face_owner.get(f).into_iter().flatten() {
                let at = match s
                    .occurrences
                    .iter()
                    .position(|o| o.path == *path && o.part == part)
                {
                    Some(i) => i,
                    None => {
                        s.occurrences.push(Occurrence {
                            path: path.clone(),
                            part,
                            ..Occurrence::default()
                        });
                        s.occurrences.len() - 1
                    }
                };
                if !s.occurrences[at].faces.contains(&face) {
                    s.occurrences[at].faces.push(face);
                }
            }
        }
        let product_part = || {
            let pds = self.rec(of_shape?, "PRODUCT_DEFINITION_SHAPE").ok()?;
            let pd = refp(pds, 2)?;
            self.pd_parts.get(&pd)?.first().copied()
        };
        s.part = faces
            .first()
            .map(|f| f.0)
            .or_else(product_part)
            .unwrap_or_default();
        s.faces = faces
            .iter()
            .filter(|f| f.0 == s.part)
            .map(|f| f.1)
            .collect();
        s.faces.sort_unstable();
        s.faces.dedup();
        s.callouts = callouts;
        others
    }

    /// `nX ` for aspects grouping `n` features: a pattern's features, or else, for a diameter
    /// of `radius`, the axes in the group with that radius (a group of several elements may
    /// hold a hole's bottom or thread too).
    fn count_prefix(&self, aspects: &[u64], radius: Option<f64>, k: &Links) -> String {
        let n = aspects
            .iter()
            .filter_map(|&a| {
                let e = self.ent(a).ok()?;
                e.record("COMPOSITE_GROUP_SHAPE_ASPECT")?;
                let r = e
                    .record("SHAPE_ASPECT")
                    .or_else(|| e.record(e.primary_name()))?;
                let pattern = r
                    .params
                    .get(1)
                    .and_then(Param::str)
                    .is_some_and(|d| d.contains("pattern"));
                if pattern {
                    Some(self.feature_count(a, k))
                } else {
                    let r = radius?;
                    let q = (r * 1e4).round() as i64;
                    let (faces, others) = self.aspect_items(&[a], k);
                    let mut axes: Vec<[i64; 6]> = Vec::new();
                    for key in faces
                        .iter()
                        .map(|(f, _)| f)
                        .chain(&others)
                        .filter_map(|&i| self.axis_key(i))
                    {
                        let axis = [key[0], key[1], key[2], key[3], key[4], key[5]];
                        if (key[6] - q).abs() <= 1 && !axes.contains(&axis) {
                            axes.push(axis);
                        }
                    }
                    Some(axes.len())
                }
            })
            .max()
            .unwrap_or(0);
        if n > 1 {
            format!("{n}X ")
        } else {
            String::new()
        }
    }

    /// How many features a group holds: its members one each, except that edges on one axis
    /// with one radius are one feature (the rims of a hole).
    fn feature_count(&self, group: u64, k: &Links) -> usize {
        let mut n = 0;
        let mut rims: Vec<[i64; 7]> = Vec::new();
        for &m in k.members.get(&group).into_iter().flatten() {
            let items = k.usage.get(&m).map(Vec::as_slice).unwrap_or_default();
            let edges = !items.is_empty()
                && items
                    .iter()
                    .all(|&i| self.ent(i).is_ok_and(|e| e.primary_name() == "EDGE_CURVE"));
            let keys: Vec<[i64; 7]> = items.iter().filter_map(|&i| self.axis_key(i)).collect();
            if edges && keys.len() == items.len() {
                for key in keys {
                    if !rims.contains(&key) {
                        rims.push(key);
                    }
                }
            } else {
                n += 1;
            }
        }
        n + rims.len()
    }

    /// The axis and radius of the circle, or surface of revolution, a face, edge or curve lies
    /// on, rounded to tell features apart.
    fn axis_key(&self, item: u64) -> Option<[i64; 7]> {
        let e = self.ent(item).ok()?;
        let at = |name: &str, i: usize| e.record(name).and_then(|r| refp(r, i));
        let geom = match e.primary_name() {
            "ADVANCED_FACE" | "FACE_SURFACE" => at(e.primary_name(), 2)?,
            "EDGE_CURVE" => at("EDGE_CURVE", 3)?,
            "TRIMMED_CURVE" => at("TRIMMED_CURVE", 1)?,
            _ => item,
        };
        let g = self.ent(geom).ok()?;
        let r = g.record(g.primary_name())?;
        let radius = match g.primary_name() {
            "CIRCLE"
            | "CYLINDRICAL_SURFACE"
            | "CONICAL_SURFACE"
            | "SPHERICAL_SURFACE"
            | "TOROIDAL_SURFACE"
            | "DEGENERATE_TOROIDAL_SURFACE" => r.params.get(2)?.f64()?,
            _ => return None,
        };
        let pl = self.rec(refp(r, 1)?, "AXIS2_PLACEMENT_3D").ok()?;
        let o = super::vec3(
            self.rec(refp(pl, 1)?, "CARTESIAN_POINT")
                .ok()?
                .params
                .get(1)?,
        )
        .ok()?;
        let z = match refp(pl, 2) {
            Some(d) => super::vec3(self.rec(d, "DIRECTION").ok()?.params.get(1)?).ok()?,
            None => Vec3::new(0.0, 0.0, 1.0),
        };
        let z = z / z.length().max(1e-300);
        // one direction for both senses of an axis
        let flip = [z.x, z.y, z.z]
            .into_iter()
            .find(|c| c.abs() > 1e-9)
            .is_some_and(|c| c < 0.0);
        let z = if flip { -z } else { z };
        let foot = o - z * o.dot(z);
        let q = |v: f64| (v * 1e4).round() as i64;
        Some([
            q(z.x),
            q(z.y),
            q(z.z),
            q(foot.x),
            q(foot.y),
            q(foot.z),
            q(radius),
        ])
    }

    fn dimension(&self, id: u64, e: &Entity, k: &Links) -> Option<Pending> {
        let (what, aspects, size, symbol) = if let Some(r) = SIZES.iter().find_map(|n| e.record(n))
        {
            let a = refp(r, 0)?;
            let what = r.params.get(1).and_then(Param::str).unwrap_or("");
            let symbol = if what.contains("diameter") {
                if what.contains("spherical") {
                    "SØ"
                } else {
                    "Ø"
                }
            } else if what.contains("radius") {
                if what.contains("spherical") {
                    "SR"
                } else {
                    "R"
                }
            } else {
                ""
            };
            (what, vec![a], true, symbol)
        } else {
            let r = LOCATIONS.iter().find_map(|n| e.record(n))?;
            let what = r.params.first().and_then(Param::str).unwrap_or("");
            let aspects: Vec<u64> = [refp(r, 2), refp(r, 3)].into_iter().flatten().collect();
            (what, aspects, false, "")
        };

        // the value: nominal, or limits; notes on how it is meant (basic, reference, …)
        let (mut nominal, mut upper, mut lower) = (None, None, None);
        let mut notes = Vec::new();
        let items = k
            .values
            .get(&id)
            .and_then(|rep| self.ent(*rep).ok())
            .and_then(|re| re.record(re.primary_name()))
            .map(|rr| refs(rr.params.get(1)))
            .unwrap_or_default();
        let mut stack = items;
        while let Some(i) = stack.pop() {
            let Ok(ie) = self.ent(i) else { continue };
            if let Some(d) = ie.record("DESCRIPTIVE_REPRESENTATION_ITEM") {
                if let Some(t) = d.params.get(1).and_then(Param::str) {
                    notes.push(t.to_string());
                }
            } else if let Some(c) = ie.record("COMPOUND_REPRESENTATION_ITEM") {
                // its items: a typed list (SET_REPRESENTATION_ITEM((...))) or a plain one
                match c.params.get(1) {
                    Some(Param::Typed(_, p)) => stack.extend(refs(p.first())),
                    other => stack.extend(refs(other)),
                }
            } else if let Some(m) = self.measure(i, k) {
                match m.name.as_str() {
                    "upper limit" => upper = Some(m),
                    "lower limit" => lower = Some(m),
                    _ => nominal = Some(m),
                }
            }
        }
        let mut deviations = None;
        let mut tol = String::new();
        if let Some(range) = k.range.get(&id).and_then(|r| self.ent(*r).ok()) {
            if let Some(tv) = range.record("TOLERANCE_VALUE") {
                let lo = refp(tv, 0).and_then(|m| self.measure(m, k));
                let hi = refp(tv, 1).and_then(|m| self.measure(m, k));
                if let (Some(lo), Some(hi)) = (lo, hi) {
                    deviations = Some((lo.value, hi.value));
                    tol = if hi.value > 0.0 && (hi.value + lo.value).abs() < 1e-12 {
                        format!(" ±{}", hi.text())
                    } else {
                        format!(" {}/{}", signed(&hi, true), signed(&lo, false))
                    };
                }
            } else if let Some(lf) = range.record("LIMITS_AND_FITS") {
                let s = |i: usize| lf.params.get(i).and_then(Param::str).unwrap_or("");
                tol = format!(" {}{}", s(0), s(2));
            }
        }
        let value = match (&nominal, &lower, &upper) {
            (_, Some(lo), Some(hi)) => format!("{} - {}", lo.text(), hi.text()),
            (Some(n), _, _) => n.text(),
            _ => String::new(),
        };
        // the radius a diameter of a group of features (holes, pins) gives each of them
        let radius = nominal
            .as_ref()
            .filter(|_| size && matches!(symbol, "Ø" | "SØ"))
            .map(|n| n.value * n.to_file / 2.0);
        let count = self.count_prefix(&aspects, radius, k);
        let symbol = match symbol {
            "R" if notes.iter().any(|n| n == "controlled radius") => "CR",
            _ if notes.iter().any(|n| n == "square") => "□",
            s => s,
        };
        let mut text = if value.is_empty() {
            format!("{count}{what} (value not given)")
        } else {
            format!("{count}{symbol}{value}")
        };
        let kinds = nominal.iter().flat_map(|n| n.kinds.iter());
        for kd in kinds {
            match kd.as_str() {
                "maximum" => text.push_str(" MAX"),
                "minimum" => text.push_str(" MIN"),
                _ => {}
            }
        }
        if notes.iter().any(|n| n == "theoretical") {
            text = format!("[{text}]");
        } else if notes.iter().any(|n| n == "auxiliary") {
            text = format!("({text})");
        }
        text.push_str(&tol);
        for (note, mark) in [
            ("statistical", " (ST)"),
            ("continuous feature", " (CF)"),
            ("free state", " (F)"),
        ] {
            if notes.iter().any(|n| n == note) {
                text.push_str(mark);
            }
        }
        let mut s = Semantic {
            kind: SemanticKind::Dimension,
            name: what.to_string(),
            text,
            value: nominal.as_ref().map(|n| n.value),
            deviations,
            ..Default::default()
        };
        let of_shape = aspects.first().and_then(|a| self.of_shape(*a));
        let shown: Vec<u64> = if k.shown.contains_key(&id) {
            vec![id]
        } else {
            aspects.clone()
        };
        let others = self.place(&mut s, &aspects, of_shape, &shown, k);
        Some((s, others))
    }

    fn tolerance(&self, id: u64, e: &Entity, k: &Links) -> Option<Pending> {
        let (kind, label) = TOLERANCES
            .iter()
            .copied()
            .find(|(n, _)| e.has(n))
            .or_else(|| {
                e.has("GEOMETRIC_TOLERANCE")
                    .then_some(("GEOMETRIC_TOLERANCE", "Geometric tolerance"))
            })?;
        // a complex instance keeps the supertype's attributes in its own record, a simple one
        // all of them in the subtype's
        let base = e.record("GEOMETRIC_TOLERANCE").or_else(|| e.record(kind))?;
        let simple = matches!(e, Entity::Simple(_));
        let name = base.params.first().and_then(Param::str).unwrap_or("");
        let magnitude = refp(base, 2).and_then(|m| self.measure(m, k));
        let target = refp(base, 3);

        let mut frame = label.to_string();
        let mut zone = String::new();
        match k.zone.get(&id).map(String::as_str) {
            Some("cylindrical or circular" | "within a circle" | "within a cylinder") => {
                zone.push('Ø')
            }
            Some("spherical") => zone.push_str("SØ"),
            _ => {}
        }
        if let Some(m) = &magnitude {
            frame.push_str(&format!(" {zone}{}", m.text()));
        }
        let modifiers = e
            .record("GEOMETRIC_TOLERANCE_WITH_MODIFIERS")
            .and_then(|r| r.params.first())
            .and_then(Param::list)
            .unwrap_or_default()
            .iter()
            .chain(
                e.record("MODIFIED_GEOMETRIC_TOLERANCE")
                    .and_then(|r| r.params.first()),
            );
        for m in modifiers {
            if let Param::Enum(m) = m {
                frame.push(' ');
                frame.push_str(&modifier(m));
            }
        }
        if let Some(len) = k.projected.get(&id).and_then(|m| self.measure(*m, k)) {
            frame.push_str(&format!(" (P) {}", len.text()));
        }
        if let Some(u) = e
            .record("UNEQUALLY_DISPOSED_GEOMETRIC_TOLERANCE")
            .and_then(|r| refp(r, 0))
            .and_then(|m| self.measure(m, k))
        {
            frame.push_str(&format!(" (U) {}", u.text()));
        }
        if let Some(unit) = e
            .record("GEOMETRIC_TOLERANCE_WITH_DEFINED_UNIT")
            .and_then(|r| refp(r, 0))
            .and_then(|m| self.measure(m, k))
        {
            let area = e.record("GEOMETRIC_TOLERANCE_WITH_DEFINED_AREA_UNIT");
            let shape = area.and_then(|r| match r.params.first() {
                Some(Param::Enum(s)) => Some(s.as_str()),
                _ => None,
            });
            let second = area
                .and_then(|r| refp(r, 1))
                .and_then(|m| self.measure(m, k));
            let u = unit.text();
            frame.push_str(&match (shape, second) {
                (Some("CIRCULAR"), _) => format!(" / Ø{u}"),
                (Some("SQUARE"), _) => format!(" / {u}×{u}"),
                (Some(_), Some(b)) => format!(" / {u}×{}", b.text()),
                _ => format!(" / {u}"),
            });
        }
        if let Some(max) = e
            .record("GEOMETRIC_TOLERANCE_WITH_MAXIMUM_TOLERANCE")
            .and_then(|r| refp(r, 0))
            .and_then(|m| self.measure(m, k))
        {
            frame.push_str(&format!(" MAX {}", max.text()));
        }
        let systems = e
            .record("GEOMETRIC_TOLERANCE_WITH_DATUM_REFERENCE")
            .map(|r| refs(r.params.first()))
            .or_else(|| (simple && base.params.len() > 4).then(|| refs(base.params.get(4))))
            .unwrap_or_default();
        for d in self.datum_references(&systems) {
            frame.push_str(" | ");
            frame.push_str(&d);
        }

        // what it applies to: a feature of size, both sides of a location, or an aspect
        let target_e = target.and_then(|t| self.ent(t).ok());
        let aspects: Vec<u64> = match (target, target_e) {
            (Some(_), Some(te)) if SIZES.iter().any(|n| te.has(n)) => SIZES
                .iter()
                .find_map(|n| te.record(n))
                .and_then(|r| refp(r, 0))
                .into_iter()
                .collect(),
            (Some(_), Some(te)) if LOCATIONS.iter().any(|n| te.has(n)) => LOCATIONS
                .iter()
                .find_map(|n| te.record(n))
                .map(|r| [refp(r, 2), refp(r, 3)].into_iter().flatten().collect())
                .unwrap_or_default(),
            (Some(_), Some(te)) if te.has("PRODUCT_DEFINITION_SHAPE") => Vec::new(),
            (Some(t), _) => vec![t],
            _ => Vec::new(),
        };
        let of_shape = match target_e {
            Some(te) if te.has("PRODUCT_DEFINITION_SHAPE") => target,
            _ => aspects.first().and_then(|a| self.of_shape(*a)),
        };
        let mut s = Semantic {
            kind: SemanticKind::Tolerance,
            name: name.to_string(),
            text: frame,
            value: magnitude.map(|m| m.value),
            ..Default::default()
        };
        let shown: Vec<u64> = if k.shown.contains_key(&id) {
            vec![id]
        } else {
            target.into_iter().collect()
        };
        let others = self.place(&mut s, &aspects, of_shape, &shown, k);
        Some((s, others))
    }

    /// The datum letters of a datum system, compartment by compartment (`A`, `B(M)`, `A-B`), or
    /// of older datum references ordered by precedence.
    fn datum_references(&self, systems: &[u64]) -> Vec<String> {
        let mut out = Vec::new();
        let mut ranked = Vec::new();
        for &s in systems {
            let Ok(e) = self.ent(s) else { continue };
            if let Some(ds) = e.record("DATUM_SYSTEM") {
                for c in refs(ds.params.get(4)) {
                    out.extend(self.compartment(c));
                }
            } else if let Some(dr) = e.record("DATUM_REFERENCE") {
                let rank = dr.params.first().and_then(Param::int).unwrap_or(0);
                if let Some(d) = refp(dr, 1).and_then(|d| self.datum_label(d)) {
                    ranked.push((rank, d));
                }
            } else {
                out.extend(self.compartment(s));
            }
        }
        ranked.sort();
        out.extend(ranked.into_iter().map(|(_, d)| d));
        out
    }

    /// One compartment (or element) of a datum reference: its datum, or common datums joined
    /// by `-`, with modifiers.
    fn compartment(&self, id: u64) -> Option<String> {
        let e = self.ent(id).ok()?;
        let r = e
            .record("DATUM_REFERENCE_COMPARTMENT")
            .or_else(|| e.record("DATUM_REFERENCE_ELEMENT"))
            .or_else(|| e.record("GENERAL_DATUM_REFERENCE"))?;
        let mut text = match r.params.get(4)? {
            Param::Ref(d) => self.datum_label(*d)?,
            Param::Typed(_, p) => self.common(refs(p.first())),
            l @ Param::List(_) => self.common(refs(Some(l))),
            _ => return None,
        };
        let mods: Vec<&Param> = match r.params.get(5) {
            Some(Param::List(l)) => l.iter().collect(),
            _ => Vec::new(),
        };
        for m in mods {
            match m {
                Param::Typed(_, p) => {
                    if let Some(Param::Enum(v)) = p.first() {
                        text.push_str(&modifier(v));
                    }
                }
                Param::Enum(v) => text.push_str(&modifier(v)),
                _ => {}
            }
        }
        Some(text)
    }

    fn common(&self, elements: Vec<u64>) -> String {
        elements
            .into_iter()
            .filter_map(|el| self.compartment(el))
            .collect::<Vec<_>>()
            .join("-")
    }

    fn datum_label(&self, id: u64) -> Option<String> {
        let d = self.rec(id, "DATUM").ok()?;
        Some(d.params.get(4)?.str()?.to_string())
    }

    /// The item of a datum (with what its features apply to, or else its targets), and one of
    /// each of its targets.
    fn datum(&self, id: u64, k: &Links, out: &mut Vec<Pending>) -> Option<Pending> {
        let label = self.datum_label(id)?;
        let features = k.features.get(&id).cloned().unwrap_or_default();
        let is_target = |f: &u64| {
            self.ent(*f).is_ok_and(|e| {
                matches!(
                    e.primary_name(),
                    "PLACED_DATUM_TARGET_FEATURE" | "DATUM_TARGET"
                )
            })
        };
        let (targets, plain): (Vec<u64>, Vec<u64>) = features.iter().partition(|f| is_target(f));
        let mut target_aspects = Vec::new();
        for &t in &targets {
            let Some(r) = self.ent(t).ok().and_then(|e| e.record(e.primary_name())) else {
                continue;
            };
            let shape = r.params.get(1).and_then(Param::str).unwrap_or("");
            let number = r.params.get(4).and_then(Param::str).unwrap_or("");
            let mut text = format!("Datum target {label}{number}");
            if !shape.is_empty() {
                text.push_str(&format!(" ({shape})"));
            }
            let mut s = Semantic {
                kind: SemanticKind::DatumTarget,
                name: r
                    .params
                    .first()
                    .and_then(Param::str)
                    .unwrap_or("")
                    .to_string(),
                text,
                ..Default::default()
            };
            let mut on = k.target_on.get(&t).cloned().unwrap_or_default();
            on.push(t);
            target_aspects.extend(on.iter().copied());
            let mut others = self.place(&mut s, &on, self.of_shape(t), &[t], k);
            others.push(t);
            out.push((s, others));
        }
        let name = plain
            .iter()
            .find_map(|f| {
                let e = self.ent(*f).ok()?;
                let r = e
                    .record("DATUM_FEATURE")
                    .or_else(|| e.record(e.primary_name()))?;
                r.params.first()?.str().map(str::to_string)
            })
            .unwrap_or_default();
        let mut s = Semantic {
            kind: SemanticKind::Datum,
            name,
            text: format!("Datum {label}"),
            ..Default::default()
        };
        // a datum is where its features and targets are
        let mut aspects = plain.clone();
        aspects.extend(target_aspects);
        let mut shown = vec![id];
        shown.extend(plain.iter().chain(&targets));
        let mut others = self.place(&mut s, &aspects, self.of_shape(id), &shown, k);
        others.extend(&targets);
        Some((s, others))
    }
}
