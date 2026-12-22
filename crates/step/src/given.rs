//! PMI given in the program (not read from a file), to be written as semantic PMI of AP242:
//! datums, sizes, distances, geometric tolerances and notes on faces of the parts, as the
//! CAx-IF recommended practices lay them out.

use crate::writer::{esc, r, PartIds, W};
use std::collections::HashMap;

/// What an item of PMI says.
#[derive(Clone, Debug, PartialEq)]
pub enum GivenKind {
    /// A datum: its letter.
    Datum(String),
    /// The size of a feature: `diameter`, `radius`, `spherical diameter`, ….
    Size(&'static str, Value),
    /// A distance, or an angle (degrees), between the item's features and `to`.
    Distance {
        value: Value,
        angle: bool,
    },
    Tolerance {
        /// The entity of its characteristic: `FLATNESS_TOLERANCE`.
        entity: &'static str,
        zone: f64,
        /// The form of a zone that is not flat: `cylindrical or circular`, `spherical`.
        form: Option<&'static str>,
        material: Option<&'static str>,
        /// The datums in order: a letter, or letters joined by `-` for a common datum; and at
        /// which material.
        datums: Vec<(String, Option<&'static str>)>,
    },
    Note(String),
}

/// A dimension's value and how it is meant.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Value {
    pub nominal: f64,
    /// The upper and the lower deviation.
    pub limits: Option<[f64; 2]>,
    /// A fit in place of deviations: `H7`, `g6`.
    pub fit: Option<String>,
    /// `theoretical` (a basic dimension) or `auxiliary` (a reference one).
    pub note: Option<&'static str>,
}

/// An item of PMI and what it is given to.
#[derive(Clone, Debug, PartialEq)]
pub struct Given {
    /// The part (index into the parts written).
    pub part: usize,
    pub name: String,
    pub kind: GivenKind,
    /// The features it is given to, each as its faces (a hole in two halves is one feature);
    /// none for a note on the whole part.
    pub features: Vec<Vec<usize>>,
    /// The feature a distance goes to.
    pub to: Vec<usize>,
    /// The callout presenting it (index into the annotations written).
    pub callout: Option<usize>,
}

impl Given {
    /// The item for the part `part` written `scale` times as large, its callout after `first`
    /// others.
    pub fn placed(&self, part: usize, scale: f64, first: usize) -> Given {
        let mut g = self.clone();
        g.part = part;
        g.callout = g.callout.map(|c| c + first);
        let grow = |v: &mut Value| {
            v.nominal *= scale;
            v.limits = v.limits.map(|l| l.map(|x| x * scale));
        };
        match &mut g.kind {
            GivenKind::Size(_, v)
            | GivenKind::Distance {
                value: v,
                angle: false,
            } => grow(v),
            GivenKind::Tolerance { zone, .. } => *zone *= scale,
            _ => {}
        }
        g
    }
}

/// The entities of one part's PMI made so far.
struct Made<'a> {
    ids: &'a PartIds,
    /// Shape aspects by the features they stand for.
    aspects: HashMap<Vec<Vec<usize>>, u64>,
    datums: HashMap<String, u64>,
    /// Datum systems by what their frame says.
    systems: HashMap<String, u64>,
}

impl W {
    /// The PMI `items` of the parts written as `ids`. An item of a face that was not written
    /// as itself is left out.
    pub(crate) fn given(
        &mut self,
        items: &[Given],
        ids: &[PartIds],
        units: [u64; 2],
        callouts: &HashMap<usize, u64>,
    ) {
        for (part, ids) in ids.iter().enumerate() {
            let there = |f: &Vec<usize>| {
                !f.is_empty() && f.iter().all(|i| ids.faces.get(*i).is_some_and(|x| *x != 0))
            };
            let mine: Vec<&Given> = items
                .iter()
                .filter(|g| g.part == part && ids.shape != 0)
                .filter(|g| g.features.iter().all(there))
                .filter(|g| match g.kind {
                    GivenKind::Distance { .. } => g.features.len() == 1 && there(&g.to),
                    GivenKind::Note(_) => true,
                    _ => !g.features.is_empty(),
                })
                .collect();
            let mut made = Made {
                ids,
                aspects: HashMap::new(),
                datums: HashMap::new(),
                systems: HashMap::new(),
            };
            // the datums first: the frames name them, and their features are aspects others
            // are given to
            let (datums, others): (Vec<&Given>, Vec<&Given>) = mine
                .into_iter()
                .partition(|g| matches!(g.kind, GivenKind::Datum(_)));
            for g in datums.into_iter().chain(others) {
                let Some(item) = self.given_item(g, &mut made, units) else {
                    continue;
                };
                let callout = g.callout.and_then(|c| callouts.get(&c));
                if let (Some(model), Some(callout)) = (ids.model, callout) {
                    self.emit(format!(
                        "DRAUGHTING_MODEL_ITEM_ASSOCIATION('','',#{item},#{model},#{callout})"
                    ));
                }
            }
        }
    }

    /// One shape aspect of the faces of a feature; as a datum feature when `datum`.
    fn feature(&mut self, faces: &[usize], ids: &PartIds, datum: Option<&str>) -> u64 {
        let shape = ids.shape;
        let a = self.emit(match datum {
            Some(l) => format!("DATUM_FEATURE('Datum {}','',#{shape},.T.)", esc(l)),
            None => format!("SHAPE_ASPECT('','',#{shape},.T.)"),
        });
        for f in faces {
            self.emit(format!(
                "GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#{a},#{},#{})",
                ids.representation, ids.faces[*f]
            ));
        }
        a
    }

    /// The shape aspect standing for `features`: the one made before, a feature's own, or that
    /// of a group of features.
    fn aspect(&mut self, features: &[Vec<usize>], made: &mut Made, datum: Option<&str>) -> u64 {
        if let (Some(a), None) = (made.aspects.get(features), datum) {
            return *a;
        }
        let a = if let [one] = features {
            self.feature(one, made.ids, datum)
        } else {
            let members: Vec<u64> = features
                .iter()
                .map(|f| self.aspect(std::slice::from_ref(f), made, None))
                .collect();
            let shape = made.ids.shape;
            let group = self.emit(match datum {
                Some(l) => format!(
                    "(COMPOSITE_GROUP_SHAPE_ASPECT() COMPOSITE_SHAPE_ASPECT() DATUM_FEATURE() SHAPE_ASPECT('Datum {}','pattern of features',#{shape},.T.))",
                    esc(l)
                ),
                None => format!(
                    "COMPOSITE_GROUP_SHAPE_ASPECT('','pattern of features',#{shape},.T.)"
                ),
            });
            for m in members {
                self.emit(format!("SHAPE_ASPECT_RELATIONSHIP('','',#{group},#{m})"));
            }
            group
        };
        made.aspects.insert(features.to_vec(), a);
        a
    }

    fn given_item(&mut self, g: &Given, made: &mut Made, units: [u64; 2]) -> Option<u64> {
        let shape = made.ids.shape;
        match &g.kind {
            GivenKind::Datum(letter) => {
                if made.datums.contains_key(letter) {
                    return None;
                }
                let feature = self.aspect(&g.features, made, Some(letter));
                let datum = self.emit(format!("DATUM('','',#{shape},.F.,'{}')", esc(letter)));
                self.emit(format!(
                    "SHAPE_ASPECT_RELATIONSHIP('','',#{feature},#{datum})"
                ));
                made.datums.insert(letter.clone(), datum);
                Some(feature)
            }
            GivenKind::Size(what, value) => {
                let a = self.aspect(&g.features, made, None);
                let d = self.emit(format!("DIMENSIONAL_SIZE(#{a},'{what}')"));
                self.value(d, value, false, made.ids.context, units);
                Some(d)
            }
            GivenKind::Distance { value, angle } => {
                let a = self.aspect(&g.features, made, None);
                let b = self.aspect(std::slice::from_ref(&g.to), made, None);
                let d = self.emit(if *angle {
                    format!("ANGULAR_LOCATION('','',#{a},#{b},.SMALL.)")
                } else {
                    format!("DIMENSIONAL_LOCATION('linear distance','',#{a},#{b})")
                });
                self.value(d, value, *angle, made.ids.context, units);
                Some(d)
            }
            GivenKind::Tolerance {
                entity,
                zone,
                form,
                material,
                datums,
            } => {
                let system = if datums.is_empty() {
                    None
                } else {
                    Some(self.system(datums, made)?)
                };
                let a = self.aspect(&g.features, made, None);
                let size = self.emit(format!(
                    "LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE({}),#{})",
                    r(*zone),
                    units[0]
                ));
                let base = format!("'{}','',#{size},#{a}", esc(&g.name));
                // these are tolerances with datums by themselves
                let datumed = matches!(
                    *entity,
                    "ANGULARITY_TOLERANCE"
                        | "CIRCULAR_RUNOUT_TOLERANCE"
                        | "COAXIALITY_TOLERANCE"
                        | "CONCENTRICITY_TOLERANCE"
                        | "PARALLELISM_TOLERANCE"
                        | "PERPENDICULARITY_TOLERANCE"
                        | "SYMMETRY_TOLERANCE"
                        | "TOTAL_RUNOUT_TOLERANCE"
                );
                let t = match (system, material) {
                    (None, None) => self.emit(format!("{entity}({base})")),
                    (Some(s), None) if datumed => self.emit(format!("{entity}({base},(#{s}))")),
                    _ => {
                        // a complex instance: its records in alphabetical order
                        let mut records = vec![
                            format!("GEOMETRIC_TOLERANCE({base})"),
                            format!("{entity}()"),
                        ];
                        if let Some(s) = system {
                            records
                                .push(format!("GEOMETRIC_TOLERANCE_WITH_DATUM_REFERENCE((#{s}))"));
                        }
                        if let Some(m) = material {
                            records.push(format!("GEOMETRIC_TOLERANCE_WITH_MODIFIERS((.{m}.))"));
                        }
                        records.sort_by(|a, b| a.split('(').next().cmp(&b.split('(').next()));
                        self.emit(format!("({})", records.join(" ")))
                    }
                };
                if let Some(form) = form {
                    let f = self.emit(format!("TOLERANCE_ZONE_FORM('{form}')"));
                    self.emit(format!("TOLERANCE_ZONE('','',#{shape},.F.,(#{t}),#{f})"));
                }
                Some(t)
            }
            GivenKind::Note(text) => {
                let about = if g.features.is_empty() {
                    shape
                } else {
                    self.aspect(&g.features, made, None)
                };
                let p = self.emit(format!("PROPERTY_DEFINITION('semantic text','',#{about})"));
                let t = self.emit(format!(
                    "DESCRIPTIVE_REPRESENTATION_ITEM('','{}')",
                    esc(text)
                ));
                let rep = self.emit(format!("REPRESENTATION('',(#{t}),#{})", made.ids.context));
                self.emit(format!("PROPERTY_DEFINITION_REPRESENTATION(#{p},#{rep})"));
                Some(p)
            }
        }
    }

    /// The datum system of a tolerance frame; `None` when it names a datum not written.
    fn system(
        &mut self,
        datums: &[(String, Option<&'static str>)],
        made: &mut Made,
    ) -> Option<u64> {
        let key = format!("{datums:?}");
        if let Some(s) = made.systems.get(&key) {
            return Some(*s);
        }
        let shape = made.ids.shape;
        let mut each: Vec<Vec<u64>> = Vec::new();
        for (d, _) in datums {
            each.push(
                d.split('-')
                    .map(|l| made.datums.get(l).copied())
                    .collect::<Option<_>>()?,
            );
        }
        let mut parts = Vec::new();
        for (ids, (_, material)) in each.iter().zip(datums) {
            let how = material.map_or("$".to_string(), |m| {
                format!("(SIMPLE_DATUM_REFERENCE_MODIFIER(.{m}.))")
            });
            let base = if let [one] = ids[..] {
                format!("#{one}")
            } else {
                let elements: Vec<String> = ids
                    .iter()
                    .map(|d| {
                        let e = self.emit(format!(
                            "DATUM_REFERENCE_ELEMENT('','',#{shape},.F.,#{d},$)"
                        ));
                        format!("#{e}")
                    })
                    .collect();
                format!("COMMON_DATUM_LIST(({}))", elements.join(","))
            };
            let c = self.emit(format!(
                "DATUM_REFERENCE_COMPARTMENT('','',#{shape},.F.,{base},{how})"
            ));
            parts.push(format!("#{c}"));
        }
        let s = self.emit(format!(
            "DATUM_SYSTEM('','',#{shape},.F.,({}))",
            parts.join(",")
        ));
        made.systems.insert(key, s);
        Some(s)
    }

    /// The value of the dimension `d`, its tolerance and how it is meant.
    fn value(&mut self, d: u64, v: &Value, angle: bool, context: u64, units: [u64; 2]) {
        let measure = |x: f64| {
            if angle {
                (
                    "PLANE_ANGLE_MEASURE_WITH_UNIT",
                    format!("PLANE_ANGLE_MEASURE({})", r(x.to_radians())),
                    units[1],
                )
            } else {
                (
                    "LENGTH_MEASURE_WITH_UNIT",
                    format!("LENGTH_MEASURE({})", r(x)),
                    units[0],
                )
            }
        };
        let (kind, x, unit) = measure(v.nominal);
        // (its records in alphabetical order)
        let mut records = [
            format!("{kind}()"),
            "MEASURE_REPRESENTATION_ITEM()".to_string(),
            format!("MEASURE_WITH_UNIT({x},#{unit})"),
            "REPRESENTATION_ITEM('nominal value')".to_string(),
        ];
        records.sort();
        let n = self.emit(format!("({})", records.join(" ")));
        let mut items = format!("#{n}");
        if let Some(note) = v.note {
            let t = self.emit(format!(
                "DESCRIPTIVE_REPRESENTATION_ITEM('dimensional note','{note}')"
            ));
            items += &format!(",#{t}");
        }
        let rep = self.emit(format!(
            "SHAPE_DIMENSION_REPRESENTATION('',({items}),#{context})"
        ));
        self.emit(format!(
            "DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#{d},#{rep})"
        ));
        let range = if let Some(fit) = &v.fit {
            let at = fit.find(|c: char| c.is_ascii_digit()).unwrap_or(fit.len());
            let (form, grade) = fit.split_at(at);
            let of = if form.starts_with(|c: char| c.is_ascii_uppercase()) {
                "hole"
            } else {
                "shaft"
            };
            Some(self.emit(format!(
                "LIMITS_AND_FITS('{}','{of}','{}','ISO 286')",
                esc(form),
                esc(grade)
            )))
        } else {
            v.limits.map(|[up, low]| {
                let [low, up] = [low, up].map(|x| {
                    let (kind, x, unit) = measure(x);
                    self.emit(format!("{kind}({x},#{unit})"))
                });
                self.emit(format!("TOLERANCE_VALUE(#{low},#{up})"))
            })
        };
        if let Some(range) = range {
            self.emit(format!("PLUS_MINUS_TOLERANCE(#{range},#{d})"));
        }
    }
}
