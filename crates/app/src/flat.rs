//! The flat pattern of a body as a feature: of a sheet metal body, with whatever was done to it
//! since, or of any other solid that is bent sheet ([`nurbix_brep::unfold`]).

use crate::derived::{sheet_of, Source};
use crate::model::{FaceRef, Geometry};
use nurbix_brep::bend_rule::{BendRule, BendTable, Gives, Row};
use nurbix_brep::unfold::{main_face, unfold_in, Unfolded};
use nurbix_brep::Xform;
use serde::{Deserialize, Serialize};
use std::sync::Arc;

/// How a body is laid flat.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct FlatHow {
    /// The face it is looked at from, which stays where it is; none: its largest flat one.
    pub face: Option<FaceRef>,
    /// How much its bends take; none: as the sheet metal body itself has it.
    pub rule: Option<BendRule>,
    /// In how many strokes of the press brake a wide bend is made (0 and 1: in one).
    pub strokes: usize,
}

/// The rule a body brings along: that of the sheet metal body its history begins with.
pub fn own_rule(of: &Geometry) -> Option<BendRule> {
    sheet_of(of).map(|s| s.rule())
}

/// The sheet `from` is made of, laid flat in the coordinates of the feature, beside the body.
pub fn laid(how: &FlatHow, from: &Source) -> Result<Unfolded, String> {
    let of = &from.of;
    let rule = how.rule.clone().or_else(|| own_rule(&of.geom));
    let rule = rule.unwrap_or_default();
    let whole = from.part()?;
    let mut own = None;
    let flat = match (&of.geom, &how.face) {
        (Geometry::SheetMetal(s), None) if how.strokes < 2 => {
            let mut s = s.clone();
            match rule {
                BendRule::K(k) => (s.k_factor, s.table) = (k, None),
                BendRule::Table(t) => s.table = Some(t),
            }
            own = Some(-30.0);
            s.unfolded().map_err(|e| e.to_string())?.moved(&of.xf)
        }
        _ => {
            let face = match &how.face {
                Some(f) => f.resolve(&whole),
                None => main_face(&whole),
            };
            let face = face.ok_or("the body is not a bent sheet")?;
            unfold_in(&whole, face, &rule, how.strokes).map_err(|e| e.to_string())?
        }
    };
    // beside the body, on the near side of it
    let Some((lo, hi)) = whole.bounds() else {
        return Ok(flat);
    };
    let near = (0..8)
        .map(|i| {
            let pick = |bit: usize, a: f64, b: f64| if i >> bit & 1 == 0 { a } else { b };
            nurbix_nurbs::Vec3::new(
                pick(0, lo.x, hi.x),
                pick(1, lo.y, hi.y),
                pick(2, lo.z, hi.z),
            )
        })
        .map(|p| flat.frame.local(p).y)
        .fold(f64::MAX, f64::min);
    let clear = (0.1 * (hi - lo).length()).clamp(5.0, 30.0);
    let top = own.map_or(near - clear, |at: f64| (at * of.xf.s).min(near - 5.0));
    let shift = flat.frame.y * (top - flat.bounds().1[1]);
    Ok(flat.moved(&Xform::translation(shift)))
}

/// The bends of a body that is a flat pattern, for its drawing; `x` takes it into the world.
pub fn notes(of: &Geometry, x: &Xform) -> Vec<nurbix_mesh::drawing::BendNote> {
    let Geometry::Linked {
        from,
        make: crate::derived::Make::Flat(how),
    } = of
    else {
        return Vec::new();
    };
    let flat = from.first().and_then(|s| laid(how, s).ok());
    let Some(flat) = flat.map(|f| f.moved(x)) else {
        return Vec::new();
    };
    let up = flat.frame.z;
    (flat.bends.into_iter())
        .map(|b| nurbix_mesh::drawing::BendNote {
            lines: b.lines,
            up,
            thickness: flat.thickness,
            angle: b.angle,
            radius: b.radius,
            allowance: b.allowance,
        })
        .collect()
}

/// A bend table as it is saved: thickness, inside radius, angle and value a row.
#[derive(Clone, Serialize, Deserialize)]
pub struct TableDto {
    #[serde(default, skip_serializing_if = "String::is_empty")]
    name: String,
    gives: String,
    rows: Vec<[f64; 4]>,
}

#[derive(Clone, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RuleDto {
    K(f64),
    Table(TableDto),
}

pub fn table_to(t: &BendTable) -> TableDto {
    TableDto {
        name: t.name.clone(),
        gives: t.gives.name().into(),
        rows: (t.rows.iter())
            .map(|r| [r.thickness, r.radius, r.angle, r.value])
            .collect(),
    }
}

/// A saved table; none when it is no table (its rows are looked at where it is used).
pub fn table_from(t: TableDto) -> Option<Arc<BendTable>> {
    let gives = Gives::ALL.into_iter().find(|g| g.name() == t.gives)?;
    let rows = t
        .rows
        .into_iter()
        .map(|[thickness, radius, angle, value]| Row {
            thickness,
            radius,
            angle,
            value,
        });
    Some(Arc::new(BendTable {
        name: t.name,
        gives,
        rows: rows.collect(),
    }))
}

pub fn rule_to(r: &BendRule) -> RuleDto {
    match r {
        BendRule::K(k) => RuleDto::K(*k),
        BendRule::Table(t) => RuleDto::Table(table_to(t)),
    }
}

pub fn rule_from(r: RuleDto) -> Option<BendRule> {
    match r {
        RuleDto::K(k) => Some(BendRule::K(k)),
        RuleDto::Table(t) => table_from(t).map(BendRule::Table),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::derived::Make;
    use crate::holding::body;
    use crate::model::Operand;
    use nurbix_brep::sheet::SheetMetal;
    use nurbix_mesh::csg::BoolOp;
    use nurbix_nurbs::Vec3;

    /// A channel of sheet metal with a hole through its base, as a history has it.
    fn drilled() -> Geometry {
        Geometry::Boolean {
            a: Arc::new(Operand {
                geom: Geometry::SheetMetal(SheetMetal::default()),
                xf: Xform::IDENTITY,
            }),
            b: Arc::new(Operand {
                geom: Geometry::Cylinder { r: 5.0, h: 20.0 },
                xf: Xform::translation(Vec3::new(40.0, 30.0, -5.0)),
            }),
            op: BoolOp::Subtract,
        }
    }

    #[test]
    fn a_hole_drilled_since_is_in_the_flat_pattern_and_the_sheets_rule_holds() {
        let plain = body(1, Geometry::SheetMetal(SheetMetal::default()));
        let source = Source::new(&plain, Xform::IDENTITY);
        let of_sheet = laid(&FlatHow::default(), &source).unwrap();
        let sheet = body(1, drilled());
        let source = Source::new(&sheet, Xform::IDENTITY);
        let flat = laid(&FlatHow::default(), &source).unwrap();
        assert_eq!((of_sheet.loops.len(), flat.loops.len()), (1, 2));
        let size = |f: &Unfolded| {
            let (lo, hi) = f.bounds();
            let (a, b) = (hi[0] - lo[0], hi[1] - lo[1]);
            // (the longest edge lies along x: which way that is depends on the hole's side)
            [a.min(b), a.max(b)]
        };
        let (a, b) = (size(&of_sheet), size(&flat));
        assert!(
            (a[0] - b[0]).abs() + (a[1] - b[1]).abs() < 1e-6,
            "{a:?} {b:?}"
        );
        assert!(flat.bends.iter().all(|b| b.angle > 0.0));
        // it lies beside the body
        let (a, b) = (
            flat.part().unwrap().bounds(),
            source.part().unwrap().bounds(),
        );
        let (a, b) = (a.unwrap(), b.unwrap());
        let gap = (a.0.x - b.1.x).max(b.0.x - a.1.x);
        let gap = gap.max(a.0.y - b.1.y).max(b.0.y - a.1.y);
        assert!((gap - 11.8).abs() < 1.0, "{gap}");
        // another rule, another length: 2 bends of 90 degrees, 1.5 thick, K 0.44 less 0.2
        let how = FlatHow {
            face: None,
            rule: Some(BendRule::K(0.24)),
            strokes: 0,
        };
        let shorter = laid(&how, &source).unwrap();
        let long = |f: &Unfolded| size(f)[1];
        let less = 2.0 * 90f64.to_radians() * 0.2 * 1.5;
        assert!((long(&flat) - long(&shorter) - less).abs() < 1e-6);
    }

    #[test]
    fn it_is_saved_with_its_face_and_its_table() {
        let table = BendTable::parse(
            "shop",
            "thickness,radius,angle,deduction\n1.5,2,90,2.9\n1.5,2,45,1.1\n",
        )
        .unwrap();
        let sheet = body(1, drilled());
        let source = Source::new(&sheet, Xform::IDENTITY);
        let face = main_face(&source.part().unwrap()).unwrap();
        let how = FlatHow {
            face: FaceRef::of(&source.part().unwrap(), face),
            rule: Some(BendRule::Table(Arc::new(table))),
            strokes: 8,
        };
        for how in [FlatHow::default(), how] {
            let flat = body(
                2,
                Geometry::Linked {
                    from: vec![source.clone()],
                    make: Make::Flat(how.clone()),
                },
            );
            let text = crate::doc::save_string(&[sheet.clone(), flat]);
            let back = crate::doc::load_project(&text, 1).unwrap().0;
            let Geometry::Linked {
                make: Make::Flat(read),
                from,
            } = &back[1].geom
            else {
                panic!("no flat pattern read back");
            };
            assert_eq!(*read, how);
            assert!(laid(read, &from[0]).is_ok());
        }
    }

    /// On its drawing each bend says which way it goes, seen from above and from below, its line
    /// drawn as a centre line; or it has a tag, and the table says so.
    #[test]
    fn its_drawing_says_what_is_bent_where() {
        use nurbix_mesh::drawing::{Drawing, Kind};
        let sheet = body(1, drilled());
        let flat = body(
            2,
            Geometry::Linked {
                from: vec![Source::new(&sheet, Xform::IDENTITY)],
                make: Make::Flat(FlatHow::default()),
            },
        );
        let bodies = [flat];
        let mut cache = crate::model::BuiltCache::default();
        crate::model::refresh_cache(&bodies, &mut cache);
        let mut drawing = Drawing::default();
        let texts = |d: &Drawing| -> Vec<String> {
            let made = crate::app::drawing::sheets_of(&bodies, &cache, d, None, "");
            let centre = made[0]
                .sheet
                .lines
                .iter()
                .filter(|l| l.kind == Kind::Center);
            // (two in the view from above, two in the isometric one, and those of the hole)
            assert!(centre.count() >= 4);
            (made[0].sheet.texts.iter())
                .map(|t| t.text.clone())
                .collect()
        };
        let said = texts(&drawing);
        assert_eq!(
            said.iter().filter(|t| *t == "UP 90° R2").count(),
            2,
            "{said:?}"
        );
        drawing.sheets[0].bend_table = true;
        let said = texts(&drawing);
        let has = |t: &str| said.iter().filter(|s| *s == t).count();
        assert_eq!(
            (has("UP 90° R2"), has("B1"), has("B2")),
            (0, 2, 2),
            "{said:?}"
        );
        assert_eq!(
            (has("TAKES"), has("4.18"), has("100")),
            (1, 2, 3),
            "{said:?}"
        );
    }
}
