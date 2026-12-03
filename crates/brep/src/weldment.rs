//! Weldments: structural members along lines, each a standard section extruded along its line,
//! mitred where exactly two members meet at an end (the cut plane halves the angle between
//! them, its normal the sum of the two directions away from and into the joint), cut square
//! elsewhere; and the cut list of the members. Sections are drawn without their rolling
//! radii.

use crate::boolean::boolean;
use crate::geom::Frame;
use crate::primitives::box_part;
use crate::profile::{circle_loop, extrude, Loop2, Profile, Seg2};
use crate::topo::Part;
use crate::xform::Xform;
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;

/// A member's cross-section (millimetres), centred on the member's line; `y` runs along the
/// frame's up direction.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Section {
    /// Rectangular hollow section, `w` across and `h` up, wall `t`.
    RectTube { w: f64, h: f64, t: f64 },
    /// Circular hollow section of outside diameter `d`, wall `t`.
    RoundTube { d: f64, t: f64 },
    /// Equal or unequal angle: legs `a` (across) and `b` (up), thickness `t`.
    Angle { a: f64, b: f64, t: f64 },
    /// I-beam `h` high (up), flanges `b` wide and `tf` thick, web `tw` thick.
    IBeam { h: f64, b: f64, tw: f64, tf: f64 },
    /// Flat bar `w` across, `t` up.
    Flat { w: f64, t: f64 },
}

fn polygon(pts: &[[f64; 2]]) -> Loop2 {
    Loop2 {
        segs: (0..pts.len())
            .map(|i| Seg2::Line {
                a: pts[i],
                b: pts[(i + 1) % pts.len()],
            })
            .collect(),
    }
}

impl Section {
    /// The section as a profile about the origin, counter-clockwise outside, holes clockwise.
    pub fn profile(&self) -> Profile {
        match *self {
            Section::RectTube { w, h, t } => {
                let (x, y) = (0.5 * w, 0.5 * h);
                let (i, j) = (x - t, y - t);
                Profile {
                    outer: polygon(&[[-x, -y], [x, -y], [x, y], [-x, y]]),
                    holes: vec![polygon(&[[-i, -j], [-i, j], [i, j], [i, -j]])],
                }
            }
            Section::RoundTube { d, t } => Profile {
                outer: circle_loop([0.0, 0.0], 0.5 * d, true),
                holes: vec![circle_loop([0.0, 0.0], 0.5 * d - t, false)],
            },
            Section::Angle { a, b, t } => {
                // the heel at the middle of the box, so the section is centred on the line
                let (x0, y0) = (-0.5 * a, -0.5 * b);
                Profile {
                    outer: polygon(&[
                        [x0, y0],
                        [x0 + a, y0],
                        [x0 + a, y0 + t],
                        [x0 + t, y0 + t],
                        [x0 + t, y0 + b],
                        [x0, y0 + b],
                    ]),
                    holes: Vec::new(),
                }
            }
            Section::IBeam { h, b, tw, tf } => {
                let (x, y, w) = (0.5 * b, 0.5 * h, 0.5 * tw);
                Profile {
                    outer: polygon(&[
                        [-x, -y],
                        [x, -y],
                        [x, -y + tf],
                        [w, -y + tf],
                        [w, y - tf],
                        [x, y - tf],
                        [x, y],
                        [-x, y],
                        [-x, y - tf],
                        [-w, y - tf],
                        [-w, -y + tf],
                        [-x, -y + tf],
                    ]),
                    holes: Vec::new(),
                }
            }
            Section::Flat { w, t } => {
                let (x, y) = (0.5 * w, 0.5 * t);
                Profile {
                    outer: polygon(&[[-x, -y], [x, -y], [x, y], [-x, y]]),
                    holes: Vec::new(),
                }
            }
        }
    }

    /// The section's area.
    pub fn area(&self) -> f64 {
        let p = self.profile();
        p.outer.signed_area().abs() - p.holes.iter().map(|h| h.signed_area().abs()).sum::<f64>()
    }

    /// Points round the outside of the section (corners, or the circle sampled).
    fn outline(&self) -> Vec<[f64; 2]> {
        match *self {
            Section::RoundTube { d, .. } => (0..64)
                .map(|k| {
                    let a = k as f64 * std::f64::consts::TAU / 64.0;
                    [0.5 * d * a.cos(), 0.5 * d * a.sin()]
                })
                .collect(),
            _ => self
                .profile()
                .outer
                .segs
                .iter()
                .map(|s| s.start())
                .collect(),
        }
    }

    /// How far the section reaches from its centre.
    fn reach(&self) -> f64 {
        self.outline()
            .iter()
            .map(|p| p[0].hypot(p[1]))
            .fold(0.0, f64::max)
    }
}

/// How a member ends: square, or cut by the plane through `at` with normal `normal`, the
/// member kept on the side the normal points away from.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum End {
    Square,
    Cut { at: Vec3, normal: Vec3 },
}

/// One member of a frame.
#[derive(Clone, Debug)]
pub struct Member {
    pub part: Part,
    pub from: Vec3,
    pub to: Vec3,
    /// Length from end to end at the longest edge.
    pub length: f64,
    /// Each end's cut from square (degrees; 0 square).
    pub angles: [f64; 2],
    /// Whether three or more members meet at the end (left square, to be fitted by hand).
    pub crowded: [bool; 2],
}

/// The frame a member's section is drawn in: z along the member, y up (as near `up` as square
/// to it allows), x = y × z.
fn member_frame(from: Vec3, dir: Vec3, up: Vec3) -> Frame {
    let mut y = up - dir * up.dot(dir);
    if y.length() < 1e-9 {
        // a member along `up`: any other direction across it
        let other = if dir.x.abs() < 0.9 {
            Vec3::new(1.0, 0.0, 0.0)
        } else {
            Vec3::new(0.0, 1.0, 0.0)
        };
        y = other - dir * other.dot(dir);
    }
    let y = y * (1.0 / y.length());
    Frame::new(from, dir, y.cross(dir))
}

/// The part of `part` on the side of the plane through `at` that `normal` points away from.
fn keep_behind(part: &Part, at: Vec3, normal: Vec3, size: f64) -> Result<Part, String> {
    let n = normal * (1.0 / normal.length());
    // a box `size` big with one face on the plane, reaching away from the normal
    let x = if n.x.abs() < 0.9 {
        Vec3::new(1.0, 0.0, 0.0)
    } else {
        Vec3::new(0.0, 1.0, 0.0)
    };
    let frame = Frame::new(at, n * -1.0, x);
    let corner = Frame {
        o: frame.at(-0.5 * size, -0.5 * size, 0.0),
        ..frame
    };
    let half =
        box_part(size, size, size).transformed(&Xform::from_frames(&Frame::world(), &corner));
    boolean(part, &half, BoolOp::Intersect).map_err(|e| format!("end cut failed: {e:?}"))
}

/// A member of `section` from `from` to `to`, its section's y towards `up`, ended as `ends`
/// say.
pub fn member(
    section: &Section,
    from: Vec3,
    to: Vec3,
    up: Vec3,
    ends: [End; 2],
) -> Result<Part, String> {
    let along = to - from;
    let len = along.length();
    if len < 1e-9 {
        return Err("a member of no length".into());
    }
    let dir = along * (1.0 / len);
    let reach = section.reach();
    // room past each cut end for the plane to cut through the whole section
    let extra = |e: &End| match e {
        End::Square => 0.0,
        End::Cut { normal, .. } => {
            let c = (normal.dot(dir).abs() / normal.length()).clamp(0.05, 1.0);
            reach * (1.0 - c * c).sqrt() / c + 1.0
        }
    };
    let (e0, e1) = (extra(&ends[0]), extra(&ends[1]));
    let frame = member_frame(from - dir * e0, dir, up);
    let mut part = extrude(&section.profile(), &frame, len + e0 + e1)
        .map_err(|e| format!("section: {e:?}"))?;
    let size = 4.0 * (len + e0 + e1 + 2.0 * reach);
    for e in &ends {
        if let End::Cut { at, normal } = e {
            part = keep_behind(&part, *at, *normal, size)?;
        }
    }
    part.name = "member".into();
    Ok(part)
}

/// A member planned: its line, how it ends, its long-edge length, its end cuts from square
/// (degrees) and whether three or more members meet at each end.
#[derive(Clone, Debug, PartialEq)]
pub struct Plan {
    pub from: Vec3,
    pub to: Vec3,
    pub ends: [End; 2],
    pub length: f64,
    pub angles: [f64; 2],
    pub crowded: [bool; 2],
    /// Whether the end met another member's side (a rail between posts) and was cut back to
    /// that member's face.
    pub abuts: [bool; 2],
}

/// How the members along `lines` (each a member, sections towards `up`) end: the ends two
/// members share are mitred, the rest square (three or more members at a point are left square
/// and marked crowded); an end on another member's line between its ends (a T) is cut back to
/// that member's face, square. Cheap: no solids are made.
pub fn plan(lines: &[[Vec3; 2]], section: &Section, up: Vec3) -> Result<Vec<Plan>, String> {
    let size = lines
        .iter()
        .flatten()
        .fold(0.0f64, |m, p| m.max(p.length()))
        .max(1.0);
    let tol = size * 1e-7;
    let outline = section.outline();
    lines
        .iter()
        .enumerate()
        .map(|(i, &[a, b])| {
            let len = (b - a).length();
            if len < tol {
                return Err(format!("line {} has no length", i + 1));
            }
            let dir = (b - a) * (1.0 / len);
            let frame = member_frame(a, dir, up);
            let mut ends = [End::Square; 2];
            let mut angles = [0.0; 2];
            let mut crowded = [false; 2];
            let mut abuts = [false; 2];
            let mut back = [0.0; 2];
            let mut over = [0.0; 2];
            for (k, p) in [a, b].into_iter().enumerate() {
                // this member's direction into the joint
                let into = if k == 1 { dir } else { dir * -1.0 };
                let others: Vec<Vec3> = lines
                    .iter()
                    .enumerate()
                    .filter(|(j, _)| *j != i)
                    .filter_map(|(_, &[c, d])| {
                        let l = (d - c).length();
                        if (c - p).length() < tol {
                            Some((d - c) * (1.0 / l))
                        } else if (d - p).length() < tol {
                            Some((c - d) * (1.0 / l))
                        } else {
                            None
                        }
                    })
                    .collect();
                match others[..] {
                    [away] => {
                        let cos = into.dot(away);
                        if cos.abs() < 1.0 - 1e-9 {
                            let n = (into + away) * (1.0 / (into + away).length());
                            ends[k] = End::Cut { at: p, normal: n };
                            // the cut's tilt from square, and how far the long edge reaches
                            // past the joint
                            angles[k] = n.dot(into).clamp(-1.0, 1.0).acos().to_degrees();
                            over[k] = outline
                                .iter()
                                .map(|q| {
                                    let off = frame.x * q[0] + frame.y * q[1];
                                    -off.dot(n) / n.dot(into)
                                })
                                .fold(f64::MIN, f64::max);
                        }
                    }
                    [] => {
                        // on another member's line between its ends: back to its face
                        let side = lines.iter().enumerate().find_map(|(j, &[c, d])| {
                            if j == i {
                                return None;
                            }
                            let l = (d - c).length();
                            let along = (d - c) * (1.0 / l);
                            let t = (p - c).dot(along);
                            let off = p - c - along * t;
                            (t > tol
                                && t < l - tol
                                && off.length() < tol
                                && into.dot(along).abs() < 1.0 - 1e-6)
                                .then_some((c, along))
                        });
                        if let Some((c, along)) = side {
                            let other = member_frame(c, along, up);
                            back[k] = outline
                                .iter()
                                .map(|q| (other.x * q[0] + other.y * q[1]).dot(into * -1.0))
                                .fold(0.0f64, f64::max);
                            abuts[k] = true;
                        }
                    }
                    _ => crowded[k] = true,
                }
            }
            let (from, to) = (a + dir * back[0], b - dir * back[1]);
            if (to - from).dot(dir) < tol {
                return Err(format!(
                    "line {} is shorter than the members it runs between",
                    i + 1
                ));
            }
            Ok(Plan {
                from,
                to,
                ends,
                length: (to - from).length() + over[0].max(0.0) + over[1].max(0.0),
                angles,
                crowded,
                abuts,
            })
        })
        .collect()
}

/// The members of a frame along `lines`, as [`plan`] ends them, made solid.
pub fn frame(lines: &[[Vec3; 2]], section: &Section, up: Vec3) -> Result<Vec<Member>, String> {
    plan(lines, section, up)?
        .into_iter()
        .map(|p| {
            Ok(Member {
                part: member(section, p.from, p.to, up, p.ends)?,
                from: p.from,
                to: p.to,
                length: p.length,
                angles: p.angles,
                crowded: p.crowded,
            })
        })
        .collect()
}

/// One line of a cut list: how many members of `length` with end cuts `angles`.
#[derive(Clone, Debug, PartialEq)]
pub struct CutItem {
    pub count: usize,
    pub length: f64,
    pub angles: [f64; 2],
}

/// The members (each its long-edge length and end cuts, as [`Plan`] and [`Member`] give them)
/// grouped by length (to 0.1 mm) and end cuts (to 0.1°, either way round), longest first.
pub fn cut_list(members: &[(f64, [f64; 2])]) -> Vec<CutItem> {
    let mut items: Vec<CutItem> = Vec::new();
    for &(length, angles) in members {
        let mut a = angles;
        if a[0] > a[1] {
            a.swap(0, 1);
        }
        let key = |x: f64, step: f64| (x / step).round();
        match items.iter_mut().find(|c| {
            key(c.length, 0.1) == key(length, 0.1)
                && key(c.angles[0], 0.1) == key(a[0], 0.1)
                && key(c.angles[1], 0.1) == key(a[1], 0.1)
        }) {
            Some(c) => c.count += 1,
            None => items.push(CutItem {
                count: 1,
                length,
                angles: a,
            }),
        }
    }
    items.sort_by(|a, b| b.length.total_cmp(&a.length));
    items
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tess::{tessellate_part, TessParams};

    fn volume(p: &Part) -> f64 {
        let (mut m, _) = tessellate_part(p, &TessParams::for_part(p));
        m.weld(1e-6);
        assert!(m.is_watertight(), "member not closed");
        m.signed_volume()
    }

    #[test]
    fn a_rectangular_frame_is_mitred_at_its_corners() {
        // centre lines 400 × 300, square tube 40 × 40 × 3
        let c = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(400.0, 0.0, 0.0),
            Vec3::new(400.0, 300.0, 0.0),
            Vec3::new(0.0, 300.0, 0.0),
        ];
        let lines: Vec<[Vec3; 2]> = (0..4).map(|i| [c[i], c[(i + 1) % 4]]).collect();
        let s = Section::RectTube {
            w: 40.0,
            h: 40.0,
            t: 3.0,
        };
        let up = Vec3::new(0.0, 0.0, 1.0);
        let members = frame(&lines, &s, up).unwrap();
        assert_eq!(members.len(), 4);
        for m in &members {
            for a in m.angles {
                assert!((a - 45.0).abs() < 1e-9, "{:?}", m.angles);
            }
            assert!(!m.crowded[0] && !m.crowded[1]);
        }
        let list = cut_list(
            &members
                .iter()
                .map(|m| (m.length, m.angles))
                .collect::<Vec<_>>(),
        );
        // the plan alone says the same, without the solids
        let planned = plan(&lines, &s, up).unwrap();
        assert!(planned
            .iter()
            .zip(&members)
            .all(|(p, m)| p.length == m.length));
        assert_eq!(list.len(), 2, "{list:?}");
        assert_eq!((list[0].count, list[1].count), (2, 2));
        assert!((list[0].length - 440.0).abs() < 1e-9 && (list[1].length - 340.0).abs() < 1e-9);
        // a cut through the centre line keeps the area times the centre line's length
        let total: f64 = members.iter().map(|m| volume(&m.part)).sum();
        let want = s.area() * 1400.0;
        assert!((s.area() - 444.0).abs() < 1e-9);
        assert!((total - want).abs() < 1e-3 * want, "{total} vs {want}");
        // the top member's long edge spans the whole 440, its short one 360
        let top = &members[0].part;
        let (m, _) = tessellate_part(top, &TessParams::for_part(top));
        let (lo, hi) = m.bounds().unwrap();
        assert!((hi.x - lo.x - 440.0).abs() < 1e-6, "{lo:?} {hi:?}");
    }

    #[test]
    fn a_rail_between_posts_is_cut_back_to_their_faces() {
        let s = Section::RectTube {
            w: 40.0,
            h: 40.0,
            t: 3.0,
        };
        let up = Vec3::new(0.0, 1.0, 0.0);
        let lines = [
            [Vec3::ZERO, Vec3::new(0.0, 0.0, 600.0)],
            [Vec3::new(500.0, 0.0, 0.0), Vec3::new(500.0, 0.0, 600.0)],
            [Vec3::new(0.0, 0.0, 300.0), Vec3::new(500.0, 0.0, 300.0)],
        ];
        let p = plan(&lines, &s, up).unwrap();
        assert_eq!(p[2].abuts, [true, true]);
        assert!((p[2].length - 460.0).abs() < 1e-9, "{}", p[2].length);
        assert!((p[2].from.x - 20.0).abs() < 1e-9 && (p[2].to.x - 480.0).abs() < 1e-9);
        // the posts run on, whole
        assert_eq!((p[0].abuts, p[0].length), ([false, false], 600.0));
        let members = frame(&lines, &s, up).unwrap();
        // the rail meets the posts' faces without overlapping them
        let total: f64 = members.iter().map(|m| volume(&m.part)).sum();
        let want = s.area() * (600.0 + 600.0 + 460.0);
        assert!((total - want).abs() < 1e-3 * want, "{total} vs {want}");
    }

    #[test]
    fn every_section_closes_mitred_at_a_corner() {
        let up = Vec3::new(0.0, 0.0, 1.0);
        let lines = [
            [Vec3::ZERO, Vec3::new(300.0, 0.0, 0.0)],
            [Vec3::new(300.0, 0.0, 0.0), Vec3::new(300.0, 200.0, 0.0)],
        ];
        for s in [
            Section::RoundTube { d: 48.3, t: 3.2 },
            Section::Angle {
                a: 40.0,
                b: 40.0,
                t: 4.0,
            },
            Section::IBeam {
                h: 100.0,
                b: 55.0,
                tw: 4.1,
                tf: 5.7,
            },
            Section::Flat { w: 40.0, t: 8.0 },
        ] {
            let members = frame(&lines, &s, up).unwrap();
            let total: f64 = members.iter().map(|m| volume(&m.part)).sum();
            for m in &members {
                assert!(m.angles.iter().any(|a| (a - 45.0).abs() < 1e-9));
            }
            // symmetric about the bend: the cut through the centre keeps area × centre line;
            // the angle's corner sits off its middle, so only closure is checked for it
            if !matches!(s, Section::Angle { .. }) {
                // (a round tube's tessellated circles fall short by their chords)
                let tol = if matches!(s, Section::RoundTube { .. }) {
                    1e-2
                } else {
                    5e-3
                };
                let want = s.area() * 500.0;
                assert!(
                    (total - want).abs() < tol * want,
                    "{s:?}: {total} vs {want}"
                );
            }
        }
    }

    #[test]
    fn three_members_at_a_point_stay_square_and_sections_build() {
        let o = Vec3::ZERO;
        let lines = [
            [o, Vec3::new(200.0, 0.0, 0.0)],
            [o, Vec3::new(-150.0, 0.0, 0.0)],
            [o, Vec3::new(0.0, 0.0, 120.0)],
        ];
        let up = Vec3::new(0.0, 1.0, 0.0);
        for s in [
            Section::RoundTube { d: 48.3, t: 3.2 },
            Section::Angle {
                a: 40.0,
                b: 40.0,
                t: 4.0,
            },
            Section::IBeam {
                h: 100.0,
                b: 55.0,
                tw: 4.1,
                tf: 5.7,
            },
            Section::Flat { w: 40.0, t: 8.0 },
        ] {
            let members = frame(&lines, &s, up).unwrap();
            for (m, line) in members.iter().zip(&lines) {
                assert!(m.crowded[0] && !m.crowded[1]);
                assert_eq!(m.angles, [0.0, 0.0]);
                let len = (line[1] - line[0]).length();
                assert!((m.length - len).abs() < 1e-9);
                let v = volume(&m.part);
                // (the tessellated circle of a round tube falls short of it by its chords)
                assert!(
                    (v - s.area() * len).abs() < 5e-3 * v,
                    "{s:?}: {v} vs {}",
                    s.area() * len
                );
            }
        }
        assert!(frame(&[[o, o]], &Section::Flat { w: 1.0, t: 1.0 }, up).is_err());
    }
}
