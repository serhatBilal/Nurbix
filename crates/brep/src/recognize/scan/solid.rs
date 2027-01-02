//! The solid of a scanned part: its mesh's corners put on the surfaces its faces were found to
//! be, and where faces meet on both, and then made a solid as an exact mesh is.

use super::Regions;
use crate::recognize::border::corner;
use crate::recognize::fit::Kind;
use crate::recognize::segment::{borders, Mesh, Segments, NONE};
use crate::recognize::{build, Recognized, Trouble};
use crate::tess::{tessellate_part, TessParams};
use crate::topo::Part;
use nurbix_mesh::tree::Tree;
use nurbix_nurbs::work::checkpoint;
use nurbix_nurbs::Vec3;
use rayon::prelude::*;
use std::collections::{BTreeMap, BTreeSet};

/// What became of a scan.
#[derive(Clone, Debug, Default)]
pub struct Made {
    pub part: Part,
    pub count: Recognized,
    /// The faces left as the triangles they were measured as: the freeform ones,
    pub free: usize,
    /// narrow ones between faces that do not meet,
    pub strips: usize,
    /// and those of a known surface whose borders could not be drawn, by their number.
    pub given_up: Vec<u32>,
    /// How far the points of the scan's mesh lie from the solid: as their root mean square,
    /// ninety-five of a hundred of them at most, and the farthest.
    pub off: [f64; 3],
}

/// The faces of the triangles, those triangles that stick out into another face given to it, so that borders
/// run without teeth, and each face is one sheet at every corner.
pub(crate) fn tidied(m: &Mesh, of: &[u32]) -> Vec<u32> {
    let mut of = of.to_vec();
    for _ in 0..30 {
        let mut changed = 0;
        for t in 0..m.t.len() as u32 {
            let own = of[t as usize];
            let mut others = [NONE; 3];
            let mut n = 0;
            for (s, _) in m.beside(t) {
                if of[s as usize] != own {
                    others[n] = of[s as usize];
                    n += 1;
                }
            }
            if n >= 2 {
                // (to the one it has two sides with, else to either)
                let to = if n == 3 && others[1] == others[2] {
                    others[1]
                } else {
                    others[0]
                };
                let two = (n == 2 && others[0] == others[1])
                    || n == 3
                        && (others[0] == others[1]
                            || others[1] == others[2]
                            || others[0] == others[2]);
                if two || n == 3 {
                    of[t as usize] = to;
                    changed += 1;
                }
            }
        }
        // a face that comes twice to one corner: its smaller fan there to the next face
        let mut at: Vec<Vec<u32>> = vec![Vec::new(); m.v.len()];
        for (t, c) in m.t.iter().enumerate() {
            c.iter().for_each(|c| at[*c as usize].push(t as u32));
        }
        for here in &at {
            let tags: BTreeSet<u32> = here.iter().map(|t| of[*t as usize]).collect();
            if tags.len() < 2 {
                continue;
            }
            for g in tags {
                let own: Vec<u32> = here
                    .iter()
                    .copied()
                    .filter(|t| of[*t as usize] == g)
                    .collect();
                let mut fans: Vec<Vec<u32>> = Vec::new();
                let mut left: BTreeSet<u32> = own.iter().copied().collect();
                while let Some(first) = left.pop_first() {
                    let mut fan = vec![first];
                    let mut k = 0;
                    while k < fan.len() {
                        for (s, _) in m.beside(fan[k]) {
                            if left.remove(&s) {
                                fan.push(s);
                            }
                        }
                        k += 1;
                    }
                    fans.push(fan);
                }
                if fans.len() < 2 {
                    continue;
                }
                fans.sort_by_key(|f| std::cmp::Reverse(f.len()));
                for t in fans[1..].iter().flatten() {
                    let next = m.beside(*t).map(|s| of[s.0 as usize]).find(|h| *h != g);
                    if let Some(h) = next {
                        of[*t as usize] = h;
                        changed += 1;
                    }
                }
            }
        }
        if changed == 0 {
            break;
        }
    }
    of
}

/// The face `g`, one without a border, parted into itself and a new one.
fn halved(m: &Mesh, tags: &[u32], g: u32) -> Option<Vec<u32>> {
    let all: Vec<u32> = (0..tags.len() as u32)
        .filter(|t| tags[*t as usize] == g)
        .collect();
    let new = tags.iter().max()? + 1;
    let mut out = tags.to_vec();
    let mut line = vec![*all.first()?];
    out[line[0] as usize] = new;
    let mut k = 0;
    while k < line.len() && 2 * line.len() < all.len() {
        for (s, _) in m.beside(line[k]) {
            if out[s as usize] == g {
                out[s as usize] = new;
                line.push(s);
            }
        }
        k += 1;
    }
    let out = tidied(m, &out);
    let has = |g: u32| out.contains(&g);
    (has(g) && has(new)).then_some(out)
}

/// `p` put on the surface.
fn onto(k: &Kind, p: Vec3) -> Vec3 {
    let mut q = p;
    for _ in 0..3 {
        q = q - k.normal(q) * k.off(q);
    }
    q
}

/// The points of a border one after the other: those of a mesh go to and fro along it.
pub(in crate::recognize) fn in_order(points: &[Vec3], side: f64) -> Vec<Vec3> {
    let n = points.len();
    let (first, last) = (points[0], points[n - 1]);
    if n < 3 {
        return points.to_vec();
    }
    let ring = (first - last).length() == 0.0;
    let even = |i: usize| -> Vec3 {
        let (mut sum, mut count) = (Vec3::ZERO, 0.0);
        for d in -3i64..=3 {
            let k = i as i64 + d;
            let k = match ring {
                true => k.rem_euclid(n as i64 - 1),
                false => k.clamp(0, n as i64 - 1),
            };
            sum += points[k as usize];
            count += 1.0;
        }
        sum * (1.0 / count)
    };
    let smooth: Vec<Vec3> = (0..n).map(even).collect();
    let way = |i: usize| {
        let (a, b) = match ring {
            true => ((i + n - 2) % (n - 1), (i + 1) % (n - 1)),
            false => (i.saturating_sub(1), (i + 1).min(n - 1)),
        };
        let d = smooth[b] - smooth[a];
        d * (1.0 / d.length().max(1e-300))
    };
    let on = |from: Vec3, to: Vec3, way: Vec3| {
        let d = to - from;
        d.length() > 0.5 * side && d.dot(way) > 0.5 * d.length()
    };
    let mut kept = vec![first];
    for (i, p) in points.iter().enumerate().take(n - 1).skip(1) {
        if on(kept[kept.len() - 1], *p, way(i)) {
            kept.push(*p);
        }
    }
    while kept.len() > 1 && !on(kept[kept.len() - 1], last, way(n - 1)) {
        kept.pop();
    }
    kept.push(last);
    if ring && kept.len() < 4 {
        return points.to_vec();
    }
    kept
}

/// The faces at each corner.
fn met(m: &Mesh, tags: &[u32]) -> Vec<Vec<u32>> {
    let mut at: Vec<Vec<u32>> = vec![Vec::new(); m.v.len()];
    for (t, g) in m.t.iter().zip(tags) {
        for &c in t {
            if !at[c as usize].contains(g) {
                at[c as usize].push(*g);
            }
        }
    }
    at
}

impl Regions {
    /// The corner `p` put on all the surfaces it is on.
    fn placed(&self, p: Vec3, on: &[&Kind]) -> Vec3 {
        match on {
            [] => p,
            [k] => onto(k, p),
            _ => corner(p, on, self.reach()),
        }
    }

    /// Where two faces are beside each other in the mesh but their surfaces do not meet there,
    /// something narrow is between them: its triangles made faces of their own, numbered after
    /// the others. How many there are.
    fn strips(&self, m: &Mesh, tags: &mut Vec<u32>) -> u32 {
        let first = self.faces.len() as u32;
        let was = tags.clone();
        let shape = |g: u32| self.faces.get(g as usize).and_then(|f| f.shape);
        for _ in 0..4 {
            let at = met(m, tags);
            let apart = |v: u32| {
                let here: Vec<Kind> = at[v as usize].iter().filter_map(|g| shape(*g)).collect();
                if here.len() < 2 {
                    return false;
                }
                let on: Vec<&Kind> = here.iter().collect();
                let q = self.placed(m.v[v as usize], &on);
                on.iter()
                    .any(|k| k.off(q).abs() > self.tol + 0.3 * self.side)
            };
            let bad: Vec<bool> = (0..m.v.len() as u32).map(apart).collect();
            let mut own: Vec<u32> = (0..m.t.len() as u32)
                .filter(|t| {
                    tags[*t as usize] < first && m.t[*t as usize].iter().any(|c| bad[*c as usize])
                })
                .collect();
            if own.is_empty() {
                break;
            }
            // (and what beside them does not lie on its face either)
            let mut k = 0;
            let mut seen: BTreeSet<u32> = own.iter().copied().collect();
            while k < own.len() {
                for (s, _) in m.beside(own[k]) {
                    let g = tags[s as usize];
                    let off = shape(g).map_or(0.0, |f| f.off(m.facets[s as usize].mid).abs());
                    if off > 0.2 * self.side + self.tol && seen.insert(s) {
                        own.push(s);
                    }
                }
                k += 1;
            }
            own.iter().for_each(|t| tags[*t as usize] = first);
            *tags = tidied(m, tags);
        }
        // each that hangs together a face
        let mut many = 0;
        let mut done = vec![false; m.t.len()];
        for t in 0..m.t.len() as u32 {
            if tags[t as usize] != first || done[t as usize] {
                continue;
            }
            done[t as usize] = true;
            let mut all = vec![t];
            let mut k = 0;
            while k < all.len() {
                for (s, _) in m.beside(all[k]) {
                    if tags[s as usize] == first && !done[s as usize] {
                        done[s as usize] = true;
                        all.push(s);
                    }
                }
                k += 1;
            }
            // (a few triangles are none)
            let name = if all.len() < 16 { NONE } else { first + many };
            all.iter().for_each(|t| tags[*t as usize] = name);
            many += u32::from(name != NONE);
        }
        for (g, was) in tags.iter_mut().zip(was) {
            if *g == NONE {
                *g = was;
            }
        }
        *tags = tidied(m, tags);
        many
    }

    /// Faces that are left no width once their corners are put where the faces meet, given to the
    /// face beside them; and faces beside each other that are on one surface after all made one.
    fn slivers(&self, m: &Mesh, tags: &mut Vec<u32>) {
        let shape = |g: u32| self.faces.get(g as usize).and_then(|f| f.shape);
        for _ in 0..4 {
            let at = met(m, tags);
            let v: Vec<Vec3> = (m.v.iter().zip(&at))
                .map(|(p, here)| {
                    let known: Vec<Kind> = here.iter().filter_map(|g| shape(*g)).collect();
                    self.placed(*p, &known.iter().collect::<Vec<_>>())
                })
                .collect();
            let mut new = tags.clone();
            let mut done = vec![false; m.t.len()];
            for t in 0..m.t.len() as u32 {
                if done[t as usize] {
                    continue;
                }
                done[t as usize] = true;
                let g = tags[t as usize];
                let (mut all, mut k) = (vec![t], 0);
                let (mut area, mut round) = (0.0, 0.0);
                let mut by: BTreeMap<u32, f64> = BTreeMap::new();
                while k < all.len() {
                    let tri = m.t[all[k] as usize];
                    let [a, b, c] = tri.map(|i| v[i as usize]);
                    area += 0.5 * (b - a).cross(c - a).length();
                    for (s, _) in m.beside(all[k]) {
                        if tags[s as usize] == g {
                            if !done[s as usize] {
                                done[s as usize] = true;
                                all.push(s);
                            }
                            continue;
                        }
                        let both = tri.iter().filter(|i| m.t[s as usize].contains(i));
                        let ends: Vec<Vec3> = both.map(|i| v[*i as usize]).collect();
                        if let [a, b] = ends[..] {
                            round += (a - b).length();
                            *by.entry(tags[s as usize]).or_default() += (a - b).length();
                        }
                    }
                    k += 1;
                }
                if crate::recognize::traced() && 2.0 * area < 2.0 * self.side * round {
                    eprintln!("thin face {g}: {} triangles, {:.2} wide, {round:.1} round, beside {by:?}, side {:.2} at {:?}", all.len(), 2.0 * area / round, self.side, m.v[m.t[all[0] as usize][0] as usize]);
                }
                let most = by.iter().max_by(|a, b| a.1.total_cmp(b.1)).map(|x| *x.0);
                if let Some(to) = most.filter(|_| 2.0 * area < 0.7 * self.side * round) {
                    all.iter().for_each(|t| new[*t as usize] = to);
                }
            }
            // (a face's corners are on the other's surface)
            let mut pairs: BTreeSet<(u32, u32)> = BTreeSet::new();
            for t in 0..m.t.len() as u32 {
                let g = new[t as usize];
                let beside = m.beside(t).map(|(s, _)| new[s as usize]);
                pairs.extend(beside.filter(|h| *h != g).map(|h| (g, h)));
            }
            let mut count: BTreeMap<u32, usize> = BTreeMap::new();
            new.iter().for_each(|g| *count.entry(*g).or_default() += 1);
            for (small, big) in pairs {
                let (Some(a), Some(b)) = (shape(small), shape(big)) else {
                    continue;
                };
                let (few, many) = (count[&small], count[&big]);
                if std::mem::discriminant(&a) != std::mem::discriminant(&b)
                    || (few, small) > (many, big)
                {
                    continue;
                }
                let of = (0..m.t.len()).filter(|t| new[*t] == small);
                let corners = of.flat_map(|t| m.t[t]).map(|c| v[c as usize]);
                let mut any = false;
                let same = { corners }.all(|p| {
                    any = true;
                    b.off(p).abs() < 0.3 * self.tol
                });
                if any && same {
                    new.iter_mut()
                        .filter(|g| **g == small)
                        .for_each(|g| *g = big);
                }
            }
            if new == *tags {
                break;
            }
            *tags = tidied(m, &new);
        }
    }

    /// How far the mesh's corners lie from `part`, and which of them lie farther than a corner
    /// may be moved.
    fn off(&self, part: &Part) -> ([f64; 3], Vec<u32>) {
        let mut fine = TessParams::for_part(part);
        fine.deflection = fine.deflection.min(0.1 * self.tol.max(0.05 * self.side));
        let (mesh, _) = tessellate_part(part, &fine);
        checkpoint();
        let tree = Tree::new(&mesh);
        let v = &self.mesh.vertices;
        let step = v.len().div_ceil(60_000).max(1);
        let each: Vec<(f64, u32)> = (v.par_iter().enumerate().step_by(step))
            .filter_map(|(i, p)| {
                let mut within = 4.0 * self.side;
                for _ in 0..8 {
                    let near = tree.near(*p, 0.0, within);
                    if let Some(d) = near.iter().map(|n| n.0).min_by(f64::total_cmp) {
                        return Some((d, i as u32));
                    }
                    within *= 4.0;
                }
                None
            })
            .collect();
        let far = self.tol + 0.5 * self.side;
        let out = each.iter().filter(|e| e.0 > far).map(|e| e.1).collect();
        let mut all: Vec<f64> = each.iter().map(|e| e.0).collect();
        all.sort_by(f64::total_cmp);
        let sum: f64 = all.iter().map(|d| d * d).sum();
        let at = |f: f64| {
            let i = (all.len() as f64 * f) as usize;
            all.get(i.min(all.len().saturating_sub(1)))
                .copied()
                .unwrap_or(0.0)
        };
        let rms = (sum / all.len().max(1) as f64).sqrt();
        ([rms, at(0.95), at(1.0)], out)
    }

    /// How far a corner of the mesh may be moved to where its surfaces meet.
    fn reach(&self) -> f64 {
        2.5 * self.side + 2.0 * self.tol
    }

    /// The part as a solid. Its mesh must be closed.
    pub fn solid(&self, name: &str) -> Result<Made, String> {
        let side = self.side;
        let first = Mesh::new(&self.mesh.vertices, &self.mesh.triangles);
        if first.t.len() != self.of.len()
            || (0..first.t.len() as u32).any(|t| first.beside(t).count() < 3)
        {
            return Err("the mesh is open: close its holes first".into());
        }
        let mut tags = tidied(&first, &self.of);
        let known = self.faces.len() as u32;
        let strips = self.strips(&first, &mut tags);
        self.slivers(&first, &mut tags);
        checkpoint();
        let mut loose: BTreeSet<u32> = (self.faces.iter().enumerate())
            .filter(|(_, f)| f.shape.is_none())
            .map(|(g, _)| g as u32)
            .chain(known..known + strips)
            .collect();
        let any = Kind::Plane {
            n: Vec3::new(0.0, 0.0, 1.0),
            o: Vec3::ZERO,
        };
        let mut kinds: Vec<Kind> = self.faces.iter().map(|f| f.shape.unwrap_or(any)).collect();
        kinds.resize((known + strips) as usize, any);
        let mut corners = met(&first, &tags);
        let size = {
            let (lo, hi) = self.mesh.bounds().unwrap_or_default();
            (hi - lo).length()
        };
        let far = self
            .mesh
            .vertices
            .iter()
            .map(|p| p.length())
            .fold(0.0, f64::max);
        let tol = 0.5 * self.tol;
        let fine = (1e-9 * far.max(size)).min(0.01 * tol);
        let mut rough: BTreeSet<(u32, u32)> = BTreeSet::new();
        for _ in 0..80 {
            checkpoint();
            // the corners put on the surfaces they are on
            let vertices: Vec<Vec3> = (first.v.iter().zip(&corners))
                .map(|(p, here)| {
                    let known: Vec<&Kind> = (here.iter())
                        .filter(|g| !loose.contains(g))
                        .map(|g| &kinds[*g as usize])
                        .collect();
                    self.placed(*p, &known)
                })
                .collect();
            let mesh = Mesh::new(&vertices, &first.t);
            let segments = Segments {
                tags: tags.clone(),
                kinds: kinds.clone(),
                facet: (0..kinds.len() as u32)
                    .map(|g| loose.contains(&g))
                    .collect(),
            };
            let made = match mesh.t.len() == tags.len() {
                true => build(&mesh, &segments, &rough, name, tol, fine, size, Some(side)),
                false => Err(Trouble::of("corners that fell together", [])),
            };
            let Trouble { why, mut bad, at } = match made {
                Ok((part, count)) => {
                    let (off, out) = self.off(&part);
                    // (a face many of whose own corners lie off the solid is not what was found)
                    let mut own = vec![[0usize; 2]; kinds.len()];
                    let one = |p: &[u32]| (p.len() == 1).then(|| p[0] as usize);
                    for g in corners.iter().filter_map(|h| one(h)) {
                        own[g][0] += 1;
                    }
                    for g in out.iter().filter_map(|p| one(&corners[*p as usize])) {
                        own[g][1] += 1;
                    }
                    let wrong = (0..own.len() as u32).filter(|g| {
                        let [all, out] = own[*g as usize];
                        out > 3 && 10 * out > all && !loose.contains(g)
                    });
                    let wrong: Vec<u32> = wrong.collect();
                    if !wrong.is_empty() {
                        loose.extend(wrong);
                        continue;
                    }
                    return Ok(Made {
                        off,
                        part,
                        count,
                        free: self.faces.iter().filter(|f| f.shape.is_none()).count(),
                        strips: strips as usize,
                        given_up: (loose.into_iter())
                            .filter(|g| {
                                let f = self.faces.get(*g as usize);
                                f.is_some_and(|f| f.shape.is_some())
                            })
                            .collect(),
                    });
                }
                Err(trouble) => trouble,
            };
            if crate::recognize::traced() {
                let show: Vec<_> = bad
                    .iter()
                    .take(6)
                    .map(|g| (*g, kinds[*g as usize]))
                    .collect();
                eprintln!("scan solid: {why}: {} {show:?} at {at:?}", bad.len());
            }
            // a lump of its own without any border: in halves
            let lump = bad
                .first()
                .filter(|g| why == "a closed face" && loose.contains(g));
            let halved = lump.and_then(|g| halved(&first, &tags, *g));
            if let Some(new) = halved {
                tags = new;
                loose.insert(kinds.len() as u32);
                kinds.push(any);
                corners = met(&first, &tags);
                continue;
            }
            // the borders in the way drawn through the mesh's corners, then the faces left loose
            let sides = borders(&mesh, &tags);
            let was = rough.len();
            rough.extend(at.iter().copied());
            if at.is_empty() {
                let of = sides.keys().filter(|s| bad.contains(&s.0));
                rough.extend(of.map(|&(g, h)| (g.min(h), g.max(h))));
            }
            if rough.len() > was {
                continue;
            }
            bad.retain(|g| !loose.contains(g));
            if bad.is_empty() {
                // (the smallest that is known)
                let last = (0..kinds.len() as u32).rev().find(|g| !loose.contains(g));
                bad.extend(last);
            }
            if bad.is_empty() {
                break;
            }
            loose.extend(bad);
        }
        Err("no solid can be made of these faces".into())
    }
}
