//! The products of a file as they are nested: parts and assemblies, each once, and where they
//! are in one another.
//!
//! Files place things in each other in their own ways, some mirrored or stretched on the way
//! ([`Nest`]); in the model a component is only ever moved and turned ([`Tree`]).
//! [`Nest::settle`] makes the one of the other.

use crate::topo::Part;
use crate::xform::Xform;
use nurbix_mesh::TriMesh;
use nurbix_nurbs::Vec3;
use std::collections::HashMap;

/// The products of a file and what each is made of.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Tree {
    pub products: Vec<Product>,
    /// Those that are part of no other.
    pub roots: Vec<usize>,
}

/// A part or an assembly: its solids (indices of parts) and the products in it.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Product {
    pub name: String,
    /// Its part number and what it is described as ("" where nothing is said).
    pub number: String,
    pub description: String,
    pub parts: Vec<usize>,
    pub kids: Vec<Use>,
}

/// A product in another: where it is there. The name is that of the occurrence, empty when it
/// has none of its own.
#[derive(Clone, Debug, PartialEq)]
pub struct Use {
    pub product: usize,
    pub name: String,
    pub xform: Xform,
}

/// More bodies than any file sensibly places (one that nests products over and over).
const MOST: usize = 1 << 20;

impl Tree {
    /// The parts met on the way through the tree with their places, each product's own before
    /// those of the products in it.
    fn placed(&self) -> Vec<(usize, Xform)> {
        let mut out = Vec::new();
        let mut todo: Vec<(usize, Xform)> = Vec::new();
        for &r in self.roots.iter().rev() {
            todo.push((r, Xform::IDENTITY));
        }
        while let Some((k, at)) = todo.pop() {
            let p = &self.products[k];
            out.extend(p.parts.iter().map(|&i| (i, at)));
            let kids = p.kids.iter().rev();
            todo.extend(kids.map(|u| (u.product, u.xform.then(&at))));
        }
        out
    }
}

/// A linear map and a shift: how a file may put one thing in another.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Affine {
    /// By rows; it works on column vectors.
    pub m: [[f64; 3]; 3],
    pub t: Vec3,
}

impl From<&Xform> for Affine {
    fn from(x: &Xform) -> Self {
        Affine {
            m: x.r.map(|row| row.map(|v| v * x.s)),
            t: x.t,
        }
    }
}

impl Affine {
    pub const IDENTITY: Affine = Affine {
        m: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        t: Vec3::ZERO,
    };

    fn diagonal(d: [f64; 3]) -> Affine {
        let mut a = Affine::IDENTITY;
        for (i, v) in d.into_iter().enumerate() {
            a.m[i][i] = v;
        }
        a
    }

    fn vector(&self, v: Vec3) -> Vec3 {
        let row = |r: &[f64; 3]| r[0] * v.x + r[1] * v.y + r[2] * v.z;
        Vec3::new(row(&self.m[0]), row(&self.m[1]), row(&self.m[2]))
    }

    pub fn point(&self, p: Vec3) -> Vec3 {
        self.vector(p) + self.t
    }

    /// `self` first, then `other`.
    pub fn then(&self, other: &Affine) -> Affine {
        let mut m = [[0.0; 3]; 3];
        for (i, row) in m.iter_mut().enumerate() {
            for (j, v) in row.iter_mut().enumerate() {
                *v = (0..3).map(|k| other.m[i][k] * self.m[k][j]).sum();
            }
        }
        Affine {
            m,
            t: other.point(self.t),
        }
    }

    fn column(&self, j: usize) -> Vec3 {
        Vec3::new(self.m[0][j], self.m[1][j], self.m[2][j])
    }

    fn determinant(&self) -> f64 {
        self.column(0).cross(self.column(1)).dot(self.column(2))
    }

    /// How many times larger it makes everything, where that is the same every way.
    fn scale(&self) -> Option<f64> {
        let s = self.determinant().abs().cbrt();
        let c = [0, 1, 2].map(|j| self.column(j));
        let even = s > 1e-12
            && s.is_finite()
            && (0..3).all(|i| {
                (0..=i).all(|j| {
                    let want = if i == j { 1.0 } else { 0.0 };
                    (c[i].dot(c[j]) / (s * s) - want).abs() < 1e-6
                })
            });
        even.then_some(if (s - 1.0).abs() < 1e-7 { 1.0 } else { s })
    }

    /// What it does to a shape, and the move that then puts it in its place.
    fn split(&self) -> (Affine, Xform) {
        let still = Xform {
            t: self.t,
            ..Xform::IDENTITY
        };
        let Some(s) = self.scale() else {
            return (
                Affine {
                    t: Vec3::ZERO,
                    ..*self
                },
                still,
            );
        };
        let first = if self.determinant() < 0.0 { -s } else { s };
        // the axes it takes the shape's to, square to each other to the last digit
        let x = self.column(0) / first;
        let x = x / x.length();
        let y = self.column(1) / s;
        let y = y - x * x.dot(y);
        let y = y / y.length();
        let z = x.cross(y);
        let shape = Affine::diagonal([first, s, s]);
        let r = [[x.x, y.x, z.x], [x.y, y.y, z.y], [x.z, y.z, z.z]];
        (shape, Xform { r, ..still })
    }

    /// `part` put there, exactly; `None` where it is stretched, as its surfaces would become
    /// others.
    pub fn part(&self, part: &Part) -> Option<Part> {
        let s = self.scale()?;
        let (_, to) = self.split();
        let mirrored = (self.determinant() < 0.0)
            .then(|| part.mirrored(Vec3::ZERO, Vec3::new(1.0, 0.0, 0.0)))
            .flatten();
        let x = Xform { s, ..to };
        Some(mirrored.as_ref().unwrap_or(part).transformed(&x))
    }

    /// `mesh` put there.
    pub fn mesh(&self, mesh: &TriMesh) -> TriMesh {
        if *self == Affine::IDENTITY {
            return mesh.clone();
        }
        let c = [0, 1, 2].map(|j| self.column(j));
        let flip = self.determinant() < 0.0;
        let sign = if flip { -1.0 } else { 1.0 };
        // normals go by the cofactors
        let n = [c[1].cross(c[2]), c[2].cross(c[0]), c[0].cross(c[1])];
        let normal = |v: Vec3| {
            let w = (n[0] * v.x + n[1] * v.y + n[2] * v.z) * sign;
            let l = w.length();
            if l > 0.0 {
                w / l
            } else {
                v
            }
        };
        let turned = |t: &[u32; 3]| if flip { [t[0], t[2], t[1]] } else { *t };
        TriMesh {
            vertices: mesh.vertices.iter().map(|&p| self.point(p)).collect(),
            normals: mesh.normals.iter().map(|&v| normal(v)).collect(),
            triangles: mesh.triangles.iter().map(turned).collect(),
        }
    }

    /// Itself as whole numbers, to tell the same ones by (files with short numbers have them
    /// differ in the seventh digit).
    pub fn key(&self) -> [i64; 12] {
        let mut k = [0; 12];
        let shift = [self.t.x, self.t.y, self.t.z];
        for (i, v) in self.m.iter().flatten().enumerate() {
            k[i] = (v * 1e6).round() as i64;
        }
        for (i, v) in shift.into_iter().enumerate() {
            k[9 + i] = (v * 1e4).round() as i64;
        }
        k
    }
}

/// The products of a file as it has them, each part and product put in another anyhow.
#[derive(Clone, Debug, Default)]
pub struct Nest {
    pub products: Vec<Nested>,
    pub roots: Vec<usize>,
}

#[derive(Clone, Debug, Default)]
pub struct Nested {
    pub name: String,
    /// Its own parts, by number, and where they are in it.
    pub parts: Vec<(usize, Affine)>,
    /// The products in it, the names of the occurrences (empty: none) and where they are.
    pub kids: Vec<(usize, String, Affine)>,
}

/// What a [`Nest`] comes to.
#[derive(Clone, Debug, Default)]
pub struct Settled {
    /// The parts to make: which of the file's, and put how.
    pub parts: Vec<(usize, Affine)>,
    /// The parts (of `parts`) where they are in the whole, in the order met on the way through
    /// the tree.
    pub placed: Vec<(usize, Xform)>,
    /// `None` when nothing is nested: the parts stand by themselves.
    pub tree: Option<Tree>,
}

impl Settled {
    /// Without the parts nothing could be made of (`gone`).
    pub fn without(mut self, gone: &[bool]) -> Settled {
        let gone = |i: usize| gone.get(i) == Some(&true);
        let mut left = 0;
        let to: Vec<Option<usize>> = (0..self.parts.len())
            .map(|i| {
                left += usize::from(!gone(i));
                (!gone(i)).then(|| left - 1)
            })
            .collect();
        let mut i = 0;
        self.parts.retain(|_| {
            i += 1;
            to[i - 1].is_some()
        });
        self.placed = self
            .placed
            .iter()
            .filter_map(|&(i, x)| Some((to[i]?, x)))
            .collect();
        for p in self.tree.iter_mut().flat_map(|t| &mut t.products) {
            p.parts = p.parts.iter().filter_map(|&i| to[i]).collect();
        }
        if self.placed.len() < 2 {
            self.tree = None;
        }
        self
    }
}

/// A product by what is in it, to find the same one again: its name, parts and products.
type Content = (
    String,
    Vec<(usize, [i64; 12])>,
    Vec<(usize, String, [i64; 12])>,
);

struct Settling<'a> {
    nest: &'a Nest,
    /// The products on the way down to where it is.
    above: Vec<usize>,
    known: HashMap<(usize, [i64; 12]), Option<usize>>,
    same: HashMap<Content, usize>,
    tree: Tree,
    parts: Vec<(usize, Affine)>,
    numbers: HashMap<(usize, [i64; 12]), usize>,
    /// How many bodies each product comes to.
    bodies: Vec<usize>,
}

impl Settling<'_> {
    /// Product `k` with `shape` done to it: its number in the tree, `Some(None)` when there is
    /// nothing in it, `None` when it holds itself or far too much.
    fn product(&mut self, k: usize, shape: &Affine) -> Option<Option<usize>> {
        let key = (k, shape.key());
        if let Some(&made) = self.known.get(&key) {
            return Some(made);
        }
        if self.above.contains(&k) || self.above.len() > 256 {
            return None;
        }
        self.above.push(k);
        let p = self.nest.products.get(k)?;
        let parts: Vec<(usize, Affine)> =
            p.parts.iter().map(|(i, a)| (*i, a.then(shape))).collect();
        let mut kids: Vec<Use> = Vec::new();
        for (kid, name, a) in &p.kids {
            let (shape, xform) = a.then(shape).split();
            if let Some(product) = self.product(*kid, &shape)? {
                kids.push(Use {
                    product,
                    name: name.clone(),
                    xform,
                });
            }
        }
        self.above.pop();
        let made = self.put(p.name.clone(), parts, kids)?;
        self.known.insert(key, made);
        Some(made)
    }

    fn put(
        &mut self,
        name: String,
        parts: Vec<(usize, Affine)>,
        kids: Vec<Use>,
    ) -> Option<Option<usize>> {
        if parts.is_empty() && kids.is_empty() {
            return Some(None);
        }
        // one that only holds another of its name, or without one, is that one
        if let ([only], []) = (kids.as_slice(), parts.as_slice()) {
            let inner = self.tree.products[only.product].name.as_str();
            let known = inner == name || inner.is_empty() || name.is_empty();
            let named = only.name.is_empty() || only.name == name || only.name == inner;
            if known && named && Affine::from(&only.xform).key() == Affine::IDENTITY.key() {
                if inner == name || name.is_empty() {
                    return Some(Some(only.product));
                }
                let mut same = self.tree.products[only.product].clone();
                same.name = name;
                self.tree.products.push(same);
                self.bodies.push(self.bodies[only.product]);
                return Some(Some(self.tree.products.len() - 1));
            }
        }
        let content = (
            name.clone(),
            parts.iter().map(|(i, a)| (*i, a.key())).collect(),
            kids.iter()
                .map(|u| (u.product, u.name.clone(), Affine::from(&u.xform).key()))
                .collect(),
        );
        if let Some(&k) = self.same.get(&content) {
            return Some(Some(k));
        }
        let within = kids.iter().map(|u| self.bodies[u.product]);
        let bodies = within.fold(parts.len(), usize::saturating_add);
        if bodies > MOST {
            return None;
        }
        let mut number = |(i, a): (usize, Affine)| {
            *self.numbers.entry((i, a.key())).or_insert_with(|| {
                self.parts.push((i, a));
                self.parts.len() - 1
            })
        };
        let parts = parts.into_iter().map(&mut number).collect();
        self.tree.products.push(Product {
            name,
            parts,
            kids,
            ..Product::default()
        });
        self.bodies.push(bodies);
        let k = self.tree.products.len() - 1;
        self.same.insert(content, k);
        Some(Some(k))
    }
}

impl Nest {
    /// Its products with everything in them only moved and turned: what is mirrored or scaled
    /// is a product of its own, products that are the same one, and those with nothing in them
    /// left out. `None` when a product holds itself.
    pub fn settle(&self) -> Option<Settled> {
        let mut s = Settling {
            nest: self,
            above: Vec::new(),
            known: HashMap::new(),
            same: HashMap::new(),
            tree: Tree::default(),
            parts: Vec::new(),
            numbers: HashMap::new(),
            bodies: Vec::new(),
        };
        let mut all = 0usize;
        for &r in &self.roots {
            if let Some(k) = s.product(r, &Affine::IDENTITY)? {
                all = all.saturating_add(s.bodies[k]);
                s.tree.roots.push(k);
            }
        }
        if all > MOST {
            return None;
        }
        let placed = s.tree.placed();
        let nested = s.tree.products.iter().any(|p| !p.kids.is_empty());
        Some(Settled {
            tree: (nested && placed.len() > 1).then_some(s.tree),
            parts: s.parts,
            placed,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn at(x: f64, y: f64, z: f64) -> Affine {
        Affine {
            t: Vec3::new(x, y, z),
            ..Affine::IDENTITY
        }
    }

    fn product(name: &str, parts: &[(usize, Affine)], kids: &[(usize, Affine)]) -> Nested {
        Nested {
            name: name.into(),
            parts: parts.to_vec(),
            kids: kids.iter().map(|(k, a)| (*k, String::new(), *a)).collect(),
        }
    }

    #[test]
    fn a_mirrored_use_is_a_product_of_its_own_and_lands_where_the_file_puts_it() {
        // a box off its origin, twice in an assembly that is there as it is, turned, and
        // mirrored and doubled
        let turned = Affine {
            m: [[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]],
            t: Vec3::new(5.0, 6.0, 7.0),
        };
        let mirrored = Affine {
            m: [[0.0, 2.0, 0.0], [2.0, 0.0, 0.0], [0.0, 0.0, 2.0]],
            t: Vec3::new(-3.0, 0.0, 1.0),
        };
        let nest = Nest {
            products: vec![
                product(
                    "top",
                    &[],
                    &[(1, at(1.0, 0.0, 0.0)), (1, turned), (1, mirrored)],
                ),
                product(
                    "pair",
                    &[],
                    &[(2, at(0.0, 0.0, 0.0)), (2, at(0.0, 9.0, 0.0))],
                ),
                product("box", &[(0, at(4.0, 0.0, 0.0))], &[]),
            ],
            roots: vec![0],
        };
        let s = nest.settle().unwrap();
        let tree = s.tree.as_ref().unwrap();
        // the box and the pair, each also mirrored, and the whole
        assert_eq!(tree.products.len(), 5);
        assert_eq!(s.parts.len(), 2);
        let top = &tree.products[tree.roots[0]];
        let of: Vec<usize> = top.kids.iter().map(|u| u.product).collect();
        assert!(of[0] == of[1] && of[1] != of[2]);
        let part = crate::primitives::box_part(1.0, 2.0, 3.0);
        let made: Vec<Part> = s
            .parts
            .iter()
            .map(|(_, a)| a.part(&part).unwrap())
            .collect();
        let mut k = 0;
        for a in [at(1.0, 0.0, 0.0), turned, mirrored] {
            for b in [at(0.0, 0.0, 0.0), at(0.0, 9.0, 0.0)] {
                let whole = at(4.0, 0.0, 0.0).then(&b).then(&a);
                let want = whole.part(&part).unwrap().bounds().unwrap();
                let (i, x) = &s.placed[k];
                assert_eq!(x.s, 1.0);
                let got = made[*i].transformed(x).bounds().unwrap();
                assert!((got.0 - want.0).length() + (got.1 - want.1).length() < 1e-9);
                // and right side out
                let put = made[*i].transformed(x);
                let params = crate::TessParams::for_part(&put);
                let v = crate::tessellate_part(&put, &params).0.signed_volume();
                assert!((v - 6.0 * whole.determinant().abs()).abs() < 1e-6, "{v}");
                k += 1;
            }
        }
        assert_eq!(k, s.placed.len());
    }

    #[test]
    fn what_only_holds_another_of_its_name_is_that_one() {
        let nest = Nest {
            products: vec![
                product("", &[], &[(1, Affine::IDENTITY), (3, at(1.0, 0.0, 0.0))]),
                product("nut", &[], &[(2, Affine::IDENTITY)]),
                product("", &[(0, Affine::IDENTITY)], &[]),
                // the same again, as some writers have it
                product("nut", &[(0, Affine::IDENTITY)], &[]),
                product("nothing", &[], &[]),
            ],
            roots: vec![0, 4],
        };
        let s = nest.settle().unwrap();
        let tree = s.tree.unwrap();
        assert_eq!(tree.roots.len(), 1);
        let kids = &tree.products[tree.roots[0]].kids;
        let names: Vec<&str> = kids
            .iter()
            .map(|u| tree.products[u.product].name.as_str())
            .collect();
        assert_eq!(names, ["nut", "nut"]);
        assert_eq!(s.placed.len(), 2);
        // a part on its own is no assembly
        let one = Nest {
            products: vec![
                nest.products[1].clone(),
                Nested::default(),
                nest.products[2].clone(),
            ],
            roots: vec![0],
        };
        let s = one.settle().unwrap();
        assert!(s.tree.is_none() && s.placed.len() == 1);
    }

    #[test]
    fn products_that_hold_themselves_or_too_much_are_refused() {
        let nest = Nest {
            products: vec![
                product("a", &[], &[(1, at(1.0, 0.0, 0.0))]),
                product("b", &[], &[(0, at(1.0, 0.0, 0.0))]),
            ],
            roots: vec![0],
        };
        assert!(nest.settle().is_none());
        // forty times ten in one another
        let mut products = vec![product("leaf", &[(0, Affine::IDENTITY)], &[])];
        for k in 0..40 {
            let kids: Vec<_> = (0..10).map(|i| (k, at(i as f64, 0.0, 0.0))).collect();
            products.push(product(&format!("p{k}"), &[], &kids));
        }
        let roots = vec![products.len() - 1];
        assert!(Nest { products, roots }.settle().is_none());
    }

    #[test]
    fn what_is_stretched_goes_as_triangles() {
        let a = Affine {
            m: [[2.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, 1.0]],
            t: Vec3::new(1.0, 2.0, 3.0),
        };
        let part = crate::primitives::box_part(1.0, 2.0, 3.0);
        assert!(a.part(&part).is_none());
        let params = crate::TessParams::for_part(&part);
        let (mesh, _) = crate::tessellate_part(&part, &params);
        let m = a.mesh(&mesh);
        assert!(
            (m.signed_volume() - 12.0).abs() < 1e-9,
            "{}",
            m.signed_volume()
        );
        let (shape, to) = a.split();
        assert!(to.t == a.t && shape.m == a.m);
    }
}
