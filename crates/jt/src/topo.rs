//! The polygon mesh topology decoder of JT 9 (reference Appendix E): it rebuilds the dual of
//! a closed manifold mesh (dual vertices are the primal polygons, dual faces the primal
//! vertices) from the face degrees, vertex valences and split symbols the coder wrote.

use crate::codec::{hash16, hash32, hash_i32};

/// The symbol arrays of a Topologically Compressed Rep Data collection.
pub(crate) struct Symbols {
    /// Face degrees, one array per compression context.
    pub degrees: [Vec<i32>; 8],
    pub valences: Vec<i32>,
    pub groups: Vec<i32>,
    /// 1 marks a cover face added to close the mesh.
    pub flags: Vec<i32>,
    /// Face attribute masks per context; for context 7 the 30 low bits (JT 10: 32).
    pub masks: [Vec<i32>; 8],
    /// The next 30 and the top 4 bits of the context 7 masks (JT 10: the high 32, no top).
    pub mask7_mid: Vec<i32>,
    pub mask7_top: Vec<i32>,
    /// JT 10 layout of the context 7 masks.
    pub v10: bool,
    /// Masks of faces of degree above 64, end to end.
    pub large: Vec<u32>,
    pub split_faces: Vec<i32>,
    pub split_positions: Vec<i32>,
}

impl Symbols {
    /// The composite hash the file stores after the symbols.
    pub fn hash(&self) -> u32 {
        let mut h = 0;
        for d in &self.degrees {
            h = hash_i32(d, h);
        }
        h = hash_i32(&self.valences, h);
        h = hash_i32(&self.groups, h);
        let flags: Vec<u16> = self.flags.iter().map(|&f| f as u16).collect();
        h = hash16(&flags, h);
        for m in &self.masks[..7] {
            h = hash_i32(m, h);
        }
        if self.v10 {
            h = hash_i32(&self.masks[7], h);
            h = hash_i32(&self.mask7_mid, h);
        } else {
            h = hash32(self.masks[7].iter().map(|&x| x as u32 & 0x3fff_ffff), h);
            h = hash32(self.mask7_mid.iter().map(|&x| x as u32 & 0x3fff_ffff), h);
            h = hash32(self.mask7_top.iter().map(|&x| x as u32 & 0xf), h);
        }
        h = hash32(self.large.iter().copied(), h);
        h = hash_i32(&self.split_faces, h);
        hash_i32(&self.split_positions, h)
    }

    /// The attribute mask of the `i`-th face coded in mask context `ctx` (zero past the end,
    /// as the reference does).
    fn mask(&self, ctx: usize, i: usize) -> u64 {
        match self.masks[ctx].get(i) {
            None => 0,
            Some(&low) if ctx < 7 => low as i64 as u64,
            Some(&low) if self.v10 => {
                let high = self.mask7_mid.get(i).copied().unwrap_or(0);
                u64::from(low as u32) | (u64::from(high as u32) << 32)
            }
            Some(&low) => {
                let mid = self.mask7_mid.get(i).copied().unwrap_or(0);
                let top = self.mask7_top.get(i).copied().unwrap_or(0);
                (low as u64 & 0x3fff_ffff)
                    | ((mid as u64 & 0x3fff_ffff) << 30)
                    | ((top as u64 & 0xf) << 60)
            }
        }
    }
}

/// Valence and degree totals beyond this are refused (memory).
const MAX_RING: usize = 1 << 27;

/// The decoded dual mesh.
#[derive(Default)]
pub(crate) struct Dual {
    pub valence: Vec<u32>,
    vstart: Vec<usize>,
    /// Faces around each vertex, counter-clockwise, flat.
    pub vfaces: Vec<i32>,
    pub vflags: Vec<i32>,
    pub degree: Vec<u32>,
    fstart: Vec<usize>,
    /// Vertices around each face, counter-clockwise, flat.
    pub fvtx: Vec<i32>,
    empty: Vec<u32>,
    /// One attribute bit per face ring slot (parallel to `fvtx`).
    pub fbits: Vec<bool>,
    /// The first attribute record of each face.
    pub fattr: Vec<u32>,
    pub attributes: u32,
    active: Vec<i32>,
    removed: Vec<bool>,
}

fn broken(what: &str) -> String {
    format!("corrupt mesh topology: {what}")
}

struct Decoder<'s> {
    s: &'s Symbols,
    m: Dual,
    at_val: usize,
    at_deg: [usize; 8],
    at_mask: [usize; 8],
    at_large: usize,
    at_split: usize,
    at_pos: usize,
}

/// Rebuilds the dual mesh; every symbol must be used.
pub(crate) fn decode(s: &Symbols) -> Result<Dual, String> {
    let mut d = Decoder {
        s,
        m: Dual::default(),
        at_val: 0,
        at_deg: [0; 8],
        at_mask: [0; 8],
        at_large: 0,
        at_split: 0,
        at_pos: 0,
    };
    while d.component()? {}
    let used = d.at_val == s.valences.len()
        && d.at_split == s.split_faces.len()
        && d.at_pos == s.split_positions.len()
        && (0..8).all(|k| d.at_deg[k] == s.degrees[k].len() && d.at_mask[k] == s.masks[k].len());
    if !used {
        return Err(broken("symbols left over"));
    }
    Ok(d.m)
}

impl Dual {
    pub fn vertices(&self) -> usize {
        self.valence.len()
    }

    pub fn faces(&self) -> usize {
        self.degree.len()
    }

    /// The faces around vertex `v`.
    pub fn ring(&self, v: usize) -> &[i32] {
        &self.vfaces[self.vstart[v]..self.vstart[v] + self.valence[v] as usize]
    }

    /// The vertices around face `f` and their attribute bits.
    pub fn face_ring(&self, f: usize) -> (&[i32], &[bool]) {
        let r = self.fstart[f]..self.fstart[f] + self.degree[f] as usize;
        (&self.fvtx[r.clone()], &self.fbits[r])
    }

    fn face(&self, v: usize, i: usize) -> i32 {
        if i < self.valence[v] as usize {
            self.vfaces[self.vstart[v] + i]
        } else {
            -1
        }
    }

    fn vtx(&self, f: usize, j: usize) -> i32 {
        self.fvtx[self.fstart[f] + j]
    }

    fn set_face(&mut self, v: usize, i: usize, f: i32) {
        let at = self.vstart[v] + i;
        self.vfaces[at] = f;
    }

    fn set_vtx(&mut self, f: usize, j: usize, v: i32) {
        let at = self.fstart[f] + j;
        if self.fvtx[at] != v {
            self.empty[f] = self.empty[f].saturating_sub(1);
        }
        self.fvtx[at] = v;
    }

    fn vtx_slot(&self, f: usize, target: i32) -> Option<usize> {
        self.face_ring(f).0.iter().position(|&v| v == target)
    }

    fn face_slot(&self, v: usize, target: i32) -> Option<usize> {
        self.ring(v).iter().position(|&f| f == target)
    }
}

/// An index read from the mesh that must name an existing element.
fn index(i: i32, n: usize) -> Result<usize, String> {
    usize::try_from(i)
        .ok()
        .filter(|&i| i < n)
        .ok_or_else(|| broken("a missing neighbour"))
}

impl Decoder<'_> {
    fn component(&mut self) -> Result<bool, String> {
        let Some(v) = self.new_vertex()? else {
            return Ok(false);
        };
        for i in 0..self.m.valence[v] as usize {
            self.activate_face(v, i)?;
        }
        loop {
            let f = self.next_active();
            if f < 0 {
                break;
            }
            let f = f as usize;
            self.complete_face(f)?;
            self.m.removed[f] = true;
        }
        Ok(true)
    }

    fn complete_face(&mut self, f: usize) -> Result<(), String> {
        while let Some(j) = self.m.vtx_slot(f, -1) {
            let v = self.activate_vertex(f, j)?;
            self.complete_vertex(v, j)?;
        }
        Ok(())
    }

    fn activate_vertex(&mut self, f: usize, j: usize) -> Result<usize, String> {
        let v = self
            .new_vertex()?
            .ok_or_else(|| broken("valences ran out"))?;
        self.m.set_face(v, 0, f as i32);
        self.add_vertex_to_face(v, 0, f, j)?;
        Ok(v)
    }

    fn activate_face(&mut self, v: usize, i: usize) -> Result<(), String> {
        match self.new_face(v)? {
            Some(f) => {
                self.m.set_face(v, i, f as i32);
                self.m.set_vtx(f, 0, v as i32);
                self.m.active.push(f as i32);
            }
            None => {
                // a split: the face is already active
                let off = *self
                    .s
                    .split_faces
                    .get(self.at_split)
                    .ok_or_else(|| broken("split faces ran out"))?;
                self.at_split += 1;
                let len = self.m.active.len();
                let off = usize::try_from(off)
                    .ok()
                    .filter(|&o| o >= 1 && o <= len)
                    .ok_or_else(|| broken("a split face outside the active faces"))?;
                let f = self.m.active[len - off] as usize;
                let j = *self
                    .s
                    .split_positions
                    .get(self.at_pos)
                    .ok_or_else(|| broken("split positions ran out"))?;
                self.at_pos += 1;
                let j = index(j, self.m.degree[f] as usize)?;
                self.m.set_face(v, i, f as i32);
                self.add_vertex_to_face(v, i, f, j)?;
            }
        }
        Ok(())
    }

    fn complete_vertex(&mut self, v: usize, j0: usize) -> Result<(), String> {
        let nf = self.m.faces();
        let val = self.m.valence[v] as usize;
        // counter-clockwise from face 0, linking faces the neighbours already know
        let mut vp = index(self.m.face(v, 0), nf)?;
        let mut jp = j0;
        let mut i = 1;
        loop {
            let vn = self.m.face(v, i);
            if vn < 0 {
                break;
            }
            let vn = index(vn, nf)?;
            let dp = self.m.degree[vp] as usize;
            jp = (jp + dp - 1) % dp;
            let v2 = self.m.vtx(vp, jp);
            if v2 < 0 {
                break;
            }
            let dn = self.m.degree[vn] as usize;
            let jn = self
                .m
                .vtx_slot(vn, v2)
                .ok_or_else(|| broken("faces that do not meet"))?;
            let jn = (jn + dn - 1) % dn;
            self.add_vertex_to_face(v, i, vn, jn)?;
            vp = vn;
            jp = jn;
            i += 1;
            if i >= val {
                return Ok(());
            }
        }
        let first = i;
        // clockwise from face 0
        vp = index(self.m.face(v, 0), nf)?;
        jp = j0;
        let mut i = val as isize - 1;
        loop {
            let vn = self.m.face(v, i as usize);
            if vn < 0 {
                break;
            }
            let vn = index(vn, nf)?;
            let dp = self.m.degree[vp] as usize;
            jp = (jp + 1) % dp;
            let v2 = self.m.vtx(vp, jp);
            if v2 < 0 {
                break;
            }
            let dn = self.m.degree[vn] as usize;
            let jn = self
                .m
                .vtx_slot(vn, v2)
                .ok_or_else(|| broken("faces that do not meet"))?;
            let jn = (jn + 1) % dn;
            self.add_vertex_to_face(v, i as usize, vn, jn)?;
            vp = vn;
            jp = jn;
            i -= 1;
            if i < first as isize {
                return Ok(());
            }
        }
        // the faces the topology does not tell are read
        for k in first..=(i as usize) {
            self.activate_face(v, k)?;
        }
        Ok(())
    }

    /// Puts vertex `v` (its face slot `jf`) into face `f` at slot `jv`, and links `v` to the
    /// faces across the edges it now shares with its neighbours on `f`.
    fn add_vertex_to_face(
        &mut self,
        v: usize,
        jf: usize,
        f: usize,
        jv: usize,
    ) -> Result<(), String> {
        let m = &mut self.m;
        let deg = m.degree[f] as usize;
        let val = m.valence[v] as usize;
        let ccw = (jv + 1) % deg;
        let cw = (jv + deg - 1) % deg;
        m.set_vtx(f, jv, v as i32);
        let fp = m.vtx(f, cw);
        if fp >= 0 {
            let fp = index(fp, m.vertices())?;
            let ip = m
                .face_slot(fp, f as i32)
                .ok_or_else(|| broken("a vertex not on its face"))?;
            let s = (jf + 1) % val;
            if m.face(v, s) < 0 {
                let vp = m.valence[fp] as usize;
                let g = m.face(fp, (ip + vp - 1) % vp);
                m.set_face(v, s, g);
            }
        }
        let fn_ = m.vtx(f, ccw);
        if fn_ >= 0 {
            let fn_ = index(fn_, m.vertices())?;
            let k = m
                .face_slot(fn_, f as i32)
                .ok_or_else(|| broken("a vertex not on its face"))?;
            let s = (jf + val - 1) % val;
            if m.face(v, s) < 0 {
                let vn = m.valence[fn_] as usize;
                let g = m.face(fn_, (k + 1) % vn);
                m.set_face(v, s, g);
            }
        }
        Ok(())
    }

    /// Of the 16 most recent active faces, the first with the fewest empty slots.
    fn next_active(&mut self) -> i32 {
        let m = &mut self.m;
        while let Some(&f) = m.active.last() {
            if m.removed[f as usize] {
                m.active.pop();
            } else {
                break;
            }
        }
        let (mut best, mut face) = (u32::MAX, -1);
        let mut i = m.active.len() as isize - 1;
        while i >= 0 && i >= m.active.len() as isize - 16 {
            let f = m.active[i as usize];
            if m.removed[f as usize] {
                m.active.remove(i as usize);
                i -= 1;
                continue;
            }
            let e = m.empty[f as usize];
            if e < best {
                best = e;
                face = f;
            }
            i -= 1;
        }
        face
    }

    fn new_vertex(&mut self) -> Result<Option<usize>, String> {
        let Some(&val) = self.s.valences.get(self.at_val) else {
            return Ok(None);
        };
        let at = self.at_val;
        self.at_val += 1;
        let val = usize::try_from(val)
            .ok()
            .filter(|&v| v >= 1)
            .ok_or_else(|| broken("a vertex valence below 1"))?;
        let m = &mut self.m;
        if m.vfaces.len() + val > MAX_RING {
            return Err(broken("too many faces around vertices"));
        }
        m.valence.push(val as u32);
        m.vstart.push(m.vfaces.len());
        m.vfaces.resize(m.vfaces.len() + val, -1);
        m.vflags.push(self.s.flags.get(at).copied().unwrap_or(0));
        Ok(Some(m.valence.len() - 1))
    }

    /// The compression context of the next face degree around vertex `v`.
    fn context(&self, v: usize) -> usize {
        let (mut n, mut total) = (0u64, 0u64);
        for &f in self.m.ring(v) {
            if f >= 0 {
                n += 1;
                total += u64::from(self.m.degree[f as usize]);
            }
        }
        match self.m.valence[v] {
            3 => match total.cmp(&(n * 6)) {
                std::cmp::Ordering::Less => 0,
                std::cmp::Ordering::Equal => 1,
                std::cmp::Ordering::Greater => 2,
            },
            4 => match total.cmp(&(n * 4)) {
                std::cmp::Ordering::Less => 3,
                std::cmp::Ordering::Equal => 4,
                std::cmp::Ordering::Greater => 5,
            },
            5 => 6,
            _ => 7,
        }
    }

    /// Reads a face degree: a new face, or `None` for a split (degree 0).
    fn new_face(&mut self, v: usize) -> Result<Option<usize>, String> {
        let k = self.context(v);
        let deg = *self.s.degrees[k]
            .get(self.at_deg[k])
            .ok_or_else(|| broken("face degrees ran out"))?;
        self.at_deg[k] += 1;
        if deg == 0 {
            return Ok(None);
        }
        let deg = usize::try_from(deg).map_err(|_| broken("a negative face degree"))?;
        if self.m.fvtx.len() + deg > MAX_RING {
            return Err(broken("too many vertices around faces"));
        }
        let start = self.m.fbits.len();
        if deg <= 64 {
            let c = deg.saturating_sub(2).min(7);
            let mask = self.s.mask(c, self.at_mask[c]);
            self.at_mask[c] += 1;
            self.m.fbits.extend((0..deg).map(|i| (mask >> i) & 1 == 1));
        } else {
            let words = deg.div_ceil(32);
            let large = &self.s.large;
            match large.get(self.at_large..self.at_large + words) {
                Some(w) => {
                    self.m
                        .fbits
                        .extend((0..deg).map(|i| (w[i >> 5] >> (i & 31)) & 1 == 1));
                    self.at_large += words;
                }
                None => self.m.fbits.extend(std::iter::repeat_n(false, deg)),
            }
        }
        let n = self.m.fbits[start..].iter().filter(|&&b| b).count() as u32;
        let m = &mut self.m;
        m.degree.push(deg as u32);
        m.fstart.push(m.fvtx.len());
        m.fvtx.resize(m.fvtx.len() + deg, -1);
        m.empty.push(deg as u32);
        m.fattr.push(m.attributes);
        m.attributes = m.attributes.saturating_add(n);
        m.removed.push(false);
        Ok(Some(m.degree.len() - 1))
    }
}
