//! Objects: the classes, the object header, the common entity data and handles, and the
//! entities read (lines, arcs, circles, light-weight, 2D and 3D polylines).

use crate::bits::{string_stream, Bits};
use std::collections::HashMap;

type R<T> = Result<T, String>;

/// Class number → (DXF name, whether it makes entities).
pub(crate) fn classes(c: &[u8], ver: u32, maint: u8) -> R<HashMap<i32, (String, bool)>> {
    let mut out = HashMap::new();
    let size = c
        .get(16..20)
        .map(|s| u32::from_le_bytes([s[0], s[1], s[2], s[3]]) as usize)
        .ok_or_else(crate::bits::early)?;
    let mut o = 20;
    if ver >= 32 || (ver >= 24 && maint > 3) {
        o += 4;
    }
    let (mut b, end, mut strs) = if ver >= 21 {
        let s = c.get(o..o + 4).ok_or_else(crate::bits::early)?;
        let bitsize = u32::from_le_bytes([s[0], s[1], s[2], s[3]]) as usize;
        let strs = string_stream(c, o * 8, bitsize)?;
        (Bits::at(c, o + 4), o * 8 + bitsize, strs)
    } else {
        (Bits::at(c, 20), (20 + size) * 8, None)
    };
    let maxnum = if ver >= 18 {
        let m = b.bs()?;
        b.rc()?;
        b.rc()?;
        b.bit()?;
        Some(m)
    } else {
        None
    };
    while b.p + 40 < end && out.len() < 4096 {
        let num = b.bs()?;
        b.bs()?;
        let dxf = if let Some(s) = strs.as_mut() {
            s.tu()?;
            s.tu()?;
            s.tu()?
        } else {
            b.t()?;
            b.t()?;
            b.t()?
        };
        b.bit()?;
        let item = b.bs()?;
        if ver >= 18 {
            // count, dwg version, maintenance version and two unknowns: all BL (the
            // specification has BS for some; files with large values show otherwise)
            for _ in 0..5 {
                b.bl()?;
            }
        }
        out.insert(num, (dxf.trim_end_matches('\0').to_string(), item == 0x1f2));
        if maxnum.is_some_and(|m| num >= m) {
            break;
        }
    }
    Ok(out)
}

/// The DXF name of a fixed object type, and whether it is an entity.
pub(crate) fn fixed(t: i32) -> Option<(&'static str, bool)> {
    Some(match t {
        1 => ("TEXT", true),
        2 => ("ATTRIB", true),
        3 => ("ATTDEF", true),
        4 => ("BLOCK", true),
        5 => ("ENDBLK", true),
        6 => ("SEQEND", true),
        7 => ("INSERT", true),
        8 => ("MINSERT", true),
        0x0a..=0x0e => ("VERTEX", true),
        0x0f | 0x10 | 0x1d | 0x1e => ("POLYLINE", true),
        0x11 => ("ARC", true),
        0x12 => ("CIRCLE", true),
        0x13 => ("LINE", true),
        0x14..=0x1a => ("DIMENSION", true),
        0x1b => ("POINT", true),
        0x1c => ("3DFACE", true),
        0x1f => ("SOLID", true),
        0x20 => ("TRACE", true),
        0x21 => ("SHAPE", true),
        0x22 => ("VIEWPORT", true),
        0x23 => ("ELLIPSE", true),
        0x24 => ("SPLINE", true),
        0x25 => ("REGION", true),
        0x26 => ("3DSOLID", true),
        0x27 => ("BODY", true),
        0x28 => ("RAY", true),
        0x29 => ("XLINE", true),
        0x2c => ("MTEXT", true),
        0x2d => ("LEADER", true),
        0x2e => ("TOLERANCE", true),
        0x2f => ("MLINE", true),
        0x4d => ("LWPOLYLINE", true),
        0x4e => ("HATCH", true),
        0x4a => ("OLE2FRAME", true),
        _ => return None,
    })
}

/// An object's header: type, bits in its data part, and where its handles start.
pub(crate) struct Head<'a> {
    pub ty: i32,
    pub bits: Bits<'a>,
    pub start: usize,
    /// Where the handle stream starts, when the header gives it.
    pub endbit: Option<usize>,
}

pub(crate) fn head(data: &[u8], loc: usize, ver: u32) -> R<Head<'_>> {
    let mut b = Bits::at(data, loc);
    let size = b.ms()? as usize;
    let mut start = b.p;
    let mut endbit = None;
    let ty;
    if ver >= 24 {
        let hsize = b.mcu()? as usize;
        // the object's bits are counted from after this size
        start = b.p;
        ty = match b.bb()? {
            0 => i32::from(b.rc()?),
            1 => i32::from(b.rc()?) + 0x1f0,
            _ => i32::from(b.rs()?),
        };
        endbit = Some(
            (start + size * 8)
                .checked_sub(hsize)
                .ok_or("corrupt object size")?,
        );
    } else {
        ty = b.bs()?;
        if ver >= 15 {
            endbit = Some(start + b.rl()? as u32 as usize);
        }
    }
    Ok(Head {
        ty,
        bits: b,
        start,
        endbit,
    })
}

/// The common entity data that matters here.
pub(crate) struct Common {
    pub handle: u64,
    pub entmode: u32,
    nreact: usize,
    xdic: bool,
    links: bool,
    bylayer_lt: bool,
    book: bool,
    lt: u32,
    ps: u32,
    mat: u32,
    vis: usize,
    objbits: Option<usize>,
}

pub(crate) fn common(b: &mut Bits, ver: u32) -> R<Common> {
    let (_, handle) = b.h()?;
    let mut eed = b.bs()?;
    let mut guard = 0;
    while eed != 0 {
        let n = usize::try_from(eed).map_err(|_| "corrupt extended data size")?;
        b.h()?;
        b.skip_bytes(n)?;
        eed = b.bs()?;
        guard += 1;
        if guard > 1 << 16 {
            return Err("corrupt extended data".into());
        }
    }
    if b.bit()? == 1 {
        let n = if ver >= 24 {
            b.bll()? as usize
        } else {
            b.rl()? as u32 as usize
        };
        b.skip_bytes(n)?;
    }
    let objbits = if ver <= 14 {
        Some(b.rl()? as u32 as usize)
    } else {
        None
    };
    let entmode = b.bb()?;
    let nreact = usize::try_from(b.bl()?).map_err(|_| "corrupt reactor count")?;
    if nreact > 1 << 16 {
        return Err("corrupt reactor count".into());
    }
    let xdic = if ver >= 18 { b.bit()? == 0 } else { true };
    if ver >= 27 {
        b.bit()?;
    }
    let bylayer_lt = if ver <= 14 { b.bit()? == 1 } else { true };
    // the specification lists nolinks for every version; R2004+ files do not store it
    let links = if ver < 18 { b.bit()? == 0 } else { false };
    let color = b.bs()?;
    let mut book = false;
    if ver >= 18 {
        // a colour book colour (0x4000) is a handle: no RGB value follows, whatever the
        // specification says
        book = color & 0x4000 != 0;
        if color & 0x8000 != 0 && !book {
            b.bl()?;
        }
        if color & 0x2000 != 0 {
            b.bl()?;
        }
    }
    b.bd()?;
    let (mut lt, mut ps, mut mat) = (0, 0, 0);
    if ver >= 15 {
        lt = b.bb()?;
        ps = b.bb()?;
    }
    if ver >= 21 {
        mat = b.bb()?;
        b.rc()?;
    }
    let mut vis = 0;
    if ver >= 24 {
        for _ in 0..3 {
            vis += b.bit()? as usize;
        }
    }
    b.bs()?;
    if ver >= 15 {
        b.rc()?;
    }
    Ok(Common {
        handle,
        entmode,
        nreact,
        xdic,
        links,
        bylayer_lt,
        book,
        lt,
        ps,
        mat,
        vis,
        objbits,
    })
}

/// What an entity read here holds.
pub(crate) enum Geo {
    Line([f64; 3], [f64; 3], [f64; 3]),
    Circle([f64; 3], f64, [f64; 3]),
    Arc([f64; 3], f64, f64, f64, [f64; 3]),
    LwPoly(Vec<([f64; 2], f64)>, bool, [f64; 3]),
    /// A 2D or 3D polyline: closed, extrusion, its vertices (by handle).
    Poly(bool, [f64; 3], Vec<u64>, Option<(u64, u64)>),
    Vertex([f64; 3], f64),
    /// Centre, semi-major axis (both world), extrusion, axis ratio, start and end parameter.
    Ellipse([f64; 3], [f64; 3], [f64; 3], f64, f64, f64),
    Spline(Spline),
    Insert(Insert),
}

/// A block placed (INSERT, MINSERT), in the insert's object coordinates.
#[derive(Clone, Debug, PartialEq)]
pub struct Insert {
    /// The BLOCK_HEADER's handle.
    pub block: u64,
    pub at: [f64; 3],
    pub scale: [f64; 3],
    /// Radians.
    pub rot: f64,
    pub ext: [f64; 3],
    /// A MINSERT's columns and rows (1 and 1 for an INSERT), and their spacing.
    pub cols: u32,
    pub rows: u32,
    pub spacing: [f64; 2],
}

/// A spline as the file keeps it: control points with knots (and weights), or fit points.
#[derive(Clone, Debug, PartialEq)]
pub struct Spline {
    pub degree: u32,
    pub closed: bool,
    pub knots: Vec<f64>,
    /// World control points; empty when only fit points are kept.
    pub ctrl: Vec<[f64; 3]>,
    /// One per control point when the spline is rational.
    pub weights: Vec<f64>,
    pub fit: Vec<[f64; 3]>,
}

pub(crate) struct Ent {
    pub handle: u64,
    pub entmode: u32,
    pub owner: Option<u64>,
    pub geo: Geo,
}

/// A SPLINE's data after the common entity data (20.4.40).
fn spline(b: &mut Bits, ver: u32) -> R<Spline> {
    let count = |b: &mut Bits| -> R<usize> {
        usize::try_from(b.bl()?)
            .ok()
            .filter(|&n| n <= 1 << 20)
            .ok_or_else(|| "corrupt spline count".to_string())
    };
    let mut scenario = b.bl()?;
    let mut closed = false;
    // chord length unless R2013+ says otherwise
    let mut knot_param = 0;
    if ver >= 27 {
        // spline flags (1: made by fit points, 4: closed) and the knot parameterization; the
        // scenario follows from them: 1 when the knots are custom or there is no fit data,
        // else 2 (the stored one is not to be trusted: the samples' fit-made spline has 1)
        let flags = b.bl()?;
        knot_param = b.bl()?;
        closed = flags & 4 != 0;
        scenario = if knot_param == 15 || flags & 1 == 0 {
            1
        } else {
            2
        };
    }
    let degree = u32::try_from(b.bl()?)
        .ok()
        .filter(|d| (1..=25).contains(d))
        .ok_or("corrupt spline degree")?;
    let (mut nknots, mut nctrl, mut nfit, mut weighted) = (0, 0, 0, false);
    let mut tangents = (None, None);
    match scenario {
        2 => {
            b.bd()?;
            // the end derivatives, not unit vectors as the specification says: 3 (P1 - P0) and
            // 3 (Pn - Pn-1) of the Bézier the samples' fit spline of two points is
            tangents = (Some(b.bd3()?), Some(b.bd3()?));
            nfit = count(b)?;
        }
        1 => {
            let rational = b.bit()? == 1;
            closed |= b.bit()? == 1;
            b.bit()?;
            b.bd()?;
            b.bd()?;
            nknots = count(b)?;
            nctrl = count(b)?;
            weighted = b.bit()? == 1 || rational;
        }
        _ => return Err(format!("spline scenario {scenario}")),
    }
    let mut knots = Vec::with_capacity(nknots);
    for _ in 0..nknots {
        knots.push(b.bd()?);
    }
    let (mut ctrl, mut weights) = (Vec::with_capacity(nctrl), Vec::new());
    for _ in 0..nctrl {
        ctrl.push(b.bd3()?);
        if weighted {
            // the specification has "D"; read as a bit double (not checked on a file: the
            // samples have no rational spline)
            weights.push(b.bd()?);
        }
    }
    let mut fit = Vec::with_capacity(nfit);
    for _ in 0..nfit {
        fit.push(b.bd3()?);
    }
    // a spline kept by its fit points alone: its control points as AutoCAD makes them
    if ctrl.is_empty() && fit.len() >= 2 {
        let param = match knot_param {
            1 => Param::Centripetal,
            2 => Param::Uniform,
            _ => Param::Chord,
        };
        if let Some((k, c)) = interpolate(&fit, tangents.0, tangents.1, param) {
            (knots, ctrl) = (k, c);
        }
    }
    Ok(Spline {
        // (fit splines are cubic)
        degree: if ctrl.is_empty() || nctrl > 0 {
            degree
        } else {
            3
        },
        closed,
        knots,
        ctrl,
        weights,
        fit,
    })
}

/// How fit points are spread over a spline's parameter.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Param {
    /// By the distances between the points.
    Chord,
    /// By their square roots.
    Centripetal,
    /// Evenly.
    Uniform,
}

/// The cubic through `fit` with the end derivatives `d0`, `d1` (with respect to a parameter
/// running from 0 to 1; estimated from the first and last three points when missing): knots
/// `0 0 0 0 u1 … un-1 1 1 1 1` at the points' parameters and n + 3 control points, the second
/// and the second last set by the derivatives (The NURBS Book, 9.2.2). `None` for fewer than two
/// points or points that coincide.
pub fn interpolate(
    fit: &[[f64; 3]],
    d0: Option<[f64; 3]>,
    d1: Option<[f64; 3]>,
    param: Param,
) -> Option<(Vec<f64>, Vec<[f64; 3]>)> {
    let n = fit.len().checked_sub(1).filter(|&n| n >= 1)?;
    let dist = |a: [f64; 3], b: [f64; 3]| {
        ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
    };
    let steps: Vec<f64> = fit
        .windows(2)
        .map(|w| match param {
            Param::Chord => dist(w[0], w[1]),
            Param::Centripetal => dist(w[0], w[1]).sqrt(),
            Param::Uniform => 1.0,
        })
        .collect();
    let total: f64 = steps.iter().sum();
    if total.is_nan() || total <= 0.0 || steps.iter().any(|s| s.is_nan() || *s <= 0.0) {
        return None;
    }
    let mut u = vec![0.0; n + 1];
    for k in 1..=n {
        u[k] = u[k - 1] + steps[k - 1] / total;
    }
    u[n] = 1.0;
    let mut knots = vec![0.0; 4];
    knots.extend_from_slice(&u[1..n]);
    knots.extend([1.0; 4]);
    let sub = |a: [f64; 3], b: [f64; 3]| [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    let axpy =
        |a: [f64; 3], s: f64, d: [f64; 3]| [a[0] + s * d[0], a[1] + s * d[1], a[2] + s * d[2]];
    // a missing derivative: that of the parabola through the end's three points (two: the chord)
    let end = |q: [[f64; 3]; 3], t: [f64; 3]| -> [f64; 3] {
        let (h1, h2) = (t[1] - t[0], t[2] - t[1]);
        let (s1, s2) = (sub(q[1], q[0]), sub(q[2], q[1]));
        let mut d = [0.0; 3];
        for k in 0..3 {
            let (m1, m2) = (s1[k] / h1, s2[k] / h2);
            d[k] = m1 + (m1 - m2) * h1 / (h1 + h2);
        }
        d
    };
    let d0 = d0
        .filter(|d| d.iter().any(|x| *x != 0.0))
        .unwrap_or_else(|| {
            if n >= 2 {
                end([fit[0], fit[1], fit[2]], [u[0], u[1], u[2]])
            } else {
                sub(fit[1], fit[0])
            }
        });
    let d1 = d1
        .filter(|d| d.iter().any(|x| *x != 0.0))
        .unwrap_or_else(|| {
            if n >= 2 {
                let r = end(
                    [fit[n], fit[n - 1], fit[n - 2]],
                    [1.0 - u[n], 1.0 - u[n - 1], 1.0 - u[n - 2]],
                );
                [-r[0], -r[1], -r[2]]
            } else {
                sub(fit[1], fit[0])
            }
        });
    let mut ctrl = vec![[0.0; 3]; n + 3];
    ctrl[0] = fit[0];
    ctrl[1] = axpy(fit[0], u[1] / 3.0, d0);
    ctrl[n + 2] = fit[n];
    ctrl[n + 1] = axpy(fit[n], -(1.0 - u[n - 1]) / 3.0, d1);
    if n >= 2 {
        // C(u_k) = fit[k] for k = 1 … n-1: the cubic basis functions k, k+1, k+2 are the ones
        // alive at the knot u_k, a tridiagonal system for P2 … Pn (Thomas' algorithm)
        let m = n - 1;
        let (mut a, mut b, mut c) = (vec![0.0; m], vec![0.0; m], vec![0.0; m]);
        let mut r = vec![[0.0; 3]; m];
        for j in 0..m {
            let k = j + 1;
            let nb = basis(&knots, k + 3, u[k]);
            (a[j], b[j], c[j]) = (nb[0], nb[1], nb[2]);
            r[j] = fit[k];
        }
        r[0] = axpy(r[0], -a[0], ctrl[1]);
        r[m - 1] = axpy(r[m - 1], -c[m - 1], ctrl[n + 1]);
        for j in 1..m {
            let w = a[j] / b[j - 1];
            b[j] -= w * c[j - 1];
            let prev = r[j - 1];
            r[j] = axpy(r[j], -w, prev);
        }
        if b.iter().any(|x| !x.is_finite() || x.abs() < 1e-300) {
            return None;
        }
        let mut x = vec![[0.0; 3]; m];
        x[m - 1] = r[m - 1].map(|v| v / b[m - 1]);
        for j in (0..m - 1).rev() {
            let t = axpy(r[j], -c[j], x[j + 1]);
            x[j] = t.map(|v| v / b[j]);
        }
        ctrl[2..2 + m].copy_from_slice(&x);
    }
    Some((knots, ctrl))
}

#[cfg(test)]
pub(crate) fn basis_for_tests(knots: &[f64], span: usize, u: f64) -> [f64; 4] {
    basis(knots, span, u)
}

/// The cubic basis functions `span - 3` … `span` at `u` (The NURBS Book, A2.2).
fn basis(knots: &[f64], span: usize, u: f64) -> [f64; 4] {
    let mut n = [1.0, 0.0, 0.0, 0.0];
    let (mut left, mut right) = ([0.0; 4], [0.0; 4]);
    for j in 1..=3 {
        left[j] = u - knots[span + 1 - j];
        right[j] = knots[span + j] - u;
        let mut saved = 0.0;
        for r in 0..j {
            let t = n[r] / (right[r + 1] + left[j - r]);
            n[r] = saved + right[r + 1] * t;
            saved = left[j - r] * t;
        }
        n[j] = saved;
    }
    n
}

/// Reads the entity at `loc` when it is one of the kinds read; `None` for other objects.
/// `lwpline` is the class number light-weight polylines have where they are not a fixed type
/// (R14).
pub(crate) fn entity(data: &[u8], loc: usize, ver: u32, lwpline: Option<i32>) -> R<Option<Ent>> {
    let Head {
        ty,
        mut bits,
        start,
        mut endbit,
    } = head(data, loc, ver)?;
    let ty = if Some(ty) == lwpline { 0x4d } else { ty };
    if !matches!(
        ty,
        0x07 | 0x08 | 0x0a | 0x0b | 0x0f | 0x10 | 0x11 | 0x12 | 0x13 | 0x23 | 0x24 | 0x4d
    ) {
        return Ok(None);
    }
    let b = &mut bits;
    let e = common(b, ver)?;
    if let Some(n) = e.objbits {
        endbit = Some(start + n);
    }
    let own = e.handle;
    let geo = match ty {
        0x13 => {
            let (a, c) = if ver <= 14 {
                (b.bd3()?, b.bd3()?)
            } else {
                let zero_z = b.bit()? == 1;
                let x0 = b.rd()?;
                let x1 = b.dd(x0)?;
                let y0 = b.rd()?;
                let y1 = b.dd(y0)?;
                let (mut z0, mut z1) = (0.0, 0.0);
                if !zero_z {
                    z0 = b.rd()?;
                    z1 = b.dd(z0)?;
                }
                ([x0, y0, z0], [x1, y1, z1])
            };
            b.bt(ver)?;
            Geo::Line(a, c, b.be(ver)?)
        }
        0x11 | 0x12 => {
            let c = b.bd3()?;
            let r = b.bd()?;
            b.bt(ver)?;
            let ext = b.be(ver)?;
            if ty == 0x12 {
                Geo::Circle(c, r, ext)
            } else {
                Geo::Arc(c, r, b.bd()?, b.bd()?, ext)
            }
        }
        0x4d => {
            let fl = b.bs()?;
            if fl & 4 != 0 {
                b.bd()?;
            }
            if fl & 8 != 0 {
                b.bd()?;
            }
            if fl & 2 != 0 {
                b.bd()?;
            }
            let ext = if fl & 1 != 0 {
                b.bd3()?
            } else {
                [0.0, 0.0, 1.0]
            };
            let count = |b: &mut Bits| -> R<usize> {
                usize::try_from(b.bl()?)
                    .ok()
                    .filter(|&n| n <= 1 << 22)
                    .ok_or_else(|| "corrupt polyline count".to_string())
            };
            let n = count(b)?;
            let nb = if fl & 16 != 0 { count(b)? } else { 0 };
            if ver >= 24 && fl & 1024 != 0 {
                count(b)?;
            }
            if fl & 32 != 0 {
                count(b)?;
            }
            let mut pts: Vec<[f64; 2]> = Vec::with_capacity(n);
            for k in 0..n {
                if ver <= 14 || k == 0 {
                    pts.push([b.rd()?, b.rd()?]);
                } else {
                    let p = pts[k - 1];
                    pts.push([b.dd(p[0])?, b.dd(p[1])?]);
                }
            }
            let mut bulges = Vec::with_capacity(nb);
            for _ in 0..nb {
                bulges.push(b.bd()?);
            }
            let verts = pts
                .into_iter()
                .enumerate()
                .map(|(k, p)| (p, bulges.get(k).copied().unwrap_or(0.0)))
                .collect();
            // closed is 512 in the file (1 in DXF)
            Geo::LwPoly(verts, fl & 512 != 0, ext)
        }
        0x0f => {
            let fl = b.bs()?;
            b.bs()?;
            b.bd()?;
            b.bd()?;
            b.bt(ver)?;
            b.bd()?;
            let ext = b.be(ver)?;
            let n = if ver >= 18 { b.bl()? } else { 0 };
            Geo::Poly(
                fl & 1 != 0,
                ext,
                vec![0; n.clamp(0, 1 << 20) as usize],
                None,
            )
        }
        0x10 => {
            b.rc()?;
            let fl = b.rc()?;
            let n = if ver >= 18 { b.bl()? } else { 0 };
            Geo::Poly(
                fl & 1 != 0,
                [0.0, 0.0, 1.0],
                vec![0; n.clamp(0, 1 << 20) as usize],
                None,
            )
        }
        0x23 => {
            let (c, major, ext) = (b.bd3()?, b.bd3()?, b.bd3()?);
            Geo::Ellipse(c, major, ext, b.bd()?, b.bd()?, b.bd()?)
        }
        0x24 => Geo::Spline(spline(b, ver)?),
        0x07 | 0x08 => {
            let at = b.bd3()?;
            let scale = if ver <= 14 {
                b.bd3()?
            } else {
                match b.bb()? {
                    3 => [1.0; 3],
                    1 => {
                        let y = b.dd(1.0)?;
                        [1.0, y, b.dd(1.0)?]
                    }
                    2 => {
                        let x = b.rd()?;
                        [x; 3]
                    }
                    _ => {
                        let x = b.rd()?;
                        let y = b.dd(x)?;
                        [x, y, b.dd(x)?]
                    }
                }
            };
            let rot = b.bd()?;
            let ext = b.bd3()?;
            b.bit()?;
            if ver >= 18 {
                b.bl()?;
            }
            let (mut cols, mut rows, mut spacing) = (1, 1, [0.0; 2]);
            if ty == 0x08 {
                cols = u32::try_from(b.bs()?).unwrap_or(1).clamp(1, 1 << 16);
                rows = u32::try_from(b.bs()?).unwrap_or(1).clamp(1, 1 << 16);
                spacing = [b.bd()?, b.bd()?];
            }
            Geo::Insert(Insert {
                block: 0,
                at,
                scale,
                rot,
                ext,
                cols,
                rows,
                spacing,
            })
        }
        0x0a => {
            b.rc()?;
            let p = b.bd3()?;
            if b.bd()? >= 0.0 {
                b.bd()?;
            }
            Geo::Vertex(p, b.bd()?)
        }
        _ => {
            b.rc()?;
            Geo::Vertex(b.bd3()?, 0.0)
        }
    };
    // the handles: the owner (entities inside a block or a polyline), then the common ones,
    // then a polyline's vertices
    let mut owner = None;
    let mut geo = geo;
    let needs = e.entmode == 0 || matches!(geo, Geo::Poly(..) | Geo::Insert(..));
    if let (true, Some(eb)) = (needs, endbit) {
        let mut h = Bits { b: data, p: eb };
        if e.entmode == 0 {
            owner = Some(h.href(own)?);
        }
        if let Geo::Insert(ref mut ins) = geo {
            common_handles(&mut h, &e, ver, own)?;
            ins.block = h.href(own)?;
        }
        if let Geo::Poly(_, _, ref mut verts, ref mut range) = geo {
            common_handles(&mut h, &e, ver, own)?;
            if ver >= 18 {
                for v in verts.iter_mut() {
                    *v = h.href(own)?;
                }
            } else {
                *range = Some((h.href(own)?, h.href(own)?));
            }
        }
    }
    Ok(Some(Ent {
        handle: own,
        entmode: e.entmode,
        owner,
        geo,
    }))
}

/// Skips an entity's common handles after its owner: reactors, extension dictionary, layer,
/// line type, neighbours, colour book, material, plot style, visual styles.
fn common_handles(h: &mut Bits, e: &Common, ver: u32, own: u64) -> R<()> {
    for _ in 0..e.nreact {
        h.href(own)?;
    }
    if e.xdic {
        h.href(own)?;
    }
    if ver <= 14 {
        h.href(own)?;
        if !e.bylayer_lt {
            h.href(own)?;
        }
    }
    if ver <= 15 && e.links {
        h.href(own)?;
        h.href(own)?;
    }
    if e.book {
        h.href(own)?;
    }
    if ver >= 15 {
        h.href(own)?;
        if e.lt == 3 {
            h.href(own)?;
        }
    }
    if ver >= 21 && e.mat == 3 {
        h.href(own)?;
    }
    if ver >= 15 && e.ps == 3 {
        h.href(own)?;
    }
    for _ in 0..e.vis {
        h.href(own)?;
    }
    Ok(())
}

/// The handle and base point of a BLOCK_HEADER object at `loc` (20.4.52); `None` for other
/// objects.
pub(crate) fn block_header(data: &[u8], loc: usize, ver: u32) -> R<Option<(u64, [f64; 3])>> {
    let Head { ty, mut bits, .. } = head(data, loc, ver)?;
    if ty != 0x31 {
        return Ok(None);
    }
    let b = &mut bits;
    let (_, handle) = b.h()?;
    let mut eed = b.bs()?;
    let mut guard = 0;
    while eed != 0 {
        let n = usize::try_from(eed).map_err(|_| "corrupt extended data size")?;
        b.h()?;
        b.skip_bytes(n)?;
        eed = b.bs()?;
        guard += 1;
        if guard > 1 << 16 {
            return Err("corrupt extended data".into());
        }
    }
    if ver <= 14 {
        b.rl()?;
    }
    b.bl()?;
    if ver >= 18 {
        b.bit()?;
    }
    if ver >= 27 {
        b.bit()?;
    }
    // the entry name: inline before R2007, in the string stream after
    if ver < 21 {
        b.t()?;
    }
    // the 64-flag, xrefindex + 1 (not stored from R2007 on, whatever the specification says:
    // the files' bits go from the 64-flag straight to the five flags), then xref-dependent,
    // anonymous, has attributes, is an xref, overlaid
    b.bit()?;
    if ver < 21 {
        b.bs()?;
    }
    for _ in 0..5 {
        b.bit()?;
    }
    if ver >= 15 {
        b.bit()?;
    }
    if ver >= 18 {
        b.bl()?;
    }
    Ok(Some((handle, b.bd3()?)))
}

/// The entity kind of the object at `loc`, by name, when it is drawn in model or paper space
/// (not inside a block definition or owned by another entity).
pub(crate) fn drawn_kind(
    data: &[u8],
    loc: usize,
    ver: u32,
    classes: &HashMap<i32, (String, bool)>,
) -> R<Option<String>> {
    let mut h = head(data, loc, ver)?;
    let name = match fixed(h.ty) {
        Some((n, true)) => n.to_string(),
        Some((_, false)) => return Ok(None),
        None => match classes.get(&h.ty) {
            Some((n, true)) => n.clone(),
            _ => return Ok(None),
        },
    };
    // the block records of model and paper space are not drawn entities
    if matches!(name.as_str(), "BLOCK" | "ENDBLK" | "SEQEND" | "VERTEX") {
        return Ok(None);
    }
    let e = common(&mut h.bits, ver)?;
    Ok((e.entmode != 0).then_some(name))
}
