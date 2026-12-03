//! Nurbix's kernel for the browser. Built for `wasm32-unknown-unknown` this is a WebAssembly
//! module with a plain C interface (no bindings generator): the page copies a STEP file into
//! memory it asks for with [`nurbix_alloc`], calls [`nurbix_step_mesh`] and reads the triangles
//! back from the buffer the result points to. Threads are not used there: the kernel's
//! parallel loops run on the one thread a page has.
//!
//! Every function also builds natively, where the tests run it.

use nurbix_brep::tess::{tessellate_part, TessParams};
use nurbix_mesh::TriMesh;
use nurbix_nurbs::Vec3;

/// The version of the module.
#[unsafe(no_mangle)]
pub extern "C" fn nurbix_version() -> u32 {
    let mut v = env!("CARGO_PKG_VERSION")
        .split('.')
        .map(|p| p.parse::<u32>().unwrap_or(0));
    let (a, b, c) = (
        v.next().unwrap_or(0),
        v.next().unwrap_or(0),
        v.next().unwrap_or(0),
    );
    a * 10_000 + b * 100 + c
}

/// `len` bytes of memory for the page to fill (give them back with [`nurbix_free`]).
#[unsafe(no_mangle)]
pub extern "C" fn nurbix_alloc(len: usize) -> *mut u8 {
    let mut v = vec![0u8; len.max(1)];
    let p = v.as_mut_ptr();
    std::mem::forget(v);
    p
}

/// Gives back memory from [`nurbix_alloc`] (or a result buffer) of `len` bytes.
///
/// # Safety
/// `p` must come from [`nurbix_alloc`] or a result of this module with that length, and not be
/// used again.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nurbix_free(p: *mut u8, len: usize) {
    if !p.is_null() {
        drop(unsafe { Vec::from_raw_parts(p, len.max(1), len.max(1)) });
    }
}

/// The meshes of all the parts of a STEP file, placed: `None` when it cannot be read.
pub fn step_mesh(text: &str) -> Option<TriMesh> {
    let model = nurbix_step::read_step(text).ok()?;
    let mut out = TriMesh::default();
    for inst in &model.instances {
        let part = model.parts.get(inst.part)?;
        let (m, _) = tessellate_part(part, &TessParams::for_part(part));
        out.append(&TriMesh {
            vertices: m.vertices.iter().map(|v| inst.xform.point(*v)).collect(),
            normals: Vec::new(),
            triangles: m.triangles,
        });
    }
    Some(out)
}

/// The mesh as the buffer [`nurbix_step_mesh`] hands back: the triangle count (u32), then
/// three f32 corners (x, y, z) per triangle.
pub fn pack(m: &TriMesh) -> Vec<u8> {
    let mut out = Vec::with_capacity(4 + m.triangles.len() * 36);
    out.extend_from_slice(&(m.triangles.len() as u32).to_le_bytes());
    for t in &m.triangles {
        for &i in t {
            let v = m.vertices[i as usize];
            for c in [v.x, v.y, v.z] {
                out.extend_from_slice(&(c as f32).to_le_bytes());
            }
        }
    }
    out
}

thread_local! {
    static LAST_LEN: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

/// Reads the STEP text in `len` bytes at `p` and meshes it; returns a buffer laid out as
/// [`pack`] says (its length from [`nurbix_last_len`]), or null when the file cannot be read.
///
/// # Safety
/// `p` must point to `len` readable bytes.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nurbix_step_mesh(p: *const u8, len: usize) -> *mut u8 {
    let bytes = unsafe { std::slice::from_raw_parts(p, len) };
    let Some(m) = step_mesh(&String::from_utf8_lossy(bytes)) else {
        return std::ptr::null_mut();
    };
    let mut v = pack(&m);
    v.shrink_to_fit();
    LAST_LEN.with(|l| l.set(v.len()));
    let out = v.as_mut_ptr();
    std::mem::forget(v);
    out
}

/// The length of the last buffer [`nurbix_step_mesh`] returned.
#[unsafe(no_mangle)]
pub extern "C" fn nurbix_last_len() -> usize {
    LAST_LEN.with(|l| l.get())
}

/// A check the page can run with nothing to read: a 40 × 30 × 20 block less a Ø16 bore through
/// it, made with the B-Rep boolean and meshed; its volume (24 000 − 64π·20 ≈ 19 978.76).
#[unsafe(no_mangle)]
pub extern "C" fn nurbix_selftest() -> f64 {
    use nurbix_brep::primitives::{box_part, cylinder_part};
    let block = box_part(40.0, 30.0, 20.0);
    let bore = cylinder_part(8.0, 40.0).transformed(&nurbix_brep::Xform::translation(Vec3::new(
        20.0, 15.0, -10.0,
    )));
    match nurbix_brep::boolean(&block, &bore, nurbix_mesh::csg::BoolOp::Subtract) {
        Ok(part) => {
            let (mut m, _) = tessellate_part(&part, &TessParams::for_part(&part));
            m.weld(1e-9);
            m.signed_volume()
        }
        Err(_) => -1.0,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_self_test_bores_a_block() {
        let v = nurbix_selftest();
        let want = 24_000.0 - std::f64::consts::PI * 64.0 * 20.0;
        assert!((v - want).abs() < 2e-3 * want, "{v} vs {want}");
        assert_eq!(nurbix_version(), 100);
    }

    #[test]
    fn a_step_file_comes_back_as_packed_triangles() {
        let part = nurbix_brep::primitives::box_part(10.0, 20.0, 30.0);
        let text = nurbix_step::write_step(&[part], "box");
        let p = nurbix_alloc(text.len());
        unsafe { std::ptr::copy_nonoverlapping(text.as_ptr(), p, text.len()) };
        let out = unsafe { nurbix_step_mesh(p, text.len()) };
        assert!(!out.is_null());
        let len = nurbix_last_len();
        let buf = unsafe { std::slice::from_raw_parts(out, len) }.to_vec();
        unsafe {
            nurbix_free(p, text.len());
            nurbix_free(out, len);
        }
        let n = u32::from_le_bytes(buf[..4].try_into().unwrap()) as usize;
        assert_eq!(buf.len(), 4 + n * 36);
        assert_eq!(n, 12);
        // the triangles enclose the box
        let f = |k: usize| f32::from_le_bytes(buf[4 + 4 * k..8 + 4 * k].try_into().unwrap()) as f64;
        let vol: f64 = (0..n)
            .map(|t| {
                let v = |c: usize| {
                    Vec3::new(f(t * 9 + c * 3), f(t * 9 + c * 3 + 1), f(t * 9 + c * 3 + 2))
                };
                v(0).dot(v(1).cross(v(2))) / 6.0
            })
            .sum();
        assert!((vol - 6000.0).abs() < 1e-3, "{vol}");
        assert!(unsafe { nurbix_step_mesh(b"nonsense".as_ptr(), 8) }.is_null());
    }
}
