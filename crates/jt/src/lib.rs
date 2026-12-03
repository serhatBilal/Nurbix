//! JT reader (`.jt`, JT File Format 9 and 10): the tessellated parts of a file, placed by its
//! assembly, with their names and colours, in millimetres.
//!
//! A part's finest level of detail is read: its triangles (stored by the JT 9 topology coder),
//! vertex coordinates and normals. Each decoded topology and vertex array is checked against
//! the hash the file stores with it. Other shape kinds (polylines, points, primitives), B-Rep
//! segments (JT B-Rep, XT B-Rep), PMI and textures are not read; JT 8 files are refused with a
//! message.
//!
//! The data structures and operators read here are those of the JT File Format Reference
//! Version 9.5 Rev-A and Version 10.0, © Siemens Product Lifecycle Management
//! Software Inc., used under its
//! Intellectual Property License Terms. JT is a trademark of Siemens. Where the reference is
//! silent (the JT 9 bit-length codec layout, the JT 10 probability table) the reading follows
//! FerroJT (MIT, © 2024 Maksym
//! Pavlenko); every array read that way is still checked by the file's own hashes.
#![forbid(unsafe_code)]

mod codec;
mod file;
mod lsg;
mod shape;
mod topo;

#[cfg(test)]
mod tests;

pub use lsg::{JtModel, JtPart};

/// Reads a JT file: its parts (tessellations placed by their assembly instances) in
/// millimetres.
pub fn read_jt(data: &[u8]) -> Result<JtModel, String> {
    let (version, major) = file::version(data)?;
    if major < 9 {
        return Err(format!(
            "{version} files are not read (JT 9 and 10 are); save the file as JT 10"
        ));
    }
    if major > 10 {
        return Err(format!(
            "{version} files are not read (JT 9 and 10 are); save the file as JT 10"
        ));
    }
    lsg::model(&file::JtFile::open(data)?)
}
