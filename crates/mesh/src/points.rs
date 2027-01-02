//! Scanners' files read: XYZ / ASC / PTS text (a point a line, with its normal where six
//! numbers give one), PTX (with the scanner's place), PCD (the Point Cloud Library's format,
//! ASCII, binary or compressed), PLY (ASCII or binary; its faces too when it has them, as a
//! mesh) and E57 ([`e57`]). Colours and other fields are passed over.

pub mod e57;

use crate::scan::join::Place;
use crate::scan::Scan;
use crate::TriMesh;
use nurbix_nurbs::Vec3;

/// What a scanner's file held of one scan: its points, the way out of the part at each where
/// told (none or as many as there are points), its triangles when it is a mesh, and where the
/// scanner stood.
#[derive(Clone, Debug, Default)]
pub struct Cloud {
    pub name: String,
    pub points: Vec<Vec3>,
    pub normals: Vec<Vec3>,
    pub triangles: Vec<[u32; 3]>,
    pub eye: Option<Vec3>,
}

impl Cloud {
    /// The cloud as a mesh (its triangles, if any).
    pub fn mesh(&self) -> TriMesh {
        TriMesh {
            vertices: self.points.clone(),
            normals: Vec::new(),
            triangles: self.triangles.clone(),
        }
    }

    /// A point that is one, with its normal if it has one.
    fn put(&mut self, p: Vec3, way: Option<Vec3>) {
        if !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite()) {
            return;
        }
        self.points.push(p);
        if let Some(n) = way {
            let long = n.length();
            self.normals.push(match long > 1e-6 && long.is_finite() {
                true => n * (1.0 / long),
                false => Vec3::ZERO,
            });
        }
    }

    fn metres(&mut self) {
        self.points.iter_mut().for_each(|p| *p = *p * 1000.0);
        self.eye = self.eye.map(|e| e * 1000.0);
    }

    /// The points with the way out at each: those told, or turned to where the scanner stood.
    pub fn scan(&self) -> Scan {
        let whole = self.normals.len() == self.points.len()
            && self.normals.iter().all(|n| n.dot(*n) > 0.25);
        let mut out = Scan {
            points: self.points.clone(),
            normals: whole.then(|| self.normals.clone()),
        };
        if let (None, Some(eye)) = (&out.normals, self.eye) {
            out.turn_to(eye);
        }
        out
    }
}

/// The cloud in `data`, the format told by `ext`; several scans in a file as one.
pub fn read(data: &[u8], ext: &str) -> Result<Cloud, String> {
    let mut all = read_all(data, ext)?.into_iter();
    let mut out = all.next().unwrap_or_default();
    for c in all {
        let n = out.points.len() as u32;
        if out.normals.len() != out.points.len() || c.normals.len() != c.points.len() {
            out.normals.clear();
        } else {
            out.normals.extend(c.normals);
        }
        out.points.extend(c.points);
        out.triangles
            .extend(c.triangles.iter().map(|t| t.map(|i| i + n)));
        out.eye = None;
    }
    Ok(out)
}

/// The scans in `data`, the format told by `ext` (xyz, asc, txt, pts, ptx, pcd, ply, e57, stl,
/// obj).
pub fn read_all(data: &[u8], ext: &str) -> Result<Vec<Cloud>, String> {
    let meshed = |m: Result<TriMesh, crate::Error>| {
        let mut m = m.map_err(|e| e.to_string())?;
        let size = m.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
        m.weld(1e-7 * size);
        Ok(vec![Cloud {
            points: m.vertices,
            triangles: m.triangles,
            ..Cloud::default()
        }])
    };
    match ext.to_ascii_lowercase().as_str() {
        "pcd" => read_pcd(data).map(|c| vec![c]),
        "ply" => read_ply(data).map(|c| vec![c]),
        "ptx" => read_ptx(data),
        "e57" => e57::read(data),
        "stl" => meshed(crate::io::read_stl(data)),
        "obj" => meshed(crate::io::read_obj(&String::from_utf8_lossy(data))),
        _ => read_xyz(data).map(|c| vec![c]),
    }
}

/// The numbers of a line, up to the first word that is none.
fn numbers(line: &str) -> Vec<f64> {
    line.split(|c: char| c.is_whitespace() || c == ',' || c == ';')
        .filter(|w| !w.is_empty())
        .map_while(|w| w.parse::<f64>().ok())
        .collect()
}

/// PTX text: for each scan how many columns and rows, where the scanner stood and its axes, a
/// matrix that places the points, then a point a line (0 0 0 where nothing was seen).
pub fn read_ptx(data: &[u8]) -> Result<Vec<Cloud>, String> {
    let text = String::from_utf8_lossy(data);
    let mut lines = text.lines().map(numbers);
    let mut out: Vec<Cloud> = Vec::new();
    while let Some(first) = lines.next() {
        if first.is_empty() {
            continue;
        }
        let rows = lines.next().filter(|r| r.len() == 1 && first.len() == 1);
        let rows = rows.ok_or("not a PTX file, or a damaged one")?;
        let (w, h) = (first[0].max(0.0), rows[0].max(0.0));
        let head: Vec<Vec<f64>> = lines.by_ref().take(8).collect();
        let whole = head.len() == 8
            && head[..4].iter().all(|l| l.len() >= 3)
            && head[4..].iter().all(|l| l.len() >= 4);
        if !whole {
            return Err("not a PTX file, or a damaged one".into());
        }
        // (a point stands before the matrix: its rows are the axes, the last one the shift)
        let m = &head[4..];
        let place = Place {
            r: std::array::from_fn(|i| std::array::from_fn(|j| m[j][i])),
            t: Vec3::new(m[3][0], m[3][1], m[3][2]),
        };
        let mut c = Cloud {
            name: (out.len() + 1).to_string(),
            eye: Some(Vec3::new(head[0][0], head[0][1], head[0][2])),
            ..Cloud::default()
        };
        for p in lines.by_ref().take((w * h) as usize) {
            if p.len() < 3 {
                return Err("the file ends early".into());
            }
            if p[..3] != [0.0; 3] {
                c.put(place.point(Vec3::new(p[0], p[1], p[2])), None);
            }
        }
        c.metres();
        out.push(c);
    }
    out.retain(|c| !c.points.is_empty());
    match out.is_empty() {
        true => Err("no points in the file".into()),
        false => Ok(out),
    }
}

/// XYZ / ASC text: the first three numbers of each line (separated by spaces, tabs, commas
/// or semicolons), and the last three as the normal where they are one on every line; lines
/// that do not start with three numbers (headers, comments) are passed.
pub fn read_xyz(data: &[u8]) -> Result<Cloud, String> {
    let text = String::from_utf8_lossy(data);
    let mut out = Cloud::default();
    let mut told = true;
    for line in text.lines() {
        let v = numbers(line);
        if v.len() < 3 {
            continue;
        }
        let n = match &v[3..] {
            [.., x, y, z] => Vec3::new(*x, *y, *z),
            _ => Vec3::ZERO,
        };
        told &= (n.length() - 1.0).abs() < 0.02;
        out.put(Vec3::new(v[0], v[1], v[2]), told.then_some(n));
    }
    if out.points.is_empty() {
        return Err("no points (lines of three numbers) in the file".into());
    }
    if !told {
        out.normals.clear();
    }
    Ok(out)
}

/// The bytes of a header up to and including the line starting with `last`, as text lines,
/// and where the data after it begins.
fn header(data: &[u8], last: &str) -> Result<(Vec<String>, usize), String> {
    let mut lines = Vec::new();
    let mut at = 0;
    while at < data.len() {
        let end = data[at..]
            .iter()
            .position(|&b| b == b'\n')
            .map_or(data.len(), |p| at + p);
        let line = String::from_utf8_lossy(&data[at..end]).trim().to_string();
        at = (end + 1).min(data.len());
        let done = line.to_ascii_lowercase().starts_with(last);
        lines.push(line);
        if done {
            return Ok((lines, at));
        }
        if lines.len() > 1000 {
            break;
        }
    }
    Err(format!("no '{last}' line ending the header"))
}

/// PCD: the `FIELDS`, `SIZE`, `TYPE`, `COUNT` and `POINTS` of its header, then the points as
/// text (`DATA ascii`), as packed values (`DATA binary`) or as those field by field, compressed
/// (`DATA binary_compressed`).
pub fn read_pcd(data: &[u8]) -> Result<Cloud, String> {
    let (lines, start) = header(data, "data")?;
    let field = |name: &str| -> Vec<String> {
        lines
            .iter()
            .find(|l| l.to_ascii_uppercase().starts_with(name))
            .map(|l| l.split_whitespace().skip(1).map(str::to_string).collect())
            .unwrap_or_default()
    };
    let fields = field("FIELDS");
    let sizes: Vec<usize> = field("SIZE")
        .iter()
        .filter_map(|s| s.parse().ok())
        .collect();
    let types = field("TYPE");
    let counts: Vec<usize> = {
        let c: Vec<usize> = field("COUNT")
            .iter()
            .filter_map(|s| s.parse().ok())
            .collect();
        if c.len() == fields.len() {
            c
        } else {
            vec![1; fields.len()]
        }
    };
    let n: usize = field("POINTS")
        .first()
        .and_then(|s| s.parse().ok())
        .or_else(|| {
            let w = field("WIDTH").first()?.parse::<usize>().ok()?;
            let h = field("HEIGHT").first()?.parse::<usize>().ok()?;
            Some(w * h)
        })
        .ok_or("no POINTS in the header")?;
    let kind = lines
        .last()
        .and_then(|l| l.split_whitespace().nth(1))
        .unwrap_or("")
        .to_ascii_lowercase();
    let index = |name: &str| fields.iter().position(|f| f == name);
    let (ix, iy, iz) = (
        index("x").ok_or("no x field")?,
        index("y").ok_or("no y field")?,
        index("z").ok_or("no z field")?,
    );
    let way = ["normal_x", "normal_y", "normal_z"].map(index);
    let way = match way {
        [Some(a), Some(b), Some(c)] => Some([a, b, c]),
        _ => None,
    };
    let mut out = Cloud::default();
    let mut take = |get: &dyn Fn(usize) -> f64| {
        let n = way.map(|w| w.map(get));
        out.put(
            Vec3::new(get(ix), get(iy), get(iz)),
            n.map(|[x, y, z]| Vec3::new(x, y, z)),
        );
    };
    match kind.as_str() {
        "ascii" => {
            // the value number of each field, counting repeated ones
            let first: Vec<usize> = (0..fields.len())
                .map(|f| counts[..f].iter().sum())
                .collect();
            let text = String::from_utf8_lossy(&data[start..]);
            for line in text.lines().take(n) {
                let vals: Vec<f64> = line
                    .split_whitespace()
                    .map(|w| w.parse::<f64>().unwrap_or(f64::NAN))
                    .collect();
                let get = |f: usize| vals.get(first[f]).copied().unwrap_or(f64::NAN);
                take(&get);
            }
        }
        "binary" | "binary_compressed" => {
            if sizes.len() != fields.len() || types.len() != fields.len() {
                return Err("SIZE or TYPE do not match FIELDS".into());
            }
            let offs: Vec<usize> = (0..fields.len())
                .map(|f| (0..f).map(|g| sizes[g] * counts[g]).sum())
                .collect();
            let stride: usize = (0..fields.len()).map(|f| sizes[f] * counts[f]).sum();
            let value = |b: &[u8], f: usize| -> f64 {
                match (types[f].as_str(), sizes[f]) {
                    ("F", 4) => f32::from_le_bytes([b[0], b[1], b[2], b[3]]) as f64,
                    ("F", 8) => f64::from_le_bytes(b.try_into().unwrap_or([0; 8])),
                    ("I", 4) => i32::from_le_bytes([b[0], b[1], b[2], b[3]]) as f64,
                    ("U", 4) => u32::from_le_bytes([b[0], b[1], b[2], b[3]]) as f64,
                    ("I", 2) => i16::from_le_bytes([b[0], b[1]]) as f64,
                    ("U", 2) => u16::from_le_bytes([b[0], b[1]]) as f64,
                    _ => f64::NAN,
                }
            };
            let packed = kind != "binary";
            let own = data.get(start..).unwrap_or_default();
            let all = match packed {
                true => unpacked(own)?,
                false => own.to_vec(),
            };
            let n = n.min(all.len() / stride.max(1));
            for k in 0..n {
                take(&|f: usize| {
                    // (compressed, all values of a field lie together)
                    let at = match packed {
                        true => offs[f] * n + k * sizes[f] * counts[f],
                        false => k * stride + offs[f],
                    };
                    all.get(at..at + sizes[f]).map_or(f64::NAN, |b| value(b, f))
                });
            }
        }
        other => return Err(format!("PCD data '{other}' is not read")),
    }
    if out.points.is_empty() {
        return Err("no points in the file".into());
    }
    Ok(out)
}

/// The bytes of a compressed block (LZF): its two sizes, then runs of bytes as they are and of
/// bytes that stood shortly before.
fn unpacked(data: &[u8]) -> Result<Vec<u8>, String> {
    let bad = || "the points in the file are damaged".to_string();
    let size = |at: usize| -> Option<usize> {
        let b: [u8; 4] = data.get(at..at + 4)?.try_into().ok()?;
        Some(u32::from_le_bytes(b) as usize)
    };
    let (long, whole) = (size(0).ok_or_else(bad)?, size(4).ok_or_else(bad)?);
    let own = data.get(8..8 + long).ok_or_else(bad)?;
    let mut out: Vec<u8> = Vec::with_capacity(whole.min(1 << 28));
    let mut at = 0;
    while at < own.len() {
        let c = own[at] as usize;
        at += 1;
        if c < 32 {
            out.extend_from_slice(own.get(at..at + c + 1).ok_or_else(bad)?);
            at += c + 1;
            continue;
        }
        let mut n = c >> 5;
        if n == 7 {
            n += *own.get(at).ok_or_else(bad)? as usize;
            at += 1;
        }
        let back = (c & 31) << 8 | *own.get(at).ok_or_else(bad)? as usize;
        at += 1;
        let from = out.len().checked_sub(back + 1).ok_or_else(bad)?;
        for k in 0..n + 2 {
            out.push(out[from + k]);
        }
    }
    match out.len() == whole {
        true => Ok(out),
        false => Err(bad()),
    }
}

/// A PLY property: its name, its type, and for a list its count's and items' types.
type Property = (String, String, Option<(String, String)>);

/// A PLY element: its name, count and properties.
struct Element {
    name: String,
    count: usize,
    props: Vec<Property>,
}

fn ply_size(t: &str) -> usize {
    match t {
        "char" | "uchar" | "int8" | "uint8" => 1,
        "short" | "ushort" | "int16" | "uint16" => 2,
        "int" | "uint" | "float" | "int32" | "uint32" | "float32" => 4,
        "double" | "float64" => 8,
        _ => 0,
    }
}

fn ply_value(b: &[u8], t: &str) -> f64 {
    match t {
        "char" | "int8" => b[0] as i8 as f64,
        "uchar" | "uint8" => b[0] as f64,
        "short" | "int16" => i16::from_le_bytes([b[0], b[1]]) as f64,
        "ushort" | "uint16" => u16::from_le_bytes([b[0], b[1]]) as f64,
        "int" | "int32" => i32::from_le_bytes([b[0], b[1], b[2], b[3]]) as f64,
        "uint" | "uint32" => u32::from_le_bytes([b[0], b[1], b[2], b[3]]) as f64,
        "float" | "float32" => f32::from_le_bytes([b[0], b[1], b[2], b[3]]) as f64,
        "double" | "float64" => f64::from_le_bytes(b[..8].try_into().unwrap_or([0; 8])),
        _ => f64::NAN,
    }
}

/// PLY: its `vertex` element's x, y, z, and its `face` element's vertex lists (polygons fanned
/// into triangles), in ASCII or binary; the normals of the vertices where told.
pub fn read_ply(data: &[u8]) -> Result<Cloud, String> {
    if !data.starts_with(b"ply") {
        return Err("not a PLY file".into());
    }
    let (lines, start) = header(data, "end_header")?;
    let format = lines
        .iter()
        .find(|l| l.starts_with("format"))
        .and_then(|l| l.split_whitespace().nth(1))
        .unwrap_or("")
        .to_string();
    let mut elements: Vec<Element> = Vec::new();
    for l in &lines {
        let w: Vec<&str> = l.split_whitespace().collect();
        match w.as_slice() {
            ["element", name, count] => elements.push(Element {
                name: name.to_string(),
                count: count.parse().map_err(|_| "bad element count")?,
                props: Vec::new(),
            }),
            ["property", "list", ct, it, name] => {
                if let Some(e) = elements.last_mut() {
                    e.props.push((
                        name.to_string(),
                        String::new(),
                        Some((ct.to_string(), it.to_string())),
                    ));
                }
            }
            ["property", t, name] => {
                if let Some(e) = elements.last_mut() {
                    e.props.push((name.to_string(), t.to_string(), None));
                }
            }
            _ => {}
        }
    }
    let mut cloud = Cloud::default();
    // (every vertex is kept, for the faces' numbers)
    let vertex = |cloud: &mut Cloud, p: Vec3, n: Option<Vec3>| {
        cloud.points.push(p);
        cloud.normals.extend(n);
    };
    let take_face = |cloud: &mut Cloud, idx: &[f64]| {
        let v: Vec<u32> = idx.iter().map(|&i| i as u32).collect();
        for k in 1..v.len().saturating_sub(1) {
            cloud.triangles.push([v[0], v[k], v[k + 1]]);
        }
    };
    match format.as_str() {
        "ascii" => {
            let text = String::from_utf8_lossy(&data[start..]);
            let mut rows = text.lines();
            for e in &elements {
                for _ in 0..e.count {
                    let Some(row) = rows.next() else { break };
                    let vals: Vec<f64> = row
                        .split_whitespace()
                        .map(|w| w.parse::<f64>().unwrap_or(f64::NAN))
                        .collect();
                    if e.name == "vertex" {
                        let at = |n: &str| e.props.iter().position(|p| p.0 == n);
                        let get = |n: &str| at(n).and_then(|k| vals.get(k)).copied();
                        let three =
                            |a: &str, b: &str, c: &str| Some(Vec3::new(get(a)?, get(b)?, get(c)?));
                        if let Some(p) = three("x", "y", "z") {
                            vertex(&mut cloud, p, three("nx", "ny", "nz"));
                        }
                    } else if e.name == "face" {
                        // the first list: its count then the indices
                        if let Some(&n) = vals.first() {
                            let n = n as usize;
                            if vals.len() > n {
                                take_face(&mut cloud, &vals[1..=n]);
                            }
                        }
                    }
                }
            }
        }
        "binary_little_endian" | "binary_big_endian" => {
            let big = format == "binary_big_endian";
            let ply_value = |b: &[u8], t: &str| match big {
                true => {
                    let mut own = [0u8; 8];
                    let n = b.len().min(8);
                    own[..n].copy_from_slice(&b[..n]);
                    own[..n].reverse();
                    ply_value(&own[..n], t)
                }
                false => ply_value(b, t),
            };
            let mut at = start;
            for e in &elements {
                for _ in 0..e.count {
                    let mut xyz = [f64::NAN; 3];
                    let mut way = [f64::NAN; 3];
                    let mut list: Vec<f64> = Vec::new();
                    for (name, t, l) in &e.props {
                        match l {
                            None => {
                                let s = ply_size(t);
                                let b = data.get(at..at + s).ok_or("the file ends early")?;
                                let v = ply_value(b, t);
                                at += s;
                                match name.as_str() {
                                    "x" => xyz[0] = v,
                                    "y" => xyz[1] = v,
                                    "z" => xyz[2] = v,
                                    "nx" => way[0] = v,
                                    "ny" => way[1] = v,
                                    "nz" => way[2] = v,
                                    _ => {}
                                }
                            }
                            Some((ct, it)) => {
                                let cs = ply_size(ct);
                                let b = data.get(at..at + cs).ok_or("the file ends early")?;
                                let n = ply_value(b, ct) as usize;
                                at += cs;
                                let is = ply_size(it);
                                for _ in 0..n {
                                    let b = data.get(at..at + is).ok_or("the file ends early")?;
                                    list.push(ply_value(b, it));
                                    at += is;
                                }
                            }
                        }
                    }
                    if e.name == "vertex" {
                        let n = (!way[0].is_nan()).then(|| Vec3::new(way[0], way[1], way[2]));
                        vertex(&mut cloud, Vec3::new(xyz[0], xyz[1], xyz[2]), n);
                    } else if e.name == "face" {
                        take_face(&mut cloud, &list);
                    }
                }
            }
        }
        other => return Err(format!("PLY format '{other}' is not read")),
    }
    if cloud.points.is_empty() {
        return Err("no vertices in the file".into());
    }
    let n = cloud.points.len() as u32;
    cloud.triangles.retain(|t| t.iter().all(|&i| i < n));
    let whole = |v: &[Vec3]| v.iter().all(|p| (p.x + p.y + p.z).is_finite());
    if !whole(&cloud.points) {
        return Err("a vertex in the file is not a number".into());
    }
    if cloud.normals.len() != cloud.points.len() || !whole(&cloud.normals) {
        cloud.normals.clear();
    }
    Ok(cloud)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn xyz_text_with_a_header_and_commas() {
        let c = read_xyz(b"# scan\nX Y Z\n1 2 3\n4,5,6,255,0,0\n\n7;8;9\n").unwrap();
        assert_eq!(
            c.points,
            vec![
                Vec3::new(1.0, 2.0, 3.0),
                Vec3::new(4.0, 5.0, 6.0),
                Vec3::new(7.0, 8.0, 9.0)
            ]
        );
        assert!(read_xyz(b"nothing here\n").is_err());
    }

    #[test]
    fn pcd_ascii_and_binary() {
        let ascii = b"# .PCD v0.7\nVERSION 0.7\nFIELDS x y z rgb\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH 2\nHEIGHT 1\nPOINTS 2\nDATA ascii\n1 2 3 0\n4 5 6 0\n";
        let c = read_pcd(ascii).unwrap();
        assert_eq!(
            c.points,
            vec![Vec3::new(1.0, 2.0, 3.0), Vec3::new(4.0, 5.0, 6.0)]
        );
        let mut bin = b"VERSION 0.7\nFIELDS intensity x y z\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH 2\nHEIGHT 1\nPOINTS 2\nDATA binary\n".to_vec();
        for p in [[9.0f32, 1.5, -2.0, 3.25], [9.0, 0.0, 0.5, -1.0]] {
            for v in p {
                bin.extend_from_slice(&v.to_le_bytes());
            }
        }
        let c = read_pcd(&bin).unwrap();
        assert_eq!(
            c.points,
            vec![Vec3::new(1.5, -2.0, 3.25), Vec3::new(0.0, 0.5, -1.0)]
        );
    }

    #[test]
    fn ply_ascii_and_binary_with_faces() {
        let ascii = b"ply\nformat ascii 1.0\ncomment made by hand\nelement vertex 4\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nelement face 1\nproperty list uchar int vertex_indices\nend_header\n0 0 0 255\n1 0 0 255\n1 1 0 255\n0 1 0 255\n4 0 1 2 3\n";
        let c = read_ply(ascii).unwrap();
        assert_eq!(c.points.len(), 4);
        assert_eq!(c.triangles, vec![[0, 1, 2], [0, 2, 3]]);
        let mut bin = b"ply\nformat binary_little_endian 1.0\nelement vertex 3\nproperty double x\nproperty double y\nproperty double z\nelement face 1\nproperty list uchar uint vertex_indices\nend_header\n".to_vec();
        for p in [[0.0f64, 0.0, 1.0], [2.0, 0.0, 1.0], [0.0, 3.0, 1.0]] {
            for v in p {
                bin.extend_from_slice(&v.to_le_bytes());
            }
        }
        bin.push(3);
        for i in [0u32, 1, 2] {
            bin.extend_from_slice(&i.to_le_bytes());
        }
        let c = read_ply(&bin).unwrap();
        assert_eq!(c.points[1], Vec3::new(2.0, 0.0, 1.0));
        assert_eq!(c.triangles, vec![[0, 1, 2]]);
    }

    #[test]
    fn normals_come_with_the_points() {
        let c = read_xyz(b"1 2 3 200 0 0 1\n4 5 6 200 0.6 0 0.8\n").unwrap();
        assert_eq!(c.normals[1], Vec3::new(0.6, 0.0, 0.8));
        assert!(read_xyz(b"1 2 3 200 0 0 1\n4 5 6 200 7 8 9\n")
            .unwrap()
            .normals
            .is_empty());
        let ply = b"ply\nformat binary_big_endian 1.0\nelement vertex 1\nproperty float x\nproperty float y\nproperty float z\nproperty float nx\nproperty float ny\nproperty float nz\nend_header\n";
        let mut ply = ply.to_vec();
        for v in [1.5f32, -2.0, 0.25, 0.0, -1.0, 0.0] {
            ply.extend(v.to_be_bytes());
        }
        let c = read_ply(&ply).unwrap();
        assert_eq!(
            (c.points[0], c.normals[0]),
            (Vec3::new(1.5, -2.0, 0.25), Vec3::new(0.0, -1.0, 0.0))
        );
    }

    #[test]
    fn a_compressed_cloud() {
        // (as it is, and then a run that stood before: x = 1, 1, 1, 1; y and z 0)
        let mut own = vec![3u8];
        own.extend(1.0f32.to_le_bytes());
        own.extend([7 << 5, 3, 3]);
        own.extend([0, 0, 7 << 5, 22, 0]);
        let mut data = b"FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 4\nHEIGHT 1\nPOINTS 4\nDATA binary_compressed\n".to_vec();
        data.extend((own.len() as u32).to_le_bytes());
        data.extend(48u32.to_le_bytes());
        data.extend(&own);
        let c = read_pcd(&data).unwrap();
        assert_eq!(c.points, vec![Vec3::new(1.0, 0.0, 0.0); 4]);
        data.truncate(data.len() - 2);
        assert!(read_pcd(&data).is_err());
    }

    #[test]
    fn a_ptx_scan_lies_where_its_matrix_says() {
        let text = b"2\n2\n1 0 0\n1 0 0\n0 1 0\n0 0 1\n0 1 0 0\n-1 0 0 0\n0 0 1 0\n1 0 0 1\n1 2 3 0.5\n0 0 0 0.5\n0.5 0 0 0.5\n0 0 1 0.5\n";
        let c = read_ptx(text).unwrap();
        assert_eq!(c.len(), 1);
        assert_eq!(c[0].points[0], Vec3::new(-1000.0, 1000.0, 3000.0));
        assert_eq!(c[0].points.len(), 3);
        assert_eq!(c[0].eye, Some(Vec3::new(1000.0, 0.0, 0.0)));
    }
}
