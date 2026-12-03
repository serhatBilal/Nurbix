//! Point clouds read from scanners' files: XYZ / ASC text (a point a line), PCD (the Point
//! Cloud Library's format, ASCII or binary) and PLY (ASCII or binary little-endian; its faces
//! too when it has them, as a mesh). Only the positions are read; colours, normals and other
//! fields are passed over.

use crate::TriMesh;
use nurbix_nurbs::Vec3;

/// What a point-cloud file held: its points, and its triangles when it is a mesh (PLY).
#[derive(Clone, Debug, Default)]
pub struct Cloud {
    pub points: Vec<Vec3>,
    pub triangles: Vec<[u32; 3]>,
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
}

/// The cloud in `data`, the format told by `ext` (xyz, asc, txt, pts, pcd, ply).
pub fn read(data: &[u8], ext: &str) -> Result<Cloud, String> {
    match ext.to_ascii_lowercase().as_str() {
        "pcd" => read_pcd(data),
        "ply" => read_ply(data),
        _ => read_xyz(data),
    }
}

/// XYZ / ASC text: the first three numbers of each line (separated by spaces, tabs, commas
/// or semicolons); lines that do not start with three numbers (headers, comments) are passed.
pub fn read_xyz(data: &[u8]) -> Result<Cloud, String> {
    let text = String::from_utf8_lossy(data);
    let mut points = Vec::new();
    for line in text.lines() {
        let mut nums = line
            .split(|c: char| c.is_whitespace() || c == ',' || c == ';')
            .filter(|w| !w.is_empty())
            .map(|w| w.parse::<f64>());
        if let (Some(Ok(x)), Some(Ok(y)), Some(Ok(z))) = (nums.next(), nums.next(), nums.next()) {
            if x.is_finite() && y.is_finite() && z.is_finite() {
                points.push(Vec3::new(x, y, z));
            }
        }
    }
    if points.is_empty() {
        return Err("no points (lines of three numbers) in the file".into());
    }
    Ok(Cloud {
        points,
        triangles: Vec::new(),
    })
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
/// text (`DATA ascii`) or packed values (`DATA binary`); compressed data is not read.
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
    let mut points = Vec::with_capacity(n);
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
                let p = Vec3::new(get(ix), get(iy), get(iz));
                if p.x.is_finite() && p.y.is_finite() && p.z.is_finite() {
                    points.push(p);
                }
            }
        }
        "binary" => {
            if sizes.len() != fields.len() || types.len() != fields.len() {
                return Err("SIZE or TYPE do not match FIELDS".into());
            }
            let offs: Vec<usize> = (0..fields.len())
                .map(|f| (0..f).map(|g| sizes[g] * counts[g]).sum())
                .collect();
            let stride: usize = (0..fields.len()).map(|f| sizes[f] * counts[f]).sum();
            let value = |rec: &[u8], f: usize| -> f64 {
                let b = &rec[offs[f]..offs[f] + sizes[f]];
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
            for k in 0..n {
                let Some(rec) = data.get(start + k * stride..start + (k + 1) * stride) else {
                    break;
                };
                let p = Vec3::new(value(rec, ix), value(rec, iy), value(rec, iz));
                if p.x.is_finite() && p.y.is_finite() && p.z.is_finite() {
                    points.push(p);
                }
            }
        }
        other => {
            return Err(format!(
                "PCD data '{other}' is not read (only ascii and binary)"
            ))
        }
    }
    if points.is_empty() {
        return Err("no points in the file".into());
    }
    Ok(Cloud {
        points,
        triangles: Vec::new(),
    })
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
/// into triangles), in ASCII or binary little-endian.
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
                        if let (Some(x), Some(y), Some(z)) = (at("x"), at("y"), at("z")) {
                            cloud.points.push(Vec3::new(vals[x], vals[y], vals[z]));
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
        "binary_little_endian" => {
            let mut at = start;
            for e in &elements {
                for _ in 0..e.count {
                    let mut xyz = [f64::NAN; 3];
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
                        cloud.points.push(Vec3::new(xyz[0], xyz[1], xyz[2]));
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
}
