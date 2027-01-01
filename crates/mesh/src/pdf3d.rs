//! 3D PDF (ISO 32000-1, 13.6): one page filled by a 3D annotation that holds the scene as U3D,
//! with a default view from a camera and a poster image, which viewers without 3D show in its
//! place (and 3D viewers before the annotation is activated).

use crate::render::{Image, View};
use crate::u3d::{self, Part};
use nurbix_nurbs::Vec3;
use std::fmt::Write;

/// Page width in points (the height follows the view's aspect ratio).
const PAGE_WIDTH: f64 = 720.0;

/// `s` as a PDF text string: literal when it is printable ASCII, else UTF-16 with a byte order
/// mark.
fn text(s: &str) -> String {
    if s.bytes().all(|b| (32..127).contains(&b)) {
        let mut out = String::from("(");
        for c in s.chars() {
            if matches!(c, '(' | ')' | '\\') {
                out.push('\\');
            }
            out.push(c);
        }
        out.push(')');
        out
    } else {
        let mut out = String::from("<FEFF");
        for u in s.encode_utf16() {
            let _ = write!(out, "{u:04X}");
        }
        out.push('>');
        out
    }
}

fn unit(v: Vec3) -> Vec3 {
    let l = v.length();
    if l > 0.0 {
        v / l
    } else {
        v
    }
}

/// The camera-to-world matrix of `view` as PDF wants it (columns: the camera's left, up and
/// viewing directions, then its position; as movie15, media9 and libHaru write it) and the
/// distance to the centre of orbit.
fn camera(view: &View) -> ([f64; 12], f64) {
    let along = view.target - view.eye;
    let distance = along.length().max(1e-9);
    let ahead = unit(along);
    let mut up = view.up - ahead * view.up.dot(ahead);
    if up.length() < 1e-9 {
        // looking straight along the given up: any perpendicular will do
        let other = if ahead.z.abs() < 0.9 {
            Vec3::new(0.0, 0.0, 1.0)
        } else {
            Vec3::new(0.0, 1.0, 0.0)
        };
        up = other - ahead * other.dot(ahead);
    }
    let up = unit(up);
    let left = up.cross(ahead);
    let e = view.eye;
    (
        [
            left.x, left.y, left.z, up.x, up.y, up.z, ahead.x, ahead.y, ahead.z, e.x, e.y, e.z,
        ],
        distance,
    )
}

fn stream(dict: &str, data: &[u8]) -> Vec<u8> {
    let mut o = format!("<< {dict} /Length {} >>\nstream\n", data.len()).into_bytes();
    o.extend_from_slice(data);
    o.extend_from_slice(b"\nendstream");
    o
}

fn deflate(data: &[u8]) -> Vec<u8> {
    miniz_oxide::deflate::compress_to_vec_zlib(data, 6)
}

/// A one-page PDF showing `parts` in 3D from `view` (its size sets the page's shape), with
/// `poster` (an image of the same view) shown where 3D is not; `None` when no part has
/// triangles.
pub fn write(parts: &[Part], view: &View, poster: Option<&Image>, title: &str) -> Option<Vec<u8>> {
    if parts.iter().all(|p| p.mesh.triangles.is_empty()) {
        return None;
    }
    let (w, h) = (
        PAGE_WIDTH,
        PAGE_WIDTH * view.height.max(1) as f64 / view.width.max(1) as f64,
    );
    let (c2w, orbit) = camera(view);
    let matrix: Vec<String> = c2w.iter().map(|v| format!("{v:.6}")).collect();
    let name = text(title);
    // 1 catalog, 2 pages, 3 page, 4 contents, 5 annotation, 6 3D stream, 7 appearance,
    // 8 view, 9 poster image, 10 info
    let view_dict = format!(
        "<< /Type /3DView /XN (Default) /IN (Default) /MS /M /C2W [{}] /CO {orbit:.6} \
         /P << /Subtype /P /FOV {:.4} /PS /H >> /BG << /Type /3DBG /C [1 1 1] >> \
         /LS << /Type /3DLightingScheme /Subtype /CAD >> \
         /RM << /Type /3DRenderMode /Subtype /Solid >> >>",
        matrix.join(" "),
        view.fov_y.to_degrees()
    );
    let appearance = match poster {
        Some(_) => format!("q {w:.2} 0 0 {h:.2} 0 0 cm /Poster Do Q"),
        None => format!("0.94 g 0 0 {w:.2} {h:.2} re f"),
    };
    let resources = if poster.is_some() {
        "/Resources << /XObject << /Poster 9 0 R >> >>"
    } else {
        "/Resources << >>"
    };
    let image = poster.map_or_else(
        || stream("", b""),
        |img| {
            stream(
                &format!(
                    "/Type /XObject /Subtype /Image /Width {} /Height {} /ColorSpace /DeviceRGB \
                     /BitsPerComponent 8 /Filter /FlateDecode",
                    img.width, img.height
                ),
                &deflate(&img.rgb),
            )
        },
    );
    let objects: Vec<Vec<u8>> = vec![
        b"<< /Type /Catalog /Pages 2 0 R >>".to_vec(),
        b"<< /Type /Pages /Kids [3 0 R] /Count 1 >>".to_vec(),
        format!(
            "<< /Type /Page /Parent 2 0 R /MediaBox [0 0 {w:.2} {h:.2}] /Resources << >> \
             /Contents 4 0 R /Annots [5 0 R] >>"
        )
        .into_bytes(),
        stream("", b""),
        format!(
            "<< /Type /Annot /Subtype /3D /Rect [0 0 {w:.2} {h:.2}] /P 3 0 R /F 4 \
             /Contents {name} /NM (3D model) /3DD 6 0 R /3DV 8 0 R \
             /3DA << /A /PV /D /PI /TB true >> /AP << /N 7 0 R >> >>"
        )
        .into_bytes(),
        stream(
            "/Type /3D /Subtype /U3D /VA [8 0 R] /DV 0 /Filter /FlateDecode",
            &deflate(&u3d::write(parts)),
        ),
        stream(
            &format!("/Type /XObject /Subtype /Form /BBox [0 0 {w:.2} {h:.2}] {resources}"),
            appearance.as_bytes(),
        ),
        view_dict.into_bytes(),
        image,
        format!("<< /Title {name} /Producer (Nurbix) >>").into_bytes(),
    ];
    let mut out = b"%PDF-1.7\n%\xe2\xe3\xcf\xd3\n".to_vec();
    let mut at = Vec::new();
    for (i, o) in objects.iter().enumerate() {
        at.push(out.len());
        out.extend_from_slice(format!("{} 0 obj\n", i + 1).as_bytes());
        out.extend_from_slice(o);
        out.extend_from_slice(b"\nendobj\n");
    }
    let xref = out.len();
    let mut tail = format!("xref\n0 {}\n0000000000 65535 f \n", objects.len() + 1);
    for a in at {
        let _ = writeln!(tail, "{a:010} 00000 n ");
    }
    let _ = write!(
        tail,
        "trailer\n<< /Size {} /Root 1 0 R /Info 10 0 R >>\nstartxref\n{xref}\n%%EOF\n",
        objects.len() + 1
    );
    out.extend_from_slice(tail.as_bytes());
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::TriMesh;

    fn cube(size: f64) -> TriMesh {
        let p = |x: f64, y: f64, z: f64| Vec3::new(x * size, y * size, z * size);
        let vertices = vec![
            p(0.0, 0.0, 0.0),
            p(1.0, 0.0, 0.0),
            p(1.0, 1.0, 0.0),
            p(0.0, 1.0, 0.0),
            p(0.0, 0.0, 1.0),
            p(1.0, 0.0, 1.0),
            p(1.0, 1.0, 1.0),
            p(0.0, 1.0, 1.0),
        ];
        let triangles = vec![
            [0, 2, 1],
            [0, 3, 2],
            [4, 5, 6],
            [4, 6, 7],
            [0, 1, 5],
            [0, 5, 4],
            [1, 2, 6],
            [1, 6, 5],
            [2, 3, 7],
            [2, 7, 6],
            [3, 0, 4],
            [3, 4, 7],
        ];
        TriMesh {
            vertices,
            normals: Vec::new(),
            triangles,
        }
    }

    fn view() -> View {
        View {
            eye: Vec3::new(60.0, -80.0, 50.0),
            target: Vec3::new(10.0, 10.0, 10.0),
            up: Vec3::new(0.0, 0.0, 1.0),
            fov_y: 30f64.to_radians(),
            width: 64,
            height: 48,
        }
    }

    fn find(hay: &[u8], needle: &[u8]) -> Option<usize> {
        hay.windows(needle.len()).position(|w| w == needle)
    }

    /// The PDF's object `n`: its dictionary as text and its stream's bytes.
    fn object(pdf: &[u8], n: usize) -> (String, Vec<u8>) {
        let start = find(pdf, format!("\n{n} 0 obj\n").as_bytes()).unwrap() + 1;
        let body = &pdf[start..start + find(&pdf[start..], b"endobj").unwrap()];
        match find(body, b"stream\n") {
            Some(at) => {
                let dict = String::from_utf8_lossy(&body[..at]).into_owned();
                let len: usize = dict
                    .split("/Length ")
                    .nth(1)
                    .unwrap()
                    .split(' ')
                    .next()
                    .unwrap()
                    .parse()
                    .unwrap();
                (dict, body[at + 7..at + 7 + len].to_vec())
            }
            None => (String::from_utf8_lossy(body).into_owned(), Vec::new()),
        }
    }

    #[test]
    fn the_camera_matrix_holds_left_up_and_ahead_with_the_eye() {
        let (m, orbit) = camera(&View {
            eye: Vec3::new(0.0, -100.0, 0.0),
            target: Vec3::ZERO,
            up: Vec3::new(0.0, 0.0, 1.0),
            ..view()
        });
        // looking along +y with z up (libHaru's default view): left is -x
        let want = [
            -1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 1.0, 0.0, 0.0, -100.0, 0.0,
        ];
        for (a, b) in m.iter().zip(want) {
            assert!((a - b).abs() < 1e-12, "{m:?}");
        }
        assert!((orbit - 100.0).abs() < 1e-12);
        // a tilted camera: orthonormal, right-handed (left × up = ahead), eye in place
        let v = view();
        let (m, orbit) = camera(&v);
        let col = |k: usize| Vec3::new(m[3 * k], m[3 * k + 1], m[3 * k + 2]);
        for k in 0..3 {
            assert!((col(k).length() - 1.0).abs() < 1e-12);
        }
        assert!(col(0).dot(col(1)).abs() < 1e-12 && col(1).dot(col(2)).abs() < 1e-12);
        assert!((col(0).cross(col(1)) - col(2)).length() < 1e-12);
        assert!((col(3) - v.eye).length() < 1e-12);
        assert!((col(2) - unit(v.target - v.eye)).length() < 1e-12);
        assert!((orbit - (v.target - v.eye).length()).abs() < 1e-9);
        assert!(col(1).z > 0.0, "up stays up");
    }

    #[test]
    fn a_page_holds_the_3d_annotation_its_view_and_poster() {
        let mesh = cube(20.0);
        let parts = [Part {
            name: "Küp (1)",
            mesh: &mesh,
            color: [0.8, 0.5, 0.2],
        }];
        let poster = Image {
            width: 64,
            height: 48,
            rgb: vec![200; 64 * 48 * 3],
            alpha: Vec::new(),
        };
        let pdf = write(&parts, &view(), Some(&poster), "Küp (1)").unwrap();
        assert!(pdf.starts_with(b"%PDF-1.7\n") && pdf.ends_with(b"%%EOF\n"));
        // the cross reference points at each object
        let tail = String::from_utf8_lossy(&pdf[pdf.len() - 400..]).into_owned();
        let xref: usize = tail[tail.rfind("startxref\n").unwrap() + 10..]
            .lines()
            .next()
            .unwrap()
            .parse()
            .unwrap();
        let table = String::from_utf8_lossy(&pdf[xref..]).into_owned();
        assert!(table.starts_with("xref\n0 11\n"));
        for (n, line) in table.lines().skip(3).take(10).enumerate() {
            let at: usize = line[..10].parse().unwrap();
            assert!(pdf[at..].starts_with(format!("{} 0 obj\n", n + 1).as_bytes()));
        }
        let (page, _) = object(&pdf, 3);
        assert!(page.contains("/MediaBox [0 0 720.00 540.00]") && page.contains("/Annots [5 0 R]"));
        let (annot, _) = object(&pdf, 5);
        for key in [
            "/Subtype /3D",
            "/3DD 6 0 R",
            "/3DV 8 0 R",
            "/AP << /N 7 0 R >>",
        ] {
            assert!(annot.contains(key), "{key} in {annot}");
        }
        // the title in UTF-16
        assert!(annot.contains("/Contents <FEFF004B00FC00700020002800310029>"));
        let (view_dict, _) = object(&pdf, 8);
        assert!(view_dict.contains("/MS /M /C2W [") && view_dict.contains("/FOV 30.0000 /PS /H"));
        // the 3D stream inflates to the U3D file, the poster to its pixels
        let (_, packed) = object(&pdf, 6);
        let inflate = |b: &[u8]| miniz_oxide::inflate::decompress_to_vec_zlib(b).unwrap();
        assert_eq!(inflate(&packed), u3d::write(&parts));
        let (image, pixels) = object(&pdf, 9);
        assert!(image.contains("/Width 64 /Height 48"));
        assert_eq!(inflate(&pixels), poster.rgb);
        assert!(object(&pdf, 7).0.contains("/XObject << /Poster 9 0 R >>"));
        // without a poster the appearance is a plain panel; nothing to show, no file
        let plain = write(&parts, &view(), None, "x").unwrap();
        assert!(object(&plain, 7).0.contains("/Resources << >>"));
        let empty = TriMesh::default();
        let none = [Part {
            name: "e",
            mesh: &empty,
            color: [1.0; 3],
        }];
        assert!(write(&none, &view(), None, "x").is_none());
        assert_eq!(text("a(b)\\"), "(a\\(b\\)\\\\)");
    }
}
