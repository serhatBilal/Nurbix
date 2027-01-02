//! `nurbix mcp`: a Model Context Protocol server on standard input and output, so that an AI
//! assistant can model with Nurbix: open files, make solids, combine, round, hollow, measure,
//! export and look at the result. Messages are JSON-RPC 2.0, one per line; the tools work on a
//! session of named bodies (as `nurbix convert` reads and writes them).
//!
//! Register it with a client, for example Claude Code: `claude mcp add nurbix -- nurbix mcp`.
//! The tools read and write files where the client asks: run it where that is wanted.

use crate::assembly::{self, Model};
use crate::doc::Settings;
use crate::files::{self, PALETTE};
use crate::model::{boxes_joined, refresh_cache, Body, BuiltCache, Geometry, Pmi};
use nurbix_brep::tess::{tessellate_part_tagged, TessParams};
use nurbix_brep::{Curve, EdgeForm, Form, Part, Surface, Xform};
use nurbix_nurbs::Vec3;
use serde_json::{json, Value};
use std::io::{BufRead, Write};
use std::path::Path;
use std::sync::Arc;

/// The newest protocol version spoken; an older one a client asks for is answered in kind.
const PROTOCOL: &str = "2025-06-18";
const KNOWN: [&str; 4] = ["2025-06-18", "2025-03-26", "2024-11-05", "2024-10-07"];

/// The bodies of the session.
#[derive(Default)]
pub struct Session {
    pub(crate) bodies: Model,
    pub(crate) cache: BuiltCache,
    pub(crate) pmi: Pmi,
    /// The last number given (to a body, a component or a shape).
    pub(crate) next_id: u64,
    /// Those of the project it was opened as.
    pub(crate) settings: Settings,
    /// What the mates were last brought to.
    pub(crate) ties: crate::ties::Ties,
    /// The project file it has to do with.
    pub(crate) opened: crate::mcp_team::Opened,
    /// The bodies before each change, the latest last (for `undo`).
    pub(crate) undo: Vec<(Model, Settings)>,
    /// What is done is taken down for a macro.
    pub(crate) recorder: Option<crate::macros::Recorder>,
}

/// Serves `input` until it ends, writing a reply to `output` for every request.
pub fn serve(input: impl BufRead, mut output: impl Write) -> std::io::Result<()> {
    let mut session = Session::default();
    for line in input.lines() {
        let line = line?;
        if line.trim().is_empty() {
            continue;
        }
        if let Some(reply) = session.handle(&line) {
            writeln!(output, "{reply}")?;
            output.flush()?;
        }
    }
    Ok(())
}

fn err(id: &Value, code: i64, message: &str) -> Value {
    json!({"jsonrpc": "2.0", "id": id, "error": {"code": code, "message": message}})
}

pub(crate) fn text(t: impl Into<String>) -> Value {
    json!({"content": [{"type": "text", "text": t.into()}]})
}

pub(crate) fn arr3(v: Vec3) -> Value {
    json!([round(v.x), round(v.y), round(v.z)])
}

/// Six significant decimals are plenty for an assistant to read.
pub(crate) fn round(x: f64) -> f64 {
    if x.abs() < 1e-12 {
        0.0
    } else {
        (x * 1e6).round() / 1e6
    }
}

pub(crate) fn num(args: &Value, key: &str) -> Result<f64, String> {
    args.get(key)
        .and_then(Value::as_f64)
        .filter(|x| x.is_finite())
        .ok_or_else(|| format!("'{key}' must be a number"))
}

pub(crate) fn vec3(v: Option<&Value>, key: &str) -> Result<Option<Vec3>, String> {
    match v {
        None | Some(Value::Null) => Ok(None),
        Some(Value::Array(a)) if a.len() == 3 => {
            let c: Vec<f64> = a.iter().filter_map(Value::as_f64).collect();
            match c.as_slice() {
                [x, y, z] => Ok(Some(Vec3::new(*x, *y, *z))),
                _ => Err(format!("'{key}' must be three numbers")),
            }
        }
        _ => Err(format!("'{key}' must be three numbers")),
    }
}

pub(crate) fn indices(args: &Value, key: &str) -> Result<Vec<usize>, String> {
    match args.get(key) {
        None | Some(Value::Null) => Ok(Vec::new()),
        Some(Value::Array(a)) => a
            .iter()
            .map(|v| {
                v.as_u64()
                    .map(|n| n as usize)
                    .ok_or_else(|| format!("'{key}' must be a list of numbers"))
            })
            .collect(),
        _ => Err(format!("'{key}' must be a list of numbers")),
    }
}

pub(crate) fn string<'a>(args: &'a Value, key: &str) -> Result<&'a str, String> {
    args.get(key)
        .and_then(Value::as_str)
        .ok_or_else(|| format!("'{key}' must be a string"))
}

/// A value as the modelling tools take it.
pub(crate) fn amount_schema() -> Value {
    json!({"type": ["number", "string"], "description": "a number, or an expression over the project's parameters (\"w / 2\") the value then goes by"})
}

/// The tools, as `tools/list` lists them.
fn tools() -> Value {
    let body = json!({"type": "string", "description": "a body's name (as `list` gives it)"});
    let schema = |props: Value, required: &[&str]| json!({"type": "object", "properties": props, "required": required});
    let amount = amount_schema();
    let point = json!({"type": "array", "items": {"type": "number"}, "description": "[x, y, z]"});
    let plane = json!({"type": "string", "enum": ["xy", "xz", "yz"], "description": "default xy"});
    let profile = json!({"type": "object", "description":
        "one of: {\"rectangle\": [w, h]}, {\"rounded_rectangle\": [w, h, r]}, {\"circle\": r}, \
         {\"regular\": [sides, r]}, {\"slot\": [length, width]}, {\"polygon\": [[x, y], ...]}, a round side of it as \
         {\"through\": [x, y], \"to\": [x, y]} in place of a point; \
         with \"center\": [x, y] (a rectangle from the origin without one) and \"holes\": \
         [profiles taken out]. Its numbers may be expressions over the parameters."});
    let on = json!({"type": "object", "properties": {"body": body, "face": {"type": "integer"},
        "op": {"type": "string", "enum": ["add", "cut", "split"],
               "description": "split: the faces are split along the outline, the body stays as it is; the face alone, or all down to `depth`"},
        "x": {"type": "array", "items": {"type": "number"}, "description": "the profile's x axis, default X"}},
        "required": ["body", "face", "op"]});
    let mut list = json!([
        {"name": "open", "description": "Read a file into the session: STEP, IGES, SAT, Parasolid XT and JT solids, STL, OBJ and 3MF meshes, or a Nurbix project (.nbx). Lengths in millimetres.",
         "inputSchema": schema(json!({"path": {"type": "string"}}), &["path"])},
        {"name": "list", "description": "The bodies of the session: name, faces, edges, volume and bounds (mm).",
         "inputSchema": schema(json!({}), &[])},
        {"name": "create", "description": "Make a solid: box [x, y, z] from its corner at `at`; cylinder [r, h] and cone [r, h] standing on `at`; sphere [r] and torus [R, r] about `at`.",
         "inputSchema": schema(json!({
            "shape": {"type": "string", "enum": ["box", "cylinder", "cone", "sphere", "torus"]},
            "size": {"type": "array", "items": amount},
            "at": {"type": "array", "items": {"type": "number"}, "description": "[x, y, z], default the origin"},
            "name": {"type": "string"}}), &["shape", "size"])},
        {"name": "boolean", "description": "Combine two bodies (union, subtract b from a, intersect, or split the faces of a where b, a solid, surface or curves, crosses them): the result takes `name` (default a's) and both are removed unless `keep`.",
         "inputSchema": schema(json!({"a": body, "b": body,
            "op": {"type": "string", "enum": ["union", "subtract", "intersect", "split"]},
            "name": {"type": "string"}, "keep": {"type": "boolean"}}), &["a", "b", "op"])},
        {"name": "transform", "description": "Move a body: scaled by `scale` about `origin`, turned by `angle` degrees about `axis` through `origin`, then moved by `translate`.",
         "inputSchema": schema(json!({"body": body,
            "translate": {"type": "array", "items": {"type": "number"}},
            "axis": {"type": "array", "items": {"type": "number"}},
            "angle": {"type": "number"}, "scale": {"type": "number"},
            "origin": {"type": "array", "items": {"type": "number"}}}), &["body"])},
        {"name": "edges", "description": "A body's edges by number (what fillet and chamfer take): kind (line, circle, ellipse, curve), ends, middle, length, radius.",
         "inputSchema": schema(json!({"body": body}), &["body"])},
        {"name": "faces", "description": "A body's faces by number (what shell takes): kind (plane, cylinder, cone, sphere, torus, also when the file gave them as B-splines; turned about an axis with another outline; straight one way; any other surface), area, centre, outward normal, radius.",
         "inputSchema": schema(json!({"body": body}), &["body"])},
        {"name": "fillet", "description": "Round edges of a body (numbers from `edges`) with `radius`; edges meeting at a corner of three planes get a ball corner. With `smooth` the faces' curvature runs on into the rounds (G2), their borders where they are for an arc of that radius.",
         "inputSchema": schema(json!({"body": body, "radius": amount, "smooth": {"type": "boolean"},
            "edges": {"type": "array", "items": {"type": "integer"}}}), &["body", "radius", "edges"])},
        {"name": "chamfer", "description": "Bevel edges of a body (numbers from `edges`) by `distance`. With `second` (a distance) or `angle` (degrees, from the first face) it is not alike on both faces: `distance` is then its width on the first face, the flat one beside a curved one, or the one that looks more along z (then y, x); `swap` exchanges the two.",
         "inputSchema": schema(json!({"body": body, "distance": amount, "second": amount, "angle": amount,
            "swap": {"type": "boolean"},
            "edges": {"type": "array", "items": {"type": "integer"}}}), &["body", "distance", "edges"])},
        {"name": "shell", "description": "Hollow a body to walls of `thickness`, the faces `open` (numbers from `faces`) removed.",
         "inputSchema": schema(json!({"body": body, "thickness": amount,
            "open": {"type": "array", "items": {"type": "integer"}}}), &["body", "thickness"])},
        {"name": "measure", "description": "A body's volume, area, centre of mass, bounds and whether it is closed.",
         "inputSchema": schema(json!({"body": body}), &["body"])},
        {"name": "export", "description": "Write bodies (default all) to `path`, the format by its extension: .step/.stp, .iges/.igs, .sat (exact), .stl, .obj, .3mf, .glb (triangles), .nbx (project), .html (a web page that shows them in any browser: to turn, cut open, measure, take apart and move; `title` and `note` head it).",
         "inputSchema": schema(json!({"path": {"type": "string"},
            "bodies": {"type": "array", "items": {"type": "string"}},
            "title": {"type": "string"}, "note": {"type": "string"}}), &["path"])},
        {"name": "solidify", "description": "Make a closed mesh body (from STL, OBJ, 3MF or JT) a solid: its planes, cylinders, cones, spheres and tori exact faces with true edges, free-form ones a face of triangles each.",
         "inputSchema": schema(json!({"body": body}), &["body"])},
        {"name": "delete", "description": "Remove a body from the session.",
         "inputSchema": schema(json!({"body": body}), &["body"])},
        {"name": "extrude", "description": "A solid from a 2D profile drawn on a plane and raised by `depth` (negative: the other way). Planes: xy (raised along +Z), xz (the front plane, raised along -Y), yz (raised along +X); `at` moves the plane's origin. The profile's x, y are the plane's first and second axes (xy: X, Y; xz: X, Z; yz: Y, Z). With `on` it is drawn on a flat face of a body instead, about `at` (default the face's middle), and added to the body (raised out of the face) or cut out of it (into the material) as a step that follows the face, or the faces are split along it (`depth` then optional). On a curved face it is wrapped round it, lengths kept, about the point of the face nearest `at` (x round the axis, y up it), and raised or sunk by `depth` square to the face.",
         "inputSchema": schema(json!({"profile": profile, "depth": amount, "on": on,
            "plane": plane, "at": point, "name": {"type": "string"}}), &["profile"])},
        {"name": "revolve", "description": "A solid from a 2D profile (as extrude takes it) turned by `angle` degrees (default 360) about the profile's x or y axis; the profile must lie to one side of the axis.",
         "inputSchema": schema(json!({"profile": profile, "angle": amount, "on": on,
            "axis": {"type": "string", "enum": ["x", "y"]},
            "plane": plane, "at": point, "name": {"type": "string"}}), &["profile"])},
        {"name": "hole", "description": "Drill a round hole into a body from the point `at` along `direction` (into the material), `diameter` across and `depth` deep, its bottom the point of the drill (default: through the body); or one made to a standard for a metric `size` (\"M6\"): a clearance hole of a `fit`, `counterbore`, `countersink` or `tapped` (`depth` then the thread's). It follows the flat face it is drilled into.",
         "inputSchema": schema(json!({"body": body, "at": point,
            "direction": {"type": "array", "items": {"type": "number"}, "description": "[x, y, z], default into the flat face there, else down"},
            "diameter": amount, "depth": amount,
            "kind": {"type": "string", "enum": ["simple", "counterbore", "countersink", "tapped"]},
            "size": {"type": "string", "description": "\"M8\" (M1.6 to M36), \"1/4-20 UNC\"; tapped also \"M8x1\", \"1/4-28 UNF\", \"G 1/2\", \"1/2-14 NPT\""},
            "fit": {"type": "string", "enum": ["close", "normal", "loose"]}}), &["body", "at"])},
        {"name": "pattern", "description": "Copies of a body as new bodies: linear (`step` [x, y, z] between copies) or circular (`axis` through `origin`, the copies spread over `angle` degrees, default 360). `count` includes the original.",
         "inputSchema": schema(json!({"body": body, "count": {"type": "integer", "minimum": 2},
            "step": point, "axis": point, "origin": point, "angle": {"type": "number"}}), &["body", "count"])},
        {"name": "mirror", "description": "The exact mirror image of a body across the plane through `point` (default the origin) with `normal`: a new body (`name`, default the body's with -mirror), which follows it when it changes, or in place of the body when `copy` is false. Of a component: one more of the same part where that is its own mirror image, else a component of a part that is the image and follows it.",
         "inputSchema": schema(json!({"body": body, "normal": point, "point": point,
            "name": {"type": "string"}, "copy": {"type": "boolean"}}), &["body", "normal"])},
        {"name": "section", "description": "The cross-section of a body by the plane through `point` (default the body's centre) with `normal`: its area (mm2), number of loops and perimeter (mm).",
         "inputSchema": schema(json!({"body": body, "normal": point, "point": point}), &["body", "normal"])},
        {"name": "mass", "description": "A body's mass from a material (steel, stainless steel, aluminium, copper, brass, titanium, abs) or a density in g/cm3 (default 1): mass, volume, centre of mass and principal moments of inertia (kg·mm2).",
         "inputSchema": schema(json!({"body": body,
            "material": {"type": "string", "enum": ["steel", "stainless steel", "aluminium", "copper", "brass", "titanium", "abs"]},
            "density": {"type": "number", "description": "g/cm3"}}), &["body"])},
        {"name": "machining", "description": "The whole way from a blank to the part: a job kept in the project, with setups (sides the tool comes from), tools and operations (face, rough, walls, surface, holes; with rotary axes in `turning` also a tool that leans: `follow` along faces, `side` walls with the tool's side, `round` all round an axis, `holes` with `every` side), each worked out from the material the ones before it left and checked against the part, the holder and what holds the work. With `suggest`, setups without operations are filled from the tool library (none yet: from the top and the bottom); the answer ends with the job as JSON, to be changed and given back as `job`. Returns times, what is left on the part and warnings; `path` writes the G-code, `sheet` a page for the machine's operator. Check every program before running a machine.",
         "inputSchema": schema(json!({"suggest": {"type": "boolean"},
            "kinds": {"type": "boolean", "description": "only tell every kind of operation and of machine as the job's JSON has it"},
            "job": {"type": "object", "description": "the job, in the shape a call returns it (without it, the project's)"},
            "parts": {"type": "array", "items": body, "description": "what to make (default: every visible body)"},
            "holding": {"type": "array", "items": body, "description": "vice jaws and clamps to keep off"},
            "blank_body": {"type": "string", "description": "a body to cut from, in place of the job's block or bar"},
            "controller": {"type": "string", "description": "plain, grbl, linuxcnc, mach3, fanuc, haas, sinumerik, heidenhain, or the name of one of the user's own (see controller)"},
            "path": {"type": "string"}, "sheet": {"type": "string", "description": "an .html file"},
            "anyway": {"type": "boolean", "description": "write it in spite of warnings"},
            "remove": {"type": "boolean", "description": "take the job out of the project"}}), &[])},
        {"name": "turning", "description": "A shaft, bush or other round part made on a lathe: a job kept in the project with the bar, one or two clampings (the second turned end for end), lathe tools and operations (face, drill, rough, finish, groove, thread, part-off; outside and in the bore). The axis is found from the part's round faces, threads from the threads cut into it. `suggest` makes the whole job; the answer ends with it as JSON, to be changed and given back as `job` (Z0 is the finished face, Z negative towards the chuck; speeds in m/min, feeds in mm a turn). With `driven_tools` (mills, drills and taps that turn in the turret) the suggestion adds what turning leaves: flats, hexagons, keyways, holes across the axis and beside it; such an operation is `driven`, with `way` (`front`, or `side` with the spindle at the angles `at`) and `mill`, an operation as in `machining`. Every operation is worked out from the material the ones before it left and checked against the part and the chuck. Returns times, what is left and warnings; `path` writes the G-code, `sheet` a page for the machine's operator. Check every program before running a machine.",
         "inputSchema": schema(json!({"suggest": {"type": "boolean"},
            "job": {"type": "object", "description": "the job, in the shape a call returns it (without it, the project's)"},
            "body": body, "bar": {"type": "number", "description": "the bar's diameter (default: the next common size)"},
            "driven_tools": {"type": "object", "description": "the lathe's driven tools: `most`, their highest speed (rpm), and `y`, how far the turret travels to each side along Y (mm; 0: no Y axis)", "properties": {"most": {"type": "number"}, "y": {"type": "number"}}, "required": ["most"]},
            "controller": {"type": "string", "description": "fanuc, haas, linuxcnc, or the name of a lathe of the user's own (see controller)"},
            "path": {"type": "string"}, "sheet": {"type": "string", "description": "an .html file"},
            "anyway": {"type": "boolean", "description": "write it in spite of warnings"},
            "remove": {"type": "boolean", "description": "take the job out of the project"}}), &[])},
        {"name": "cam", "description": "Toolpaths for bodies (default all, machined from above, +Z) written as G-code to `path`: rough (2.5D pockets and outlines, flat end mill), finish (3-axis ball-end raster) or drill (the round holes reachable from above). Check every program before running a machine.",
         "inputSchema": schema(json!({"operation": {"type": "string", "enum": ["rough", "finish", "drill"]},
            "path": {"type": "string"}, "bodies": {"type": "array", "items": body},
            "controller": {"type": "string", "description": "plain, grbl, linuxcnc, mach3, fanuc, haas, sinumerik, heidenhain, or the name of one of the user's own (see controller)"},
            "tool_diameter": {"type": "number"}, "stepover": {"type": "number", "description": "rough: a fraction of the diameter; finish: mm"},
            "stepdown": {"type": "number"}, "allowance": {"type": "number"},
            "feed": {"type": "number"}, "plunge_feed": {"type": "number"}, "spindle": {"type": "number"}}), &["operation", "path"])},
        {"name": "repair", "description": "Repair a mesh body (from STL, OBJ, 3MF or JT): weld points, drop broken and repeated triangles, turn triangles facing the wrong way, fill holes; says what is left.",
         "inputSchema": schema(json!({"body": body}), &["body"])},
        {"name": "smooth", "description": "Smooth a mesh body (10 Taubin steps, which keep its size).",
         "inputSchema": schema(json!({"body": body}), &["body"])},
        {"name": "deviation", "description": "How far the points of a scan (.e57, .ply, .pcd, .ptx, .xyz, .stl, .obj) lie from a body, as they are (`scan` lays them on it first): the smallest, largest, mean and RMS distance and how many are within `tolerance` (default 0.1 mm).",
         "inputSchema": schema(json!({"body": body, "points": {"type": "string"}, "tolerance": {"type": "number"}}), &["body", "points"])},
        {"name": "relief", "description": "A relief (lithophane) from a picture (.png, .jpg) or a table of heights (.csv, .txt): a mesh body `width` wide on a base `base` thick, rising `height` where the picture is light (dark with `invert`).",
         "inputSchema": schema(json!({"path": {"type": "string"}, "width": {"type": "number"}, "height": {"type": "number"},
            "base": {"type": "number"}, "invert": {"type": "boolean"}, "name": {"type": "string"}}), &["path"])},
        {"name": "minkowski", "description": "The Minkowski sum of two bodies as a mesh body (one of them convex: a ball rounds, a box grows), e.g. a part grown by a tool's shape.",
         "inputSchema": schema(json!({"a": body, "b": body, "name": {"type": "string"}}), &["a", "b"])},
        {"name": "roof", "description": "A hipped roof over a 2D profile (as extrude takes it): faces sloping at `angle` degrees (default 30) from every edge, meeting at the ridges.",
         "inputSchema": schema(json!({"profile": profile, "angle": {"type": "number"},
            "plane": plane, "at": point, "name": {"type": "string"}}), &["profile"])},
        {"name": "copy", "description": "A copy of a body as a new body (`name`, default the body's), moved by `translate`.",
         "inputSchema": schema(json!({"body": body, "name": {"type": "string"}, "translate": point}), &["body"])},
        {"name": "rename", "description": "Give a body another name.",
         "inputSchema": schema(json!({"body": body, "to": {"type": "string"}}), &["body", "to"])},
        {"name": "interference", "description": "Which bodies overlap one another, and by how much volume (mm3).",
         "inputSchema": schema(json!({}), &[])},
        {"name": "undo", "description": "Take back the last change to the session's bodies (up to 50 back).",
         "inputSchema": schema(json!({}), &[])}
    ]);
    let all = list.as_array_mut().expect("a list");
    all.push(json!({"name": "scale", "description": "A body made larger or smaller about the point `about` (default the middle of its box), as a step of its history: by `factor` all round, or by `factors` along the axes it was modelled in. Faces stay exact; a round hole scaled unevenly becomes an elliptical one.",
         "inputSchema": schema(json!({"body": body, "factor": amount,
            "factors": {"type": "array", "items": amount, "minItems": 3, "maxItems": 3}, "about": point}), &["body"])}));
    all.push(json!({"name": "flex", "description": "A body bent, twisted, tapered or stretched over a stretch of its length, as a step of its history: what lies before the stretch stays, what lies after it goes along rigidly. `amount` is the angle in degrees (bend, twist), the far end's width as a factor (taper) or the stretch's new length (stretch). Directions are in the axes the body was modelled in.",
         "inputSchema": schema(json!({"body": body, "kind": {"type": "string", "enum": ["bend", "twist", "taper", "stretch"]}, "amount": amount,
            "along": {"type": "array", "items": {"type": "number"}, "description": "the way of its length (default its longest side, upwards)"},
            "towards": {"type": "array", "items": {"type": "number"}, "description": "the way a bend goes, across `along`"},
            "about": {"type": "array", "items": {"type": "number"}, "description": "a point of the line that keeps its length in a bend, or that a twist or a taper is about (default the body's middle)"},
            "start": {"type": "number", "description": "where the stretch begins, from the body's lower end along `along` (default 0)"},
            "length": {"type": "number", "description": "default the rest of the body"}}), &["body", "kind", "amount"])}));
    all.push(json!({"name": "full_round", "description": "A narrow face (a rib's top, a disc's rim, a tube's end, a groove's bottom) made the one round that touches it and the faces on both sides of it; its radius follows from them. Between the two sides it is narrowest between, or with `other` the next two.",
         "inputSchema": schema(json!({"body": body, "face": {"type": "integer", "description": "its number from `faces`"},
            "other": {"type": "boolean"}}), &["body", "face"])}));
    all.extend(crate::mcp_parts::tools());
    all.extend(crate::mcp_motion::tools());
    all.extend(crate::mcp_strength::tools());
    all.extend(crate::mcp_elements::tools());
    all.extend(crate::mcp_compare::tools());
    all.extend(crate::mcp_wires::tools());
    all.extend(crate::mcp_wire_cut::tools());
    all.push(crate::mcp_controls::tools());
    all.push(crate::mcp_speeds::tools());
    all.push(crate::mcp_nest::tools());
    crate::mcp_speeds::join(all);
    all.extend(crate::mcp_metal::tools());
    all.extend(crate::mcp_free::tools());
    all.extend(crate::mcp_infill::tools());
    all.extend(crate::mcp_frames::tools());
    all.extend(crate::mcp_pipes::tools());
    all.extend(crate::mcp_hoses::tools());
    all.extend(crate::mcp_harness::tools());
    all.extend(crate::mcp_scans::tools());
    all.extend(crate::mcp_regions::tools());
    all.extend(crate::mcp_looks::tools());
    all.extend(crate::mcp_render::tools());
    all.push(crate::mcp_film::tool());
    all.extend(crate::mcp_team::tools());
    all.extend(crate::mcp_macro::tools());
    all.extend(crate::mcp_sheets::tools());
    all.extend(crate::mcp_tolerances::tools());
    all.extend(crate::mcp_family::tools());
    all.extend(crate::mcp_own::tools());
    all.extend(crate::mcp_steps::tools());
    all.extend(crate::mcp_patterns::tools());
    // what each tool does to the session, for the client to judge before calling it
    for t in list.as_array_mut().expect("a list") {
        let name = t["name"].as_str().unwrap_or("").to_string();
        let read_only = READ_ONLY.contains(&name.as_str());
        let destructive = matches!(
            name.as_str(),
            "delete"
                | "boolean"
                | "export"
                | "drawing"
                | "render_file"
                | "film"
                | "cam"
                | "machining"
                | "turning"
                | "wire_cutting"
                | "motion"
                | "strength"
                | "take_apart"
                | "release"
        );
        t["annotations"] = json!({
            "title": title(&name),
            "readOnlyHint": read_only,
            "destructiveHint": destructive,
            "idempotentHint": read_only,
            "openWorldHint": matches!(
                name.as_str(),
                "open" | "insert" | "exchange" | "family" | "export" | "drawing" | "render" | "render_file" | "film" | "cam" | "machining" | "turning" | "wire_cutting" | "motion" | "strength" | "deviation" | "scan" | "relief" | "compare"
            ),
        });
    }
    list
}

/// The tools that change nothing in the session.
const READ_ONLY: [&str; 15] = [
    "cage",
    "check_drawing",
    "compare",
    "joins",
    "list",
    "tree",
    "edges",
    "faces",
    "measure",
    "render",
    "interference",
    "section",
    "mass",
    "deviation",
    "pipe_sizes",
];

/// The tools that write files and change nothing in the session (kept out of undo).
const WRITES_ONLY: [&str; 6] = [
    "comments",
    "export",
    "drawing",
    "render_file",
    "film",
    "cam",
];

/// A tool's name as a title ("fillet" → "Fillet").
fn title(name: &str) -> String {
    let name = name.replace('_', " ");
    let mut c = name.chars();
    c.next()
        .map(|f| f.to_uppercase().collect::<String>() + c.as_str())
        .unwrap_or_default()
}

/// The centre of the arc from `a` through `m` to `b`, and whether it runs counter-clockwise.
pub(crate) fn round_through(a: [f64; 2], m: [f64; 2], b: [f64; 2]) -> Option<([f64; 2], bool)> {
    let (u, v) = ([m[0] - a[0], m[1] - a[1]], [b[0] - a[0], b[1] - a[1]]);
    let d = 2.0 * (u[0] * v[1] - u[1] * v[0]);
    let (uu, vv) = (u[0].hypot(u[1]), v[0].hypot(v[1]));
    if d.abs() <= 1e-9 * uu * vv {
        return None;
    }
    let (uu, vv) = (uu * uu, vv * vv);
    let c = [(v[1] * uu - u[1] * vv) / d, (u[0] * vv - v[0] * uu) / d];
    Some(([a[0] + c[0], a[1] + c[1]], d > 0.0))
}

/// The corners of a polygon's JSON, and the point the side after each goes through where it is
/// an arc: `[x, y]` for a straight side, `{"through": [x, y], "to": [x, y]}` for a round one.
/// One that comes back to its first point is closed there.
pub(crate) type Corners<T> = (Vec<[T; 2]>, Vec<Option<[T; 2]>>);

pub(crate) fn corners<T: Clone>(
    list: &[Value],
    read: &dyn Fn(&Value) -> Option<[T; 2]>,
    same: &dyn Fn(&[T; 2], &[T; 2]) -> bool,
) -> Result<Corners<T>, String> {
    let bad =
        "polygon: a list of [x, y] points, a round side as {\"through\": [x, y], \"to\": [x, y]}";
    let (mut at, mut via) = (Vec::new(), Vec::new());
    for p in list {
        match (p.get("through"), p.get("to")) {
            (Some(m), Some(b)) if !at.is_empty() => {
                let last: &mut Option<[T; 2]> = via.last_mut().ok_or(bad)?;
                *last = Some(read(m).ok_or(bad)?);
                at.push(read(b).ok_or(bad)?);
            }
            (None, None) => at.push(read(p).ok_or(bad)?),
            _ => return Err(bad.into()),
        }
        via.push(None);
    }
    if at.len() > 2 && same(&at[0], &at[at.len() - 1]) {
        at.pop();
        via.pop();
    }
    Ok((at, via))
}

/// The closed outline through `points`, counter-clockwise; `via` as [`corners`] has it.
fn polygon_loop(
    points: &[[f64; 2]],
    via: &[Option<[f64; 2]>],
) -> Result<nurbix_brep::Loop2, String> {
    use nurbix_brep::{Loop2, Seg2};
    let n = points.len();
    if n < 3 && !(n == 2 && via.iter().any(Option::is_some)) {
        return Err("an outline needs three points".into());
    }
    let side = |i: usize| -> Result<Seg2, String> {
        let (a, b) = (points[i], points[(i + 1) % n]);
        let Some(m) = via[i] else {
            return Ok(Seg2::Line { a, b });
        };
        let (center, turn) = round_through(a, m, b).ok_or("an arc's three points lie in line")?;
        let to = |p: [f64; 2]| (p[1] - center[1]).atan2(p[0] - center[0]);
        let (a0, mut a1) = (to(a), to(b));
        let whole = std::f64::consts::TAU;
        while turn && a1 <= a0 {
            a1 += whole;
        }
        while !turn && a1 >= a0 {
            a1 -= whole;
        }
        let r = (a[0] - center[0]).hypot(a[1] - center[1]);
        Ok(Seg2::Arc { center, r, a0, a1 })
    };
    let l = Loop2 {
        segs: (0..n).map(side).collect::<Result<_, _>>()?,
    };
    if l.signed_area().abs() < 1e-12 {
        return Err("the outline has no area".into());
    }
    Ok(if l.signed_area() < 0.0 {
        l.reversed()
    } else {
        l
    })
}

/// A 2D profile from its JSON: one shape (`rectangle`, `rounded_rectangle`, `circle`,
/// `regular`, `slot`, `polygon`) and `holes` (shapes taken out of it).
pub(crate) fn profile(v: &Value) -> Result<nurbix_brep::Profile, String> {
    use nurbix_brep::Profile;
    let nums = |key: &str| -> Option<Vec<f64>> {
        v.get(key)
            .and_then(Value::as_array)
            .map(|a| a.iter().filter_map(Value::as_f64).collect())
    };
    let positive = |xs: &[f64]| xs.iter().all(|x| *x > 0.0 && x.is_finite());
    let centre = vec3_2d(v.get("center"))?;
    let p = if let Some(s) = nums("rectangle") {
        match s.as_slice() {
            [w, h] if positive(&s) => {
                let p = Profile::rectangle(*w, *h);
                // (from `center` when one is given, else from the origin)
                match centre {
                    Some(c) => moved_profile(&p, [c[0] - w / 2.0, c[1] - h / 2.0]),
                    None => p,
                }
            }
            _ => return Err("rectangle: [width, height], positive".into()),
        }
    } else if let Some(s) = nums("rounded_rectangle") {
        match s.as_slice() {
            [w, h, r] if positive(&s) && 2.0 * r < w.min(*h) => {
                let p = Profile::rounded_rectangle(*w, *h, *r);
                match centre {
                    Some(c) => moved_profile(&p, [c[0] - w / 2.0, c[1] - h / 2.0]),
                    None => p,
                }
            }
            _ => return Err("rounded_rectangle: [width, height, radius], the radius under half the shorter side".into()),
        }
    } else if let Some(r) = v.get("circle").and_then(Value::as_f64) {
        if !(r > 0.0 && r.is_finite()) {
            return Err("circle: a positive radius".into());
        }
        Profile::circle(centre.unwrap_or([0.0, 0.0]), r)
    } else if let Some(s) = nums("regular") {
        match s.as_slice() {
            [n, r] if *n >= 3.0 && *n <= 1000.0 && n.fract() == 0.0 && *r > 0.0 => {
                let p = Profile::polygon(*n as usize, *r);
                match centre {
                    Some(c) => moved_profile(&p, c),
                    None => p,
                }
            }
            _ => return Err("regular: [sides (3 or more), radius]".into()),
        }
    } else if let Some(s) = nums("slot") {
        match s.as_slice() {
            [l, w] if positive(&s) && l > w => {
                let p = Profile::slot(*l, *w);
                match centre {
                    Some(c) => moved_profile(&p, [c[0] - l / 2.0, c[1] - w / 2.0]),
                    None => p,
                }
            }
            _ => return Err("slot: [length, width], longer than wide".into()),
        }
    } else if let Some(pts) = v.get("polygon").and_then(Value::as_array) {
        let read = |p: &Value| match p.as_array().map(Vec::as_slice) {
            Some([x, y]) => Some([x.as_f64()?, y.as_f64()?]),
            _ => None,
        };
        let (pts, via) = corners(pts, &read, &|a, b| a == b)?;
        Profile {
            outer: polygon_loop(&pts, &via)?,
            holes: Vec::new(),
        }
    } else {
        return Err(
            "a profile is one of rectangle [w, h], rounded_rectangle [w, h, r], circle r, \
             regular [sides, r], slot [length, width], polygon [[x, y], ...] (with center [x, y] \
             and holes [profiles])"
                .into(),
        );
    };
    let mut p = p;
    for h in v
        .get("holes")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
    {
        let hole = profile(h)?.outer;
        let hole = if hole.signed_area() > 0.0 {
            hole.reversed()
        } else {
            hole
        };
        p = p.with_hole(hole);
    }
    Ok(p)
}

/// `[x, y]` from JSON (none when absent).
fn vec3_2d(v: Option<&Value>) -> Result<Option<[f64; 2]>, String> {
    match v {
        None | Some(Value::Null) => Ok(None),
        Some(Value::Array(a)) if a.len() == 2 => match (a[0].as_f64(), a[1].as_f64()) {
            (Some(x), Some(y)) => Ok(Some([x, y])),
            _ => Err("center: [x, y]".into()),
        },
        _ => Err("center: [x, y]".into()),
    }
}

/// `p` moved by `d` in its plane.
fn moved_profile(p: &nurbix_brep::Profile, d: [f64; 2]) -> nurbix_brep::Profile {
    use nurbix_brep::{Loop2, Profile, Seg2};
    let mv = |q: [f64; 2]| [q[0] + d[0], q[1] + d[1]];
    let lp = |l: &Loop2| Loop2 {
        segs: l
            .segs
            .iter()
            .map(|s| match *s {
                Seg2::Line { a, b } => Seg2::Line { a: mv(a), b: mv(b) },
                Seg2::Arc { center, r, a0, a1 } => Seg2::Arc {
                    center: mv(center),
                    r,
                    a0,
                    a1,
                },
            })
            .collect(),
    };
    Profile {
        outer: lp(&p.outer),
        holes: p.holes.iter().map(lp).collect(),
    }
}

/// Where a profile drawn in the plane `plane` (xy, xz, yz) with its origin at `at` lands.
pub(crate) fn plane_xform(plane: &str, at: Vec3) -> Result<Xform, String> {
    nurbix_brep::SketchPlane::from_name(plane)
        .map(|p| p.placement(at))
        .ok_or_else(|| format!("no plane '{plane}' (xy, xz, yz)"))
}

impl Session {
    /// The reply to one message (none for a notification).
    pub fn handle(&mut self, line: &str) -> Option<String> {
        let msg: Value = match serde_json::from_str(line) {
            Ok(v) => v,
            Err(e) => {
                return Some(err(&Value::Null, -32700, &format!("parse error: {e}")).to_string())
            }
        };
        let id = msg.get("id").cloned()?;
        let method = msg.get("method").and_then(Value::as_str).unwrap_or("");
        let params = msg.get("params").cloned().unwrap_or(Value::Null);
        let result = match method {
            "initialize" => {
                let asked = params.get("protocolVersion").and_then(Value::as_str);
                let version = asked.filter(|v| KNOWN.contains(v)).unwrap_or(PROTOCOL);
                json!({
                    "protocolVersion": version,
                    "capabilities": {"tools": {"listChanged": false}},
                    "serverInfo": {"name": "nurbix", "version": crate::cli::version()},
                    "instructions": "Nurbix CAD: solids in millimetres. Make solids with create, \
                        or extrude / revolve / roof a profile; combine with boolean, drill with \
                        hole, copy with pattern or mirror. List edges or faces before rounding \
                        or shelling. Check with measure, mass, section, interference and render; \
                        write files with export, drawing (PDF/SVG/DXF/DWG) and cam (G-code); drive \
                        sizes with parameters and make a family of parts from a table; undo \
                        takes back a change."
                })
            }
            "ping" => json!({}),
            "tools/list" => json!({"tools": tools()}),
            "tools/call" => {
                let name = params.get("name").and_then(Value::as_str).unwrap_or("");
                let args = params.get("arguments").cloned().unwrap_or(json!({}));
                match self.call(name, &args) {
                    Ok(v) => v,
                    Err(e) => json!({"content": [{"type": "text", "text": e}], "isError": true}),
                }
            }
            _ => return Some(err(&id, -32601, &format!("no method '{method}'")).to_string()),
        };
        Some(json!({"jsonrpc": "2.0", "id": id, "result": result}).to_string())
    }

    fn call(&mut self, name: &str, args: &Value) -> Result<Value, String> {
        if name == "undo" {
            let Some(before) = self.undo.pop() else {
                return Err("nothing to undo".into());
            };
            (self.bodies, self.settings) = before;
            self.refresh();
            if let Some(r) = &mut self.recorder {
                r.undone(&self.bodies);
            }
            return Ok(text(format!("undone; {} bodies", self.bodies.len())));
        }
        let asks = READ_ONLY.contains(&name)
            || WRITES_ONLY.contains(&name)
            || crate::mcp_family::only_asks(name, args)
            || crate::mcp_macro::only_asks(name, args);
        let before = (!asks).then(|| (self.bodies.clone(), self.settings.clone()));
        let out = self.run(name, args);
        match (&out, before) {
            (Ok(_), Some(b)) => {
                self.undo.push(b);
                if self.undo.len() > 50 {
                    self.undo.remove(0);
                }
                if let Some(r) = &mut self.recorder {
                    r.close(&self.bodies);
                }
            }
            // (nothing half done is left)
            (Err(_), Some(b)) => {
                (self.bodies, self.settings) = b;
                self.refresh();
            }
            _ => {}
        }
        out
    }

    pub(crate) fn run(&mut self, name: &str, args: &Value) -> Result<Value, String> {
        match name {
            "open" => self.open(Path::new(string(args, "path")?)),
            "list" => Ok(self.list()),
            "create" => self.create(args),
            "boolean" => self.boolean(args),
            "transform" => self.transform(args),
            "edges" => self.edges(string(args, "body")?),
            "faces" => self.faces(string(args, "body")?),
            "fillet" | "chamfer" => self.round(args, name == "chamfer"),
            "shell" => self.shell(args),
            "measure" => self.measure(string(args, "body")?),
            "solidify" => self.solidify(string(args, "body")?),
            "export" => self.export(args),
            "render" => self.render(args, None),
            "film" => self.film(args),
            "comments" => self.comments(args),
            "approval" => self.approval(args),
            "macro" => self.macros(args),
            "render_file" => self.render(args, Some(string(args, "path")?)),
            "explode" => self.explode(args),
            "delete" => {
                let name = string(args, "body")?;
                match self.component(name) {
                    Some(comp) => self.with_ids(|m, b, id| assembly::remove(m, b, id, comp)),
                    None => {
                        let i = self.index(name)?;
                        self.bodies.remove(i);
                    }
                }
                self.refresh();
                Ok(text(format!("{name} removed")))
            }
            "component" => self.make_component(args),
            "insert" => self.insert_part(args),
            "tree" => Ok(self.tree()),
            "flexible" => self.flexible(args),
            "here_only" => self.here_only(args),
            "cut_through" => self.cut_through(args),
            "separate" | "take_apart" => self.part_component(args, name == "separate"),
            "mate" => self.mate(args),
            "drive" => self.drive(args),
            "release" => self.release(args),
            "curve" => self.curve(args),
            "blend" => self.blend(args),
            "sheet_metal" => self.sheet_metal(args),
            "freeform" => self.freeform(args),
            "cage" => self.cage(args),
            "frame_lines" => self.frame_lines(args),
            "profiles" => self.profiles(args),
            "frame" => self.frame(args),
            "pipe_sizes" => self.pipe_sizes(args),
            "pipes" => self.pipes(args),
            "hose" => self.hose(args),
            "harness" => self.harness(args),
            "scan" => self.scan(args),
            "scan_faces" => self.scan_faces(args),
            "paint" => self.paint(args),
            "gusset_plates" => self.gusset_plates(args),
            "end_plates" => self.end_plates(args),
            "weld_beads" => self.weld_beads(args),
            "cut_list" => self.cut_list(args),
            "sheet_from_solid" => self.sheet_from_solid(args),
            "lofted_sheet" => self.lofted_sheet(args),
            "sheet_step" => self.sheet_step(args),
            "flat_pattern" => self.flat_pattern(args),
            "match_edge" => self.match_edge(args),
            "joins" => self.joins(args),
            "surface" => self.surface(args),
            "loft" => self.loft(args),
            "sweep" => self.sweep(args),
            "trim" => self.trim(args),
            "knit" => self.knit(args),
            "shape" => self.shape(args),
            "extrude" | "revolve" => self.sketch_solid(args, name == "revolve"),
            "hole" => self.hole(args),
            "section" => self.section(args),
            "mass" => self.mass(args),
            "sheets" => self.sheets(args),
            "dimensions" => self.dimensions(args),
            "tolerances" => self.tolerances(args),
            "parameters" => self.parameters(args),
            "family" => self.family(args),
            "rules" => self.rules(args),
            "feature" => self.feature(args),
            "steps" => self.steps(args),
            "exchange" => self.exchange(args),
            "drawing" => self.drawing(args),
            "check_drawing" => self.check_drawing(),
            "cam" => self.cam(args),
            "machining" => self.machining(args),
            "controller" => self.controller(args),
            "cutting_data" => self.cutting_data(args),
            "nest" => self.nest(args),
            "turning" => self.turning(args),
            "wire_cutting" => self.wire_cutting(args),
            "couple" => self.couple(args),
            "motion" => self.motion(args),
            "strength" => self.strength(args),
            "gears" => self.gears(args),
            "element" => self.element(args),
            "fastener" => self.fastener(args),
            "look" => self.look(args),
            "part_data" => self.part_data(args),
            "bill_of_materials" => self.bill_of_materials(args),
            "tolerance_chain" => self.tolerance_chain(args),
            "compare" => self.compare(args),
            "repair" | "smooth" => self.heal(string(args, "body")?, name == "smooth"),
            "deviation" => self.deviation(args),
            "relief" => self.relief(args),
            "minkowski" => self.minkowski(args),
            "lattice" => self.lattice(args),
            "scale" => self.scale(args),
            "flex" => self.flex(args),
            "full_round" => self.full_round(args),
            "feature_pattern" => self.feature_pattern(args),
            "roof" => self.roof(args),
            "mirror" => {
                let normal = vec3(args.get("normal"), "normal")?.ok_or("'normal' is needed")?;
                let point = vec3(args.get("point"), "point")?.unwrap_or(Vec3::ZERO);
                if normal.length() <= 0.0 {
                    return Err("the normal needs a direction".into());
                }
                if let Some(comp) = self.component(string(args, "body")?) {
                    return self.mirror_component(comp, (point, normal));
                }
                let (body, part) = self.part_of(string(args, "body")?)?;
                if args.get("copy").and_then(Value::as_bool) == Some(false) {
                    let image = part.mirrored(point, normal);
                    return self.replace(&body, image.ok_or("the normal needs a direction")?);
                }
                // (the image follows the body it is of)
                let of = &self.bodies[self.index(&body)?];
                let color = of.color;
                let image = Geometry::Linked {
                    from: vec![crate::derived::Source::new(of, Xform::IDENTITY)],
                    make: crate::derived::Make::Mirror(crate::derived::MirrorPlane {
                        point: [point.x, point.y, point.z],
                        normal: [normal.x, normal.y, normal.z],
                        face: None,
                    }),
                };
                let want = args
                    .get("name")
                    .and_then(Value::as_str)
                    .map_or_else(|| format!("{body}-mirror"), str::to_string);
                let name = self.push(&want, image, Xform::IDENTITY, Some(color));
                self.refresh();
                Ok(text(self.summary(&name)))
            }
            "pattern" => self.pattern(args),
            "copy" => {
                let t = vec3(args.get("translate"), "translate")?.unwrap_or(Vec3::ZERO);
                if let Some(comp) = self.component(string(args, "body")?) {
                    let made = self.more_of(comp, &[Xform::translation(t)])?;
                    return Ok(text(format!("{} put in", made.join(", "))));
                }
                let b = self.bodies[self.index(string(args, "body")?)?].clone();
                let want = args
                    .get("name")
                    .and_then(Value::as_str)
                    .unwrap_or(&b.name)
                    .to_string();
                let name = self.push(
                    &want,
                    b.geom.clone(),
                    b.world_xform().then(&Xform::translation(t)),
                    Some(b.color),
                );
                self.refresh();
                Ok(text(self.summary(&name)))
            }
            "rename" => {
                let to = string(args, "to")?.trim();
                if to.is_empty() {
                    return Err("the name is empty".into());
                }
                let from = string(args, "body")?;
                if let Some(comp) = self.component(from) {
                    if self.bodies.assembly.defs.iter().any(|d| d.name == to) {
                        return Err(format!("a part is named '{to}' already"));
                    }
                    assembly::rename(&mut self.bodies, comp, to);
                    self.refresh();
                    let now = self.names().comps.remove(&comp).unwrap_or_default();
                    return Ok(text(format!("{from} is now {now}")));
                }
                let i = self.index(from)?;
                // (a body of a component is told apart by the component's name)
                let around = self.bodies[i].member.map(|p| p.comp);
                let beside = |b: &&Body| b.member.map(|p| p.comp) == around;
                if self.bodies.iter().filter(beside).any(|b| b.name == to) {
                    return Err(format!("a body is named '{to}' already"));
                }
                if around.is_some() {
                    self.bodies[i].name = to.to_string();
                    self.refresh();
                    return Ok(text(format!("{from} is now {}", self.label(i))));
                }
                let was = std::mem::replace(&mut self.bodies[i].name, to.to_string());
                Ok(text(format!("{was} is now {to}")))
            }
            "interference" => {
                let r = crate::model::interferences(&self.bodies, &self.cache);
                let names = self.names().bodies;
                let of: std::collections::HashMap<u64, &String> =
                    self.bodies.iter().map(|b| b.id).zip(&names).collect();
                let name = |id: u64| of.get(&id).map_or("", |n| n.as_str());
                let mut lines: Vec<String> = r
                    .clashes
                    .iter()
                    .map(|c| {
                        format!(
                            "{} and {} overlap by {:.3} mm3",
                            name(c.a),
                            name(c.b),
                            c.volume
                        )
                    })
                    .collect();
                if lines.is_empty() {
                    lines.push(format!("no overlaps among {} solids", r.bodies));
                }
                if r.unjudged > 0 {
                    lines.push(format!(
                        "{} pairs could not be judged (open bodies)",
                        r.unjudged
                    ));
                }
                Ok(text(lines.join("\n")))
            }
            _ => Err(format!("no tool '{name}'")),
        }
    }

    /// `pattern`: copies of a body along a line or round an axis.
    fn pattern(&mut self, args: &Value) -> Result<Value, String> {
        let count = args
            .get("count")
            .and_then(Value::as_u64)
            .filter(|n| (2..=1000).contains(n))
            .ok_or("'count' is a whole number from 2 to 1000")? as usize;
        let step = vec3(args.get("step"), "step")?;
        let axis = vec3(args.get("axis"), "axis")?;
        let place = |k: usize| -> Result<Xform, String> {
            match (step, axis) {
                (Some(s), None) => Ok(Xform::translation(s * k as f64)),
                (None, Some(a)) => {
                    let l = a.length();
                    if l <= 0.0 || l.is_nan() {
                        return Err("the axis needs a direction".into());
                    }
                    let total = args.get("angle").and_then(Value::as_f64).unwrap_or(360.0);
                    // a full turn spreads the copies round; less puts the last at its end
                    let each = if (total.abs() - 360.0).abs() < 1e-9 {
                        total / count as f64
                    } else {
                        total / (count - 1) as f64
                    };
                    let o = vec3(args.get("origin"), "origin")?.unwrap_or(Vec3::ZERO);
                    Ok(Xform::translation(o * -1.0)
                        .then(&Xform::rotation_about(
                            a / l,
                            (each * k as f64).to_radians(),
                        ))
                        .then(&Xform::translation(o)))
                }
                _ => Err("give either 'step' (linear) or 'axis' (circular)".into()),
            }
        };
        let places: Vec<Xform> = (1..count).map(place).collect::<Result<_, _>>()?;
        if let Some(comp) = self.component(string(args, "body")?) {
            let made = self.more_of(comp, &places)?;
            return Ok(text(format!("{} more: {}", made.len(), made.join(", "))));
        }
        let b = self.bodies[self.index(string(args, "body")?)?].clone();
        let mut made = Vec::new();
        for x in places {
            let at = b.world_xform().then(&x);
            made.push(self.push(&b.name, b.geom.clone(), at, Some(b.color)));
        }
        self.refresh();
        Ok(text(format!("{} copies: {}", made.len(), made.join(", "))))
    }

    pub(crate) fn index(&self, name: &str) -> Result<usize, String> {
        // (most often one that is in no component)
        let loose = |b: &Body| b.member.is_none() && b.name == name;
        if let Some(i) = self.bodies.iter().position(loose) {
            return Ok(i);
        }
        let names = self.names();
        if let Some(i) = names.bodies.iter().position(|n| n == name) {
            return Ok(i);
        }
        if names.comps.values().any(|n| n == name) {
            let its = names.bodies.iter();
            let its: Vec<&str> = its
                .filter(|n| n.strip_prefix(name).is_some_and(|n| n.starts_with('/')))
                .take(20)
                .map(String::as_str)
                .collect();
            return Err(format!(
                "'{name}' is a component: name one of its bodies ({})",
                its.join(", ")
            ));
        }
        let some: Vec<&str> = names.bodies.iter().take(50).map(String::as_str).collect();
        let more = if names.bodies.len() > 50 { ", ..." } else { "" };
        Err(format!(
            "no body '{name}' (bodies: {}{more})",
            some.join(", ")
        ))
    }

    /// A body's name and its solid where it stands.
    pub(crate) fn part_of(&self, name: &str) -> Result<(String, Part), String> {
        let i = self.index(name)?;
        let b = &self.bodies[i];
        let part = b
            .geom
            .part()
            .ok_or_else(|| format!("'{name}' is not a solid (a mesh or a failed body)"))?;
        Ok((self.label(i), part.transformed(&b.world_xform())))
    }

    pub(crate) fn unique(&self, want: &str) -> String {
        let taken = |n: &str| {
            let mut loose = self.bodies.iter().filter(|b| b.member.is_none());
            loose.any(|b| b.name == n)
        };
        if !taken(want) {
            return want.to_string();
        }
        (2..)
            .map(|k| format!("{want}-{k}"))
            .find(|n| !taken(n))
            .expect("a free name")
    }

    pub(crate) fn push(
        &mut self,
        name: &str,
        geom: Geometry,
        xf: Xform,
        color: Option<[f32; 3]>,
    ) -> String {
        self.next_id += 1;
        let id = self.next_id;
        let name = self.unique(name);
        let own = match geom.is_curves() {
            true => crate::model::CURVE_COLOR,
            false => PALETTE[(id as usize) % PALETTE.len()],
        };
        self.bodies.push(Body {
            id,
            name: name.clone(),
            geom,
            xf,
            rot: [0.0; 3],
            pos: [0.0; 3],
            color: color.unwrap_or(own),
            card: Default::default(),
            density: 1.0,
            mates: Vec::new(),
            visible: true,
            rev: id,
            tail: Default::default(),
            used: false,
            callouts: Vec::new(),
            looks: Default::default(),
            member: None,
        });
        name
    }

    pub(crate) fn refresh(&mut self) {
        let rows = self.settings.effective_parameters();
        let vars = crate::expr::eval_table(&rows).unwrap_or_default();
        // mates, components, and sketches lying on faces of other bodies, body after body
        for _ in 0..16 {
            let mut any = self.ties.follow(&mut self.bodies, &self.cache);
            if any {
                self.with_ids(assembly::settle_inside);
            }
            any |= crate::model::solve_mates(&mut self.bodies);
            let bound = &self.settings.bindings;
            any |= crate::params::drive_places(&mut self.bodies, bound, &vars).0;
            any |= self.with_ids(assembly::settle);
            let next = &mut self.next_id;
            let mut rev = || {
                *next += 1;
                *next
            };
            any |= crate::derived::relink(&mut self.bodies, |_| rev());
            refresh_cache(&self.bodies, &mut self.cache);
            let refs = &mut self.settings.references;
            any |= crate::place::follow(&mut self.bodies, refs, &self.cache, &vars, &mut rev);
            if !any {
                break;
            }
        }
    }

    /// The shape of `body` replaced by the solid `part`, given where it stands: so in every
    /// component of the part it is of.
    pub(crate) fn replace(&mut self, body: &str, part: Part) -> Result<Value, String> {
        let i = self.index(body)?;
        self.next_id += 1;
        let b = &mut self.bodies[i];
        let back = b.world_xform().inverse();
        let steps = !matches!(b.geom, Geometry::Brep(_) | Geometry::Mesh(_));
        b.geom = Geometry::Brep(Arc::new(part.transformed(&back)));
        b.rev = self.next_id;
        b.tail = Default::default();
        let id = b.id;
        self.pmi.remove(&id);
        (self.settings.bindings).retain(|x| x.body != id || x.is_place());
        self.refresh();
        let i = self.bodies.iter().position(|b| b.id == id);
        let i = i.ok_or("the body is gone")?;
        let mut said = self.summary_at(i, &self.label(i));
        if steps {
            said += "\nits steps are gone: it is a fixed shape now";
        }
        let alike = assembly::alike(&self.bodies, id).len();
        if alike > 1 {
            said += &format!("\nchanged in all {alike} components of its part");
        }
        Ok(text(said))
    }

    pub(crate) fn summary(&self, name: &str) -> String {
        match self.index(name) {
            Ok(i) => self.summary_at(i, name),
            Err(_) => name.into(),
        }
    }

    pub(crate) fn summary_at(&self, i: usize, name: &str) -> String {
        let b = &self.bodies[i];
        // (what is built already is not made again)
        let built = self.cache.get(b.id).and_then(|c| c.part.clone());
        let faces = built.or_else(|| b.geom.part()).map_or(0, |p| p.faces.len());
        let hidden = if b.visible { "" } else { " (hidden)" };
        let name = format!("{name}{hidden}");
        match self.cache.get(b.id) {
            Some(c) if c.error.is_none() && !c.mesh.triangles.is_empty() => {
                let wx = b.world_xform();
                let at = c.mesh.vertices.iter().map(|v| wx.point(*v));
                let first = wx.point(c.mesh.vertices[0]);
                let (lo, hi) = at.fold((first, first), |(l, h), p| {
                    (
                        Vec3::new(l.x.min(p.x), l.y.min(p.y), l.z.min(p.z)),
                        Vec3::new(h.x.max(p.x), h.y.max(p.y), h.z.max(p.z)),
                    )
                });
                // (its faces' own box: a round's triangles end short of it)
                let own = c.part.as_ref().and_then(|p| p.transformed(&wx).bounds());
                let (lo, hi) = own.map_or((lo, hi), |b| boxes_joined((lo, hi), b));
                let sheet = c.part.as_ref().is_some_and(|p| p.is_sheet());
                let holds = match sheet {
                    true => format!("open surface, area {:.3} mm2", c.area * wx.s.powi(2)),
                    false => format!("volume {:.3} mm3", c.volume * wx.s.powi(3)),
                };
                let note = c.note.as_ref().map_or(String::new(), |e| format!(" ({e})"));
                let faces = match faces {
                    0 => format!("{} triangles", c.mesh.triangles.len()),
                    n => format!("{n} faces"),
                };
                format!(
                    "{name}: {faces}, {holds}, bounds {:?} to {:?}{note}",
                    [round(lo.x), round(lo.y), round(lo.z)],
                    [round(hi.x), round(hi.y), round(hi.z)],
                )
            }
            Some(c) if c.error.is_none() && c.is_wire() => {
                let wx = b.world_xform();
                let (lo, hi) = c
                    .part
                    .as_ref()
                    .and_then(|p| p.transformed(&wx).bounds())
                    .unwrap_or(c.bounds);
                format!(
                    "{name}: {} curves, bounds {:?} to {:?}",
                    c.edge_polys.len(),
                    [round(lo.x), round(lo.y), round(lo.z)],
                    [round(hi.x), round(hi.y), round(hi.z)],
                )
            }
            Some(c) => format!(
                "{name}: could not be built ({})",
                c.error.clone().unwrap_or_default()
            ),
            None => format!("{name}: {faces} faces"),
        }
    }

    fn list(&self) -> Value {
        if self.bodies.is_empty() {
            return text("no bodies yet: open a file or create a solid");
        }
        let names = self.names().bodies;
        let lines = names.iter().enumerate();
        let lines: Vec<String> = lines.map(|(i, n)| self.summary_at(i, n)).collect();
        text(lines.join("\n"))
    }

    fn transform(&mut self, args: &Value) -> Result<Value, String> {
        let mut x = Xform::IDENTITY;
        if let Some(f) = args.get("scale").and_then(Value::as_f64) {
            if !(f > 0.0 && f.is_finite()) {
                return Err("the scale must be positive".into());
            }
            let o = vec3(args.get("origin"), "origin")?.unwrap_or(Vec3::ZERO);
            x = Xform::translation(o * -1.0)
                .then(&Xform {
                    s: f,
                    ..Xform::IDENTITY
                })
                .then(&Xform::translation(o));
        }
        if let Some(axis) = vec3(args.get("axis"), "axis")? {
            let angle = num(args, "angle")?;
            let l = axis.length();
            if l <= 0.0 {
                return Err("the axis needs a direction".into());
            }
            let o = vec3(args.get("origin"), "origin")?.unwrap_or(Vec3::ZERO);
            x = x.then(
                &Xform::translation(o * -1.0)
                    .then(&Xform::rotation_about(axis / l, angle.to_radians()))
                    .then(&Xform::translation(o)),
            );
        }
        if let Some(t) = vec3(args.get("translate"), "translate")? {
            x = x.then(&Xform::translation(t));
        }
        let name = string(args, "body")?;
        if let Some(comp) = self.component(name) {
            if x.s != 1.0 {
                return Err("a component cannot be scaled: scale its bodies".into());
            }
            return self.move_component(comp, &x);
        }
        if x.s != 1.0 {
            let (body, part) = self.part_of(name)?;
            // (what was given to its faces goes along)
            let i = self.index(&body)?;
            let b = &mut self.bodies[i];
            let wx = b.world_xform();
            let own = wx.then(&x).then(&wx.inverse());
            b.callouts = crate::callout::moved(&b.callouts, &own);
            return self.replace(&body, part.transformed(&x));
        }
        let i = self.index(name)?;
        let b = &mut self.bodies[i];
        let to = assembly::placed(b).then(&x);
        assembly::place(b, &to);
        self.refresh();
        let far = 1e-6 * (1.0 + to.point(Vec3::ZERO).length());
        let is = assembly::placed(&self.bodies[self.index(name)?]);
        let went = [
            Vec3::ZERO,
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
        ]
        .iter()
        .all(|p| (is.point(*p) - to.point(*p)).length() < far);
        if !went && self.settings.bindings.iter().any(|x| x.is_place()) {
            return Err(format!(
                "{name} stands where the parameters say: change those, or let its position go \
                 with `parameters`"
            ));
        }
        Ok(text(self.summary(name)))
    }

    fn edges(&self, name: &str) -> Result<Value, String> {
        let (_, part) = self.part_of(name)?;
        let size = part
            .bounds()
            .map_or(1.0, |(lo, hi)| (hi - lo).length())
            .max(1e-9);
        let list: Vec<Value> = part
            .edges()
            .iter()
            .enumerate()
            .map(|(i, e)| {
                let (ta, tb) = e.range();
                let line = e.polyline(1e-5 * size);
                let length: f64 = line.windows(2).map(|w| (w[1] - w[0]).length()).sum();
                let (kind, radius) = match (e.form(), &e.curve) {
                    (Some(EdgeForm::Line), _) => ("line", None),
                    (Some(EdgeForm::Arc { radius, .. }), _) => ("circle", Some(round(radius))),
                    (_, Curve::Ellipse { .. }) => ("ellipse", None),
                    _ => ("curve", None),
                };
                json!({"index": i, "kind": kind, "start": arr3(e.start), "end": arr3(e.end),
                       "middle": arr3(e.curve.point(0.5 * (ta + tb))), "length": round(length),
                       "radius": radius})
            })
            .collect();
        Ok(text(serde_json::to_string(&list).unwrap_or_default()))
    }

    /// The triangles of `part` (fine enough to measure) and their faces.
    pub(crate) fn mesh(part: &Part) -> (nurbix_mesh::TriMesh, Vec<u32>, bool) {
        let params = TessParams::for_part(part);
        let (mesh, tags, rep) = tessellate_part_tagged(part, &params);
        let mut welded = mesh.clone();
        let size = part.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
        welded.weld(size * 1e-9);
        let closed = rep.failed_faces == 0 && !welded.triangles.is_empty() && welded.is_closed();
        (mesh, tags, closed)
    }

    fn faces(&self, name: &str) -> Result<Value, String> {
        let (_, part) = self.part_of(name)?;
        let (mesh, tags, _) = Self::mesh(&part);
        let n = part.faces.len();
        let (mut area, mut middle) = (vec![0.0; n], vec![Vec3::ZERO; n]);
        for (t, tag) in tags.iter().enumerate() {
            let [a, b, c] = mesh.triangle_vertices(t);
            let w = 0.5 * (b - a).cross(c - a).length();
            if let Some(s) = area.get_mut(*tag as usize) {
                *s += w;
                middle[*tag as usize] += (a + b + c) * (w / 3.0);
            }
        }
        let list: Vec<Value> = part
            .faces
            .iter()
            .enumerate()
            .map(|(i, f)| {
                let centre = if area[i] > 0.0 {
                    middle[i] / area[i]
                } else {
                    Vec3::ZERO
                };
                let (u, v) = f.surface.inverse(centre, None);
                let normal = f.surface.normal(u, v) * if f.same_sense { 1.0 } else { -1.0 };
                let (kind, radius) = match f.surface.form() {
                    Form::Plain(s, _) => match s {
                        Surface::Plane(_) => ("plane", None),
                        Surface::Cylinder { radius, .. } => ("cylinder", Some(round(radius))),
                        Surface::Cone { .. } => ("cone", None),
                        Surface::Sphere { radius, .. } => ("sphere", Some(round(radius))),
                        Surface::Torus { .. } => ("torus", None),
                        _ => ("surface", None),
                    },
                    Form::Turned(_) => ("turned", None),
                    Form::Straight(_) => ("straight", None),
                    Form::Free => ("surface", None),
                };
                json!({"index": i, "kind": kind, "area": round(area[i]), "centre": arr3(centre),
                       "normal": arr3(normal), "radius": radius})
            })
            .collect();
        Ok(text(serde_json::to_string(&list).unwrap_or_default()))
    }

    fn solidify(&mut self, name: &str) -> Result<Value, String> {
        let b = &self.bodies[self.index(name)?];
        let Geometry::Mesh(m) = &b.geom else {
            return Err(format!("'{name}' is not a mesh body"));
        };
        let mut mesh = (**m).clone();
        let wx = b.world_xform();
        for v in &mut mesh.vertices {
            *v = wx.point(*v);
        }
        let size = mesh
            .bounds()
            .map_or(1.0, |(lo, hi)| (hi - lo).length())
            .max(1e-9);
        mesh.weld(size * 1e-7);
        if !mesh.is_watertight() {
            return Err(format!("'{name}' is not a closed mesh"));
        }
        let (part, count) =
            nurbix_brep::mesh_to_brep(&mesh.vertices, &mesh.triangles, name, 2e-5 * size);
        if !Self::mesh(&part).2 {
            return Err("the solid would not close".into());
        }
        let body = name.to_string();
        let done = self.replace(&body, part)?;
        let summary = done["content"][0]["text"]
            .as_str()
            .unwrap_or_default()
            .to_string();
        Ok(text(format!(
            "{summary}\n{} planes, {} cylinders, {} cones, {} spheres, {} tori, {} faces of triangles",
            count.planes, count.cylinders, count.cones, count.spheres, count.tori, count.facets
        )))
    }

    fn measure(&self, name: &str) -> Result<Value, String> {
        let i = self.index(name)?;
        let b = &self.bodies[i];
        let built = self.cache.get(b.id).filter(|c| c.error.is_none());
        if let Some(c) = built.filter(|c| c.part.is_none() && !c.mesh.triangles.is_empty()) {
            // (a body of triangles: what they say)
            let wx = b.world_xform();
            let mut m = (*c.mesh).clone();
            m.vertices.iter_mut().for_each(|v| *v = wx.point(*v));
            let (lo, hi) = m.bounds().ok_or("no triangles")?;
            let count = m.triangles.len();
            m.weld((hi - lo).length() * 1e-9);
            let middle = m.centroid().unwrap_or((lo + hi) * 0.5);
            return Ok(text(
                json!({"volume": round(m.signed_volume()), "area": round(m.surface_area()),
                       "centre": arr3(middle), "bounds": [arr3(lo), arr3(hi)],
                       "closed": m.is_closed(), "triangles": count})
                .to_string(),
            ));
        }
        let (_, part) = self.part_of(name)?;
        let (mesh, tags, closed) = Self::mesh(&part);
        let (lo, hi) = mesh.bounds().ok_or("no triangles")?;
        let (mut volume, mut area) = (mesh.signed_volume(), mesh.surface_area());
        let mut c = mesh.centroid().unwrap_or(Vec3::ZERO);
        // from the surfaces themselves, unless they are far from what the triangles say (as
        // `Built::measures`)
        let near = |got: f64, seen: f64| (got - seen).abs() <= 0.05 * seen.abs();
        let m = nurbix_brep::mass_props(&part, &mesh, &tags);
        if near(m.area, area) {
            area = m.area;
        }
        if closed && near(m.volume, volume) {
            (volume, c) = (m.volume, m.centroid.unwrap_or(c));
        }
        Ok(text(
            json!({"volume": round(volume), "area": round(area),
                   "centre": arr3(c), "bounds": [arr3(lo), arr3(hi)], "closed": closed,
                   "faces": part.faces.len(), "edges": part.edges().len()})
            .to_string(),
        ))
    }

    /// The bodies named in `args.bodies` (all when none are).
    pub(crate) fn chosen(&self, args: &Value) -> Result<Vec<Body>, String> {
        match args.get("bodies").and_then(Value::as_array) {
            None => Ok(self.bodies.to_vec()),
            Some(names) => {
                let mut out: Vec<Body> = Vec::new();
                for n in names {
                    let n = n.as_str().ok_or("'bodies' must be names")?;
                    let ids = match self.component(n) {
                        Some(comp) => self.bodies_under(comp),
                        None => vec![self.bodies[self.index(n)?].id],
                    };
                    let new: Vec<Body> = self
                        .bodies
                        .iter()
                        .filter(|b| ids.contains(&b.id) && out.iter().all(|o| o.id != b.id))
                        .cloned()
                        .collect();
                    out.extend(new);
                }
                Ok(out)
            }
        }
    }

    fn export(&mut self, args: &Value) -> Result<Value, String> {
        let path = Path::new(string(args, "path")?);
        let bodies = self.chosen(args)?;
        if bodies.is_empty() {
            return Err("no bodies to write".into());
        }
        let ext = path
            .extension()
            .map(|e| e.to_string_lossy().to_ascii_lowercase())
            .unwrap_or_default();
        let stem = path
            .file_stem()
            .map(|s| s.to_string_lossy().into_owned())
            .unwrap_or_else(|| "model".into());
        const NOTHING: &str = "nothing to write: no body could be built";
        let (bytes, done) = match ext.as_str() {
            "step" | "stp" | "igs" | "iges" | "sat" => {
                let file = files::cad_file(
                    &bodies,
                    &self.bodies.assembly,
                    &self.cache,
                    &self.pmi,
                    &stem,
                    files::Cad::of(&ext).ok_or(NOTHING)?,
                )
                .ok_or(match files::too_fine(&bodies, &self.cache) {
                    0 => NOTHING,
                    _ => files::TOO_FINE,
                })?;
                let done = file.written(path);
                (file.text.into_bytes(), done)
            }
            "stl" | "obj" => {
                let (bytes, tris) =
                    files::mesh_file(&bodies, &self.cache, ext == "obj").ok_or(NOTHING)?;
                (
                    bytes,
                    format!("Exported {tris} triangles to {}", path.display()),
                )
            }
            "html" | "htm" => {
                let mut model = self.bodies.clone();
                let named = args.get("bodies").is_some();
                for b in model.iter_mut() {
                    b.visible = (b.visible || named) && bodies.iter().any(|o| o.id == b.id);
                }
                let said = |k: &str| args.get(k).and_then(Value::as_str);
                let (bytes, n, why) = crate::page::without_window(
                    &model,
                    &self.cache,
                    &self.settings,
                    said("title").unwrap_or(&stem),
                    said("note").unwrap_or_default(),
                    Default::default(),
                )
                .ok_or(NOTHING)?;
                let mut done = format!("Web page of {n} bodies written to {}", path.display());
                if let Some(e) = why {
                    done += &format!(", without the motion: {e}");
                }
                (bytes, done)
            }
            "glb" => {
                let (bytes, n) = files::glb_file(&bodies, &self.cache).ok_or(NOTHING)?;
                (bytes, format!("Exported {n} bodies to {}", path.display()))
            }
            "3mf" => {
                let objects = files::export_objects(&bodies, &self.cache);
                if objects.is_empty() {
                    return Err(NOTHING.into());
                }
                let done = format!("Exported {} bodies to {}", objects.len(), path.display());
                (nurbix_mesh::threemf::write_3mf(&objects), done)
            }
            "nbx" => {
                // some of the bodies go by themselves, all of them with what the session has
                let whole = args.get("bodies").is_none();
                let notes = match whole {
                    true => self.before_writing(path),
                    false => String::new(),
                };
                let text = if !whole {
                    let mut some = bodies.clone();
                    some.iter_mut().for_each(|b| b.member = None);
                    crate::doc::save_project(&some, &Settings::default())
                } else {
                    crate::partfile::text_at(&self.bodies, &self.settings, path)
                };
                if whole {
                    self.project_is(path, &text);
                }
                let done = format!("Saved {} bodies to {}{notes}", bodies.len(), path.display());
                (text.into_bytes(), done)
            }
            _ => {
                return Err(format!(
                    "cannot write '.{ext}' (step, iges, sat, stl, obj, 3mf, glb, nbx, html)"
                ))
            }
        };
        std::fs::write(path, bytes).map_err(|e| format!("{}: {e}", path.display()))?;
        Ok(text(done))
    }
}

/// Standard base64 with padding.
pub(crate) fn base64(data: &[u8]) -> String {
    const T: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = String::with_capacity(data.len().div_ceil(3) * 4);
    for chunk in data.chunks(3) {
        let b = [
            chunk[0],
            *chunk.get(1).unwrap_or(&0),
            *chunk.get(2).unwrap_or(&0),
        ];
        let n = (u32::from(b[0]) << 16) | (u32::from(b[1]) << 8) | u32::from(b[2]);
        for k in 0..4 {
            if k <= chunk.len() {
                out.push(T[((n >> (18 - 6 * k)) & 63) as usize] as char);
            } else {
                out.push('=');
            }
        }
    }
    out
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    fn call(s: &mut Session, id: u64, method: &str, params: Value) -> Value {
        let line =
            json!({"jsonrpc": "2.0", "id": id, "method": method, "params": params}).to_string();
        serde_json::from_str(&s.handle(&line).expect("a reply")).unwrap()
    }

    pub(crate) fn tool(s: &mut Session, name: &str, args: Value) -> (String, bool) {
        let r = call(s, 9, "tools/call", json!({"name": name, "arguments": args}));
        let res = &r["result"];
        let text = res["content"]
            .as_array()
            .unwrap()
            .iter()
            .filter_map(|c| c["text"].as_str())
            .collect::<Vec<_>>()
            .join("\n");
        (text, res["isError"].as_bool().unwrap_or(false))
    }

    #[test]
    fn a_client_is_greeted_and_told_the_tools() {
        let mut s = Session::default();
        let r = call(
            &mut s,
            1,
            "initialize",
            json!({"protocolVersion": "2024-11-05", "capabilities": {}, "clientInfo": {"name": "t", "version": "0"}}),
        );
        assert_eq!(r["result"]["protocolVersion"], "2024-11-05");
        assert_eq!(r["result"]["serverInfo"]["name"], "nurbix");
        // a notification gets no reply
        assert!(s
            .handle(&json!({"jsonrpc": "2.0", "method": "notifications/initialized"}).to_string())
            .is_none());
        let r = call(&mut s, 2, "tools/list", json!({}));
        let names: Vec<&str> = r["result"]["tools"]
            .as_array()
            .unwrap()
            .iter()
            .map(|t| t["name"].as_str().unwrap())
            .collect();
        for n in [
            "open", "create", "boolean", "fillet", "shell", "measure", "export", "render",
        ] {
            assert!(names.contains(&n), "{n}");
        }
        assert_eq!(
            call(&mut s, 3, "nothing", json!({}))["error"]["code"],
            -32601
        );
        let bad: Value = serde_json::from_str(&s.handle("{not json").unwrap()).unwrap();
        assert_eq!(bad["error"]["code"], -32700);
    }

    #[test]
    fn a_drilled_rounded_plate_is_modelled_measured_written_and_seen() {
        let mut s = Session::default();
        let (t, e) = tool(
            &mut s,
            "create",
            json!({"shape": "box", "size": [40, 30, 10], "name": "plate"}),
        );
        assert!(!e && t.starts_with("plate: 6 faces"), "{t}");
        tool(
            &mut s,
            "create",
            json!({"shape": "cylinder", "size": [5, 30], "at": [20, 15, -10], "name": "drill"}),
        );
        let (t, e) = tool(
            &mut s,
            "boolean",
            json!({"a": "plate", "b": "drill", "op": "subtract"}),
        );
        assert!(!e, "{t}");
        let (list, _) = tool(&mut s, "list", json!({}));
        assert!(list.contains("plate") && !list.contains("drill"), "{list}");
        // the four vertical edges, 10 long
        let (edges, _) = tool(&mut s, "edges", json!({"body": "plate"}));
        let edges: Vec<Value> = serde_json::from_str(&edges).unwrap();
        let upright: Vec<u64> = edges
            .iter()
            .filter(|e| e["kind"] == "line" && (e["length"].as_f64().unwrap() - 10.0).abs() < 1e-6)
            .map(|e| e["index"].as_u64().unwrap())
            .collect();
        assert_eq!(upright.len(), 4);
        let (t, e) = tool(
            &mut s,
            "fillet",
            json!({"body": "plate", "radius": 3, "edges": upright}),
        );
        assert!(!e, "{t}");
        let (m, _) = tool(&mut s, "measure", json!({"body": "plate"}));
        let m: Value = serde_json::from_str(&m).unwrap();
        let want = 40.0 * 30.0 * 10.0
            - std::f64::consts::PI * 25.0 * 10.0
            - 4.0 * (9.0 - std::f64::consts::PI * 9.0 / 4.0) * 10.0;
        assert!(
            (m["volume"].as_f64().unwrap() - want).abs() / want < 2e-3,
            "{m}"
        );
        assert_eq!(m["closed"], true);
        // a bevel twice as wide on one face as on the other
        let mut block = Session::default();
        let cube = json!({"shape": "box", "size": [10, 10, 10], "name": "cube"});
        let (t, e) = tool(&mut block, "create", cube);
        assert!(!e, "{t}");
        let bevel = json!({"body": "cube", "distance": 1, "second": 2, "edges": [0]});
        let (t, e) = tool(&mut block, "chamfer", bevel);
        assert!(!e, "{t}");
        assert!((volume(&mut block, "cube") - 990.0).abs() < 1e-6);
        let both = json!({"body": "cube", "distance": 1, "second": 2, "angle": 30, "edges": [3]});
        let (t, e) = tool(&mut block, "chamfer", both);
        assert!(e && t.contains("not both"), "{t}");
        // made twice as long along x
        let long = json!({"body": "cube", "factors": [2, 1, 1]});
        let (t, e) = tool(&mut block, "scale", long);
        assert!(!e, "{t}");
        assert!((volume(&mut block, "cube") - 1980.0).abs() < 1e-6);
        let (t, e) = tool(&mut block, "scale", json!({"body": "cube", "factor": 0}));
        assert!(e && t.contains("more than 0"), "{t}");
        // and bent a quarter round over its middle, past the bevel
        let bent = json!({"body": "cube", "kind": "bend", "amount": 90, "along": [1, 0, 0], "towards": [0, 0, 1], "start": 2, "length": 16});
        let (t, e) = tool(&mut block, "flex", bent);
        assert!(!e, "{t}");
        let bent = volume(&mut block, "cube");
        assert!((bent - 1980.0).abs() < 1e-3, "{bent}");
        let (t, e) = tool(
            &mut block,
            "flex",
            json!({"body": "cube", "kind": "fold", "amount": 1}),
        );
        assert!(e && t.contains("bend, twist"), "{t}");
        // a STEP file of it reads back as one solid
        let dir = std::env::temp_dir().join(format!("nurbix-mcp-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("plate.step");
        let (t, e) = tool(&mut s, "export", json!({"path": path.to_string_lossy()}));
        assert!(!e, "{t}");
        let mut again = Session::default();
        let (t, e) = tool(&mut again, "open", json!({"path": path.to_string_lossy()}));
        assert!(!e && t.starts_with("1 bodies read"), "{t}");
        // rounds the faces' curvature runs on into are read back too
        let (t, e) = tool(&mut again, "edges", json!({"body": "plate"}));
        assert!(!e, "{t}");
        let edges: Vec<Value> = serde_json::from_str(&t).unwrap();
        let side = edges
            .iter()
            .find(|e| e["kind"] == "line" && (e["length"].as_f64().unwrap() - 34.0).abs() < 1e-6);
        let side = side.unwrap()["index"].as_u64().unwrap();
        let round = json!({"body": "plate", "radius": 2, "smooth": true, "edges": [side]});
        let (t, e) = tool(&mut again, "fillet", round);
        assert!(!e, "{t}");
        let made = volume(&mut again, "plate");
        assert!(made < volume(&mut s, "plate") - 1.0);
        let (t, e) = tool(
            &mut again,
            "export",
            json!({"path": path.to_string_lossy()}),
        );
        assert!(!e, "{t}");
        let mut third = Session::default();
        let (t, e) = tool(&mut third, "open", json!({"path": path.to_string_lossy()}));
        assert!(!e, "{t}");
        assert!((volume(&mut third, "plate") - made).abs() < 1e-6 * made);
        let _ = std::fs::remove_dir_all(&dir);
        // a picture comes back as a PNG
        let r = call(
            &mut s,
            5,
            "tools/call",
            json!({"name": "render", "arguments": {"width": 64, "height": 48}}),
        );
        let img = &r["result"]["content"][0];
        assert_eq!(img["mimeType"], "image/png");
        assert!(img["data"].as_str().unwrap().starts_with("iVBORw0KGgo"));
        // mistakes come back as tool errors, not protocol errors
        let (t, e) = tool(
            &mut s,
            "fillet",
            json!({"body": "plate", "radius": 1, "edges": [999]}),
        );
        assert!(e && t.contains("no edge 999"), "{t}");
        let (t, e) = tool(&mut s, "measure", json!({"body": "nope"}));
        assert!(e && t.contains("no body 'nope'"), "{t}");
    }

    /// The volume `measure` reports for `body`.
    fn volume(s: &mut Session, body: &str) -> f64 {
        let (t, e) = tool(s, "measure", json!({"body": body}));
        assert!(!e, "{t}");
        let v: Value = serde_json::from_str(&t).unwrap_or_else(|_| panic!("{t}"));
        v["volume"].as_f64().unwrap_or_else(|| panic!("{t}"))
    }

    #[test]
    fn profiles_are_extruded_and_turned_drilled_copied_checked_and_undone() {
        let mut s = Session::default();
        let pi = std::f64::consts::PI;
        // a 40 x 20 plate with a round hole of r 5, 10 thick, on the front plane
        let (t, e) = tool(
            &mut s,
            "extrude",
            json!({"profile": {"rectangle": [40, 20], "holes": [{"circle": 5, "center": [20, 10]}]},
                   "depth": 10, "plane": "xz", "name": "plate"}),
        );
        assert!(!e, "{t}");
        let want = 40.0 * 20.0 * 10.0 - pi * 25.0 * 10.0;
        assert!((volume(&mut s, "plate") - want).abs() < 2e-3 * want, "{t}");
        // the front plane stands up: the plate's height runs up Z and it is raised along -Y
        assert!(t.contains("[0.0, -10.0, 0.0] to [40.0, 0.0, 20.0]"), "{t}");
        // a ring turned from a 2 x 4 rectangle 10 from the axis
        let (t, e) = tool(
            &mut s,
            "revolve",
            json!({"profile": {"rectangle": [2, 4], "center": [11, 2]}, "axis": "y", "name": "ring"}),
        );
        assert!(!e, "{t}");
        let want = pi * (12.0f64.powi(2) - 10.0f64.powi(2)) * 4.0;
        assert!((volume(&mut s, "ring") - want).abs() < 5e-3 * want, "{t}");
        // a box drilled 6 across, 5 deep, from its top
        tool(
            &mut s,
            "create",
            json!({"shape": "box", "size": [20, 20, 10], "name": "block"}),
        );
        let (t, e) = tool(
            &mut s,
            "hole",
            json!({"body": "block", "at": [10, 10, 10], "diameter": 6, "depth": 5}),
        );
        assert!(!e, "{t}");
        // (5 deep, and the drill's point below: a cone of 118 degrees)
        let drilled = pi * 45.0 + pi * 9.0 * (3.0 / 59f64.to_radians().tan()) / 3.0;
        let want = 4000.0 - drilled;
        assert!((volume(&mut s, "block") - want).abs() < 2e-3 * want, "{t}");
        let (t, e) = tool(
            &mut s,
            "hole",
            json!({"body": "block", "at": [50, 50, 10], "diameter": 6}),
        );
        assert!(e && t.contains("misses"), "{t}");
        // four copies of a pin round Z, then nothing overlaps; a copy laid on one does
        tool(
            &mut s,
            "create",
            json!({"shape": "cylinder", "size": [1, 3], "at": [30, 0, 0], "name": "pin"}),
        );
        let (t, e) = tool(
            &mut s,
            "pattern",
            json!({"body": "pin", "count": 4, "axis": [0, 0, 1]}),
        );
        assert!(!e && t.starts_with("3 copies"), "{t}");
        assert_eq!(s.bodies.len(), 7);
        let (t, _) = tool(
            &mut s,
            "copy",
            json!({"body": "block", "name": "twin", "translate": [5, 0, 0]}),
        );
        assert!(t.starts_with("twin"), "{t}");
        let (t, e) = tool(&mut s, "interference", json!({}));
        assert!(!e && t.contains("block and twin overlap"), "{t}");
        // renamed, scaled, then undone step by step
        let (t, e) = tool(&mut s, "rename", json!({"body": "twin", "to": "other"}));
        assert!(!e, "{t}");
        let (t, e) = tool(&mut s, "transform", json!({"body": "other", "scale": 2}));
        assert!(!e, "{t}");
        let w = 4000.0 - drilled;
        assert!(
            (volume(&mut s, "other") - 8.0 * w).abs() < 2e-3 * 8.0 * w,
            "{t}"
        );
        tool(&mut s, "undo", json!({}));
        assert!((volume(&mut s, "other") - w).abs() < 2e-3 * w);
        tool(&mut s, "undo", json!({}));
        assert!(s.index("twin").is_ok());
        // reading changes nothing to undo
        tool(&mut s, "list", json!({}));
        tool(&mut s, "undo", json!({}));
        assert!(s.index("twin").is_err());
        // an exact mirror image: the same volume, on the other side
        let (t, e) = tool(
            &mut s,
            "mirror",
            json!({"body": "block", "normal": [1, 0, 0], "point": [30, 0, 0]}),
        );
        assert!(
            !e && t.starts_with("block-mirror")
                && t.contains("[40.0, 0.0, 0.0] to [60.0, 20.0, 10.0]"),
            "{t}"
        );
        assert!((volume(&mut s, "block-mirror") - volume(&mut s, "block")).abs() < 1e-6);
        // bad profiles are told how to be given
        let (t, e) = tool(
            &mut s,
            "extrude",
            json!({"profile": {"star": 5}, "depth": 1}),
        );
        assert!(e && t.contains("rectangle"), "{t}");
        // every tool says what it does to the session
        let r = call(&mut s, 4, "tools/list", json!({}));
        for t in r["result"]["tools"].as_array().unwrap() {
            assert!(
                t["annotations"]["readOnlyHint"].is_boolean(),
                "{}",
                t["name"]
            );
        }
    }

    #[test]
    fn measuring_drawing_machining_and_mesh_tools_do_what_they_say() {
        let mut s = Session::default();
        let dir = std::env::temp_dir().join(format!("nurbix-mcp-more-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let file = |n: &str| dir.join(n).display().to_string();
        tool(
            &mut s,
            "create",
            json!({"shape": "box", "size": [40, 30, 10], "name": "block"}),
        );
        // a cut across the middle: 40 × 30, one loop round 140
        let (t, e) = tool(
            &mut s,
            "section",
            json!({"body": "block", "normal": [0, 0, 1]}),
        );
        assert!(!e, "{t}");
        let v: Value = serde_json::from_str(&t).unwrap();
        assert!((v["area"].as_f64().unwrap() - 1200.0).abs() < 1e-6, "{t}");
        assert_eq!(v["loops"], 1);
        assert!(
            (v["perimeter"].as_f64().unwrap() - 140.0).abs() < 1e-6,
            "{t}"
        );
        let (t, e) = tool(
            &mut s,
            "section",
            json!({"body": "block", "normal": [0, 0, 1], "point": [0, 0, 50]}),
        );
        assert!(e && t.contains("misses"), "{t}");
        // 12 000 mm3 of steel
        let (t, _) = tool(
            &mut s,
            "mass",
            json!({"body": "block", "material": "steel"}),
        );
        let v: Value = serde_json::from_str(&t).unwrap();
        assert!((v["mass_g"].as_f64().unwrap() - 94.2).abs() < 1e-6, "{t}");
        assert!(v["principal_moments_kg_mm2"].is_array(), "{t}");
        // a drawing and roughing G-code are written; neither counts as a change to undo
        let undo_before = s.undo.len();
        let (t, e) = tool(&mut s, "drawing", json!({"path": file("block.svg")}));
        assert!(!e, "{t}");
        assert!(std::fs::read_to_string(file("block.svg"))
            .unwrap()
            .contains("<svg"));
        let (t, e) = tool(
            &mut s,
            "cam",
            json!({"operation": "rough", "path": file("rough.nc"), "controller": "grbl", "tool_diameter": 6}),
        );
        assert!(!e && t.contains("GRBL"), "{t}");
        assert!(std::fs::read_to_string(file("rough.nc"))
            .unwrap()
            .contains("G1"));
        assert_eq!(s.undo.len(), undo_before);
        // a 3-axis finishing pass over the block
        let (t, e) = tool(
            &mut s,
            "cam",
            json!({"operation": "finish", "path": file("finish.nc"), "tool_diameter": 6, "stepover": 2}),
        );
        assert!(!e && t.starts_with("3-axis finishing"), "{t}");
        // a drilled hole is found and drilled
        tool(
            &mut s,
            "hole",
            json!({"body": "block", "at": [20, 15, 10], "diameter": 6}),
        );
        let (t, e) = tool(
            &mut s,
            "cam",
            json!({"operation": "drill", "path": file("drill.nc")}),
        );
        assert!(!e && t.starts_with("drilling: 1 holes"), "{t}");
        // a hipped roof over 20 × 10 at 30°: (b² tan θ / 12)(3a − b)
        let (t, e) = tool(
            &mut s,
            "roof",
            json!({"profile": {"rectangle": [20, 10]}, "angle": 30, "name": "roof"}),
        );
        assert!(!e, "{t}");
        let want = 100.0 * 30f64.to_radians().tan() / 12.0 * 50.0;
        assert!((volume(&mut s, "roof") - want).abs() < 1e-3 * want, "{t}");
        // a ball added to a box grows it by the radius on every side
        tool(
            &mut s,
            "create",
            json!({"shape": "box", "size": [10, 10, 10], "name": "cube"}),
        );
        tool(
            &mut s,
            "create",
            json!({"shape": "sphere", "size": [1], "name": "ball"}),
        );
        let (t, e) = tool(
            &mut s,
            "minkowski",
            json!({"a": "cube", "b": "ball", "name": "grown"}),
        );
        assert!(
            !e && t.contains("[-1.0, -1.0, -1.0] to [11.0, 11.0, 11.0]"),
            "{t}"
        );
        // points 0.05 off the cube's top lie 0.05 from it
        std::fs::write(file("scan.xyz"), "2 2 10.05\n5 5 10.05\n8 3 10.05\n").unwrap();
        let (t, e) = tool(
            &mut s,
            "deviation",
            json!({"body": "cube", "points": file("scan.xyz"), "tolerance": 0.1}),
        );
        assert!(!e, "{t}");
        let v: Value = serde_json::from_str(&t).unwrap();
        assert!(
            (v["mean"].as_f64().unwrap() - 0.05).abs() < 1e-6 && v["within_tolerance"] == 3,
            "{t}"
        );
        // a relief from a table of heights, and a mesh body repaired
        std::fs::write(file("heights.csv"), "0,1,0\n1,2,1\n0,1,0\n").unwrap();
        let (t, e) = tool(
            &mut s,
            "relief",
            json!({"path": file("heights.csv"), "width": 30, "name": "relief"}),
        );
        assert!(!e && t.starts_with("relief"), "{t}");
        let (t, e) = tool(&mut s, "repair", json!({"body": "relief"}));
        assert!(!e && t.contains("closed and sound"), "{t}");
        let (t, e) = tool(&mut s, "repair", json!({"body": "cube"}));
        assert!(e && t.contains("not a mesh"), "{t}");
        std::fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn base64_is_standard() {
        assert_eq!(base64(b""), "");
        assert_eq!(base64(b"f"), "Zg==");
        assert_eq!(base64(b"fo"), "Zm8=");
        assert_eq!(base64(b"foo"), "Zm9v");
        assert_eq!(base64(b"foobar"), "Zm9vYmFy");
    }
}
