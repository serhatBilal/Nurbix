//! The MCP server's tools for assemblies (`open`, `component`, `insert`, `tree`, `separate`,
//! `take_apart`, `mate`, `drive`, `release`) and how it names what is in components. Split
//! from `mcp.rs`, whose `Session` they extend.

use crate::assembly::{self, Index, Model};
use crate::doc::Binding;
use crate::files;
use crate::mating::{give, grip_of_faces, kinds, make};
use crate::mcp::{arr3, indices, num, round, string, text, vec3, Session};
use crate::model::{euler_from_matrix, mate_problem, within_one, Body, Geometry, MateKind};
use crate::variant;
use nurbix_brep::Xform;
use nurbix_nurbs::Vec3;
use serde_json::{json, Value};
use std::collections::{HashMap, HashSet};
use std::path::Path;

/// What the tools call the bodies and the components: a component inside another, and a body
/// in a component, by the way to it ("Flange:2/Bolt:1/Head").
pub(crate) struct Names {
    pub comps: HashMap<u64, String>,
    /// In the order of the bodies.
    pub bodies: Vec<String>,
}

/// The mates by the names the tools have for them.
const KINDS: [(&str, MateKind); 13] = [
    ("touch", MateKind::Face),
    ("flush", MateKind::Flush),
    ("parallel", MateKind::Parallel),
    ("perpendicular", MateKind::Perpendicular),
    ("angle", MateKind::Angle),
    ("hinge", MateKind::Revolute),
    ("slider", MateKind::Slider),
    ("coaxial", MateKind::Axis),
    ("ball", MateKind::Ball),
    ("tangent", MateKind::Tangent),
    ("on_axis", MateKind::PointLine),
    ("path", MateKind::Path),
    ("cam", MateKind::Cam),
];

fn kind_name(k: MateKind) -> &'static str {
    let k = match k {
        MateKind::TangentPlane
        | MateKind::PointPlane
        | MateKind::PlanePoint
        | MateKind::TangentAxis => MateKind::Tangent,
        MateKind::LinePoint => MateKind::PointLine,
        MateKind::CamFlat => MateKind::Cam,
        k => k,
    };
    KINDS.iter().find(|x| x.1 == k).map_or("mate", |x| x.0)
}

/// The assembly tools, as `tools/list` lists them.
pub(crate) fn tools() -> Vec<Value> {
    let name = json!({"type": "string", "description": "a component's name (as `tree` gives it)"});
    let any = json!({"type": "string", "description": "a body's or a component's name"});
    let body = json!({"type": "string", "description": "a body's name (as `list` gives it)"});
    let point = json!({"type": "array", "items": {"type": "number"}, "description": "[x, y, z]"});
    let face = json!({"type": ["integer", "array"], "items": {"type": "integer"}, "description": "a face's number, or those of two faces"});
    let kinds: Vec<&str> = KINDS.iter().map(|k| k.0).chain(["centred"]).collect();
    let schema = |props: Value, required: &[&str]| json!({"type": "object", "properties": props, "required": required});
    vec![
        json!({"name": "tree", "description": "The assembly: components as they are nested, with the part each is of, its place and how many there are, and the mates with their values. What a part holds is listed once.",
         "inputSchema": schema(json!({}), &[])}),
        json!({"name": "component", "description": "Make bodies (and components) one component, a part that can be in the model many times: `copy` and `pattern` of a component put in more of it, and a change to a body in one (fillet, hole, boolean, ...) changes all. A component moves, and is mated, as one. Its bodies are then named by the way to them, e.g. \"Bolt:1/Head\".",
         "inputSchema": schema(json!({"bodies": {"type": "array", "items": any}, "name": {"type": "string", "description": "the part's name; its components are numbered, \"Bolt:1\", \"Bolt:2\""}}), &["bodies"])}),
        json!({"name": "insert", "description": "Put a Nurbix project (.nbx) into the model as a component that follows its file, turned by `angle` degrees about `axis` and moved to `at`. The same file again gives another component of the same part. Where the project is a family of parts, `member` says which it is to be.",
         "inputSchema": schema(json!({"path": {"type": "string"}, "member": {"type": "string"}, "at": point, "axis": point, "angle": {"type": "number"}}), &["path"])}),
        json!({"name": "separate", "description": "Make a component a part of its own: what is changed in it changes in no other one.",
         "inputSchema": schema(json!({"component": name}), &["component"])}),
        json!({"name": "flexible", "description": "Let what is mated within a component move by itself, as those mates let it (a cylinder's rod, a hinge's leaf): its place there is then this one component's own, set with `drive` or by mates to other bodies; its part and every other one of it stay as they are. `on`: false makes it rigid again, as its part has it.",
         "inputSchema": schema(json!({"component": name, "on": {"type": "boolean", "description": "default yes"}}), &["component"])}),
        json!({"name": "here_only", "description": "Let a component have steps of its own: what is done to its bodies from then on (a hole, a boolean) is so in this one only, while it still follows its part, and is counted with it in `bom`. `on`: false takes those steps away again.",
         "inputSchema": schema(json!({"component": name, "on": {"type": "boolean", "description": "default yes"}}), &["component"])}),
        json!({"name": "cut_through", "description": "Cut a body out of others where they stand, e.g. a cylinder out of two plates and the frame behind them: a hole drilled through parts put together. In components the cut is in those components only (they follow their part as before), or with `here_only`: false in the part, and so in every one of it.",
         "inputSchema": schema(json!({"tool": body, "bodies": {"type": "array", "items": any, "description": "what to cut; default all solids it goes through, but for bolts and the like"}, "here_only": {"type": "boolean", "description": "default yes"}, "keep": {"type": "boolean", "description": "leave the tool in the model (default no)"}}), &["tool"])}),
        json!({"name": "take_apart", "description": "Take a component away and leave its bodies where they are.",
         "inputSchema": schema(json!({"component": name}), &["component"])}),
        json!({"name": "mate", "description": "Hold a body (with its component) by one of its faces to a face of another body, which stays; numbers from `faces`. Two planes: touch (default), flush, parallel, perpendicular, angle; two cylinders or cones: hinge (default; it turns), slider (it slides), coaxial; two spheres: ball; a plane, a cylinder or a sphere and another of them: tangent; a sphere and a cylinder: on_axis (its centre on the axis). Two face numbers instead of one stand for what lies midway between them, e.g. the two sides of a slot: centred (default). `to_edges` instead of `to_face`: path, a point of the face (its middle, axis or centre) runs along those edges. cam: a roller, ball or flat face keeps touching the outline of the cam whose end or round side `to_face` is. `value`: the gap of touch, flush and centred (mm), the angle, the turn of a hinge (degrees), the slide of a slider or the way along a path (mm). Mates may close a loop, as in a linkage. They go along with their faces when a shape is changed.",
         "inputSchema": schema(json!({"body": body, "face": face, "to": body, "to_face": face,
            "to_edges": {"type": "array", "items": {"type": "integer"}, "description": "the edges of a path, numbers from `edges`"},
            "kind": {"type": "string", "enum": kinds}, "value": {"type": "number"},
            "turns": {"type": "boolean", "description": "on a path: the body turns with it (default no)"},
            "limits": {"type": "array", "items": {"type": "number"}, "description": "[smallest, largest] value of an angle, hinge, slider or path"}}), &["body", "face", "to"])}),
        json!({"name": "drive", "description": "Turn a hinge (degrees), slide a slider or go along a path (mm) or set an angle mate of a body or component to `value`: what hangs on it follows, a closed linkage as a whole. Tells how far it got.",
         "inputSchema": schema(json!({"body": any, "value": {"type": "number"},
            "to": {"type": "string", "description": "the body it is mated to, if it has several such mates"}}), &["body", "value"])}),
        json!({"name": "release", "description": "Take the mates of a body or component away.",
         "inputSchema": schema(json!({"body": any}), &["body"])}),
    ]
}

impl Session {
    pub(crate) fn names(&self) -> Names {
        let mut taken: HashMap<String, usize> = HashMap::new();
        let mut free = |want: String| -> String {
            let n = taken.entry(want.clone()).or_insert(0);
            *n += 1;
            if *n == 1 {
                return want;
            }
            let mut k = *n;
            loop {
                let name = format!("{want}-{k}");
                if !taken.contains_key(&name) {
                    taken.insert(want, k);
                    taken.insert(name.clone(), 1);
                    return name;
                }
                k += 1;
            }
        };
        let mut bodies = vec![String::new(); self.bodies.len()];
        for (b, name) in self.bodies.iter().zip(&mut bodies) {
            if b.member.is_none() {
                *name = free(b.name.clone());
            }
        }
        let a = &self.bodies.assembly;
        let mut comps: HashMap<u64, String> = HashMap::with_capacity(a.comps.len());
        if !a.comps.is_empty() {
            for &i in &Index::of(&self.bodies).order {
                let c = &a.comps[i];
                let name = match c.parent.and_then(|p| comps.get(&p)) {
                    Some(p) => format!("{p}/{}", c.name),
                    None => c.name.clone(),
                };
                comps.insert(c.id, free(name));
            }
            for (b, name) in self.bodies.iter().zip(&mut bodies) {
                if let Some(p) = b.member {
                    let around = comps.get(&p.comp).map_or("", |n| n.as_str());
                    *name = free(format!("{around}/{}", b.name));
                }
            }
        }
        Names { comps, bodies }
    }

    /// The name of body `i`.
    pub(crate) fn label(&self, i: usize) -> String {
        match self.bodies[i].member {
            None => self.bodies[i].name.clone(),
            Some(_) => self.names().bodies.swap_remove(i),
        }
    }

    /// The component named `name`, if there is one.
    pub(crate) fn component(&self, name: &str) -> Option<u64> {
        if self.bodies.assembly.comps.is_empty() {
            return None;
        }
        let all = self.names().comps;
        all.into_iter().find(|(_, n)| n == name).map(|(id, _)| id)
    }

    fn component_of(&self, args: &Value, key: &str) -> Result<u64, String> {
        let name = string(args, key)?;
        self.component(name)
            .ok_or_else(|| format!("no component '{name}' (see `tree`)"))
    }

    /// The bodies in component `comp` and in those in it.
    pub(crate) fn bodies_under(&self, comp: u64) -> Vec<u64> {
        let all = self.bodies.assembly.under(comp);
        let its = |b: &&Body| b.member.is_some_and(|p| all.contains(&p.comp));
        self.bodies.iter().filter(its).map(|b| b.id).collect()
    }

    fn place_of(&self, id: u64) -> Result<usize, String> {
        let i = self.bodies.iter().position(|b| b.id == id);
        i.ok_or_else(|| "the body is gone".to_string())
    }

    /// `f` with the model, its bound values and the next free number.
    pub(crate) fn with_ids<R>(
        &mut self,
        f: impl FnOnce(&mut Model, &mut Vec<Binding>, &mut u64) -> R,
    ) -> R {
        let mut next = self.next_id + 1;
        let r = f(&mut self.bodies, &mut self.settings.bindings, &mut next);
        self.next_id = next - 1;
        r
    }

    /// `f` with component `comp` open for editing in place.
    pub(crate) fn inside<R>(&mut self, comp: Option<u64>, f: impl FnOnce(&mut Self) -> R) -> R {
        self.with_ids(|m, b, id| assembly::open(m, b, id, comp));
        let r = f(self);
        self.refresh();
        if comp.is_some() {
            self.with_ids(|m, b, id| assembly::open(m, b, id, None));
            self.refresh();
        }
        r
    }

    /// The innermost component both bodies are in.
    fn around(&self, a: usize, b: usize) -> Option<u64> {
        let way = |i: usize| {
            let own = self.bodies[i].member.map(|p| p.comp);
            own.map_or_else(Vec::new, |c| self.bodies.assembly.way_out(c))
        };
        let other = way(b);
        way(a).into_iter().find(|c| other.contains(c))
    }

    /// `open`: a file read into the session.
    pub(crate) fn open(&mut self, path: &Path) -> Result<Value, String> {
        let mut notes = Vec::new();
        let there: HashSet<u64> = self.bodies.iter().map(|b| b.id).collect();
        let project = path
            .extension()
            .is_some_and(|e| e.eq_ignore_ascii_case("nbx"));
        if project {
            let data =
                std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
            let (mut m, settings) = crate::doc::load_project(&data, self.next_id + 1)?;
            let mated = m.iter().any(|b| !b.mates.is_empty());
            if self.bodies.is_empty() {
                self.settings = settings;
                notes = crate::partfile::follow(&mut m, &mut self.settings.bindings, path);
                let last = m.iter().map(|b| b.rev).max().unwrap_or(0);
                self.next_id = self.next_id.max(last).max(m.last_id());
                // names of bodies in no component tell them apart
                let mut used = HashSet::new();
                for b in m.iter_mut().filter(|b| b.member.is_none()) {
                    let own = b.name.clone();
                    let mut k = 1;
                    while !used.insert(b.name.clone()) {
                        k += 1;
                        b.name = format!("{own}-{k}");
                    }
                }
                self.bodies = m;
                self.project_is(path, &data);
            } else if mated || !m.assembly.comps.is_empty() {
                let read = crate::partfile::read(path, None, &[])?;
                let def = self.put_part(read, None);
                self.with_ids(|m, b, id| assembly::insert(m, b, id, def, Xform::IDENTITY))?;
                crate::partfile::untie(&mut self.bodies, def);
            } else {
                let mut new = HashMap::new();
                for b in m {
                    let at = b.world_xform();
                    self.push(&b.name, b.geom, at, Some(b.color));
                    let made = self.bodies.last_mut().expect("pushed");
                    (made.density, made.visible, made.used) = (b.density, b.visible, b.used);
                    new.insert(b.id, made.id);
                }
                for b in self.bodies.iter_mut().filter(|b| !there.contains(&b.id)) {
                    if let Some(g) = crate::derived::renumbered(&b.geom, &new) {
                        b.geom = g;
                    }
                }
            }
        } else {
            if !path.exists() {
                return Err(format!("{}: no such file", path.display()));
            }
            let imported = files::import_file(path)?;
            let mut loose = imported.bodies;
            if let Some(tree) = &imported.tree {
                let (mut id, mut rev) = (self.next_id + 1, self.next_id);
                loose = files::put_components(
                    tree,
                    loose,
                    &mut self.bodies,
                    &mut self.settings.bindings,
                    (&mut id, &mut rev),
                    &mut self.pmi,
                );
                self.next_id = id.max(rev);
            }
            for nb in loose {
                self.push(&nb.name, nb.geom, nb.xf, nb.color);
                if let Some(b) = self.bodies.last_mut() {
                    b.card = nb.card;
                }
                if let Some(p) = nb.pmi {
                    self.pmi.insert(self.next_id, p);
                }
            }
        }
        self.refresh();
        let names = self.names().bodies;
        let new: Vec<usize> = (0..names.len())
            .filter(|&i| !there.contains(&self.bodies[i].id))
            .collect();
        let mut out = format!("{} bodies read from {}", new.len(), path.display());
        let a = &self.bodies.assembly;
        if !a.comps.is_empty() {
            out += &format!(
                "; the session has {} components of {} parts (see `tree`)",
                a.comps.len(),
                a.defs.len()
            );
        }
        for n in notes {
            out += &format!("\n{n}");
        }
        for &i in new.iter().take(100) {
            out += &format!("\n{}", self.summary_at(i, &names[i]));
        }
        if new.len() > 100 {
            out += &format!("\n... and {} more (see `list`)", new.len() - 100);
        }
        Ok(text(out))
    }

    fn put_part(&mut self, read: crate::partfile::Read, old: Option<u64>) -> u64 {
        let mut rev = self.next_id;
        let def = self.with_ids(|m, b, id| crate::partfile::put(m, b, id, &mut rev, read, old));
        self.next_id = self.next_id.max(rev);
        def
    }

    /// The number of the part `read` is, put in if it is not here as it is.
    pub(crate) fn definition_of(&mut self, read: crate::partfile::Read) -> u64 {
        // a file that is here already is the same part
        let known = self.bodies.assembly.defs.iter();
        let known = known
            .filter_map(|d| Some((d.id, d.file.clone()?)))
            .find(|(_, f)| read.link.as_ref().is_some_and(|l| f.alike(l)));
        match known {
            Some((def, f)) if Some(&f) == read.link.as_ref() => def,
            old => self.put_part(read, old.map(|o| o.0)),
        }
    }

    pub(crate) fn insert_part(&mut self, args: &Value) -> Result<Value, String> {
        let at = vec3(args.get("at"), "at")?.unwrap_or(Vec3::ZERO);
        let turn = match vec3(args.get("axis"), "axis")? {
            Some(a) if a.length() > 0.0 => {
                Xform::rotation_about(a / a.length(), num(args, "angle")?.to_radians())
            }
            Some(_) => return Err("the axis needs a direction".into()),
            None => Xform::IDENTITY,
        };
        let member = args.get("member").and_then(Value::as_str);
        let read = crate::partfile::read(Path::new(string(args, "path")?), member, &[])?;
        let def = self.definition_of(read);
        let at = turn.then(&Xform::translation(at));
        let comp = self.with_ids(|m, b, id| assembly::insert(m, b, id, def, at))?;
        self.refresh();
        Ok(self.told(comp))
    }

    /// What there is to say of a component just made.
    pub(crate) fn told(&self, comp: u64) -> Value {
        let names = self.names();
        let ids: HashSet<u64> = self.bodies_under(comp).into_iter().collect();
        let its = self.bodies.iter().zip(&names.bodies).enumerate();
        let its: Vec<String> = its
            .filter(|(_, (b, _))| ids.contains(&b.id))
            .take(50)
            .map(|(i, (_, n))| self.summary_at(i, n))
            .collect();
        let name = names.comps.get(&comp).map_or("", |n| n.as_str());
        text(format!("component {name}\n{}", its.join("\n")))
    }

    pub(crate) fn make_component(&mut self, args: &Value) -> Result<Value, String> {
        let list = args.get("bodies").and_then(Value::as_array);
        let (mut ids, mut comps) = (Vec::new(), Vec::new());
        let mut own = None;
        for n in list.ok_or("'bodies' must be names")? {
            let n = n.as_str().ok_or("'bodies' must be names")?;
            match self.component(n) {
                Some(c) => comps.push(c),
                None => {
                    let i = self.index(n)?;
                    ids.push(self.bodies[i].id);
                    own = Some(self.bodies[i].name.clone());
                }
            }
        }
        let own = own.filter(|_| ids.len() == 1 && comps.is_empty());
        let want = args.get("name").and_then(Value::as_str).map(str::trim);
        let want = want.filter(|n| !n.is_empty()).map(str::to_string);
        let want = want.or(own).unwrap_or_else(|| "Assembly".into());
        let used = |n: &String| self.bodies.assembly.defs.iter().any(|d| d.name == *n);
        let mut names = std::iter::once(want.clone()).chain((2..).map(|k| format!("{want} {k}")));
        let name = names.find(|n| !used(n)).unwrap_or(want);
        let comp = self.with_ids(|m, b, id| assembly::make(m, b, id, &ids, &comps, &name))?;
        self.refresh();
        Ok(self.told(comp))
    }

    /// More components of the part `comp` is of, each moved from it by one of `steps`; their
    /// names.
    pub(crate) fn more_of(&mut self, comp: u64, steps: &[Xform]) -> Result<Vec<String>, String> {
        let c = self.bodies.assembly.comp(comp).cloned();
        let c = c.ok_or("the component is gone")?;
        let mut made = Vec::new();
        self.inside(c.parent, |s| -> Result<(), String> {
            for x in steps {
                let at = c.at.then(x);
                made.push(s.with_ids(|m, b, id| {
                    let made = assembly::insert(m, b, id, c.def, at)?;
                    assembly::bend_like(m, b, id, made, comp);
                    Ok::<u64, &str>(made)
                })?);
            }
            Ok(())
        })?;
        let names = self.names().comps;
        Ok(made.iter().filter_map(|c| names.get(c).cloned()).collect())
    }

    /// Moves component `comp` by `x`: within the one it is in, and so in all of that part.
    pub(crate) fn move_component(&mut self, comp: u64, x: &Xform) -> Result<Value, String> {
        let c = self.bodies.assembly.comp(comp).cloned();
        let c = c.ok_or("the component is gone")?;
        self.inside(c.parent, |s| assembly::shift(&mut s.bodies, comp, x));
        Ok(self.told(comp))
    }

    pub(crate) fn flexible(&mut self, args: &Value) -> Result<Value, String> {
        let comp = self.component_of(args, "component")?;
        let on = args.get("on").and_then(Value::as_bool).unwrap_or(true);
        let inside = self.bodies.assembly.comp(comp).and_then(|c| c.parent);
        self.inside(inside, |s| {
            s.with_ids(|m, b, id| assembly::bend(m, b, id, comp, on))
        })?;
        self.refresh();
        Ok(self.told(comp))
    }

    pub(crate) fn here_only(&mut self, args: &Value) -> Result<Value, String> {
        let comp = self.component_of(args, "component")?;
        let on = args.get("on").and_then(Value::as_bool).unwrap_or(true);
        self.with_ids(|m, b, id| match on {
            true => variant::part_ways(m, b, id, comp),
            false => variant::rejoin(m, b, id, comp),
        })?;
        self.refresh();
        Ok(self.told(comp))
    }

    /// The mirror image of component `comp` as a component.
    pub(crate) fn mirror_component(
        &mut self,
        comp: u64,
        (point, normal): (Vec3, Vec3),
    ) -> Result<Value, String> {
        self.refresh();
        let part = |b: &Body| {
            let built = self.cache.current(b).and_then(|c| c.part.clone());
            built.or_else(|| b.geom.part())
        };
        let shapes = crate::own_image::shapes(&self.bodies, &[comp], &part)?;
        let same = crate::own_image::planes(&shapes);
        let plane = ([point.x, point.y, point.z], [normal.x, normal.y, normal.z]);
        let same = |d: u64| same.get(&d).copied();
        let made = self.with_ids(|m, b, id| variant::mirror(m, b, id, comp, &plane, &same))?;
        self.refresh();
        let a = &self.bodies.assembly;
        let def = |c: u64| a.comp(c).map(|c| c.def);
        let said = match def(made) == def(comp) {
            true => "its own mirror image: one more of the same part",
            false => "a part that is the mirror image and follows it",
        };
        let mut told = self.told(made);
        if let Some(t) = told.pointer_mut("/content/0/text") {
            *t = json!(format!("{}\n{said}", t.as_str().unwrap_or("")));
        }
        Ok(told)
    }

    pub(crate) fn cut_through(&mut self, args: &Value) -> Result<Value, String> {
        let here = args.get("here_only").and_then(Value::as_bool);
        let keep = args.get("keep").and_then(Value::as_bool).unwrap_or(false);
        let name = string(args, "tool")?;
        let k = self.index(name)?;
        let (tool, built_in) = (self.bodies[k].id, self.bodies[k].member.is_some());
        if built_in && !keep {
            return Err(format!("'{name}' is in a component: give keep: true"));
        }
        self.refresh();
        let of: Vec<u64> = match args.get("bodies").and_then(Value::as_array) {
            Some(list) => {
                let mut ids = Vec::new();
                for n in list {
                    let n = n.as_str().ok_or("'bodies' must be names")?;
                    match self.component(n) {
                        Some(c) => ids.extend(self.bodies_under(c)),
                        None => ids.push(self.bodies[self.index(n)?].id),
                    }
                }
                ids
            }
            None => {
                let found = crate::model::crossed_by(&self.bodies, &self.cache, tool);
                let met = |id: u64| found.clashes.iter().any(|c| c.a == id || c.b == id);
                let drilled = |b: &&Body| {
                    let whole = crate::model::whole_geometry(b);
                    b.id != tool && met(b.id) && !matches!(whole, Geometry::Fastener(_))
                };
                self.bodies.iter().filter(drilled).map(|b| b.id).collect()
            }
        };
        if of.is_empty() {
            return Err(format!("'{name}' goes through no other solid"));
        }
        let here = here.unwrap_or(true);
        self.with_ids(|m, b, id| crate::through::cut(m, b, id, (tool, &of), here))?;
        if !keep {
            self.bodies.retain(|b| b.id != tool);
            self.settings.bindings.retain(|x| x.body != tool);
        }
        self.refresh();
        let names = self.names().bodies;
        let mut out = Vec::new();
        for (i, name) in names.iter().enumerate() {
            let id = self.bodies[i].id;
            if !of.contains(&id) {
                continue;
            }
            if let Some(e) = self.cache.get(id).and_then(|c| c.error.clone()) {
                return Err(format!("{name}: {e}"));
            }
            out.push(self.summary_at(i, name));
        }
        Ok(text(format!(
            "cut out of {}\n{}",
            out.len(),
            out.join("\n")
        )))
    }

    /// `separate` and `take_apart`.
    pub(crate) fn part_component(&mut self, args: &Value, own: bool) -> Result<Value, String> {
        let comp = self.component_of(args, "component")?;
        let name = string(args, "component")?;
        let ids = self.bodies_under(comp);
        if own {
            self.with_ids(|m, b, id| assembly::separate(m, b, id, comp));
            self.refresh();
            return Ok(text(format!("{name} is a part of its own now")));
        }
        self.with_ids(|m, b, id| assembly::dissolve(m, b, id, comp));
        // (loose bodies are told apart by their names)
        for id in &ids {
            let i = self.place_of(*id)?;
            if self.bodies[i].member.is_none() {
                let own = std::mem::take(&mut self.bodies[i].name);
                self.bodies[i].name = self.unique(&own);
            }
        }
        self.refresh();
        let names = self.names().bodies;
        let its = self.bodies.iter().zip(&names);
        let its: Vec<&str> = its
            .filter(|(b, _)| ids.contains(&b.id))
            .map(|(_, n)| n.as_str())
            .collect();
        Ok(text(format!("{name} taken apart: {}", its.join(", "))))
    }

    pub(crate) fn tree(&self) -> Value {
        let a = &self.bodies.assembly;
        let names = self.names();
        let ix = Index::of(&self.bodies);
        let loose = self.bodies.iter().zip(&names.bodies);
        let mut out: Vec<String> = loose
            .filter(|(b, _)| b.member.is_none())
            .map(|(_, n)| format!("body {n}"))
            .collect();
        // each component before what is in it, the first of a part with all it holds
        let mut first: HashMap<u64, u64> = HashMap::new();
        let mut opened: HashSet<u64> = HashSet::new();
        let tops = a.comps.iter().filter(|c| c.parent.is_none());
        let mut line: Vec<(u64, usize)> = tops.map(|c| (c.id, 0)).collect();
        line.reverse();
        while let Some((id, depth)) = line.pop() {
            let (Some(c), Some(def)) = (a.comp(id), a.def_of(id)) else {
                continue;
            };
            let pad = "  ".repeat(depth);
            let r = euler_from_matrix(&c.at.r).map(round);
            let mut s = format!("{pad}component {} at {}", names.comps[&id], arr3(c.at.t));
            if r.iter().any(|a| *a != 0.0) {
                s += &format!(", turned {r:?} degrees about x, y, z");
            }
            if let Some(f) = &def.file {
                s += &format!(", follows {}", f.path.display());
            }
            if c.loose {
                s += ", flexible";
            }
            if let Some((l, of)) = (def.like.as_ref()).and_then(|l| Some((l, a.def(l.of)?))) {
                s += match l.mirrored {
                    true => ", the mirror image",
                    false => ", with steps of its own",
                };
                s += &format!(" of part \"{}\"", of.name);
            }
            if let Some(same) = first.get(&c.def).filter(|_| !c.loose) {
                out.push(format!("{s}, the same part as {}", names.comps[same]));
                continue;
            }
            first.insert(c.def, id);
            opened.insert(id);
            let n = a.count(c.def);
            out.push(format!("{s}, part \"{}\" ({n} in the model)", def.name));
            for &i in ix.bodies(id) {
                out.push(format!("{pad}  body {}", names.bodies[i]));
            }
            line.extend(
                ix.kids(id)
                    .iter()
                    .rev()
                    .map(|&k| (a.comps[k].id, depth + 1)),
            );
        }
        let at: HashMap<u64, usize> = (0..)
            .zip(self.bodies.iter())
            .map(|(i, b)| (b.id, i))
            .collect();
        for (i, b) in self.bodies.iter().enumerate() {
            for m in &b.mates {
                let Some(&k) = at.get(&m.to) else {
                    out.push(format!(
                        "mate of {}: its other body is gone",
                        names.bodies[i]
                    ));
                    continue;
                };
                if self.around(i, k).is_some_and(|c| !opened.contains(&c)) {
                    continue;
                }
                let mut s = format!(
                    "mate {} of {} to {}, value {}",
                    kind_name(m.kind),
                    names.bodies[i],
                    names.bodies[k],
                    round(m.gap)
                );
                if let Some([lo, hi]) = m.limits {
                    s += &format!(" (from {} to {})", round(lo), round(hi));
                }
                if m.follow.is_some() {
                    s += ", coupled to another";
                }
                out.push(s);
            }
            if let Some(p) = mate_problem(&self.bodies, b.id) {
                out.push(format!("mate problem of {}: {p}", names.bodies[i]));
            }
        }
        if out.is_empty() {
            return text("no bodies yet: open a file or create a solid");
        }
        text(out.join("\n"))
    }

    pub(crate) fn mate(&mut self, args: &Value) -> Result<Value, String> {
        self.refresh();
        // one face, or two: what lies midway between them
        let face = |key: &str| {
            let given = args.get(key).cloned().unwrap_or_default();
            let all = json!({ key: if given.is_array() { given } else { json!([given]) } });
            indices(&all, key)
                .ok()
                .filter(|f| matches!(f.len(), 1 | 2))
                .ok_or_else(|| format!("'{key}' must be a face's number, or those of two"))
        };
        let (i, f) = (self.index(string(args, "body")?)?, face("face")?);
        let k = self.index(string(args, "to")?)?;
        let cam = args.get("kind").and_then(Value::as_str) == Some("cam");
        let edges = match args.get("to_edges") {
            Some(_) => Some(indices(args, "to_edges")?),
            None => None,
        };
        let to_f = match edges {
            None => face("to_face")?,
            Some(_) => Vec::new(),
        };
        if i == k {
            return Err("a body cannot be mated to itself".into());
        }
        let (own, to) = (self.bodies[i].id, self.bodies[k].id);
        let wanted = match args.get("kind").and_then(Value::as_str) {
            // (midway between two faces: what is offered first)
            Some("centred") => None,
            Some(n) => {
                let k = KINDS.iter().find(|x| x.0 == n);
                Some(k.ok_or_else(|| format!("no mate '{n}'"))?.0)
            }
            None => None,
        };
        let value = match args.get("value") {
            Some(_) => Some(num(args, "value")?),
            None => None,
        };
        let limits = match args.get("limits").and_then(Value::as_array) {
            Some(l) => match l.iter().map(Value::as_f64).collect::<Vec<_>>()[..] {
                [Some(lo), Some(hi)] if lo <= hi => Some([lo, hi]),
                _ => return Err("'limits' are two numbers, the smaller first".into()),
            },
            None => None,
        };
        let around = self.around(i, k);
        self.inside(around, |s| -> Result<(), String> {
            let (i, k) = (s.place_of(own)?, s.place_of(to)?);
            let hold = |i: usize, f: &[usize]| {
                let b = &s.bodies[i];
                let c = s.cache.get(b.id);
                c.and_then(|c| grip_of_faces(b, c, f)).ok_or_else(|| {
                    format!(
                        "face {f:?} of '{}' cannot be mated (planes, cylinders, cones, spheres can; two that run alike have a middle)",
                        b.name
                    )
                })
            };
            let way = |edges: &[usize]| {
                let b = &s.bodies[k];
                let c = s.cache.get(b.id).ok_or("it is not built")?;
                crate::mating::grip_of_edges(b, c, edges).map_err(str::to_string)
            };
            let own = hold(i, &f)?;
            let on = match &edges {
                Some(e) => way(e)?,
                // (the cam a face is of: its outline)
                None if cam => {
                    let c = s.cache.get(s.bodies[k].id);
                    let all = c.and_then(|c| crate::mating::outline_at(c, to_f[0]));
                    way(&all.ok_or("give an end of the cam, or a round side, as 'to_face'")?)?
                }
                None => hold(k, &to_f)?,
            };
            let (from, to) = (own.hold, on.hold);
            let offered = kinds(to, from);
            if offered.is_empty() {
                return Err(format!(
                    "no mate joins a {} to a {}",
                    from.name(),
                    to.name()
                ));
            }
            let kind = match wanted {
                None => offered[0].0,
                Some(n) => {
                    let fits = offered.iter().find(|o| kind_name(o.0) == n);
                    fits.ok_or_else(|| {
                        let all: Vec<&str> = offered.iter().map(|o| kind_name(o.0)).collect();
                        format!(
                            "'{n}' does not join these two faces ({} would)",
                            all.join(", ")
                        )
                    })?
                    .0
                }
            };
            let mut m = make(kind, (&s.bodies[i], &own), (&s.bodies[k], &on))
                .ok_or("the two faces cannot be mated so")?;
            if let Some(v) = value {
                if !matches!(kind, MateKind::Face | MateKind::Flush) && !kind.drivable() {
                    return Err(format!("a {} mate has no value", kind_name(kind)));
                }
                m.mate.gap = v;
            }
            if let Some(t) = args.get("turns").and_then(Value::as_bool) {
                if kind != MateKind::Path {
                    return Err("only on a path does a body turn along".into());
                }
                m.mate.twist = t.then_some(0.0);
            }
            if let Some(l) = limits {
                if !kind.drivable() {
                    return Err(format!("a {} mate has no limits", kind_name(kind)));
                }
                m.mate.limits = Some(l);
            }
            give(&mut s.bodies, i, m.mate, m.placed);
            Ok(())
        })?;
        self.after_mates(own)
    }

    fn after_mates(&self, own: u64) -> Result<Value, String> {
        let i = self.place_of(own)?;
        let mut said = self.summary_at(i, &self.label(i));
        for m in &self.bodies[i].mates {
            let to = self.place_of(m.to).map(|k| self.label(k));
            said += &format!(
                "\n{} to {}, value {}",
                kind_name(m.kind),
                to.unwrap_or_default(),
                round(m.gap)
            );
        }
        if let Some(p) = mate_problem(&self.bodies, own) {
            said += &format!("\nmate problem: {p}");
        }
        Ok(text(said))
    }

    /// The bodies `args.body` names: one, or those of a component.
    fn meant(&self, args: &Value) -> Result<Vec<u64>, String> {
        let name = string(args, "body")?;
        Ok(match self.component(name) {
            Some(c) => self.bodies_under(c),
            None => vec![self.bodies[self.index(name)?].id],
        })
    }

    pub(crate) fn drive(&mut self, args: &Value) -> Result<Value, String> {
        let value = num(args, "value")?;
        let ids = self.meant(args)?;
        let to = match args.get("to") {
            Some(_) => Some(self.bodies[self.index(string(args, "to")?)?].id),
            None => None,
        };
        let mut found = Vec::new();
        for b in self.bodies.iter().filter(|b| ids.contains(&b.id)) {
            for (k, m) in b.mates.iter().enumerate() {
                if m.kind.drivable() && m.follow.is_none() && to.is_none_or(|t| t == m.to) {
                    found.push((b.id, k, m.to));
                }
            }
        }
        // (of a component's own mates only those that hold the component itself, if any does)
        let outer = found.iter().filter(|f| !ids.contains(&f.2)).copied();
        let outer: Vec<_> = outer.collect();
        let found = if outer.is_empty() { found } else { outer };
        let (id, k, other) = match found[..] {
            [one] => one,
            [] => return Err("it has no hinge, slider or angle mate to drive".into()),
            _ => {
                let all: Vec<String> = found
                    .iter()
                    .filter_map(|f| Some(self.label(self.place_of(f.2).ok()?)))
                    .collect();
                return Err(format!(
                    "it has several such mates: say which with 'to' ({})",
                    all.join(", ")
                ));
            }
        };
        let (i, j) = (self.place_of(id)?, self.place_of(other)?);
        // (what moves in a flexible component is driven there, and not in its part)
        let unit = self.bodies[i].unit();
        let apart = unit.is_none() || unit != self.bodies[j].unit();
        let around = self.around(i, j).filter(|_| !apart);
        self.inside(around, |s| -> Result<(), String> {
            let i = s.place_of(id)?;
            s.bodies[i].mates[k].gap = value;
            Ok(())
        })?;
        let i = self.place_of(id)?;
        let got = self.bodies[i].mates.get(k).map_or(f64::NAN, |m| m.gap);
        let mut said = format!("{} is at {}", self.label(i), round(got));
        if (got - value).abs() > 1e-6 {
            said +=
                &format!(" of {value}: it goes no further (a limit, or the linkage would open)");
        }
        if let Some(p) = mate_problem(&self.bodies, id) {
            said += &format!("\nmate problem: {p}");
        }
        said += &format!("\n{}", self.summary_at(i, &self.label(i)));
        Ok(text(said))
    }

    pub(crate) fn release(&mut self, args: &Value) -> Result<Value, String> {
        let ids = self.meant(args)?;
        let mut gone = 0;
        let many = ids.len() > 1;
        // what holds a body within a closed component is released in its part
        if let &[id] = &ids[..] {
            let i = self.place_of(id)?;
            let b = &self.bodies[i];
            let inner = b.mates.iter().filter(|m| within_one(&self.bodies, b, m));
            let inner: Vec<u64> = inner.map(|m| m.to).collect();
            for to in inner {
                let around = self.around(i, self.place_of(to)?);
                gone += self.inside(around, |s| -> Result<usize, String> {
                    let i = s.place_of(id)?;
                    let n = s.bodies[i].mates.len();
                    s.bodies[i].mates.retain(|m| m.to != to);
                    Ok(n - s.bodies[i].mates.len())
                })?;
            }
        }
        // (a component's own mates stay)
        for b in self.bodies.iter_mut().filter(|b| ids.contains(&b.id)) {
            let n = b.mates.len();
            b.mates.retain(|m| many && ids.contains(&m.to));
            gone += n - b.mates.len();
        }
        self.refresh();
        Ok(text(format!("{gone} mates released")))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A tool's answer (`Err`: what it refused).
    fn tool(s: &mut Session, name: &str, args: Value) -> Result<String, String> {
        let m = json!({"jsonrpc": "2.0", "id": 1, "method": "tools/call",
                       "params": {"name": name, "arguments": args}});
        let r: Value = serde_json::from_str(&s.handle(&m.to_string()).unwrap()).unwrap();
        let r = &r["result"];
        let t = r["content"][0]["text"].as_str().unwrap().to_string();
        if r["isError"] == json!(true) {
            Err(t)
        } else {
            Ok(t)
        }
    }

    fn ok(s: &mut Session, name: &str, args: Value) -> String {
        tool(s, name, args.clone()).unwrap_or_else(|e| panic!("{name} {args}: {e}"))
    }

    fn volume(s: &mut Session, body: &str) -> f64 {
        let t = ok(s, "measure", json!({"body": body}));
        let v: Value = serde_json::from_str(&t).unwrap();
        v["volume"].as_f64().unwrap()
    }

    fn centre(s: &mut Session, body: &str) -> Vec3 {
        let t = ok(s, "measure", json!({"body": body}));
        let v: Value = serde_json::from_str(&t).unwrap();
        let c: Vec<f64> = v["centre"]
            .as_array()
            .unwrap()
            .iter()
            .map(|x| x.as_f64().unwrap())
            .collect();
        Vec3::new(c[0], c[1], c[2])
    }

    /// The number of the face of `body` for which `is` holds.
    fn face(s: &mut Session, body: &str, is: impl Fn(&Value) -> bool) -> usize {
        let t = ok(s, "faces", json!({"body": body}));
        let v: Value = serde_json::from_str(&t).unwrap();
        v.as_array().unwrap().iter().position(is).unwrap()
    }

    fn near(a: Vec3, b: [f64; 3]) -> bool {
        (a - Vec3::new(b[0], b[1], b[2])).length() < 2e-3
    }

    #[test]
    fn components_are_made_copied_changed_as_one_and_written() {
        let dir = std::env::temp_dir().join(format!("nurbix-mcp-parts-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let mut s = Session::default();
        ok(
            &mut s,
            "create",
            json!({"shape": "box", "size": [100, 50, 5], "name": "Plate"}),
        );
        ok(
            &mut s,
            "create",
            json!({"shape": "box", "size": [8, 8, 4], "at": [0, 0, 5], "name": "Head"}),
        );
        ok(
            &mut s,
            "create",
            json!({"shape": "box", "size": [4, 4, 20], "at": [2, 2, -15], "name": "Shank"}),
        );
        let t = ok(
            &mut s,
            "component",
            json!({"bodies": ["Head", "Shank"], "name": "Bolt"}),
        );
        assert!(
            t.contains("component Bolt:1") && t.contains("Bolt:1/Head"),
            "{t}"
        );
        let t = ok(
            &mut s,
            "pattern",
            json!({"body": "Bolt:1", "count": 4, "step": [20, 0, 0]}),
        );
        assert!(t.contains("Bolt:2, Bolt:3, Bolt:4"), "{t}");
        assert_eq!(s.bodies.len(), 1 + 4 * 2);
        // a change of one is one of all
        let t = ok(
            &mut s,
            "hole",
            json!({"body": "Bolt:3/Head", "at": [44, 4, 9], "diameter": 2}),
        );
        assert!(t.contains("all 4 components"), "{t}");
        let drilled = 8.0 * 8.0 * 4.0 - std::f64::consts::PI * 4.0;
        for k in 1..5 {
            assert!((volume(&mut s, &format!("Bolt:{k}/Head")) - drilled).abs() < 0.2);
        }
        // moved, it is one that moves, with all its bodies
        ok(
            &mut s,
            "transform",
            json!({"body": "Bolt:2", "translate": [0, 30, 0]}),
        );
        assert!(near(centre(&mut s, "Bolt:2/Shank"), [24.0, 34.0, -5.0]));
        assert!(near(centre(&mut s, "Bolt:3/Shank"), [44.0, 4.0, -5.0]));
        // two of them a set, that put in again: moving a bolt in one set moves it in the other
        ok(
            &mut s,
            "component",
            json!({"bodies": ["Bolt:3", "Bolt:4"], "name": "Set"}),
        );
        let t = ok(
            &mut s,
            "copy",
            json!({"body": "Set:1", "translate": [0, 100, 0]}),
        );
        assert!(t.contains("Set:2"), "{t}");
        let t = ok(&mut s, "tree", json!({}));
        assert!(
            t.contains("component Set:2/") || t.contains("the same part as Set:1"),
            "{t}"
        );
        assert!(t.contains("(6 in the model)"), "{t}");
        let inner = s
            .names()
            .comps
            .into_values()
            .find(|n| n.starts_with("Set:1/"))
            .unwrap();
        let there = inner.replace("Set:1", "Set:2");
        let (a, b) = (format!("{inner}/Shank"), format!("{there}/Shank"));
        let before = (centre(&mut s, &a), centre(&mut s, &b));
        ok(
            &mut s,
            "transform",
            json!({"body": inner, "translate": [0, 0, 7]}),
        );
        let up = Vec3::new(0.0, 0.0, 7.0);
        assert!((centre(&mut s, &a) - before.0 - up).length() < 2e-3);
        assert!((centre(&mut s, &b) - before.1 - up).length() < 2e-3);
        // names
        assert!(tool(&mut s, "measure", json!({"body": "Bolt:1"}))
            .unwrap_err()
            .contains("Bolt:1/Head"));
        ok(&mut s, "rename", json!({"body": "Bolt:1", "to": "Screw"}));
        ok(
            &mut s,
            "rename",
            json!({"body": "Screw:2/Shank", "to": "Thread"}),
        );
        assert!(volume(&mut s, "Screw:1/Thread") > 0.0);
        // nothing in it moves
        let e = tool(&mut s, "flexible", json!({"component": "Screw:1"})).unwrap_err();
        assert!(e.contains("nothing to move"), "{e}");
        // of its own
        ok(&mut s, "separate", json!({"component": "Screw:1"}));
        let own = s
            .names()
            .comps
            .into_values()
            .filter(|n| !n.contains('/'))
            .collect::<Vec<_>>();
        assert_eq!(own.len(), 4, "{own:?}");
        ok(&mut s, "undo", json!({}));
        // written and read again, as a project and as STEP
        let bodies = s.bodies.len();
        // (in STEP the plate beside the components is a part as well)
        for (ext, tops, told) in [
            ("nbx", 4, "8 components of 2 parts"),
            ("step", 5, "9 components of 3 parts"),
        ] {
            let path = dir
                .join(format!("all.{ext}"))
                .to_string_lossy()
                .into_owned();
            ok(&mut s, "export", json!({"path": path}));
            let mut again = Session::default();
            let t = ok(&mut again, "open", json!({"path": path}));
            assert!(t.contains(told), "{ext}: {t}");
            assert_eq!(again.bodies.len(), bodies);
            assert!((volume(&mut again, "Screw:1/Head") - drilled).abs() < 0.2);
            // into a session with something in it, it comes as one component
            ok(&mut again, "open", json!({"path": path}));
            assert_eq!(again.bodies.len(), 2 * bodies);
            let now = again
                .bodies
                .assembly
                .comps
                .iter()
                .filter(|c| c.parent.is_none());
            assert_eq!(now.count(), tops + 1, "{ext}");
        }
        // a part file, twice, and changed
        let part = dir.join("pin.nbx").to_string_lossy().into_owned();
        let write = |x: f64| {
            let mut p = Session::default();
            ok(
                &mut p,
                "create",
                json!({"shape": "box", "size": [x, 1, 1], "name": "Pin"}),
            );
            ok(&mut p, "export", json!({"path": part}));
        };
        write(1.0);
        ok(&mut s, "insert", json!({"path": part, "at": [0, 0, 50]}));
        ok(
            &mut s,
            "insert",
            json!({"path": part, "at": [0, 0, 60], "axis": [0, 0, 1], "angle": 90}),
        );
        write(3.0);
        let all = dir.join("all.nbx").to_string_lossy().into_owned();
        ok(&mut s, "export", json!({"path": all}));
        let mut again = Session::default();
        let t = ok(&mut again, "open", json!({"path": all}));
        assert!(t.contains("pin changed on disk"), "{t}");
        assert!((volume(&mut again, "pin:2/Pin") - 3.0).abs() < 1e-6);
        assert!(near(centre(&mut again, "pin:2/Pin"), [-0.5, 1.5, 60.5]));
        // taken apart and deleted
        ok(&mut s, "take_apart", json!({"component": "Set:2"}));
        ok(&mut s, "delete", json!({"body": "Set:1"}));
        ok(&mut s, "delete", json!({"body": "Screw:1"}));
        assert!(!ok(&mut s, "tree", json!({})).contains("Set"));
        std::fs::remove_dir_all(dir).unwrap();
    }

    /// A bar from a to b in the plane z = `z`, a pin hole at both ends.
    fn bar(s: &mut Session, name: &str, a: [f64; 2], b: [f64; 2], z: f64) {
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let l = dx.hypot(dy);
        ok(
            s,
            "extrude",
            json!({"name": name, "depth": 4,
            "profile": {"rectangle": [l + 20.0, 20], "center": [l / 2.0, 0],
                        "holes": [{"circle": 4, "center": [0, 0]}, {"circle": 4, "center": [l, 0]}]}}),
        );
        ok(
            s,
            "transform",
            json!({"body": name, "axis": [0, 0, 1], "angle": dy.atan2(dx).to_degrees(),
            "translate": [a[0], a[1], z]}),
        );
    }

    fn hole_at(s: &mut Session, body: &str, at: [f64; 2]) -> usize {
        face(s, body, |f| {
            let c = &f["centre"];
            f["kind"] == "cylinder"
                && (c[0].as_f64().unwrap() - at[0]).abs() < 0.1
                && (c[1].as_f64().unwrap() - at[1]).abs() < 0.1
        })
    }

    fn hinge(s: &mut Session, body: &str, to: &str, at: [f64; 2]) {
        let (f, g) = (hole_at(s, body, at), hole_at(s, to, at));
        let t = ok(
            s,
            "mate",
            json!({"body": body, "face": f, "to": to, "to_face": g, "kind": "hinge"}),
        );
        assert!(!t.contains("problem"), "{t}");
    }

    #[test]
    fn a_flexible_component_is_driven_where_it_stands() {
        let mut s = Session::default();
        for (name, z, r, h) in [("Barrel", 0, 10, 40), ("Rod", 20, 4, 50)] {
            let what = json!({"shape": "cylinder", "size": [r, h], "at": [0, 0, z], "name": name});
            ok(&mut s, "create", what);
        }
        let side = |s: &mut Session, body: &str| face(s, body, |f| f["kind"] == "cylinder");
        let (a, b) = (side(&mut s, "Rod"), side(&mut s, "Barrel"));
        let mate =
            json!({"body": "Rod", "face": a, "to": "Barrel", "to_face": b, "kind": "slider"});
        ok(&mut s, "mate", mate);
        let made = json!({"bodies": ["Barrel", "Rod"], "name": "Ram"});
        ok(&mut s, "component", made);
        ok(
            &mut s,
            "copy",
            json!({"body": "Ram:1", "translate": [50, 0, 0]}),
        );
        let (one, two) = (centre(&mut s, "Ram:1/Rod"), centre(&mut s, "Ram:2/Rod"));
        ok(&mut s, "flexible", json!({"component": "Ram:2"}));
        let t = ok(&mut s, "tree", json!({}));
        assert!(
            t.contains("flexible") && t.matches("mate slider").count() == 2,
            "{t}"
        );
        let gap = |s: &Session, k: usize| {
            s.bodies
                .iter()
                .filter(|b| b.has_mates())
                .nth(k)
                .unwrap()
                .mates[0]
                .gap
        };
        let was = gap(&s, 0);
        let drive = |s: &mut Session, body: &str, by: f64| {
            ok(s, "drive", json!({"body": body, "value": was + by}));
        };
        drive(&mut s, "Ram:2/Rod", 12.0);
        let off = |s: &mut Session| {
            let (a, b) = (centre(s, "Ram:1/Rod") - one, centre(s, "Ram:2/Rod") - two);
            [a.length(), b.length()].map(|v| (v * 1e6).round() / 1e6)
        };
        assert_eq!(off(&mut s), [0.0, 12.0]);
        // a rigid one is driven in its part, and the flexible one stays
        drive(&mut s, "Ram:1/Rod", 5.0);
        assert_eq!(off(&mut s), [5.0, 12.0]);
        ok(
            &mut s,
            "flexible",
            json!({"component": "Ram:2", "on": false}),
        );
        assert_eq!(off(&mut s), [5.0, 5.0]);
        assert_eq!(gap(&s, 1), was + 5.0);
        // released in the part, in both
        let t = ok(&mut s, "release", json!({"body": "Ram:1/Rod"}));
        assert!(t.starts_with("1 mate"), "{t}");
        assert!(s.bodies.iter().all(|b| !b.has_mates()));
        assert_eq!(off(&mut s), [5.0, 5.0]);
    }

    #[test]
    fn faces_are_mated_and_a_linkage_is_driven() {
        let mut s = Session::default();
        // Grashof: ground 200, crank 60, coupler 180, rocker 140
        let (a, d) = ([0.0, 0.0], [200.0, 0.0]);
        let b = [0.0, 60.0];
        // where coupler and rocker meet
        let far = f64::hypot(200.0, 60.0);
        let along = (180.0f64.powi(2) - 140.0f64.powi(2) + far * far) / (2.0 * far);
        let up = (180.0f64.powi(2) - along * along).sqrt();
        let (ux, uy) = (200.0 / far, -60.0 / far);
        let c = [ux * along - uy * up, 60.0 + uy * along + ux * up];
        bar(&mut s, "Ground", a, d, 0.0);
        bar(&mut s, "Crank", a, b, 5.0);
        bar(&mut s, "Coupler", b, c, 10.0);
        bar(&mut s, "Rocker", d, c, 5.0);
        hinge(&mut s, "Crank", "Ground", a);
        hinge(&mut s, "Coupler", "Crank", b);
        hinge(&mut s, "Rocker", "Ground", d);
        hinge(&mut s, "Coupler", "Rocker", c);
        let start = centre(&mut s, "Crank");
        assert!(near(start, [0.0, 30.0, 7.0]), "{start:?}");
        // the crank a quarter turn on, on a drawing; the rocker cannot go right round
        let other = |body: &str, value: f64| json!({"sheets": [{"other_positions": [{"body": body, "value": value}]}]});
        let t = ok(&mut s, "sheets", other("Crank", 90.0));
        assert!(!t.contains("do not let"), "{t}");
        let t = ok(&mut s, "sheets", other("Rocker", 200.0));
        assert!(
            t.contains("the mates do not let position 1 be reached"),
            "{t}"
        );
        assert!(near(centre(&mut s, "Crank"), [0.0, 30.0, 7.0]));
        let mut seen = Vec::new();
        for turn in [40.0, 80.0, 120.0, 240.0, 360.0] {
            let t = ok(&mut s, "drive", json!({"body": "Crank", "value": turn}));
            assert!(!t.contains("no further") && !t.contains("problem"), "{t}");
            // the rocker's far end stays on the coupler's
            let mid = centre(&mut s, "Rocker");
            let r = (mid - Vec3::new(200.0, 0.0, 7.0)).length();
            assert!((r - 70.0).abs() < 1e-2, "{mid:?}");
            seen.push(mid);
        }
        assert!((seen[0] - seen[3]).length() > 5.0);
        // driven by the rocker it stops where the crank would have to be longer
        assert!(
            tool(&mut s, "drive", json!({"body": "Coupler", "value": 5}))
                .unwrap_err()
                .contains("Rocker")
        );
        let t = ok(&mut s, "drive", json!({"body": "Rocker", "value": 170}));
        assert!(t.contains("no further"), "{t}");
        let t = ok(&mut s, "tree", json!({}));
        assert_eq!(t.matches("mate hinge of").count(), 4, "{t}");
        ok(&mut s, "release", json!({"body": "Coupler"}));
        assert_eq!(
            ok(&mut s, "tree", json!({}))
                .matches("mate hinge of")
                .count(),
            2
        );
        // boxes: on one another with a gap, and what cannot be
        let mut s = Session::default();
        for (n, at) in [("A", [0, 0, 0]), ("B", [50, 0, 0])] {
            ok(
                &mut s,
                "create",
                json!({"shape": "box", "size": [10, 10, 10], "at": at, "name": n}),
            );
        }
        let up = |v: f64| {
            move |f: &Value| {
                f["normal"][2]
                    .as_f64()
                    .is_some_and(|z| (z - v).abs() < 1e-6)
            }
        };
        let (under, over) = (face(&mut s, "B", up(-1.0)), face(&mut s, "A", up(1.0)));
        ok(&mut s, "component", json!({"bodies": ["B"], "name": "Lid"}));
        let two = json!({"body": "Lid:1/B", "face": under, "to": "A", "to_face": over, "value": 2});
        ok(&mut s, "mate", two.clone());
        assert!(near(centre(&mut s, "Lid:1/B"), [5.0, 5.0, 17.0]));
        // it goes along
        ok(
            &mut s,
            "transform",
            json!({"body": "A", "translate": [0, 0, 100]}),
        );
        assert!(near(centre(&mut s, "Lid:1/B"), [5.0, 5.0, 117.0]));
        let mut bad = two;
        bad["kind"] = json!("hinge");
        assert!(tool(&mut s, "mate", bad)
            .unwrap_err()
            .contains("touch, flush"));
        assert!(tool(&mut s, "drive", json!({"body": "Lid:1", "value": 1})).is_err());
        // a mate inside a component is in each of its part
        let mut s = Session::default();
        for (n, at) in [("A", [0, 0, 0]), ("B", [50, 0, 0])] {
            ok(
                &mut s,
                "create",
                json!({"shape": "box", "size": [10, 10, 10], "at": at, "name": n}),
            );
        }
        ok(
            &mut s,
            "component",
            json!({"bodies": ["A", "B"], "name": "Pair"}),
        );
        ok(
            &mut s,
            "copy",
            json!({"body": "Pair:1", "translate": [0, 200, 0]}),
        );
        ok(
            &mut s,
            "mate",
            json!({"body": "Pair:1/B", "face": under, "to": "Pair:1/A", "to_face": over}),
        );
        assert!(near(centre(&mut s, "Pair:1/B"), [5.0, 5.0, 15.0]));
        assert!(near(centre(&mut s, "Pair:2/B"), [5.0, 205.0, 15.0]));
        // and holds by the same face when that is somewhere else, in each of them too
        ok(
            &mut s,
            "parameters",
            json!({"bind": [{"body": "Pair:1/A", "field": "Length Z", "value": "h"}], "set": {"h": "24"}}),
        );
        let high = |s: &mut Session, n: &str| {
            let top = face(s, n, |f| f["normal"][2].as_f64().is_some_and(|z| z > 0.9));
            s.refresh();
            let i = s.index(n).unwrap();
            let b = &s.bodies[i];
            let part = s.cache.get(b.id).unwrap().part.clone().unwrap();
            let at = nurbix_brep::naming::face_middle(&part.faces[top]);
            b.world_xform().point(at).z
        };
        for k in ["1", "2"] {
            let a = high(&mut s, &format!("Pair:{k}/A"));
            let b = high(&mut s, &format!("Pair:{k}/B"));
            assert!(
                (a - 10.0).abs() > 1.0 && (b - a - 10.0).abs() < 1e-6,
                "{a} {b}"
            );
        }
    }

    #[test]
    fn a_part_is_centred_in_a_slot_and_a_slide_runs_along_an_edge() {
        let mut s = Session::default();
        for (n, size, at) in [
            ("Rail", [200, 40, 10], [0, 0, 0]),
            ("Car", [20, 10, 8], [60, 90, 40]),
        ] {
            let box_of = json!({"shape": "box", "size": size, "at": at, "name": n});
            ok(&mut s, "create", box_of);
        }
        let side = |s: &mut Session, n: &str, k: usize, v: f64| {
            face(s, n, |f| {
                f["normal"][k]
                    .as_f64()
                    .is_some_and(|z| (z - v).abs() < 1e-6)
            })
        };
        let car = [side(&mut s, "Car", 1, 1.0), side(&mut s, "Car", 1, -1.0)];
        let rail = [side(&mut s, "Rail", 1, 1.0), side(&mut s, "Rail", 1, -1.0)];
        let t = ok(
            &mut s,
            "mate",
            json!({"body": "Car", "face": car, "to": "Rail", "to_face": rail}),
        );
        assert!(t.contains("flush to Rail"), "{t}");
        assert!(near(centre(&mut s, "Car"), [70.0, 20.0, 44.0]));
        ok(&mut s, "release", json!({"body": "Car"}));
        // along the long edge at the front of its top
        let edge = {
            s.refresh();
            let i = s.index("Rail").unwrap();
            let part = s.cache.get(s.bodies[i].id).unwrap().part.clone().unwrap();
            let w = s.bodies[i].world_xform();
            let at = |p| w.point(p);
            (part.edges().iter())
                .position(|e| {
                    let (a, b) = (at(e.start), at(e.end));
                    (a.x - b.x).abs() > 100.0 && a.y.abs() < 1e-6 && (a.z - 10.0).abs() < 1e-6
                })
                .unwrap()
        };
        let foot = side(&mut s, "Car", 2, -1.0);
        let run =
            json!({"body": "Car", "face": foot, "to": "Rail", "to_edges": [edge], "value": 50});
        let t = ok(&mut s, "mate", run.clone());
        assert!(t.contains("path to Rail, value 50"), "{t}");
        let x = centre(&mut s, "Car").x;
        assert!((x - 50.0).abs() < 1e-6 || (x - 150.0).abs() < 1e-6, "{x}");
        ok(&mut s, "drive", json!({"body": "Car", "value": 120}));
        let now = centre(&mut s, "Car");
        assert!(
            ((now.x - x).abs() - 70.0).abs() < 1e-6 && now.y.abs() < 1e-6,
            "{now:?}"
        );
        let mut bad = run;
        bad["kind"] = json!("cam");
        assert!(tool(&mut s, "mate", bad).is_err());
    }

    #[test]
    fn components_are_mirrored_and_cut_where_they_stand() {
        let mut s = Session::default();
        for (name, size, at) in [
            ("Foot", [40, 20, 5], [10, 0, 0]),
            ("Rib", [5, 20, 30], [10, 0, 5]),
            ("Base", [200, 60, 4], [-100, -20, -4]),
        ] {
            let what = json!({"shape": "box", "size": size, "at": at, "name": name});
            ok(&mut s, "create", what);
        }
        let both = json!({"a": "Foot", "b": "Rib", "op": "union", "name": "Angle"});
        ok(&mut s, "boolean", both);
        let pin = json!({"shape": "cylinder", "size": [3, 30], "at": [30, 5, -10], "name": "Pin"});
        ok(&mut s, "create", pin.clone());
        ok(
            &mut s,
            "cut_through",
            json!({"tool": "Pin", "bodies": ["Angle"]}),
        );
        ok(
            &mut s,
            "component",
            json!({"bodies": ["Angle"], "name": "Angle"}),
        );
        let across = json!({"body": "Angle:1", "normal": [1, 0, 0]});
        let t = ok(&mut s, "mirror", across);
        assert!(t.contains("follows it"), "{t}");
        let whole = volume(&mut s, "Angle:1/Angle");
        let image = "Angle mirror:1/Angle";
        assert!((volume(&mut s, image) - whole).abs() < 1e-6 * whole);
        assert!((centre(&mut s, image).x + centre(&mut s, "Angle:1/Angle").x).abs() < 1e-6);
        // the base is its own image
        ok(
            &mut s,
            "component",
            json!({"bodies": ["Base"], "name": "Base"}),
        );
        let up = json!({"body": "Base:1", "normal": [0, 0, 1], "point": [0, 0, 60]});
        let t = ok(&mut s, "mirror", up);
        assert!(t.contains("same part"), "{t}");
        // drilled through two parts: there only
        let mut pin = pin;
        pin["at"] = json!([40, 15, -10]);
        ok(&mut s, "create", pin);
        let t = ok(&mut s, "cut_through", json!({"tool": "Pin"}));
        assert!(t.starts_with("cut out of 2"), "{t}");
        let hole = |h: f64| std::f64::consts::PI * 9.0 * h;
        let near = |a: f64, b: f64| assert!((a - b).abs() < 2e-3 * b, "{a} {b}");
        near(volume(&mut s, "Angle:1/Angle"), whole - hole(5.0));
        near(volume(&mut s, image), whole);
        near(volume(&mut s, "Base:1/Base"), 48_000.0 - hole(4.0));
        near(volume(&mut s, "Base:2/Base"), 48_000.0);
        let t = ok(&mut s, "tree", json!({}));
        assert!(t.contains("with steps of its own of part \"Base\""), "{t}");
        assert!(t.contains("the mirror image of part \"Angle\""), "{t}");
        ok(
            &mut s,
            "here_only",
            json!({"component": "Base:1", "on": false}),
        );
        near(volume(&mut s, "Base:1/Base"), 48_000.0);
        // (what is changed in a part reaches its image)
        let e = tool(
            &mut s,
            "here_only",
            json!({"component": "Base:1", "on": false}),
        );
        assert!(e.unwrap_err().contains("no steps of its own"));
    }
}
