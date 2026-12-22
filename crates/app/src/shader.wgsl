struct Uniforms {
    view_proj: mat4x4<f32>,
    eye: vec4<f32>,
    light: vec4<f32>,
    clip: vec4<f32>,
};
@group(0) @binding(0) var<uniform> u: Uniforms;

struct SolidIn {
    @location(0) pos: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) color: vec3<f32>,
};
struct SolidOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) normal: vec3<f32>,
    @location(1) color: vec3<f32>,
    @location(2) world: vec3<f32>,
};

@vertex
fn vs_solid(v: SolidIn) -> SolidOut {
    var o: SolidOut;
    o.clip = u.view_proj * vec4<f32>(v.pos, 1.0);
    o.normal = v.normal;
    o.color = v.color;
    o.world = v.pos;
    return o;
}

// a placement of an instanced mesh: the rows of its transform, the body's colour (for vertices
// with a negative red) and its edges' colour
struct InstIn {
    @location(3) r0: vec4<f32>,
    @location(4) r1: vec4<f32>,
    @location(5) r2: vec4<f32>,
    @location(6) color: vec4<f32>,
    @location(7) edge: vec4<f32>,
};

fn place(i: InstIn, p: vec3<f32>) -> vec3<f32> {
    let q = vec4<f32>(p, 1.0);
    return vec3<f32>(dot(i.r0, q), dot(i.r1, q), dot(i.r2, q));
}

@vertex
fn vs_solid_inst(v: SolidIn, i: InstIn) -> SolidOut {
    var o: SolidOut;
    let w = place(i, v.pos);
    o.clip = u.view_proj * vec4<f32>(w, 1.0);
    o.normal = vec3<f32>(dot(i.r0.xyz, v.normal), dot(i.r1.xyz, v.normal), dot(i.r2.xyz, v.normal));
    o.color = select(v.color, i.color.xyz, v.color.x < 0.0);
    o.world = w;
    return o;
}

@fragment
fn fs_solid(i: SolidOut) -> @location(0) vec4<f32> {
    if (u.light.w > 0.5 && dot(i.world, u.clip.xyz) > u.clip.w) { discard; }
    // (letters and arrowheads have no normal: their colour as it is, like the lines')
    if (dot(i.normal, i.normal) < 1e-12) { return vec4<f32>(i.color, 1.0); }
    var n = normalize(i.normal);
    let view = normalize(u.eye.xyz - i.world);
    if (dot(n, view) < 0.0) { n = -n; }          // two-sided shading
    let key = normalize(u.light.xyz);             // camera-attached key light
    let fill = normalize(vec3<f32>(-key.y, key.x, -0.3));
    let diff = max(dot(n, key), 0.0) * 0.65 + max(dot(n, fill), 0.0) * 0.2;
    let sky = mix(vec3<f32>(0.22, 0.20, 0.19), vec3<f32>(0.42, 0.46, 0.52), n.z * 0.5 + 0.5);
    let h = normalize(key + view);
    let spec = pow(max(dot(n, h), 0.0), 48.0) * 0.22;
    if (u.eye.w > 1.5) {
        // zebra: stripes of the mirrored view direction; kinks in the stripes mark kinks in the
        // surface (a G1 break) and stripes that bend abruptly a curvature break (G2)
        let r = reflect(-view, n);
        let band = step(0.5, fract(r.z * 2.0 + r.x * 0.5));
        let z = mix(vec3<f32>(0.05, 0.05, 0.06), vec3<f32>(0.95, 0.95, 0.95), band);
        return vec4<f32>(z, 1.0);
    }
    let c = i.color * (sky + diff) + vec3<f32>(spec);
    return vec4<f32>(clamp(c, vec3<f32>(0.0), vec3<f32>(1.0)), 1.0);
}

struct LineIn {
    @location(0) pos: vec3<f32>,
    @location(1) color: vec3<f32>,
};
struct LineOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) color: vec3<f32>,
    @location(1) world: vec3<f32>,
};

@vertex
fn vs_line(v: LineIn) -> LineOut {
    var o: LineOut;
    o.clip = u.view_proj * vec4<f32>(v.pos, 1.0);
    o.color = v.color;
    o.world = v.pos;
    return o;
}

@vertex
fn vs_line_inst(v: LineIn, i: InstIn) -> LineOut {
    var o: LineOut;
    let w = place(i, v.pos);
    o.clip = u.view_proj * vec4<f32>(w, 1.0);
    o.color = i.edge.xyz;
    o.world = w;
    return o;
}

@fragment
fn fs_line(i: LineOut) -> @location(0) vec4<f32> {
    if (u.light.w > 0.5 && dot(i.world, u.clip.xyz) > u.clip.w) { discard; }
    return vec4<f32>(i.color, 1.0);
}
