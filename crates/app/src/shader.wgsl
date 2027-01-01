struct Uniforms {
    view_proj: mat4x4<f32>,
    eye: vec4<f32>,
    light: vec4<f32>,
    clip: vec4<f32>,
};
@group(0) @binding(0) var<uniform> u: Uniforms;
// the looks of faces: eight texels each (see `look::texels`)
@group(0) @binding(1) var looks: texture_2d<f32>;
// the pictures they show, a layer each
@group(0) @binding(2) var tiles: texture_2d_array<f32>;
@group(0) @binding(3) var over: sampler;

struct SolidIn {
    @location(0) pos: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) color: vec3<f32>,
    // the number of its look from 1, 0 for none; in an instanced mesh the number of its face
    @location(8) skin: u32,
};
struct SolidOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) normal: vec3<f32>,
    @location(1) color: vec3<f32>,
    @location(2) world: vec3<f32>,
    @location(3) @interpolate(flat) skin: u32,
};

@vertex
fn vs_solid(v: SolidIn) -> SolidOut {
    var o: SolidOut;
    o.clip = u.view_proj * vec4<f32>(v.pos, 1.0);
    o.normal = v.normal;
    o.color = v.color;
    o.world = v.pos;
    o.skin = v.skin;
    return o;
}

// a placement of an instanced mesh: the rows of its transform, the body's colour (for vertices
// with a negative red), its edges' colour, and its looks: the number of its first from 1 (0 for
// none) and 1 where every face has its own
struct InstIn {
    @location(3) r0: vec4<f32>,
    @location(4) r1: vec4<f32>,
    @location(5) r2: vec4<f32>,
    @location(6) color: vec4<f32>,
    @location(7) edge: vec4<f32>,
    @location(9) skin: vec2<u32>,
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
    o.skin = select(0u, i.skin.x + v.skin * i.skin.y, i.skin.x > 0u);
    return o;
}

fn texel(look: u32, k: u32) -> vec4<f32> {
    let t = look * 8u + k;
    return textureLoad(looks, vec2<u32>(t % 1024u, t / 1024u), 0);
}

// a picture on a surface: where on it, and the ways to its right and upward
struct Spot {
    at: vec2<f32>,
    right: vec3<f32>,
    up: vec3<f32>,
};

// the frame a picture is laid by: o, x, y, z
struct Lay {
    kind: f32,
    radius: f32,
    o: vec3<f32>,
    x: vec3<f32>,
    y: vec3<f32>,
    z: vec3<f32>,
};

fn spot_flat(l: Lay, p: vec3<f32>) -> Spot {
    let d = p - l.o;
    return Spot(vec2<f32>(dot(d, l.x), dot(d, l.y)), l.x, l.y);
}

fn spot_round(l: Lay, p: vec3<f32>) -> Spot {
    let d = p - l.o;
    let a = dot(d, l.x);
    let b = dot(d, l.y);
    let r = max(length(vec2<f32>(a, b)), 1e-20);
    return Spot(vec2<f32>(l.radius * atan2(b, a), dot(d, l.z)), (l.y * a - l.x * b) / r, l.z);
}

fn spot_side(l: Lay, p: vec3<f32>, k: i32, c: vec3<f32>) -> Spot {
    let d = p - l.o;
    var right: vec3<f32>;
    var up = l.z;
    if (k == 0) { right = l.y * select(1.0, -1.0, c.x < 0.0); }
    else if (k == 1) { right = l.x * select(-1.0, 1.0, c.y < 0.0); }
    else { right = l.x * select(1.0, -1.0, c.z < 0.0); up = l.y; }
    return Spot(vec2<f32>(dot(d, right), dot(d, up)), right, up);
}

struct Tile {
    color: vec3<f32>,
    tilt: vec3<f32>,
};

// a tile laid over the surface: its colour there and how the surface leans by its heights
fn tile_at(s: Spot, layer: i32, per: vec2<f32>, cs: vec2<f32>, depth: f32, dx: vec3<f32>, dy: vec3<f32>) -> Tile {
    let turn = mat2x2<f32>(cs.x, -cs.y, cs.y, cs.x);
    // (the picture's rows run downward)
    let k = vec2<f32>(per.x, -per.y);
    let uv = (turn * s.at) * k;
    let gx = (turn * vec2<f32>(dot(dx, s.right), dot(dx, s.up))) * k;
    let gy = (turn * vec2<f32>(dot(dy, s.right), dot(dy, s.up))) * k;
    let c = textureSampleGrad(tiles, over, uv, layer, gx, gy);
    var tilt = vec3<f32>(0.0);
    if (depth > 0.0) {
        let e = 1.0 / 512.0;
        let hu = textureSampleGrad(tiles, over, uv + vec2<f32>(e, 0.0), layer, gx, gy).a
            - textureSampleGrad(tiles, over, uv - vec2<f32>(e, 0.0), layer, gx, gy).a;
        let hv = textureSampleGrad(tiles, over, uv + vec2<f32>(0.0, e), layer, gx, gy).a
            - textureSampleGrad(tiles, over, uv - vec2<f32>(0.0, e), layer, gx, gy).a;
        let d = vec2<f32>(hu, hv) / (2.0 * e) * k;
        let g = vec2<f32>(cs.x * d.x - cs.y * d.y, cs.y * d.x + cs.x * d.y);
        tilt = (s.right * g.x + s.up * g.y) * depth;
    }
    return Tile(c.rgb, tilt);
}

// the room painted things mirror: light from above, a darker floor, two broad lamps, and upright
// strips of light and shade that go with the eye, by which round things look round; all the
// softer the rougher what mirrors them
fn room(d: vec3<f32>, rough: f32, view: vec3<f32>) -> vec3<f32> {
    let w = 0.06 + 0.9 * rough;
    let t = smoothstep(-w, w, d.z);
    var c = mix(vec3<f32>(0.40, 0.39, 0.38), vec3<f32>(0.62, 0.66, 0.71), t);
    c = mix(c, vec3<f32>(0.50, 0.53, 0.57), 0.55 * smoothstep(0.35, 1.0, d.z) * (1.0 - 0.6 * rough));
    let far = length(view.xy);
    let level = length(d.xy);
    if (far > 1e-4 && level > 1e-4) {
        let to = view.xy / far;
        let g = d.xy / level;
        // (how far round from the eye's side, to the right of it positive)
        let round = atan2(g.y * to.x - g.x * to.y, dot(g, to));
        let soft = 0.10 + 0.9 * rough;
        let left = 1.0 - smoothstep(0.22, 0.22 + soft, abs(round + 1.15));
        let right = 1.0 - smoothstep(0.10, 0.10 + soft, abs(round - 1.75));
        let shade = 1.0 - smoothstep(0.25, 0.35 + soft, abs(round - 0.55));
        let k = smoothstep(0.15, 0.7, level) * (1.0 - 0.35 * rough);
        c = c * (1.0 - 0.38 * shade * k) + vec3<f32>(0.62, 0.62, 0.61) * left * k
            + vec3<f32>(0.26, 0.28, 0.31) * right * k;
    }
    let soft = 0.03 + 0.5 * rough;
    let a = dot(d, normalize(vec3<f32>(-0.55, -0.6, 0.58)));
    let b = dot(d, normalize(vec3<f32>(0.85, 0.15, 0.5)));
    c = c + vec3<f32>(0.85, 0.84, 0.82) * smoothstep(0.90 - soft, 0.90 + soft, a) * (1.0 - 0.6 * rough);
    c = c + vec3<f32>(0.55, 0.59, 0.64) * smoothstep(0.93 - soft, 0.93 + soft, b) * (1.0 - 0.6 * rough);
    return c;
}

// the colour of a place with a look, and how much of what is behind it is covered (the colour
// times that)
fn dressed(i: SolidOut, dx: vec3<f32>, dy: vec3<f32>) -> vec4<f32> {
    let k = i.skin - 1u;
    let a = texel(k, 0u);
    var m = texel(k, 1u);
    let t2 = texel(k, 2u);
    let t3 = texel(k, 3u);
    let t4 = texel(k, 4u);
    let t5 = texel(k, 5u);
    let t6 = texel(k, 6u);
    let t7 = texel(k, 7u);
    let flags = u32(a.w + 0.5);
    let painted = (flags & 1u) != 0u;
    var c = select(i.color, a.rgb, painted);
    let out = normalize(i.normal);
    var n = out;
    if (t2.z > -0.5) {
        let l = Lay(t2.x, t2.y, t3.xyz, t4.xyz, t5.xyz, t6.xyz);
        let per = vec2<f32>(t3.w, t4.w);
        let cs = vec2<f32>(t5.w, t6.w);
        let layer = i32(t2.z + 0.5);
        var got = Tile(vec3<f32>(0.0), vec3<f32>(0.0));
        if (l.kind < 0.5) {
            got = tile_at(spot_flat(l, i.world), layer, per, cs, t2.w, dx, dy);
        } else if (l.kind < 1.5) {
            got = tile_at(spot_round(l, i.world), layer, per, cs, t2.w, dx, dy);
        } else {
            let f = vec3<f32>(dot(out, l.x), dot(out, l.y), dot(out, l.z));
            var w = pow(max(abs(f) - vec3<f32>(0.45), vec3<f32>(0.0)), vec3<f32>(3.0));
            w = w / max(w.x + w.y + w.z, 1e-9);
            for (var s = 0; s < 3; s++) {
                if (w[s] <= 0.0) { continue; }
                let one = tile_at(spot_side(l, i.world, s, f), layer, per, cs, t2.w, dx, dy);
                got.color += one.color * w[s];
                got.tilt += one.tilt * w[s];
            }
        }
        c = select(min(c * got.color * 2.0, vec3<f32>(1.0)), got.color, (flags & 2u) != 0u);
        n = normalize(out - got.tilt);
    }
    let first = u32(t7.x + 0.5);
    let many = u32(t7.y + 0.5);
    for (var q = 0u; q < many; q++) {
        let d0 = texel(first + q, 0u);
        if (d0.z < -0.5) { continue; }
        let d1 = texel(first + q, 1u);
        let d2 = texel(first + q, 2u);
        let d3 = texel(first + q, 3u);
        let d4 = texel(first + q, 4u);
        let d5 = texel(first + q, 5u);
        let l = Lay(d0.x, d0.y, d1.xyz, d2.xyz, d3.xyz, d4.xyz);
        var s: Spot;
        if (l.kind < 0.5) {
            let off = abs(dot(i.world - l.o, l.z));
            if (dot(out, l.z) < 0.2 || (d5.w > 0.0 && off > d5.w)) { continue; }
            s = spot_flat(l, i.world);
        } else {
            s = spot_round(l, i.world);
        }
        var at = s.at - d5.xy;
        if (d5.z > 0.0) { at.x -= round(at.x / d5.z) * d5.z; }
        let turn = mat2x2<f32>(d3.w, -d4.w, d4.w, d3.w);
        let per = vec2<f32>(d1.w, -d2.w);
        let uv = (turn * at) * per + vec2<f32>(0.5);
        if (any(uv < vec2<f32>(0.0)) || any(uv > vec2<f32>(1.0))) { continue; }
        let gx = (turn * vec2<f32>(dot(dx, s.right), dot(dx, s.up))) * per;
        let gy = (turn * vec2<f32>(dot(dy, s.right), dot(dy, s.up))) * per;
        // (not over the picture's rim into its other side)
        let p = clamp(uv, vec2<f32>(0.001), vec2<f32>(0.999));
        let g = textureSampleGrad(tiles, over, p, i32(d0.z + 0.5), gx, gy);
        let cover = g.a * d0.w;
        c = mix(c, g.rgb, cover);
        m = vec4<f32>(m.x * (1.0 - cover), mix(m.y, 0.45, cover), m.zw * (1.0 - cover));
    }
    let view = normalize(u.eye.xyz - i.world);
    if (dot(out, view) < 0.0) { n = -n; }
    let key = normalize(u.light.xyz);
    let fill = normalize(vec3<f32>(-key.y, key.x, -0.3));
    let diff = max(dot(n, key), 0.0) * 0.65 + max(dot(n, fill), 0.0) * 0.2;
    let sky = mix(vec3<f32>(0.22, 0.20, 0.19), vec3<f32>(0.42, 0.46, 0.52), n.z * 0.5 + 0.5);
    let h = normalize(key + view);
    if (!painted) {
        let spec = pow(max(dot(n, h), 0.0), 48.0) * 0.22;
        return vec4<f32>(c * (sky + diff) + vec3<f32>(spec), 1.0);
    }
    let metal = m.x;
    let rough = clamp(m.y, 0.03, 1.0);
    let nv = max(dot(n, view), 0.0);
    let rim = pow(1.0 - nv, 5.0) * (1.0 - 0.7 * rough);
    let f = mix(mix(vec3<f32>(0.04), c, metal), vec3<f32>(1.0), rim);
    let sharp = 2.0 / (rough * rough * rough * rough + 2e-4);
    let spec = pow(max(dot(n, h), 0.0), sharp) * min(0.35 + 0.02 * sharp, 1.6) * (1.0 - 0.75 * rough);
    let mirrored = room(reflect(-view, n), rough, view);
    let lit = f * mirrored * mix(1.0, 1.25, metal) + mix(vec3<f32>(0.25), f, metal) * spec;
    var out_color = c * (sky + diff) * (1.0 - metal) * (1.0 - rim) + lit;
    out_color = mix(out_color, min(c * 1.15 + vec3<f32>(0.12), vec3<f32>(1.0)), min(m.w, 1.0));
    let clear = m.z;
    if (clear <= 0.0) { return vec4<f32>(out_color, 1.0); }
    // glass: a little of its own colour, more at its edges, and all that it mirrors
    let dark = 1.0 - max(c.r, max(c.g, c.b));
    let body = mix(1.0, 0.10 + 0.25 * rough + 0.45 * dark + 0.4 * (1.0 - nv) * (1.0 - nv), clear);
    let alpha = clamp(body, 0.0, 1.0);
    let own = mix(out_color - lit, c * 0.75, clear);
    return vec4<f32>(own * alpha + lit, clamp(alpha + 0.6 * max(lit.r, max(lit.g, lit.b)), alpha, 1.0));
}

// whether the place is seen through
fn is_clear(skin: u32) -> bool {
    if (skin == 0u) { return false; }
    let m = texel(skin - 1u, 1u);
    return m.z > 0.0;
}

fn clear_side(i: SolidOut, front: bool) -> vec4<f32> {
    let dx = dpdx(i.world);
    let dy = dpdy(i.world);
    if (u.light.w > 0.5 && dot(i.world, u.clip.xyz) > u.clip.w) { discard; }
    if (!is_clear(i.skin)) { discard; }
    if ((dot(i.normal, u.eye.xyz - i.world) >= 0.0) != front) { discard; }
    return clamp(dressed(i, dx, dy), vec4<f32>(0.0), vec4<f32>(1.0));
}

// what is seen through, its far side first
@fragment
fn fs_clear_back(i: SolidOut) -> @location(0) vec4<f32> {
    return clear_side(i, false);
}

@fragment
fn fs_clear_front(i: SolidOut) -> @location(0) vec4<f32> {
    return clear_side(i, true);
}

@fragment
fn fs_solid(i: SolidOut) -> @location(0) vec4<f32> {
    let dx = dpdx(i.world);
    let dy = dpdy(i.world);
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
    if (i.skin > 0u) {
        if (is_clear(i.skin)) { discard; }
        return vec4<f32>(clamp(dressed(i, dx, dy).rgb, vec3<f32>(0.0), vec3<f32>(1.0)), 1.0);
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
