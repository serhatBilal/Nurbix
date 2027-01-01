// The viewer of a page Nurbix wrote (see page.rs for how the model lies in it).
'use strict';
(async () => {
const $ = (id) => document.getElementById(id);
const make = (tag, set, ...kids) => {
  const e = document.createElement(tag);
  for (const k in set) k in e ? (e[k] = set[k]) : e.setAttribute(k, set[k]);
  e.append(...kids);
  return e;
};

// ---- words ----
const WORDS = {
  loading: ['Loading the model…', 'Model yükleniyor…'],
  old: ['This browser is too old to show the model. A current Chrome, Edge, Firefox or Safari does.',
    'Bu tarayıcı modeli gösteremeyecek kadar eski. Güncel bir Chrome, Edge, Firefox ya da Safari gösterir.'],
  nogl: ['The 3D view needs WebGL 2, which is switched off or missing in this browser.',
    '3B görünüm WebGL 2 ister; bu tarayıcıda kapalı ya da yok.'],
  broken: ['The model in this page is damaged.', 'Bu sayfadaki model bozuk.'],
  find: ['Filter by name', 'Ada göre süz'],
  tree: ['Parts', 'Parçalar'], fit: ['Show all of it', 'Hepsini göster'], iso: ['From the corner', 'Köşeden bak'],
  persp: ['Perspective', 'Perspektif'], edges: ['Edges', 'Kenarlar'], section: ['Cut it open', 'Kesit al'],
  measure: ['Measure', 'Ölç'], apart: ['Take it apart', 'Parçalara ayır'], motion: ['Motion', 'Hareket'],
  theme: ['Light or dark', 'Açık ya da koyu'], full: ['Full screen', 'Tam ekran'], picture: ['Save a picture', 'Resim kaydet'],
  units: ['Millimetres or inches', 'Milimetre ya da inç'], lang: ['Türkçe', 'English'],
  flip: ['Other side', 'Öbür taraf'], play: ['Play or stop', 'Oynat ya da durdur'], loop: ['Again and again', 'Tekrar tekrar'],
  front: ['Front', 'Ön'], back: ['Back', 'Arka'], left: ['Left', 'Sol'], right: ['Right', 'Sağ'], top: ['Top', 'Üst'], bottom: ['Bottom', 'Alt'],
  hide: ['Hide', 'Gizle'], only: ['Only this', 'Yalnız bu'], all: ['Show everything', 'Hepsini göster'], near: ['Go to it', 'Yakınlaş'],
  eye: ['Show or hide', 'Göster ya da gizle'],
  size: ['Size', 'Boyut'], volume: ['Volume', 'Hacim'], mass: ['Mass', 'Kütle'], area: ['Area', 'Alan'], material: ['Material', 'Malzeme'],
  bodies: ['Bodies', 'Gövdeler'],
  ask: ['Click a face, an edge or a corner; a second one gives the distance between the two.',
    'Bir yüze, kenara ya da köşeye tıklayın; ikincisi aralarındaki uzaklığı verir.'],
  clear: ['Clear', 'Temizle'],
  plane: ['Flat face', 'Düz yüz'], cylinder: ['Cylinder', 'Silindir'], hole: ['Hole', 'Delik'], cone: ['Cone', 'Koni'], sphere: ['Sphere', 'Küre'],
  torus: ['Ring', 'Halka'], face: ['Face', 'Yüz'], edge: ['Edge', 'Kenar'], line: ['Straight edge', 'Düz kenar'], circle: ['Circle', 'Çember'], arc: ['Arc', 'Yay'],
  point: ['Point', 'Nokta'], diameter: ['Diameter', 'Çap'], radius: ['Radius', 'Yarıçap'], length: ['Length', 'Uzunluk'], angle: ['Angle', 'Açı'],
  half: ['Half angle', 'Yarım açı'], ring: ['Ring diameter', 'Halka çapı'], tube: ['Tube diameter', 'Boru çapı'], sweep: ['Opening', 'Açıklık'],
  distance: ['Distance', 'Uzaklık'], axes: ['Between the axes', 'Eksenler arası'], centres: ['Between the centres', 'Merkezler arası'],
  nearest: ['Nearest', 'En yakın'], axisplane: ['Axis to face', 'Eksenden yüze'], planes: ['Between the faces', 'Yüzler arası'],
  'Part number': ['Part number', 'Parça numarası'], Description: ['Description', 'Açıklama'],
};
const kept = { get(k) { try { return localStorage.getItem('nurbix-' + k); } catch { return null; } },
  set(k, v) { try { localStorage.setItem('nurbix-' + k, v); } catch { /* (a page on disk may have no store) */ } } };
let turkish = (kept.get('lang') || navigator.language || 'en').startsWith('tr');
const T = (k) => (WORDS[k] ? WORDS[k][+turkish] : k);
const stop = (k) => { $('word').textContent = T(k); $('wait').classList.remove('done'); };
$('word').textContent = T('loading');

// ---- the model out of the page ----
if (typeof DecompressionStream === 'undefined') return stop('old');
await new Promise((r) => setTimeout(r));
let H, B, V;
try {
  const text = $('model').textContent.trim();
  const raw = Uint8Array.fromBase64 ? Uint8Array.fromBase64(text) : Uint8Array.from(atob(text), (c) => c.charCodeAt(0));
  $('model').remove();
  const all = await new Response(new Blob([raw]).stream().pipeThrough(new DecompressionStream('deflate-raw'))).arrayBuffer();
  const long = new DataView(all).getUint32(0, true);
  H = JSON.parse(new TextDecoder().decode(new Uint8Array(all, 4, long)));
  B = new Uint8Array(all, 4 + long);
  V = new DataView(all, 4 + long);
} catch (e) { console.error(e); return stop('broken'); }

const canvas = $('view');
const gl = canvas.getContext('webgl2', { antialias: true, stencil: true, alpha: false, powerPreference: 'high-performance' });
if (!gl) return stop('nogl');

// ---- small mathematics: vectors are arrays of three, placements the rows of a matrix ----
const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const mul = (a, k) => [a[0] * k, a[1] * k, a[2] * k];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const len = (a) => Math.hypot(a[0], a[1], a[2]);
const norm = (a) => mul(a, 1 / (len(a) || 1));
const point = (m, p) => [0, 4, 8].map((i) => m[i] * p[0] + m[i + 1] * p[1] + m[i + 2] * p[2] + m[i + 3]);
const way = (m, p) => [0, 4, 8].map((i) => m[i] * p[0] + m[i + 1] * p[1] + m[i + 2] * p[2]);
const scaleOf = (m) => Math.hypot(m[0], m[4], m[8]);
const det = (m) => dot([m[0], m[4], m[8]], cross([m[1], m[5], m[9]], [m[2], m[6], m[10]]));
const clamp = (v, a, b) => Math.min(Math.max(v, a), b);

// ---- shapes ----
let at = 0;
const whole = () => { let v = 0, s = 0, b; do { b = B[at++]; v |= (b & 127) << s; s += 7; } while (b > 127); return v >>> 0; };
const signed = () => { const v = whole(); return (v >>> 1) ^ -(v & 1); };
const real = () => { const v = V.getFloat64(at, true); at += 8; return v; };
const spot = () => [real(), real(), real()];

function shape(h) {
  at = h.at;
  const s = { ...h, pos: new Float32Array(h.corners * 3), oct: new Int16Array(h.corners * 2), face: new Uint32Array(h.corners),
    index: new Uint32Array(h.triangles * 3), from: new Uint32Array(h.faces + 1), on: [], size: sub(h.hi, h.lo) };
  const counts = [];
  for (let f = 0; f < h.faces; f++) counts.push([whole(), whole()]);
  const last = [0, 0, 0], u = h.unit;
  for (let i = 0; i < h.corners * 3; i++) s.pos[i] = (last[i % 3] += signed()) * u;
  if (h.bent) {
    const o = [0, 0];
    for (let i = 0; i < h.corners * 2; i++) s.oct[i] = (o[i & 1] += signed()) * 16;
  }
  let first = 0, t = 0;
  counts.forEach(([v, n], f) => {
    s.face.fill(f, first, first + v);
    s.from[f] = t / 3;
    let next = 0;
    for (let k = 0; k < n * 3; k++) { const c = whole(); s.index[t++] = first + (c ? next - c : next++); }
    first += v;
  });
  s.from[h.faces] = t / 3;
  // the lines: where each begins among the points, and the pieces to draw
  s.lineFrom = new Uint32Array(h.lines + 1);
  const pts = [], pieces = [], of = [];
  for (let l = 0; l < h.lines; l++) {
    const n = whole(), b = pts.length / 3;
    s.lineFrom[l] = b;
    for (let k = 0; k < n; k++) {
      for (let c = 0; c < 3; c++) pts.push((last[c] += signed()) * u);
      of.push(l);
      if (k) pieces.push(b + k - 1, b + k);
    }
  }
  s.lineFrom[h.lines] = pts.length / 3;
  s.line = new Float32Array(pts); s.lineOf = new Uint32Array(of); s.pieces = new Uint32Array(pieces);
  return s;
}

// what the faces and edges of a shape are, read when first asked for
function facts(s) {
  if (s.facts || s.told == null) return s.facts;
  at = s.told;
  const faces = [], edges = [];
  for (let f = 0; f < s.faces; f++) {
    const c = B[at++], k = c & 31, v = { whole: !!(c & 32), kind: ['face', 'plane', 'cylinder', 'cone', 'sphere', 'torus'][k], hole: !!(c & 64), near: !!(c & 128), area: real() };
    if (k) v.o = spot();
    if (k && k !== 4) v.z = spot();
    if (k > 1) v.r = real();
    if (k === 3 || k === 5) v.q = real();
    faces.push(v);
  }
  for (let e = 0; s.known && e < s.lines; e++) {
    const k = B[at++], v = { kind: ['edge', 'line', 'arc'][k], length: real() };
    if (k === 2) { v.o = spot(); v.z = spot(); v.r = real(); v.sweep = real(); }
    edges.push(v);
  }
  return (s.facts = { faces, edges });
}

let shapes;
try {
  shapes = [];
  let rested = performance.now();
  for (const h of H.shapes) {
    shapes.push(shape(h));
    if (performance.now() - rested > 60) { await new Promise((r) => setTimeout(r)); rested = performance.now(); }
  }
} catch (e) { console.error(e); return stop('broken'); }

// ---- bodies, and the box round them ----
const bodies = H.bodies.map((b, i) => {
  // (the colour it is known by: that of its look, where all of it has one)
  const k = H.looks.at + (b.skin[0] - 1) * 128, painted = b.skin[0] && !b.skin[1];
  return { ...b, i, s: shapes[b.shape], shown: true, tint: painted ? [0, 4, 8].map((o) => V.getFloat32(k + o, true)) : b.color };
});
const corners = (s) => [...Array(8).keys()].map((k) => [0, 1, 2].map((i) => (k >> i & 1 ? s.hi[i] : s.lo[i])));
function boxOf(list, place = (b) => b.at) {
  const lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity];
  for (const b of list) for (const c of corners(b.s)) {
    const p = point(place(b), c);
    for (let i = 0; i < 3; i++) { lo[i] = Math.min(lo[i], p[i]); hi[i] = Math.max(hi[i], p[i]); }
  }
  return lo[0] <= hi[0] ? [lo, hi] : [[0, 0, 0], [1, 1, 1]];
}
// (numbers are largest at the middle: what is drawn is drawn from there)
const [LO, HI] = boxOf(bodies);
const MID = mul(add(LO, HI), 0.5);

// the motion: each way a list of places and turns
const M = H.motion && (() => {
  at = H.motion.at;
  const n = H.motion.moments, ways = [];
  for (let w = 0; w < H.motion.ways; w++) {
    const a = [...Array(7)].map((_, c) => { const o = new Float64Array(n); let v = 0; for (let k = 0; k < n; k++) o[k] = (v += signed()) / (c < 3 ? 1e3 : 1048576); return o; });
    ways.push(a);
  }
  return { ...H.motion, ways };
})();
function moved(w, t) {
  const f = clamp(t / M.seconds, 0, 1) * (M.moments - 1), k = Math.min(Math.floor(f), M.moments - 2), u = f - k;
  const v = M.ways[w].map((c) => c[k] * (1 - u) + c[k + 1] * u);
  const l = Math.hypot(v[3], v[4], v[5], v[6]) || 1;
  const [x, y, z, q] = v.slice(3).map((c) => c / l);
  return [1 - 2 * (y * y + z * z), 2 * (x * y - z * q), 2 * (x * z + y * q), v[0],
    2 * (x * y + z * q), 1 - 2 * (x * x + z * z), 2 * (y * z - x * q), v[1],
    2 * (x * z - y * q), 2 * (y * z + x * q), 1 - 2 * (x * x + y * y), v[2]];
}
const after = (a, b) => { // b, then a
  const o = Array(12);
  for (let r = 0; r < 12; r += 4) for (let c = 0; c < 4; c++) o[r + c] = a[r] * b[c] + a[r + 1] * b[4 + c] + a[r + 2] * b[8 + c] + (c === 3 ? a[r + 3] : 0);
  return o;
};

// ---- what is shown ----
const S = { edges: true, apart: 0, time: 0, section: null, tool: null, picked: null, hover: null, marks: [], playing: null,
  dark: H.dark ?? (kept.get('dark') ? kept.get('dark') === 'yes' : matchMedia('(prefers-color-scheme: dark)').matches),
  inches: kept.get('inches') ? kept.get('inches') === 'yes' : H.inches };
const soft = (t) => { t = clamp(t, 0, 1); return t * t * (3 - 2 * t); };
H.apart.forEach((s) => (s.who = new Set(s.bodies)));
function placeAll() {
  for (const b of bodies) {
    let m = b.at;
    if (M && M.goes[b.i] >= 0 && S.time > 0) m = after(moved(M.goes[b.i], S.time), m);
    m = m.slice();
    H.apart.forEach((s, k) => { if (S.apart > k && s.who.has(b.i)) { const d = soft(S.apart - k); m[3] += s.by[0] * d; m[7] += s.by[1] * d; m[11] += s.by[2] * d; } });
    b.now = m;
  }
}
placeAll();

// ---- camera: as the program's ----
const cam = H.camera ? { ...H.camera, target: H.camera.target.slice() }
  : { yaw: -Math.PI / 4, pitch: Math.PI / 6, roll: 0, ortho: false, fov: Math.PI / 4, dist: 1, target: MID.slice() };
function basis(c = cam) {
  const cp = Math.cos(c.pitch), sp = Math.sin(c.pitch), cy = Math.cos(c.yaw), sy = Math.sin(c.yaw);
  const d = [cp * cy, cp * sy, sp], r0 = [-sy, cy, 0], u0 = [-sp * cy, -sp * sy, cp];
  const a = Math.cos(c.roll || 0), b = Math.sin(c.roll || 0);
  return { d, r: add(mul(r0, a), mul(u0, b)), u: sub(mul(u0, a), mul(r0, b)) };
}
const aspect = () => canvas.clientWidth / Math.max(canvas.clientHeight, 1);
function fitted([lo, hi], c = cam) {
  const { d, r, u } = basis(c), mid = mul(add(lo, hi), 0.5), high = 0.8 * Math.tan(c.fov / 2), wide = high * aspect();
  let dist = 0;
  for (let k = 0; k < 8; k++) {
    const p = sub([0, 1, 2].map((i) => (k >> i & 1 ? hi[i] : lo[i])), mid);
    dist = Math.max(dist, Math.max(Math.abs(dot(p, r)) / wide, Math.abs(dot(p, u)) / high) + (c.ortho ? 0 : dot(p, d)));
  }
  return { target: mid, dist: Math.max(dist, 1e-3) };
}
let going = null;
function go(to, ms = 350) {
  const from = { ...cam, target: cam.target.slice() }, t0 = performance.now(), end = { ...from, ...to };
  let by = (end.yaw - from.yaw) % (2 * Math.PI);
  if (by > Math.PI) by -= 2 * Math.PI;
  if (by < -Math.PI) by += 2 * Math.PI;
  const mine = (going = (now) => {
    const t = soft((now - t0) / ms);
    cam.yaw = from.yaw + by * t;
    for (const k of ['pitch', 'roll', 'fov']) cam[k] = from[k] + (end[k] - from[k]) * t;
    cam.dist = from.dist * (end.dist / from.dist) ** t;
    cam.target = add(mul(from.target, 1 - t), mul(end.target, t));
    if (t >= 1 && going === mine) going = null;
  });
  draw();
}
const seenBox = () => boxOf(bodies.some((b) => b.shown) ? bodies.filter((b) => b.shown) : bodies, (b) => b.now);
const fit = (ms) => go(fitted(seenBox()), ms);
const look = (yaw, pitch) => { const c = { ...cam, yaw, pitch, roll: 0 }; go({ yaw, pitch, roll: 0, ...fitted(seenBox(), c) }); };
// the matrix, by columns, of what is `MID` from the middle
function projection() {
  const { d, r, u } = basis(), eye = add(sub(cam.target, MID), mul(d, cam.dist));
  const [lo, hi] = reach, mid = sub(mul(add(lo, hi), 0.5), MID), R = len(sub(hi, lo)) * 0.5 + 1e-6;
  const far = dot(sub(eye, mid), d), t = Math.tan(cam.fov / 2), a = aspect();
  let P;
  if (cam.ortho) {
    const h = cam.dist * t, n = far - R, f = far + R;
    P = [1 / (h * a), 1 / h, -2 / (f - n), -(f + n) / (f - n), 0, 1];
  } else {
    const f = Math.max(far + R, 1e-3), n = Math.max(far - R, f * 1e-4);
    P = [1 / (t * a), 1 / t, -(f + n) / (f - n), -2 * f * n / (f - n), -1, 0];
  }
  const v = [[r, -dot(r, eye)], [u, -dot(u, eye)], [d, -dot(d, eye)]], m = new Float64Array(16);
  for (let c = 0; c < 4; c++) {
    const g = (k) => (c < 3 ? v[k][0][c] : v[k][1]);
    m[c * 4] = P[0] * g(0); m[c * 4 + 1] = P[1] * g(1);
    m[c * 4 + 2] = P[2] * g(2) + (c === 3 ? P[3] : 0); m[c * 4 + 3] = P[4] * g(2) + (c === 3 ? P[5] : 0);
  }
  return { m, eye: cam.ortho ? add(eye, mul(d, R * 1e3)) : eye, d, r, u };
}
let reach = [LO, HI], P = projection();
// where a place in the world is seen, in the page's points
function seenAt(p) {
  const q = sub(p, MID), m = P.m, w = m[3] * q[0] + m[7] * q[1] + m[11] * q[2] + m[15];
  const x = (m[0] * q[0] + m[4] * q[1] + m[8] * q[2] + m[12]) / w, y = (m[1] * q[0] + m[5] * q[1] + m[9] * q[2] + m[13]) / w;
  return [(x + 1) / 2 * canvas.clientWidth, (1 - y) / 2 * canvas.clientHeight, w];
}
// the line of sight through a place of the page
function ray(x, y) {
  const t = Math.tan(cam.fov / 2), a = x / canvas.clientWidth * 2 - 1, b = 1 - y / canvas.clientHeight * 2;
  const { d, r, u } = basis(), side = add(mul(r, a * t * aspect()), mul(u, b * t));
  return cam.ortho ? [add(add(cam.target, mul(side, cam.dist)), mul(d, cam.dist)), mul(d, -1)]
    : [add(cam.target, mul(d, cam.dist)), norm(sub(side, d))];
}

// ---- programs ----
const HEAD = `#version 300 es
precision highp float; precision highp int; precision highp sampler2DArray;
uniform mat4 uView; uniform vec3 uEye; uniform vec3 uKey; uniform vec4 uClip; uniform bool uCut;
`;
const PLACED = `
layout(location=0) in vec3 aPos; layout(location=1) in vec2 aOct; layout(location=2) in uint aOf;
layout(location=3) in vec4 r0; layout(location=4) in vec4 r1; layout(location=5) in vec4 r2;
layout(location=6) in vec4 aColor; layout(location=7) in uvec4 aWhat;
vec3 placed(vec3 p){ vec4 q = vec4(p, 1.0); return vec3(dot(r0,q), dot(r1,q), dot(r2,q)); }
vec3 turned(vec3 n){ return vec3(dot(r0.xyz,n), dot(r1.xyz,n), dot(r2.xyz,n)); }
`;
const SOLID_V = HEAD + PLACED + `
uniform vec3 uLo; uniform bool uBent;
out vec3 vWorld; out vec3 vNormal; out vec3 vOwn; out vec3 vLocal; flat out vec4 vColor; flat out uint vSkin;
flat out vec3 vX; flat out vec3 vY; flat out vec3 vZ;
void main(){
  vec3 w = placed(aPos); vWorld = w; vColor = aColor;
  vec3 n = vec3(0.0);
  if (uBent) { vec2 o = aOct / 32752.0; n = vec3(o, 1.0 - abs(o.x) - abs(o.y));
    if (n.z < 0.0) n.xy = (1.0 - abs(n.yx)) * vec2(n.x < 0.0 ? -1.0 : 1.0, n.y < 0.0 ? -1.0 : 1.0); n = normalize(n); }
  vOwn = n; vNormal = turned(n); vLocal = aPos + uLo;
  vX = vec3(r0.x, r1.x, r2.x); vY = vec3(r0.y, r1.y, r2.y); vZ = vec3(r0.z, r1.z, r2.z);
  vSkin = aWhat.x == 0u ? 0u : aWhat.x + aOf * aWhat.y;
  gl_Position = uView * vec4(w, 1.0);
}`;
const SOLID_F = HEAD + `
in vec3 vWorld; in vec3 vNormal; in vec3 vOwn; in vec3 vLocal; flat in vec4 vColor; flat in uint vSkin;
flat in vec3 vX; flat in vec3 vY; flat in vec3 vZ;
uniform sampler2D uLooks; uniform sampler2DArray uTiles; uniform bool uBent; uniform int uPass; uniform vec3 uAccent;
out vec4 color;
vec4 texel(uint look, uint k){ uint t = look * 8u + k; return texelFetch(uLooks, ivec2(t % 1024u, t / 1024u), 0); }
struct Spot { vec2 at; vec3 right; vec3 up; };
struct Lay { float kind; float radius; vec3 o; vec3 x; vec3 y; vec3 z; };
struct Tile { vec3 color; vec3 tilt; };
Spot flatSpot(Lay l, vec3 p){ vec3 d = p - l.o; return Spot(vec2(dot(d,l.x), dot(d,l.y)), l.x, l.y); }
Spot roundSpot(Lay l, vec3 p){ vec3 d = p - l.o; float a = dot(d,l.x), b = dot(d,l.y); float r = max(length(vec2(a,b)), 1e-12);
  return Spot(vec2(l.radius * atan(b, a), dot(d,l.z)), (l.y * a - l.x * b) / r, l.z); }
Spot sideSpot(Lay l, vec3 p, int k, vec3 c){ vec3 d = p - l.o; vec3 right; vec3 up = l.z;
  if (k == 0) right = l.y * (c.x < 0.0 ? -1.0 : 1.0); else if (k == 1) right = l.x * (c.y < 0.0 ? 1.0 : -1.0);
  else { right = l.x * (c.z < 0.0 ? -1.0 : 1.0); up = l.y; }
  return Spot(vec2(dot(d,right), dot(d,up)), right, up); }
Tile tileAt(Spot s, float layer, vec2 per, vec2 cs, float depth, vec3 dx, vec3 dy){
  mat2 turn = mat2(cs.x, -cs.y, cs.y, cs.x); vec2 k = vec2(per.x, -per.y); vec2 uv = (turn * s.at) * k;
  vec2 gx = (turn * vec2(dot(dx,s.right), dot(dx,s.up))) * k, gy = (turn * vec2(dot(dy,s.right), dot(dy,s.up))) * k;
  vec4 c = textureGrad(uTiles, vec3(uv, layer), gx, gy); vec3 tilt = vec3(0.0);
  if (depth > 0.0) { float e = 1.0 / 512.0;
    float hu = textureGrad(uTiles, vec3(uv + vec2(e,0.0), layer), gx, gy).a - textureGrad(uTiles, vec3(uv - vec2(e,0.0), layer), gx, gy).a;
    float hv = textureGrad(uTiles, vec3(uv + vec2(0.0,e), layer), gx, gy).a - textureGrad(uTiles, vec3(uv - vec2(0.0,e), layer), gx, gy).a;
    vec2 d = vec2(hu, hv) / (2.0 * e) * k; vec2 g = vec2(cs.x * d.x - cs.y * d.y, cs.y * d.x + cs.x * d.y);
    tilt = (s.right * g.x + s.up * g.y) * depth; }
  return Tile(c.rgb, tilt); }
vec3 room(vec3 d, float rough, vec3 view){
  float w = 0.06 + 0.9 * rough; float t = smoothstep(-w, w, d.z);
  vec3 c = mix(vec3(0.40,0.39,0.38), vec3(0.62,0.66,0.71), t);
  c = mix(c, vec3(0.50,0.53,0.57), 0.55 * smoothstep(0.35, 1.0, d.z) * (1.0 - 0.6 * rough));
  float far = length(view.xy), level = length(d.xy);
  if (far > 1e-4 && level > 1e-4) { vec2 to = view.xy / far, g = d.xy / level;
    float round_ = atan(g.y * to.x - g.x * to.y, dot(g, to)); float soft = 0.10 + 0.9 * rough;
    float left = 1.0 - smoothstep(0.22, 0.22 + soft, abs(round_ + 1.15)), right = 1.0 - smoothstep(0.10, 0.10 + soft, abs(round_ - 1.75));
    float shade = 1.0 - smoothstep(0.25, 0.35 + soft, abs(round_ - 0.55)); float k = smoothstep(0.15, 0.7, level) * (1.0 - 0.35 * rough);
    c = c * (1.0 - 0.38 * shade * k) + vec3(0.62,0.62,0.61) * left * k + vec3(0.26,0.28,0.31) * right * k; }
  float soft = 0.03 + 0.5 * rough;
  float a = dot(d, normalize(vec3(-0.55,-0.6,0.58))), b = dot(d, normalize(vec3(0.85,0.15,0.5)));
  c += vec3(0.85,0.84,0.82) * smoothstep(0.90 - soft, 0.90 + soft, a) * (1.0 - 0.6 * rough);
  c += vec3(0.55,0.59,0.64) * smoothstep(0.93 - soft, 0.93 + soft, b) * (1.0 - 0.6 * rough);
  return c; }
void main(){
  if (uCut && dot(vWorld, uClip.xyz) > uClip.w) discard;
  vec3 dxw = dFdx(vWorld), dyw = dFdy(vWorld), dx = dFdx(vLocal), dy = dFdy(vLocal);
  vec3 view = normalize(uEye - vWorld);
  vec3 n = uBent && dot(vNormal, vNormal) > 0.0 ? normalize(vNormal) : normalize(cross(dxw, dyw));
  vec3 own = uBent ? normalize(vOwn) : normalize(cross(dx, dy));
  vec3 outward = n; vec3 c = vColor.rgb; vec4 m = vec4(0.0, 0.45, 0.0, 0.0); bool painted = false;
  if (vSkin > 0u) {
    uint k = vSkin - 1u; vec4 a = texel(k,0u); m = texel(k,1u);
    vec4 t2 = texel(k,2u), t3 = texel(k,3u), t4 = texel(k,4u), t5 = texel(k,5u), t6 = texel(k,6u), t7 = texel(k,7u);
    uint flags = uint(a.w + 0.5); painted = (flags & 1u) != 0u; c = a.rgb; vec3 tilt = vec3(0.0);
    if (t2.z > -0.5) {
      Lay l = Lay(t2.x, t2.y, t3.xyz, t4.xyz, t5.xyz, t6.xyz); vec2 per = vec2(t3.w, t4.w), cs = vec2(t5.w, t6.w);
      Tile got = Tile(vec3(0.0), vec3(0.0));
      if (l.kind < 0.5) got = tileAt(flatSpot(l, vLocal), t2.z, per, cs, t2.w, dx, dy);
      else if (l.kind < 1.5) got = tileAt(roundSpot(l, vLocal), t2.z, per, cs, t2.w, dx, dy);
      else { vec3 f = vec3(dot(own,l.x), dot(own,l.y), dot(own,l.z)); vec3 w = pow(max(abs(f) - vec3(0.45), vec3(0.0)), vec3(3.0));
        w /= max(w.x + w.y + w.z, 1e-9);
        for (int s = 0; s < 3; s++) { if (w[s] <= 0.0) continue; Tile one = tileAt(sideSpot(l, vLocal, s, f), t2.z, per, cs, t2.w, dx, dy);
          got.color += one.color * w[s]; got.tilt += one.tilt * w[s]; } }
      c = (flags & 2u) != 0u ? got.color : min(c * got.color * 2.0, vec3(1.0)); tilt = got.tilt;
    }
    uint first = uint(t7.x + 0.5), many = uint(t7.y + 0.5);
    for (uint q = 0u; q < many; q++) {
      vec4 d0 = texel(first + q, 0u); if (d0.z < -0.5) continue;
      vec4 d1 = texel(first + q, 1u), d2 = texel(first + q, 2u), d3 = texel(first + q, 3u), d4 = texel(first + q, 4u), d5 = texel(first + q, 5u);
      Lay l = Lay(d0.x, d0.y, d1.xyz, d2.xyz, d3.xyz, d4.xyz); Spot s;
      if (l.kind < 0.5) { float off = abs(dot(vLocal - l.o, l.z)); if (dot(own, l.z) < 0.2 || (d5.w > 0.0 && off > d5.w)) continue; s = flatSpot(l, vLocal); }
      else s = roundSpot(l, vLocal);
      vec2 p = s.at - d5.xy; if (d5.z > 0.0) p.x -= round(p.x / d5.z) * d5.z;
      mat2 turn = mat2(d3.w, -d4.w, d4.w, d3.w); vec2 per = vec2(d1.w, -d2.w); vec2 uv = (turn * p) * per + vec2(0.5);
      if (any(lessThan(uv, vec2(0.0))) || any(greaterThan(uv, vec2(1.0)))) continue;
      vec2 gx = (turn * vec2(dot(dx,s.right), dot(dx,s.up))) * per, gy = (turn * vec2(dot(dy,s.right), dot(dy,s.up))) * per;
      vec4 g = textureGrad(uTiles, vec3(clamp(uv, vec2(0.001), vec2(0.999)), d0.z), gx, gy); float cover = g.a * d0.w;
      c = mix(c, g.rgb, cover); m = vec4(m.x * (1.0 - cover), mix(m.y, 0.45, cover), m.zw * (1.0 - cover));
    }
    if (dot(tilt, tilt) > 0.0) { vec3 o = normalize(own - tilt); n = normalize(vX * o.x + vY * o.y + vZ * o.z); }
  }
  bool glass = m.z > 0.0;
  if (uPass == 0 ? glass : (!glass || (dot(outward, view) >= 0.0) != (uPass == 2))) discard;
  if (dot(outward, view) < 0.0) n = -n;
  vec3 key = normalize(uKey), fill = normalize(vec3(-key.y, key.x, -0.3)), h = normalize(key + view);
  float diff = max(dot(n,key), 0.0) * 0.65 + max(dot(n,fill), 0.0) * 0.2;
  vec3 sky = mix(vec3(0.22,0.20,0.19), vec3(0.42,0.46,0.52), n.z * 0.5 + 0.5);
  if (!painted) { color = vec4(c * (sky + diff) + vec3(pow(max(dot(n,h), 0.0), 48.0) * 0.22), 1.0); }
  else {
    float metal = m.x, rough = clamp(m.y, 0.03, 1.0), nv = max(dot(n,view), 0.0), rim = pow(1.0 - nv, 5.0) * (1.0 - 0.7 * rough);
    vec3 f = mix(mix(vec3(0.04), c, metal), vec3(1.0), rim); float sharp = 2.0 / (rough * rough * rough * rough + 2e-4);
    float spec = pow(max(dot(n,h), 0.0), sharp) * min(0.35 + 0.02 * sharp, 1.6) * (1.0 - 0.75 * rough);
    vec3 lit = f * room(reflect(-view, n), rough, view) * mix(1.0, 1.25, metal) + mix(vec3(0.25), f, metal) * spec;
    vec3 o = c * (sky + diff) * (1.0 - metal) * (1.0 - rim) + lit;
    o = mix(o, min(c * 1.15 + vec3(0.12), vec3(1.0)), min(m.w, 1.0));
    if (!glass) color = vec4(o, 1.0);
    else { float dark = 1.0 - max(c.r, max(c.g, c.b));
      float a = clamp(mix(1.0, 0.10 + 0.25 * rough + 0.45 * dark + 0.4 * (1.0 - nv) * (1.0 - nv), m.z), 0.0, 1.0);
      vec3 mine = mix(o - lit, c * 0.75, m.z);
      color = clamp(vec4(mine * a + lit, clamp(a + 0.6 * max(lit.r, max(lit.g, lit.b)), a, 1.0)), 0.0, 1.0); }
  }
  if (vColor.a > 0.0) color.rgb = mix(color.rgb, uAccent * (0.35 + 0.75 * (sky + diff)), vColor.a * (glass ? color.a : 1.0));
}`;
const LINE_V = HEAD + PLACED + `
out vec3 vWorld; flat out float vOn;
void main(){ vec3 w = placed(aPos); vWorld = w; vOn = aColor.a; gl_Position = uView * vec4(w, 1.0); }`;
const LINE_F = HEAD + `
in vec3 vWorld; flat in float vOn; uniform vec3 uInk; uniform vec3 uAccent; out vec4 color;
void main(){ if (uCut && dot(vWorld, uClip.xyz) > uClip.w) discard; color = vec4(vOn > 0.0 ? uAccent * 0.7 : uInk, 1.0); }`;
const PICK_V = HEAD + PLACED + `
out vec3 vWorld; flat out uvec3 vWho; uniform uint uKind;
void main(){ vec3 w = placed(aPos); vWorld = w; vWho = uvec3(aWhat.z + 1u, aOf, uKind); gl_Position = uView * vec4(w, 1.0); }`;
const PICK_F = HEAD + `
in vec3 vWorld; flat in uvec3 vWho; out uvec4 who;
void main(){ if (uCut && dot(vWorld, uClip.xyz) > uClip.w) discard; who = uvec4(vWho.xy, vWho.z | (gl_FrontFacing ? 0u : 2u), floatBitsToUint(gl_FragCoord.z)); }`;
const CAP_V = HEAD + `layout(location=0) in vec3 aPos; void main(){ gl_Position = uView * vec4(aPos, 1.0); }`;
const CAP_F = HEAD + `uniform vec3 uInk; out vec4 color;
void main(){ float s = fract((gl_FragCoord.x + gl_FragCoord.y) / 14.0); color = vec4(uInk * (s < 0.12 ? 0.62 : 1.0), 1.0); }`;
const SKY_V = `#version 300 es
out float vUp; void main(){ vec2 p = vec2(gl_VertexID == 1 ? 3.0 : -1.0, gl_VertexID == 2 ? 3.0 : -1.0); vUp = p.y * 0.5 + 0.5; gl_Position = vec4(p, 1.0, 1.0); }`;
const SKY_F = `#version 300 es
precision highp float; in float vUp; uniform vec3 uTop; uniform vec3 uLow; out vec4 color;
void main(){ float n = fract(sin(dot(gl_FragCoord.xy, vec2(12.9898, 78.233))) * 43758.5453); color = vec4(mix(uLow, uTop, vUp) + (n - 0.5) / 255.0, 1.0); }`;
function program(v, f) {
  const p = gl.createProgram();
  for (const [kind, text] of [[gl.VERTEX_SHADER, v], [gl.FRAGMENT_SHADER, f]]) {
    const s = gl.createShader(kind);
    gl.shaderSource(s, text); gl.compileShader(s); gl.attachShader(p, s);
    if (!gl.getShaderParameter(s, gl.COMPILE_STATUS) && !gl.isContextLost()) throw new Error(gl.getShaderInfoLog(s));
  }
  gl.linkProgram(p);
  if (!gl.getProgramParameter(p, gl.LINK_STATUS) && !gl.isContextLost()) throw new Error(gl.getProgramInfoLog(p));
  const u = {};
  for (let i = 0; i < gl.getProgramParameter(p, gl.ACTIVE_UNIFORMS); i++) { const n = gl.getActiveUniform(p, i).name; u[n] = gl.getUniformLocation(p, n); }
  return { p, u };
}

// ---- what lies on the graphics card (made again where the card was lost) ----
const WORDS_EACH = 20;
let G;
function buffer(kind, data) { const b = gl.createBuffer(); gl.bindBuffer(kind, b); gl.bufferData(kind, data, gl.STATIC_DRAW); return b; }
function instances(buf) {
  gl.bindBuffer(gl.ARRAY_BUFFER, buf);
  for (let k = 0; k < 4; k++) { gl.enableVertexAttribArray(3 + k); gl.vertexAttribPointer(3 + k, 4, gl.FLOAT, false, WORDS_EACH * 4, k * 16); gl.vertexAttribDivisor(3 + k, 1); }
  gl.enableVertexAttribArray(7); gl.vertexAttribIPointer(7, 4, gl.UNSIGNED_INT, WORDS_EACH * 4, 64); gl.vertexAttribDivisor(7, 1);
}
function ready() {
  G = { solid: program(SOLID_V, SOLID_F), line: program(LINE_V, LINE_F), pick: program(PICK_V, PICK_F), cap: program(CAP_V, CAP_F), sky: program(SKY_V, SKY_F), one: gl.createBuffer() };
  G.none = gl.createVertexArray();
  gl.bindBuffer(gl.ARRAY_BUFFER, G.one); gl.bufferData(gl.ARRAY_BUFFER, WORDS_EACH * 4, gl.DYNAMIC_DRAW);
  for (const s of shapes) {
    const own = { put: gl.createBuffer() };
    gl.bindVertexArray(null);
    const pos = buffer(gl.ARRAY_BUFFER, s.pos), oct = buffer(gl.ARRAY_BUFFER, s.oct), of = buffer(gl.ARRAY_BUFFER, s.face);
    const line = buffer(gl.ARRAY_BUFFER, s.line), lineOf = buffer(gl.ARRAY_BUFFER, s.lineOf);
    const index = buffer(gl.ELEMENT_ARRAY_BUFFER, s.index), pieces = buffer(gl.ELEMENT_ARRAY_BUFFER, s.pieces);
    const array = (inst, lines) => {
      const a = gl.createVertexArray(); gl.bindVertexArray(a);
      gl.bindBuffer(gl.ARRAY_BUFFER, lines ? line : pos); gl.enableVertexAttribArray(0); gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 0, 0);
      if (!lines) { gl.bindBuffer(gl.ARRAY_BUFFER, oct); gl.enableVertexAttribArray(1); gl.vertexAttribPointer(1, 2, gl.SHORT, false, 0, 0); }
      gl.bindBuffer(gl.ARRAY_BUFFER, lines ? lineOf : of); gl.enableVertexAttribArray(2); gl.vertexAttribIPointer(2, 1, gl.UNSIGNED_INT, 0, 0);
      instances(inst); gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, lines ? pieces : index); gl.bindVertexArray(null);
      return a;
    };
    own.solid = array(own.put, false); own.lines = array(own.put, true); own.single = array(G.one, false);
    s.gl = own;
  }
  const texture = (kind, unit) => { const t = gl.createTexture(); gl.activeTexture(gl.TEXTURE0 + unit); gl.bindTexture(kind, t); return t; };
  const n = H.looks.many, rows = Math.max(Math.ceil(n / 1024), 1), looks = new Float32Array(1024 * rows * 4);
  for (let i = 0; i < n * 4; i++) looks[i] = V.getFloat32(H.looks.at + i * 4, true);
  G.glass = false;
  for (const b of bodies) for (let k = 0; b.skin[0] && k < (b.skin[1] ? b.s.faces : 1); k++) if (looks[(b.skin[0] - 1 + k) * 32 + 6] > 0) { G.glass = true; break; }
  texture(gl.TEXTURE_2D, 0);
  gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA32F, 1024, rows, 0, gl.RGBA, gl.FLOAT, looks);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.NEAREST); gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.NEAREST);
  const { layers, side, pictures } = H.looks, w = layers ? side : 1;
  texture(gl.TEXTURE_2D_ARRAY, 1);
  gl.texStorage3D(gl.TEXTURE_2D_ARRAY, Math.log2(w) + 1, gl.RGBA8, w, w, Math.max(layers, 1));
  for (let k = 0; k < layers; k++) gl.texSubImage3D(gl.TEXTURE_2D_ARRAY, 0, 0, 0, k, w, w, 1, gl.RGBA, gl.UNSIGNED_BYTE, B.subarray(pictures + k * w * w * 4, pictures + (k + 1) * w * w * 4));
  gl.generateMipmap(gl.TEXTURE_2D_ARRAY);
  gl.texParameteri(gl.TEXTURE_2D_ARRAY, gl.TEXTURE_MIN_FILTER, gl.LINEAR_MIPMAP_LINEAR);
  gl.useProgram(G.solid.p); gl.uniform1i(G.solid.u.uLooks, 0); gl.uniform1i(G.solid.u.uTiles, 1);
  // where it is asked what lies under the pointer
  G.small = gl.createFramebuffer(); gl.bindFramebuffer(gl.FRAMEBUFFER, G.small);
  const part = (at_, kind) => { const r = gl.createRenderbuffer(); gl.bindRenderbuffer(gl.RENDERBUFFER, r); gl.renderbufferStorage(gl.RENDERBUFFER, kind, NEAR, NEAR); gl.framebufferRenderbuffer(gl.FRAMEBUFFER, at_, gl.RENDERBUFFER, r); };
  part(gl.COLOR_ATTACHMENT0, gl.RGBA32UI); part(gl.DEPTH_ATTACHMENT, gl.DEPTH_COMPONENT24);
  gl.bindFramebuffer(gl.FRAMEBUFFER, null);
}
const NEAR = 21;

// a body as the card takes it: its rows, its colour and how strongly it is marked, its looks
const words = new Float32Array(WORDS_EACH), ints = new Uint32Array(words.buffer);
function wordsOf(b, mark) {
  const m = b.now, o = point(m, b.s.lo);
  for (let r = 0; r < 3; r++) { for (let c = 0; c < 3; c++) words[r * 4 + c] = m[r * 4 + c]; words[r * 4 + 3] = o[r] - MID[r]; }
  words.set(b.color, 12); words[15] = mark;
  ints[16] = b.skin[0]; ints[17] = b.skin[1]; ints[18] = b.i; ints[19] = 0;
}
function load() {
  placeAll();
  reach = boxOf(bodies, (b) => b.now);
  for (const s of shapes) s.on = [];
  for (const b of bodies) if (b.shown) b.s.on.push(b);
  for (const s of shapes) {
    const all = new Float32Array(s.on.length * WORDS_EACH);
    s.on.forEach((b, k) => { wordsOf(b, S.tool !== 'measure' && S.picked && S.picked.has(b.i) ? 0.55 : 0); all.set(words, k * WORDS_EACH); });
    gl.bindBuffer(gl.ARRAY_BUFFER, s.gl.put); gl.bufferData(gl.ARRAY_BUFFER, all, gl.DYNAMIC_DRAW);
  }
}
function use(g, view = P.m) {
  gl.useProgram(g.p);
  gl.uniformMatrix4fv(g.u.uView, false, new Float32Array(view));
  const c = S.section && cutting();
  if (g.u.uCut) gl.uniform1i(g.u.uCut, c ? 1 : 0);
  if (g.u.uClip && c) gl.uniform4f(g.u.uClip, ...c.n, c.w - dot(c.n, MID));
  return g.u;
}
function cutting() {
  const k = S.section.axis, n = [0, 0, 0], sign = S.section.flip ? -1 : 1;
  n[k] = sign;
  return { n, w: sign * S.section.at, k };
}
const rgb = (name) => { const v = getComputedStyle(document.documentElement).getPropertyValue(name).trim(); return [1, 3, 5].map((i) => parseInt(v.slice(i, i + 2), 16) / 255); };
let stale = true, asked = false, slow = 0;
function draw(again) { if (again) stale = true; if (!asked) { asked = true; requestAnimationFrame(frame); } }

function solids(u, s, count, from = 0, n = s.index.length) {
  gl.uniform3fv(u.uLo, s.lo); gl.uniform1i(u.uBent, s.bent ? 1 : 0);
  gl.drawElementsInstanced(gl.TRIANGLES, n, gl.UNSIGNED_INT, from * 4, count);
}
function single(b, mark) { wordsOf(b, mark); gl.bindBuffer(gl.ARRAY_BUFFER, G.one); gl.bufferSubData(gl.ARRAY_BUFFER, 0, words); gl.bindVertexArray(b.s.gl.single); }

function paint() {
  const w = gl.drawingBufferWidth, h = gl.drawingBufferHeight;
  gl.bindFramebuffer(gl.FRAMEBUFFER, null); gl.viewport(0, 0, w, h);
  gl.depthMask(true); gl.clear(gl.DEPTH_BUFFER_BIT | gl.STENCIL_BUFFER_BIT | gl.COLOR_BUFFER_BIT);
  gl.disable(gl.DEPTH_TEST); gl.disable(gl.BLEND); gl.disable(gl.CULL_FACE); gl.bindVertexArray(G.none);
  gl.useProgram(G.sky.p);
  gl.uniform3fv(G.sky.u.uTop, S.dark ? [0.204, 0.224, 0.259] : [0.925, 0.937, 0.953]); gl.uniform3fv(G.sky.u.uLow, S.dark ? [0.094, 0.102, 0.122] : [0.769, 0.796, 0.835]);
  gl.drawArrays(gl.TRIANGLES, 0, 3);
  gl.enable(gl.DEPTH_TEST); gl.depthFunc(gl.LEQUAL);
  const accent = rgb('--accent'), key = add(add(mul(P.d, 0.7), mul(P.r, -0.5)), mul(P.u, 0.8));
  let u = use(G.solid);
  gl.uniform3fv(u.uEye, P.eye); gl.uniform3fv(u.uKey, key); gl.uniform3fv(u.uAccent, accent); gl.uniform1i(u.uPass, 0);
  gl.enable(gl.POLYGON_OFFSET_FILL); gl.polygonOffset(1, 1);
  for (const s of shapes) if (s.on.length && s.triangles) { gl.bindVertexArray(s.gl.solid); solids(u, s, s.on.length); }
  // the faces marked: those measured and the one under the pointer
  const marked = [...S.marks, ...(S.hover ? [S.hover] : [])].filter((m) => m.what === 'face');
  gl.polygonOffset(0, 0);
  for (const m of marked) { const s = bodies[m.b].s, a = s.from[m.k]; single(bodies[m.b], 0.7); solids(u, s, 1, a * 3, (s.from[m.k + 1] - a) * 3); }
  gl.disable(gl.POLYGON_OFFSET_FILL);
  if (S.section) caps();
  if (S.edges) {
    u = use(G.line);
    gl.uniform3fv(u.uInk, S.dark ? [0.05, 0.055, 0.065] : [0.13, 0.15, 0.18]); gl.uniform3fv(u.uAccent, accent);
    for (const s of shapes) if (s.on.length && s.pieces.length) { gl.bindVertexArray(s.gl.lines); gl.drawElementsInstanced(gl.LINES, s.pieces.length, gl.UNSIGNED_INT, 0, s.on.length); }
  }
  if (G.glass) {
    u = use(G.solid);
    gl.enable(gl.BLEND); gl.blendFunc(gl.ONE, gl.ONE_MINUS_SRC_ALPHA); gl.depthMask(false);
    for (const pass of [1, 2]) { gl.uniform1i(u.uPass, pass); for (const s of shapes) if (s.on.length && s.triangles) { gl.bindVertexArray(s.gl.solid); solids(u, s, s.on.length); } }
    gl.depthMask(true); gl.disable(gl.BLEND);
  }
  gl.bindVertexArray(null);
}

// what is cut is closed again: where more of its back than of its front is seen, its inside is
function caps() {
  const c = cutting(), [lo, hi] = reach, far = len(sub(hi, lo)), quad = new Float32Array(18), [i, j] = [(c.k + 1) % 3, (c.k + 2) % 3];
  [[-1, -1], [1, -1], [1, 1], [-1, -1], [1, 1], [-1, 1]].forEach(([a, b], n) => {
    quad[n * 3 + c.k] = S.section.at - MID[c.k]; quad[n * 3 + i] = (lo[i] + hi[i]) / 2 - MID[i] + a * far; quad[n * 3 + j] = (lo[j] + hi[j]) / 2 - MID[j] + b * far;
  });
  if (!G.quad) {
    G.quad = gl.createBuffer(); G.quadArray = gl.createVertexArray();
    gl.bindVertexArray(G.quadArray); gl.bindBuffer(gl.ARRAY_BUFFER, G.quad); gl.bufferData(gl.ARRAY_BUFFER, 72, gl.DYNAMIC_DRAW);
    gl.enableVertexAttribArray(0); gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 0, 0);
  }
  gl.bindVertexArray(null); gl.bindBuffer(gl.ARRAY_BUFFER, G.quad); gl.bufferSubData(gl.ARRAY_BUFFER, 0, quad);
  const cut = bodies.filter((b) => {
    if (!b.shown || !b.s.solid) return false;
    const [l, h] = boxOf([b], (x) => x.now);
    return l[c.k] < S.section.at && h[c.k] > S.section.at;
  });
  gl.enable(gl.STENCIL_TEST);
  // (each in its own colour; where there are very many the last of them all at once)
  const groups = cut.slice(0, 250).map((b) => [b]);
  if (cut.length > 250) groups.push(cut.slice(250));
  for (const g of groups) {
    const u = use(G.line);
    gl.colorMask(false, false, false, false); gl.depthMask(false); gl.disable(gl.DEPTH_TEST);
    gl.stencilFunc(gl.ALWAYS, 0, 255);
    for (const b of g) {
      const turned = det(b.now) < 0;
      gl.stencilOpSeparate(turned ? gl.FRONT : gl.BACK, gl.KEEP, gl.KEEP, gl.INCR_WRAP);
      gl.stencilOpSeparate(turned ? gl.BACK : gl.FRONT, gl.KEEP, gl.KEEP, gl.DECR_WRAP);
      single(b, 0); gl.drawElementsInstanced(gl.TRIANGLES, b.s.index.length, gl.UNSIGNED_INT, 0, 1);
    }
    gl.colorMask(true, true, true, true); gl.depthMask(true); gl.enable(gl.DEPTH_TEST);
    gl.stencilFunc(gl.NOTEQUAL, 0, 255); gl.stencilOp(gl.KEEP, gl.ZERO, gl.ZERO);
    const q = use(G.cap);
    const on = g.length === 1 && S.tool !== 'measure' && S.picked && S.picked.has(g[0].i) ? 0.5 : 0;
    gl.uniform3fv(q.uInk, add(mul(g[0].tint, 0.92 * (1 - on)), mul(rgb('--accent'), on))); gl.bindVertexArray(G.quadArray); gl.drawArrays(gl.TRIANGLES, 0, 6);
  }
  gl.disable(gl.STENCIL_TEST);
}

// what lies within a few points of a place of the page: the nearest edge, else the face there
function pick(x, y) {
  if (x < 0 || y < 0 || x >= canvas.clientWidth || y >= canvas.clientHeight) return null;
  const t0 = performance.now(), W = canvas.clientWidth, Hh = canvas.clientHeight;
  // (the small picture shows a point of the page in each of its points, the place in the middle)
  const sx = W / NEAR, sy = Hh / NEAR, cx = x / W * 2 - 1, cy = 1 - y / Hh * 2, m = P.m.slice();
  for (let c = 0; c < 4; c++) { const w = m[c * 4 + 3]; m[c * 4] = (m[c * 4] - cx * w) * sx; m[c * 4 + 1] = (m[c * 4 + 1] - cy * w) * sy; }
  gl.bindFramebuffer(gl.FRAMEBUFFER, G.small); gl.viewport(0, 0, NEAR, NEAR); gl.disable(gl.BLEND); gl.enable(gl.DEPTH_TEST); gl.depthFunc(gl.LEQUAL);
  gl.clearBufferuiv(gl.COLOR, 0, [0, 0, 0, 0]); gl.clearBufferfv(gl.DEPTH, 0, [1]);
  const u = use(G.pick, m);
  gl.uniform1ui(u.uKind, 0); gl.enable(gl.POLYGON_OFFSET_FILL); gl.polygonOffset(1, 1);
  for (const s of shapes) if (s.on.length && s.triangles) { gl.bindVertexArray(s.gl.solid); gl.drawElementsInstanced(gl.TRIANGLES, s.index.length, gl.UNSIGNED_INT, 0, s.on.length); }
  gl.disable(gl.POLYGON_OFFSET_FILL); gl.uniform1ui(u.uKind, 1);
  if (S.edges || S.tool === 'measure') for (const s of shapes) if (s.on.length && s.pieces.length) { gl.bindVertexArray(s.gl.lines); gl.drawElementsInstanced(gl.LINES, s.pieces.length, gl.UNSIGNED_INT, 0, s.on.length); }
  const got = new Uint32Array(NEAR * NEAR * 4), deep = new Float32Array(got.buffer);
  gl.readPixels(0, 0, NEAR, NEAR, gl.RGBA_INTEGER, gl.UNSIGNED_INT, got);
  gl.bindFramebuffer(gl.FRAMEBUFFER, null); gl.bindVertexArray(null);
  slow = 0.7 * slow + 0.3 * (performance.now() - t0);
  const mid = (NEAR - 1) / 2, c = (mid * NEAR + mid) * 4;
  // (the inside of a body, seen where it is cut: it is closed there, and nothing is to be had)
  if (S.section && got[c] && !(got[c + 2] & 1)) { const b = bodies[got[c] - 1]; if (b.s.solid && !!(got[c + 2] & 2) !== det(b.now) < 0) return null; }
  let best = null, near = 7.5;
  for (let j = 0; j < NEAR; j++) for (let i = 0; i < NEAR; i++) {
    const k = (j * NEAR + i) * 4, d = Math.hypot(i - mid, j - mid);
    if (got[k] && got[k + 2] & 1 && d < near) { near = d; best = [k, i, j]; }
  }
  if (got[c] && !(got[c + 2] & 1) && (!best || S.tool !== 'measure')) best = [c, mid, mid];
  if (!best) return null;
  const [k, i, j] = best, z = deep[k + 3] * 2 - 1;
  // the place in the world it is, back through the matrix
  const [o, d] = ray(x + i - mid, y - (j - mid)), g = (t) => { const p = sub(add(o, mul(d, t)), MID), q = P.m; return (q[2] * p[0] + q[6] * p[1] + q[10] * p[2] + q[14]) - z * (q[3] * p[0] + q[7] * p[1] + q[11] * p[2] + q[15]); };
  const a = g(0), b = g(1), p = add(o, mul(d, a / (a - b)));
  return { b: got[k] - 1, k: got[k + 1], what: got[k + 2] & 1 ? 'edge' : 'face', p };
}

// ---- numbers as they are read ----
const tidy = (v, n) => { const s = v.toFixed(n); return s.includes('.') ? s.replace(/\.?0+$/, '').replace(/^-0$/, '0') : s; };
const long = (v) => (S.inches ? tidy(v / 25.4, 4) + ' in' : tidy(v, 3) + ' mm');
const wide = (v) => (S.inches ? tidy(v / 645.16, 4) + ' in²' : v >= 1e5 ? tidy(v / 100, 2) + ' cm²' : tidy(v, 2) + ' mm²');
const cubic = (v) => (S.inches ? tidy(v / 16387.064, 4) + ' in³' : v >= 1e5 ? tidy(v / 1000, 2) + ' cm³' : tidy(v, 2) + ' mm³');
const weight = (g) => (S.inches ? tidy(g / 453.59237, 3) + ' lb' : g >= 1000 ? tidy(g / 1000, 3) + ' kg' : tidy(g, 2) + ' g');
const degrees = (a) => tidy(a * 180 / Math.PI, 3) + '°';

// ---- measuring ----
function entity(hit) {
  if (!hit) return null;
  const body = bodies[hit.b], s = body.s, m = body.now, k = scaleOf(m), f = facts(s);
  if (!f) return null;
  if (hit.what === 'edge') {
    const a = s.lineFrom[hit.k], b = s.lineFrom[hit.k + 1], pts = [];
    for (let i = a; i < b; i++) pts.push(point(m, add([0, 1, 2].map((c) => s.line[i * 3 + c]), s.lo)));
    // (an end of it near by is a corner)
    const q = seenAt(hit.p);
    for (const e of [pts[0], pts[pts.length - 1]]) { const r = seenAt(e); if (len(sub(pts[0], pts[pts.length - 1])) > 1e-6 && Math.hypot(q[0] - r[0], q[1] - r[1]) < 7) return { what: 'point', p: e, b: hit.b }; }
    const own = f.edges[hit.k] || { kind: 'line', length: len(sub(pts[1], pts[0])) / k };
    return { ...hit, ...own, pts, length: own.length * k, r: own.r * k, o: own.o && point(m, own.o), z: own.z ? norm(way(m, own.z)) : own.kind === 'line' ? norm(sub(pts[pts.length - 1], pts[0])) : null };
  }
  const own = f.faces[hit.k];
  return { ...hit, ...own, area: own.area * k * k, r: own.r * k, q: own.kind === 'torus' ? own.q * k : own.q, o: own.o && point(m, own.o), z: own.z && norm(way(m, own.z)) };
}
function tellOne(e) {
  if (e.what === 'point') return [[T('point'), sayPlace(e.p)]];
  const near = (v) => (e.near ? '≈ ' : '') + v;
  if (e.what === 'edge') {
    const closed = e.sweep > 2 * Math.PI - 1e-6, out = [[T(e.kind === 'arc' && closed ? 'circle' : e.kind), '']];
    if (e.kind === 'arc') out.push([T('diameter'), long(2 * e.r)], [T('radius'), long(e.r)]);
    if (e.kind === 'arc' && !closed) out.push([T('sweep'), degrees(e.sweep)]);
    return [...out, [T('length'), long(e.length)]];
  }
  const out = [[T(e.kind === 'cylinder' && e.hole ? 'hole' : e.kind), '']];
  if (e.kind === 'cylinder' || e.kind === 'sphere') out.push([T('diameter'), long(2 * e.r)], [T('radius'), long(e.r)]);
  if (e.kind === 'cone') out.push([T('half'), tidy(e.q, 3) + '°']);
  if (e.kind === 'torus') out.push([T('ring'), long(2 * e.r)], [T('tube'), long(2 * e.q)]);
  return [...out, [T('area'), near(wide(e.area))]];
}
const sayPlace = (p) => p.map((v) => (S.inches ? tidy(v / 25.4, 4) : tidy(v, 3))).join(', ');
const LEVEL = 1e-6;
// two of them: the lines to show, and from where to where the distance goes
function tellTwo(a, b) {
  const out = [], axis = (e) => e.z && (e.kind !== 'plane') && e.what !== 'point', flat = (e) => e.kind === 'plane';
  let line = null, main = null, main_ = 0;
  const say = (k, v, from, to) => { out.push([T(k), v]); if (!line && from) { line = [from, to]; main = v; main_ = len(sub(from, to)); } };
  if (a.what === 'point' && b.what === 'point') {
    const d = sub(b.p, a.p);
    say('distance', long(len(d)), a.p, b.p);
    ['X', 'Y', 'Z'].forEach((n, i) => out.push([n, long(Math.abs(d[i]))]));
    return { out, line, main };
  }
  const turn = a.z && b.z ? Math.acos(Math.min(1, Math.abs(dot(a.z, b.z)))) : null, level = turn != null && len(cross(a.z, b.z)) < LEVEL;
  const upright = turn != null && Math.abs(dot(a.z, b.z)) < LEVEL;
  const foot = (p, f) => sub(p, mul(f.z, dot(sub(p, f.o), f.z)));
  if (flat(a) && flat(b)) {
    if (level) { const q = foot(a.p, b); say('planes', long(len(sub(a.p, q))), a.p, q); }
    else out.push([T('angle'), degrees(turn)]);
  } else if (flat(a) || flat(b)) {
    const [f, e] = flat(a) ? [a, b] : [b, a];
    if (e.what === 'point') { const q = foot(e.p, f); say('distance', long(len(sub(e.p, q))), e.p, q); return { out, line, main }; }
    if (e.kind === 'line') out.push([T('angle'), degrees(Math.PI / 2 - turn)]);
    if (e.z && upright && e.o) { const q = foot(e.o, f); say('axisplane', long(len(sub(e.o, q))), e.o, q); }
    else if (e.kind === 'line' && upright) { const q = foot(e.pts[0], f); say('distance', long(len(sub(e.pts[0], q))), e.pts[0], q); return { out, line, main }; }
  } else if (axis(a) && axis(b)) {
    const pa = a.o || a.pts[0], pb = b.o || b.pts[0], round = a.o && b.o;
    if (level) { const d = sub(pb, pa), q = add(pa, mul(a.z, dot(d, a.z))); say(round ? 'axes' : 'distance', long(len(sub(pb, q))), q, pb); }
    else out.push([T('angle'), degrees(turn)]);
    if (round && a.kind === 'arc' && b.kind === 'arc' && !level) say('centres', long(len(sub(pa, pb))), pa, pb);
  } else if (a.kind === 'sphere' && b.kind === 'sphere') say('centres', long(len(sub(a.o, b.o))), a.o, b.o);
  const near = nearest(a, b);
  if (near && !(main && Math.abs(near.d - main_) < 1e-6)) { const exact = [a, b].every((e) => e.what === 'point' || e.kind === 'line' || e.whole); say('nearest', (exact ? '' : '≈ ') + long(near.d), near.p, near.q); }
  return { out, line, main };
}

// the smallest distance between two of them, by their triangles and lines in trees of boxes
function pieces(e) {
  if (e.what === 'point') return Float64Array.of(...e.p, ...e.p, ...e.p);
  if (e.what === 'edge') { const o = new Float64Array((e.pts.length - 1) * 9); for (let i = 0; i + 1 < e.pts.length; i++) { o.set(e.pts[i], i * 9); o.set(e.pts[i + 1], i * 9 + 3); o.set(e.pts[i + 1], i * 9 + 6); } return o; }
  const { s, now } = bodies[e.b], a = s.from[e.k] * 3, b = s.from[e.k + 1] * 3, o = new Float64Array((b - a) * 3);
  for (let i = a; i < b; i++) { const v = s.index[i] * 3; o.set(point(now, [s.pos[v] + s.lo[0], s.pos[v + 1] + s.lo[1], s.pos[v + 2] + s.lo[2]]), (i - a) * 3); }
  return o;
}
function boxes(t) {
  const ids = Uint32Array.from({ length: t.length / 9 }, (_, i) => i);
  const build = (from, to) => {
    const lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity];
    for (let i = from; i < to; i++) for (let k = 0; k < 9; k++) { const v = t[ids[i] * 9 + k], c = k % 3; if (v < lo[c]) lo[c] = v; if (v > hi[c]) hi[c] = v; }
    const n = { lo, hi, from, to };
    if (to - from > 4) {
      const s = sub(hi, lo), c = s[0] >= s[1] && s[0] >= s[2] ? 0 : s[1] >= s[2] ? 1 : 2, mid = (from + to) >> 1;
      ids.subarray(from, to).sort((i, j) => t[i * 9 + c] + t[i * 9 + 3 + c] + t[i * 9 + 6 + c] - t[j * 9 + c] - t[j * 9 + 3 + c] - t[j * 9 + 6 + c]);
      n.kids = [build(from, mid), build(mid, to)];
    }
    return n;
  };
  return { t, ids, root: build(0, ids.length) };
}
function toTriangle(p, a, b, c) { // the place of a triangle nearest to p
  const ab = sub(b, a), ac = sub(c, a), ap = sub(p, a), d1 = dot(ab, ap), d2 = dot(ac, ap);
  if (d1 <= 0 && d2 <= 0) return a;
  const bp = sub(p, b), d3 = dot(ab, bp), d4 = dot(ac, bp);
  if (d3 >= 0 && d4 <= d3) return b;
  const vc = d1 * d4 - d3 * d2;
  if (vc <= 0 && d1 >= 0 && d3 <= 0) return add(a, mul(ab, d1 / (d1 - d3 || 1)));
  const cp = sub(p, c), d5 = dot(ab, cp), d6 = dot(ac, cp);
  if (d6 >= 0 && d5 <= d6) return c;
  const vb = d5 * d2 - d1 * d6;
  if (vb <= 0 && d2 >= 0 && d6 <= 0) return add(a, mul(ac, d2 / (d2 - d6 || 1)));
  const va = d3 * d6 - d5 * d4;
  if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) return add(b, mul(sub(c, b), (d4 - d3) / (d4 - d3 + d5 - d6 || 1)));
  const k = 1 / (va + vb + vc);
  return add(a, add(mul(ab, vb * k), mul(ac, vc * k)));
}
function lines(p, q, r, s) { // the nearest places of two stretches
  const d = sub(q, p), e = sub(s, r), w = sub(p, r), a = dot(d, d), b = dot(e, e), f = dot(e, w);
  if (a < 1e-24) { const t = b < 1e-24 ? 0 : clamp(f / b, 0, 1); return [p, add(r, mul(e, t))]; }
  const c = dot(d, w);
  if (b < 1e-24) return [add(p, mul(d, clamp(-c / a, 0, 1))), r];
  const g = dot(d, e), n = a * b - g * g;
  let u = n > 1e-12 * a * b ? clamp((g * f - c * b) / n, 0, 1) : 0, t = (g * u + f) / b;
  if (t < 0) { t = 0; u = clamp(-c / a, 0, 1); } else if (t > 1) { t = 1; u = clamp((g - c) / a, 0, 1); }
  return [add(p, mul(d, u)), add(r, mul(e, t))];
}
function pierced(p, q, a, b, c) { // where a stretch goes through a triangle
  const n = cross(sub(b, a), sub(c, a)), x = dot(n, sub(p, a)), y = dot(n, sub(q, a));
  if (x * y > 0 || x === y) return null;
  const h = add(p, mul(sub(q, p), x / (x - y)));
  return [[a, b], [b, c], [c, a]].every(([u, v]) => dot(cross(sub(v, u), sub(h, u)), n) >= 0) ? h : null;
}
function nearest(a, b) {
  const A = boxes(pieces(a)), C = boxes(pieces(b));
  if (!A.ids.length || !C.ids.length) return null;
  const apart = (m, n) => { let d = 0; for (let i = 0; i < 3; i++) { const g = Math.max(m.lo[i] - n.hi[i], n.lo[i] - m.hi[i], 0); d += g * g; } return d; };
  const tri = (S_, i) => [0, 3, 6].map((k) => [S_.t[i * 9 + k], S_.t[i * 9 + k + 1], S_.t[i * 9 + k + 2]]);
  let best = Infinity, at_ = null;
  const take = (p, q) => { const d = sub(p, q), v = dot(d, d); if (v < best) { best = v; at_ = [p, q]; } };
  const stack = [[A.root, C.root, apart(A.root, C.root)]];
  while (stack.length && best > 0) {
    const [m, n, d] = stack.pop();
    if (d >= best) continue;
    if (!m.kids && !n.kids) {
      for (let i = m.from; i < m.to; i++) for (let j = n.from; j < n.to; j++) {
        const x = tri(A, A.ids[i]), y = tri(C, C.ids[j]);
        for (let k = 0; k < 3; k++) {
          take(x[k], toTriangle(x[k], ...y)); take(toTriangle(y[k], ...x), y[k]);
          for (let l = 0; l < 3; l++) take(...lines(x[k], x[(k + 1) % 3], y[l], y[(l + 1) % 3]));
          const h = pierced(x[k], x[(k + 1) % 3], ...y) || pierced(y[k], y[(k + 1) % 3], ...x);
          if (h) take(h, h);
        }
      }
      continue;
    }
    const next = (!n.kids || (m.kids && m.to - m.from >= n.to - n.from) ? m.kids.map((k) => [k, n]) : n.kids.map((k) => [m, k])).map(([x, y]) => [x, y, apart(x, y)]);
    next.sort((x, y) => y[2] - x[2]);
    stack.push(...next);
  }
  return at_ && { d: Math.sqrt(best), p: at_[0], q: at_[1] };
}

// ---- a frame ----
function frame(now) {
  asked = false;
  const dpr = Math.min(devicePixelRatio || 1, 2), w = Math.round(canvas.clientWidth * dpr), h = Math.round(canvas.clientHeight * dpr);
  if (canvas.width !== w || canvas.height !== h) { canvas.width = w; canvas.height = h; }
  if (gl.isContextLost()) return;
  if (going) { going(now); if (going) draw(); }
  if (S.playing) play(now);
  if (stale) { load(); stale = false; }
  P = projection();
  paint(); marks(); cube();
}
function marks() {
  const out = [], tags = [], esc = (v) => v.toFixed(1);
  const all = [...S.marks, ...(S.hover ? [S.hover] : [])];
  for (const m of all) {
    if (m.what === 'edge') { const q = m.pts.map(seenAt); q.slice(1).forEach((b, i) => { if (q[i][2] > 0 && b[2] > 0) out.push(['line', { x1: q[i][0], y1: q[i][1], x2: b[0], y2: b[1] }]); }); }
    if (m.what === 'point') { const q = seenAt(m.p); if (q[2] > 0) out.push(['circle', { cx: q[0], cy: q[1], r: 5 }]); }
  }
  if (S.result && S.result.line) {
    const [a, b] = S.result.line.map(seenAt);
    if (a[2] > 0 && b[2] > 0) {
      out.push(['line', { x1: a[0], y1: a[1], x2: b[0], y2: b[1], 'stroke-dasharray': '5 4' }], ['circle', { cx: a[0], cy: a[1], r: 4 }], ['circle', { cx: b[0], cy: b[1], r: 4 }]);
      tags.push([(a[0] + b[0]) / 2, (a[1] + b[1]) / 2 - 16, S.result.main]);
    }
  }
  $('over').replaceChildren(...out.map(([t, v]) => { const e = document.createElementNS('http://www.w3.org/2000/svg', t); for (const k in v) e.setAttribute(k, typeof v[k] === 'number' ? esc(v[k]) : v[k]); return e; }));
  $('tags').replaceChildren(...tags.map(([x, y, t]) => { const e = make('div', { textContent: t }); e.style.left = esc(x) + 'px'; e.style.top = esc(y) + 'px'; return e; }));
}

// ---- the cube that shows the sides ----
const SIDES = [['front', [0, -1, 0], [0, 0, 1], -90, 0], ['back', [0, 1, 0], [0, 0, 1], 90, 0], ['right', [1, 0, 0], [0, 0, 1], 0, 0], ['left', [-1, 0, 0], [0, 0, 1], 180, 0], ['top', [0, 0, 1], [0, 1, 0], -90, 90], ['bottom', [0, 0, -1], [0, -1, 0], -90, -90]];
function cubeFaces() {
  const half = $('cube').clientWidth / 2, css = (v) => [v[0], -v[1], v[2]];
  $('box').replaceChildren(...SIDES.map(([k, n, u, yaw, pitch]) => {
    const r = css(cross(u, n)), d = css(mul(u, -1)), o = css(n), e = make('button', { textContent: T(k), onclick: () => look(yaw * Math.PI / 180, pitch * Math.PI / 180) });
    e.style.transform = `matrix3d(${[...r, 0, ...d, 0, ...o, 0, ...mul(o, half), 1].join()})`;
    return e;
  }));
}
function cube() {
  const { r, u, d } = P, col = (i, s) => [r[i] * s, -u[i] * s, d[i] * s, 0].map((v) => v.toFixed(5));
  $('box').style.transform = `matrix3d(${[...col(0, 1), ...col(1, -1), ...col(2, 1), 0, 0, 0, 1].join()})`;
}

// ---- playing ----
function play(now) {
  const p = S.playing;
  p.last ??= now;
  const dt = Math.min((now - p.last) / 1000, 0.1);
  p.last = now;
  if (p.what === 'motion') {
    S.time += dt;
    if (S.time >= M.seconds) { if (S.loop) S.time %= M.seconds; else { S.time = M.seconds; S.playing = null; } }
  } else {
    S.apart += p.by * dt * Math.max(1.1, H.apart.length / 9);
    if (p.by < 0 ? S.apart <= 0 : S.apart >= H.apart.length) { S.apart = clamp(S.apart, 0, H.apart.length); S.playing = null; }
  }
  stale = true; sliders(); draw();
}
function start(what) {
  if (S.playing && S.playing.what === what) S.playing = null;
  else if (what === 'motion') { if (S.time >= M.seconds) S.time = 0; S.playing = { what }; forget(); }
  else {
    S.playing = { what, by: S.apart >= H.apart.length ? -1 : 1 }; forget();
    // (from as far as shows all of it when it is apart)
    if (S.playing.by > 0) { const was = S.apart; S.apart = H.apart.length; placeAll(); const to = fitted(seenBox()); S.apart = was; placeAll(); if (to.dist > cam.dist) go(to, 1500); }
  }
  sliders(); draw();
}

// ---- the tree ----
const ICONS = {
  tree: 'M4 6h3M4 12h3M4 18h3M10 6h10M10 12h10M10 18h10', fit: 'M4 9V4h5M15 4h5v5M20 15v5h-5M9 20H4v-5M9 9h6v6H9z', iso: 'M12 3l8 4.5v9L12 21l-8-4.5v-9zM12 12l8-4.5M12 12v9M12 12L4 7.5',
  persp: 'M8 6h8l4 12H4zM6 12h12M12 6v12', edges: 'M5 8l7-4 7 4v8l-7 4-7-4zM5 8l7 4 7-4M12 12v8', section: 'M4 20V9l6-5h10v11l-6 5zM4 9h10v11M14 9l6-5M7 12l4 4M7 16l2 2M9 11l4 4',
  measure: 'M3 16L16 3l5 5L8 21zM7 12l2 2M10 9l3 3M13 6l2 2', apart: 'M12 2v5M12 17v5M9.5 4.5L12 2l2.500 2.500M9.500 19.500L12 22l2.500-2.500M5 10h14v4H5z', motion: 'M12 8a4 4 0 100 8 4 4 0 000-8zM12 2v3M12 19v3M2 12h3M19 12h3M5 5l2 2M17 17l2 2M19 5l-2 2M7 17l-2 2',
  theme: 'M12 3a9 9 0 100 18zM12 3a9 9 0 010 18', full: 'M4 9V4h5M20 9V4h-5M4 15v5h5M20 15v5h-5', picture: 'M4 7h4l2-3h4l2 3h4v12H4zM12 9.500a3.500 3.500 0 100 7 3.500 3.500 0 000-7z',
  twist: 'M9 6l6 6-6 6', eye: 'M2 12s4-6.500 10-6.500S22 12 22 12s-4 6.500-10 6.500S2 12 2 12zM12 9a3 3 0 100 6 3 3 0 000-6z', off: 'M4 4l16 16M9 6a11 11 0 013-.5C18 5.500 22 12 22 12a18 18 0 01-3 3.600M6 8a18 18 0 00-4 4s4 6.500 10 6.500a10 10 0 004-.8',
  play: 'M7 4l13 8-13 8z', pause: 'M7 4v16M17 4v16', loop: 'M17 2l4 4-4 4M3 12V9a3 3 0 013-3h15M7 22l-4-4 4-4M21 12v3a3 3 0 01-3 3H3', flip: 'M12 3v18M8 7l-5 5 5 5zM16 7l5 5-5 5z',
};
const icon = (k) => { const s = document.createElementNS('http://www.w3.org/2000/svg', 'svg'), p = document.createElementNS('http://www.w3.org/2000/svg', 'path'); s.setAttribute('viewBox', '0 0 24 24'); p.setAttribute('d', ICONS[k]); s.append(p); return s; };
const tool = (k, name, run, on) => { const b = make('button', { className: 'tool', title: T(name), onclick: run }, icon(k)); b.setAttribute('aria-label', T(name)); if (on != null) b.setAttribute('aria-pressed', on); return b; };
const comps = H.comps.map((c, i) => ({ ...c, i, kids: [], own: [] })), tops = [];
comps.forEach((c) => (c.in == null ? tops : comps[c.in].kids).push(c));
const loose = [];
bodies.forEach((b) => (b.in == null ? loose : comps[b.in].own).push(b));
const all = (c) => { const o = c.own.map((b) => b.i); c.kids.forEach((k) => o.push(...all(k))); return o; };
comps.forEach((c) => (c.all = all(c)));
const open = new Set();
function row(item, ids, deep, twist) {
  const some = ids.some((i) => bodies[i].shown), on = S.picked && ids.every((i) => S.picked.has(i));
  const e = make('div', { className: 'row' + (on ? ' on' : '') + (some ? '' : ' off') });
  e.style.paddingLeft = deep * 16 + 'px';
  const t = make('button', { className: 'twist' + (twist == null ? ' none' : twist ? ' open' : ''), ariaLabel: '›' }, icon('twist'));
  t.onclick = (ev) => { ev.stopPropagation(); open.has(item) ? open.delete(item) : open.add(item); tree(); };
  const name = make('span', { className: 'name', textContent: item.name, title: item.name }), parts = [t];
  if (ids.length === 1 && !item.all) { const d = make('span', { className: 'dot' }); d.style.background = `rgb(${item.tint.map((c) => Math.round(c * 255))})`; parts.push(d); }
  const eye = make('button', { title: T('eye'), ariaLabel: T('eye') }, icon(some ? 'eye' : 'off'));
  eye.onclick = (ev) => { ev.stopPropagation(); ids.forEach((i) => (bodies[i].shown = !some)); forget(); changed(); };
  e.append(...parts, name, eye);
  e.onclick = (ev) => select(ids, ev.ctrlKey || ev.metaKey || ev.shiftKey);
  e.ondblclick = () => go(fitted(boxOf(ids.map((i) => bodies[i]), (b) => b.now)));
  return e;
}
function tree() {
  const out = [], want = $('find').value.trim().toLocaleLowerCase(), MOST = 2000;
  const body = (b, deep) => out.length < MOST && out.push(row(b, [b.i], deep));
  const comp = (c, deep) => {
    if (out.length >= MOST) return;
    // (a component that is one body is that body)
    if (!c.kids.length && c.own.length === 1) return out.push(row({ ...c.own[0], name: c.name || c.own[0].name }, c.all, deep));
    out.push(row(c, c.all, deep, open.has(c)));
    if (open.has(c)) { c.kids.forEach((k) => comp(k, deep + 1)); c.own.forEach((b) => body(b, deep + 1)); }
  };
  if (want) bodies.filter((b) => (b.name + ' ' + (b.in == null ? '' : comps[b.in].name)).toLocaleLowerCase().includes(want)).forEach((b) => body(b, 0));
  else { tops.forEach((c) => comp(c, 0)); loose.forEach((b) => body(b, 0)); }
  $('list').replaceChildren(...out);
}
function select(ids, more) {
  const now = new Set(more && S.picked ? S.picked : []), had = ids.every((i) => now.has(i));
  ids.forEach((i) => (had ? now.delete(i) : now.add(i)));
  S.picked = now.size ? now : null;
  changed();
}
function changed() { tree(); panel(); draw(true); }
function table(rows) { return make('table', {}, make('tbody', {}, ...rows.map(([a, b]) => make('tr', {}, make('td', { textContent: a }), make('td', { textContent: b }))))); }
function panel() {
  const p = $('facts'), ids = S.picked && [...S.picked];
  const hidden = bodies.some((b) => !b.shown), every = make('button', { className: 'plain', textContent: T('all'), onclick: () => { bodies.forEach((b) => (b.shown = true)); changed(); } });
  p.hidden = !ids || S.tool === 'measure';
  if (p.hidden) return p.replaceChildren();
  const list = ids.map((i) => bodies[i]), one = list.length === 1 ? list[0] : null, rows = [];
  const comp = !one && comps.find((c) => c.all.length === ids.length && c.all.every((i) => S.picked.has(i)));
  if (one && one.card) one.card.forEach(([k, v]) => rows.push([T(k), v]));
  if (!one) rows.push([T('bodies'), String(list.length)]);
  const [lo, hi] = boxOf(list), d = sub(hi, lo);
  rows.push([T('size'), d.map((v) => (S.inches ? tidy(v / 25.4, 3) : tidy(v, 2))).join(' × ') + (S.inches ? ' in' : ' mm')]);
  const sum = (k) => (list.every((b) => b[k] != null) ? list.reduce((s, b) => s + b[k], 0) : null);
  if (H.masses) {
    if (one && one.material) rows.push([T('material'), one.material]);
    if (sum('mass') != null) rows.push([T('mass'), weight(sum('mass'))]);
    if (sum('volume') != null) rows.push([T('volume'), cubic(sum('volume'))]);
    if (sum('area')) rows.push([T('area'), wide(sum('area'))]);
  }
  const act = (k, run) => make('button', { className: 'plain', textContent: T(k), onclick: run });
  p.replaceChildren(make('h2', { textContent: one ? one.name : comp ? comp.name : T('bodies') }), table(rows), make('div', { className: 'acts' },
    act('near', () => go(fitted(boxOf(list, (b) => b.now)))), act('hide', () => { list.forEach((b) => (b.shown = false)); S.picked = null; changed(); }),
    act('only', () => { bodies.forEach((b) => (b.shown = S.picked.has(b.i))); changed(); }), ...(hidden ? [every] : [])));
}

// ---- the tools and their cards ----
const cards = new Set();
function forget() { S.marks = []; S.hover = null; S.result = null; }
function toggle(k) {
  const on = !cards.has(k);
  on ? cards.add(k) : cards.delete(k);
  if (k === 'section') S.section = on ? { axis: 0, at: (reach[0][0] + reach[1][0]) / 2, flip: false } : null;
  if (k === 'measure') {
    S.tool = on ? 'measure' : null; forget();
    // (between parts taken apart there is nothing to measure)
    if (on && S.apart > 0) { S.apart = 0; cards.delete('apart'); }
  }
  if (k === 'apart' && on) { if (cards.delete('measure')) S.tool = null; forget(); S.playing = null; start('apart'); }
  if (k === 'apart' && !on) { S.apart = 0; if (S.playing && S.playing.what === 'apart') S.playing = null; }
  if (k === 'motion' && !on) { S.time = 0; S.playing = null; forget(); }
  tools(); changed();
}
let sliders = () => {};
function tools() {
  const press = (k, name = k) => tool(k, name, () => toggle(k), cards.has(k)), bar = [
    tool('fit', 'fit', () => fit()), tool('iso', 'iso', () => look(-Math.PI / 4, Math.PI / 6)),
    tool('persp', 'persp', () => { cam.ortho = !cam.ortho; tools(); draw(); }, !cam.ortho), tool('edges', 'edges', () => { S.edges = !S.edges; tools(); draw(); }, S.edges), make('hr'), press('section')];
  if (H.facts) bar.push(press('measure'));
  if (H.apart.length) bar.push(press('apart'));
  if (M) bar.push(press('motion'));
  bar.push(make('hr'), tool('picture', 'picture', shot), tool('theme', 'theme', () => { S.dark = !S.dark; kept.set('dark', S.dark ? 'yes' : 'no'); dressPage(); }));
  if (document.fullscreenEnabled) bar.push(tool('full', 'full', () => (document.fullscreenElement ? document.exitFullscreen() : document.documentElement.requestFullscreen())));
  const word = (text, name, run) => { const b = make('button', { textContent: text, title: T(name), onclick: run }); b.setAttribute('aria-label', T(name)); return b; };
  bar.push(word(S.inches ? 'in' : 'mm', 'units', () => { S.inches = !S.inches; kept.set('inches', S.inches ? 'yes' : 'no'); retell(); }), word(turkish ? 'TR' : 'EN', 'lang', () => { turkish = !turkish; kept.set('lang', turkish ? 'tr' : 'en'); retell(); }));
  $('tools').replaceChildren(...bar);
  const put = [], moves = [], slide = (max, get, set, say) => {
    const r = make('input', { type: 'range', min: 0, max: 1000, step: 'any' }), o = make('output');
    const tell = () => { r.value = get() / max * 1000; o.textContent = say(); };
    r.oninput = () => { set(r.value / 1000 * max); o.textContent = say(); draw(true); };
    moves.push(tell); tell();
    return [r, o];
  };
  const player = (k) => { const b = tool('play', 'play', () => start(k)); moves.push(() => b.replaceChildren(icon(S.playing && S.playing.what === k ? 'pause' : 'play'))); return b; };
  if (cards.has('motion')) put.push(make('div', { className: 'card' }, player('motion'), ...slide(M.seconds, () => S.time, (v) => { S.time = v; S.playing = null; forget(); }, () => `${S.time.toFixed(2)} / ${tidy(M.seconds, 2)} s`), tool('loop', 'loop', () => { S.loop = !S.loop; tools(); }, !!S.loop)));
  if (cards.has('apart')) put.push(make('div', { className: 'card' }, player('apart'), ...slide(H.apart.length, () => S.apart, (v) => { S.apart = v; S.playing = null; }, () => `${Math.round(S.apart / H.apart.length * 100)} %`)));
  if (cards.has('section')) {
    const s = S.section, [lo, hi] = reach, span = hi[s.axis] - lo[s.axis];
    const way_ = ['X', 'Y', 'Z'].map((n, k) => { const b = make('button', { textContent: n, onclick: () => { s.axis = k; s.at = (reach[0][k] + reach[1][k]) / 2; tools(); draw(); } }); b.setAttribute('aria-pressed', k === s.axis); return b; });
    put.push(make('div', { className: 'card' }, ...way_, ...slide(span || 1, () => s.at - lo[s.axis], (v) => (s.at = lo[s.axis] + v), () => long(s.at)), tool('flip', 'flip', () => { s.flip = !s.flip; draw(); })));
  }
  if (cards.has('measure')) {
    const c = make('div', { className: 'card tall' }), rows = [];
    if (S.marks.length === 1) rows.push(...tellOne(S.marks[0]));
    if (S.marks.length === 2) rows.push(...S.result.out);
    c.append(rows.length ? table(rows) : make('p', { textContent: T('ask') }));
    if (rows.length) c.append(make('div', { className: 'acts' }, make('button', { className: 'plain', textContent: T('clear'), onclick: () => { forget(); tools(); draw(); } })));
    put.push(c);
  }
  $('cards').replaceChildren(...put);
  document.documentElement.style.setProperty('--foot', $('foot').offsetHeight + 'px');
  sliders = () => moves.forEach((f) => f());
  sliders();
}
function retell() {
  document.documentElement.lang = turkish ? 'tr' : 'en';
  $('find').placeholder = T('find'); $('find').setAttribute('aria-label', T('find'));
  const t = $('tree-on'); t.replaceChildren(icon('tree')); t.title = T('tree'); t.setAttribute('aria-label', T('tree')); t.setAttribute('aria-pressed', !$('tree').hidden);
  if (S.marks.length === 2) S.result = tellTwo(...S.marks);
  cubeFaces(); tools(); tree(); panel(); draw();
}
function dressPage() { document.documentElement.classList.toggle('dark', S.dark); draw(); }
function shot() {
  P = projection(); paint();
  canvas.toBlob((b) => { const a = make('a', { href: URL.createObjectURL(b), download: (H.title || 'model') + '.png' }); a.click(); setTimeout(() => URL.revokeObjectURL(a.href), 5000); });
}

// ---- hands ----
const fingers = new Map();
let drag = null, over = null;
function pivot(x, y) { const h = pick(x, y); return h ? h.p : null; }
function turnAbout(p, run) {
  if (!p) return run();
  const a = basis(), d = sub(p, cam.target), v = [dot(d, a.d), dot(d, a.r), dot(d, a.u)];
  run();
  const b = basis();
  cam.target = sub(p, add(add(mul(b.d, v[0]), mul(b.r, v[1])), mul(b.u, v[2])));
}
function pan(dx, dy) {
  const k = 2 * cam.dist * Math.tan(cam.fov / 2) / canvas.clientHeight, { r, u } = basis();
  cam.target = add(cam.target, add(mul(r, -dx * k), mul(u, dy * k)));
}
function zoom(k, x, y) {
  const [o, d] = ray(x, y), a = basis().d, p = add(o, mul(d, dot(sub(cam.target, o), a) / dot(d, a))), was = cam.dist;
  cam.dist = clamp(cam.dist * k, 1e-3, 1e8);
  cam.target = add(p, mul(sub(cam.target, p), cam.dist / was));
}
canvas.addEventListener('contextmenu', (e) => e.preventDefault());
canvas.addEventListener('pointerdown', (e) => {
  canvas.focus({ preventScroll: true }); canvas.setPointerCapture(e.pointerId); going = null;
  fingers.set(e.pointerId, [e.offsetX, e.offsetY]);
  drag = { x: e.offsetX, y: e.offsetY, moved: false, pan: e.button !== 0 || e.shiftKey, button: e.button, many: fingers.size > 1 || !!(drag && fingers.size > 1) };
  if (!drag.pan && fingers.size === 1) drag.about = pivot(e.offsetX, e.offsetY);
  S.hover = null;
});
canvas.addEventListener('pointermove', (e) => {
  const f = fingers.get(e.pointerId);
  if (!f) { over = [e.offsetX, e.offsetY]; if (S.tool === 'measure' && slow < 30) draw(), requestAnimationFrame(hovered); return; }
  const dx = e.offsetX - f[0], dy = e.offsetY - f[1];
  if (fingers.size > 1) {
    const [a, b] = [...fingers.values()], was = Math.hypot(a[0] - b[0], a[1] - b[1]);
    f[0] = e.offsetX; f[1] = e.offsetY;
    pan(dx / 2, dy / 2); zoom(was / Math.max(Math.hypot(a[0] - b[0], a[1] - b[1]), 1), (a[0] + b[0]) / 2, (a[1] + b[1]) / 2);
    drag.moved = true;
  } else {
    if (!drag.moved && Math.hypot(e.offsetX - drag.x, e.offsetY - drag.y) < 4) return;
    drag.moved = true; f[0] = e.offsetX; f[1] = e.offsetY;
    if (drag.pan) pan(dx, dy);
    else turnAbout(drag.about, () => { cam.roll = 0; cam.yaw -= dx * 0.008; cam.pitch = clamp(cam.pitch + dy * 0.008, -Math.PI / 2, Math.PI / 2); });
  }
  draw();
});
function hovered() {
  if (!over || S.tool !== 'measure' || fingers.size) return;
  const h = entity(pick(...over)), was = S.hover, same = (a, b) => a === b || (a && b && a.what === b.what && a.b === b.b && a.k === b.k && (a.what !== 'point' || len(sub(a.p, b.p)) < 1e-9));
  over = null;
  if (!same(h, was)) { S.hover = h; draw(); }
}
const up = (e) => {
  fingers.delete(e.pointerId);
  const d = drag;
  if (fingers.size) return;
  drag = null;
  if (!d || d.moved || d.many || d.button !== 0 || e.type === 'pointercancel') return;
  const hit = pick(e.offsetX, e.offsetY);
  if (S.tool === 'measure') {
    const m = entity(hit);
    if (!m) forget();
    else { S.marks = S.marks.length === 1 ? [S.marks[0], m] : [m]; S.result = S.marks.length === 2 ? tellTwo(...S.marks) : null; S.hover = null; }
    tools(); draw();
  } else if (hit) { reveal(bodies[hit.b]); select([hit.b], e.ctrlKey || e.metaKey || e.shiftKey); const on = $('list').querySelector('.on'); if (on) on.scrollIntoView({ block: 'nearest' }); }
  else if (S.picked) { S.picked = null; changed(); }
};
canvas.addEventListener('pointerup', up);
canvas.addEventListener('pointercancel', up);
canvas.addEventListener('pointerleave', () => { over = null; if (S.hover) { S.hover = null; draw(); } });
canvas.addEventListener('dblclick', (e) => { const h = S.tool !== 'measure' && pick(e.offsetX, e.offsetY); if (h) go(fitted(boxOf([bodies[h.b]], (b) => b.now))); else if (!h) fit(); });
canvas.addEventListener('wheel', (e) => { e.preventDefault(); going = null; zoom(Math.exp(clamp(e.deltaY * (e.deltaMode ? 30 : 1), -240, 240) * 0.0015), e.offsetX, e.offsetY); draw(); }, { passive: false });
function reveal(b) { for (let c = b.in; c != null; c = comps[c].in) open.add(comps[c]); }
addEventListener('keydown', (e) => {
  if (e.target.tagName === 'INPUT' && e.target.type !== 'range') return;
  if (e.ctrlKey || e.metaKey || e.altKey) return;
  const turn = (x, y) => { cam.roll = 0; cam.yaw += x; cam.pitch = clamp(cam.pitch + y, -Math.PI / 2, Math.PI / 2); draw(); }, side = (k) => look(SIDES[k][3] * Math.PI / 180, SIDES[k][4] * Math.PI / 180);
  const run = { f: () => fit(), 0: () => look(-Math.PI / 4, Math.PI / 6), 1: () => side(0), 2: () => side(4), 3: () => side(2), 4: () => side(1), 5: () => side(5), 6: () => side(3),
    Escape: () => { if (S.tool && S.marks.length) { forget(); tools(); draw(); } else if (S.tool) toggle('measure'); else if (S.picked) { S.picked = null; changed(); } } }[e.key];
  const arrows = e.target === canvas && { ArrowLeft: () => turn(0.1, 0), ArrowRight: () => turn(-0.1, 0), ArrowUp: () => turn(0, 0.1), ArrowDown: () => turn(0, -0.1), '+': () => { cam.dist /= 1.15; draw(); }, '-': () => { cam.dist *= 1.15; draw(); } }[e.key];
  if (run || arrows) { e.preventDefault(); (run || arrows)(); }
});
addEventListener('resize', () => { cubeFaces(); draw(); });
canvas.addEventListener('webglcontextlost', (e) => e.preventDefault());
canvas.addEventListener('webglcontextrestored', () => { ready(); draw(true); });
$('find').oninput = tree;
$('tree-on').onclick = () => { $('tree').hidden = !$('tree').hidden; retell(); };

// ---- begin ----
try { ready(); } catch (e) { console.error(e); return stop('nogl'); }
$('title').textContent = H.title; $('note').textContent = H.note;
$('tree').hidden = innerWidth < 900 || bodies.length < 2;
if (tops.length === 1 && !loose.length) open.add(tops[0]);
if (!H.camera) Object.assign(cam, fitted([LO, HI]));
dressPage(); retell();
frame(performance.now());
$('wait').classList.add('done');
})();
