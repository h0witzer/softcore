// Neural Deformable Optimizer (Zhou, Zhou, Cao, Macklin, Chen 2026) on any graphics card.
// The network, its energies and the dividing planes follow github.com/zhojyu/nedo, Apache-2.0;
// the planes there are adapted from Newton, Apache-2.0. Written anew for WGSL. y is up in here.

struct Sizes {
    n: u32, chunks: u32, slices: u32, comps: u32,
    tris: u32, hinges: u32, rods: u32, sewn: u32,
    tets: u32, edges: u32, faces: u32, surface: u32,
    t_tri: u32, t_hinge: u32, t_rod: u32, t_sewn: u32,
    t_tet: u32, t_at: u32, t_corner: u32, t_near: u32,
    t_link: u32, t_chunk: u32, t_slice: u32, t_comp: u32,
    t_edge: u32, t_face: u32, t_pin: u32, t_surface: u32,
    m_tri: u32, m_hinge: u32, m_rod: u32, m_sewn: u32,
    m_tet: u32, m_vert: u32, m_pin: u32, m_pose: u32,
    m_part: u32, m_node: u32, m_skin: u32, m_comp: u32,
    parts: u32, table: u32, cap_vt: u32, cap_ee: u32,
    dt: f32, damp: f32, gravity: f32, radius: f32,
    stiff: f32, reach: f32, gamma: f32, slip: f32,
    cell: f32, half_edge: f32, max_log: f32, far: f32,
    wind: vec4f,
}
@group(0) @binding(0) var<uniform> u: Sizes;
@group(0) @binding(1) var<storage, read_write> s: array<vec4f>;          // everything that moves
@group(0) @binding(2) var<storage, read> t: array<u32>;                  // what is joined to what
@group(0) @binding(3) var<storage, read> m: array<vec4f>;                // shapes, materials, parts
@group(0) @binding(4) var<storage, read> w: array<vec4<H>>;                // the network
@group(0) @binding(5) var<storage, read_write> p: array<u32>;            // what may touch
@group(0) @binding(6) var<storage, read_write> a: array<atomic<u32>>;    // counters, sums and lists
@group(0) @binding(7) var<storage, read_write> h: array<vec4<H>>;        // what the network holds of every point
@group(1) @binding(0) var<storage, read_write> todo: array<u32>;         // how much there is to do for those

// sections of s, n long each
const Z = 0u; const Y = 1u; const X0 = 2u; const V = 3u; const PV = 4u; const G = 5u; const LG = 6u; const LU = 7u;
const PROP = 8u; const PIN = 9u; const BP = 10u; const BD = 11u; const BN = 12u; const REF = 13u; const DIR = 14u; const AIM = 15u; const TOPS = 16u;
fn at(k: u32, i: u32) -> u32 { return k * u.n + i; }
fn s_scale(c: u32) -> u32 { return TOPS * u.n + c; }                      // log of the step, per piece
fn s_rms(c: u32) -> u32 { return TOPS * u.n + u.comps + c; }
fn s_sum(c: u32) -> u32 { return TOPS * u.n + 2u * u.comps + c; }         // of each slice
fn s_pool(c: u32) -> u32 { return TOPS * u.n + 2u * u.comps + u.slices + 24u * c; }
fn s_force(i: u32) -> u32 { return TOPS * u.n + 2u * u.comps + u.slices + 24u * u.chunks + i; }
// sections of a
const STEP = 0u; const NVT = 1u; const NEE = 2u; const LOST = 3u; const RUSH = 4u; const DRIFT = 5u; const HEAD = 8u;
fn a_sum(i: u32) -> u32 { return HEAD + 3u * i; }
fn a_part(i: u32) -> u32 { return HEAD + 3u * u.n + i; }
fn a_vert(h: u32) -> u32 { return HEAD + 4u * u.n + h; }
fn a_edge(h: u32) -> u32 { return HEAD + 4u * u.n + u.table + h; }
fn a_vnext(i: u32) -> u32 { return HEAD + 4u * u.n + 2u * u.table + i; }
fn a_enext(i: u32) -> u32 { return HEAD + 5u * u.n + 2u * u.table + i; }
const NONE = 0xffffffffu;
// How far all points together go in a step, from the step before. Moving everything by that much brings nothing nearer to anything.
const FINE = 1048576.0;
fn drift() -> vec3f { return vec3f(vec3i(bitcast<i32>(atomicLoad(&a[DRIFT])), bitcast<i32>(atomicLoad(&a[DRIFT + 1u])), bitcast<i32>(atomicLoad(&a[DRIFT + 2u])))) / (FINE * f32(u.n)); }

// ------------------------------------------------------------------ forces of the material
fn put(c: u32, f: vec3f) { s[s_force(c)] = vec4f(f, 0.0); }
fn cand(i: u32) -> vec3f { return s[i].xyz; }

fn triangle(i: u32) {
    let k = u.t_tri + 3u * i; let xa = cand(t[k]); let d1 = cand(t[k + 1u]) - xa; let d2 = cand(t[k + 2u]) - xa;
    let q = u.m_tri + 4u * i; let dm = m[q]; let c = m[q + 1u]; let th = m[q + 2u]; let ka = m[q + 3u].xy;   // c: area, mu, bulk, slope
    let f0 = d1 * dm.x + d2 * dm.y; let f1 = d1 * dm.z + d2 * dm.w;
    let cr = cross(f0, f1); let det = dot(cr, cr); let j = sqrt(max(det, 1e-20));
    var der = (c.z * (j - 1.0) - c.y) / (2.0 * j);
    if (det < 1e-20) { der = c.w; }
    let p0 = c.x * (c.y * f0 + 2.0 * der * cross(f1, cr)); let p1 = c.x * (c.y * f1 + 2.0 * der * cross(cr, f0));
    var g1 = p0 * dm.x + p1 * dm.z; var g2 = p0 * dm.y + p1 * dm.w;
    // the threads along the warp and the weft
    for (var n = 0u; n < 2u; n++) {
        let v = select(th.xy, th.zw, n == 1u); let l3 = v.x * d1 + v.y * d2; let l = length(l3);
        if (l > 1e-9) { let e = l - 1.0; let h = (ka[n] * select(e, 0.04 * e, e < 0.0) / l) * l3; g1 += v.x * h; g2 += v.y * h; }
    }
    // the air in front of it: it pushes back with the square of the speed across the cloth
    var air = vec3f(0.0);
    if (u.wind.w > 0.0) { let nn = cross(d1, d2); let v = (xa + (d1 + d2) / 3.0 - (s[at(X0, t[k])].xyz + s[at(X0, t[k + 1u])].xyz + s[at(X0, t[k + 2u])].xyz) / 3.0) / u.dt - u.wind.xyz; let q = dot(v, nn) / max(length(nn), 1e-12); air = (u.wind.w * abs(q) * q / 6.0) * nn; }
    put(3u * i, air - g1 - g2); put(3u * i + 1u, air + g1); put(3u * i + 2u, air + g2);
}
fn turned(n: vec3f, l: f32, g: vec3f) -> vec3f { return (g - n * dot(n, g)) / l; }
fn hinge(i: u32) {
    let k = u.t_hinge + 4u * i; let c0 = 3u * u.tris + 4u * i;
    let x0 = cand(t[k]); let x1 = cand(t[k + 1u]); let x2 = cand(t[k + 2u]); let x3 = cand(t[k + 3u]); let wt = m[u.m_hinge + i / 4u][i % 4u];
    let a1 = x2 - x0; let b1 = x3 - x0; let c1 = x3 - x1; let d1 = x2 - x1; let fi = cross(a1, b1); let se = cross(c1, d1); let e = x3 - x2;
    let al = length(fi); let bl = length(se); let el = length(e);
    if (al < 1e-9 || bl < 1e-9 || el < 1e-6) { for (var j = 0u; j < 4u; j++) { put(c0 + j, vec3f(0.0)); } return; }
    let n1 = fi / al; let n2 = se / bl; let tg = e / el; let cr = cross(n1, n2); let co = dot(n1, n2); let si = dot(tg, cr);
    let sc = wt * atan2(si, co) / (co * co + si * si); let dc = -si * sc; let ds = co * sc;
    let g1 = turned(n1, al, dc * n2 + ds * cross(n2, tg)); let g2 = turned(n2, bl, dc * n1 + ds * cross(tg, n1)); let ge = turned(tg, el, ds * cr);
    let ga = cross(b1, g1); let gb = cross(g1, a1); let gc = cross(d1, g2); let gd = cross(g2, c1);
    put(c0, -ga - gb); put(c0 + 1u, -gc - gd); put(c0 + 2u, ga + gd - ge); put(c0 + 3u, gb + gc + ge);
}
fn rod(i: u32) {
    let k = u.t_rod + 3u * i; let c0 = 3u * u.tris + 4u * u.hinges + 3u * i; let q = m[u.m_rod + i]; let xa = cand(t[k]); let xb = cand(t[k + 1u]);       // q: length, bend, pull, length of the next
    let d = xb - xa; let n = length(d); let h = (q.z * (n - q.x) / max(n, 1e-9)) * d; var ga = -h; var gb = h; var gc = vec3f(0.0);
    if (t[k + 2u] != NONE) { let b = (2.0 * q.y / (q.x + q.w)) * ((cand(t[k + 2u]) - xb) / q.w - d / q.x); ga += b / q.x; gb -= b * (1.0 / q.x + 1.0 / q.w); gc = b / q.w; }
    put(c0, ga); put(c0 + 1u, gb); put(c0 + 2u, gc);
}
fn sew(i: u32) {                      // three points of the cloth and four of a batten, whose shares of the seam add up to nothing
    let k = u.t_sewn + 7u * i; let c0 = 3u * u.tris + 4u * u.hinges + 3u * u.rods + 7u * i; let q = m[u.m_sewn + 2u * i]; let r = m[u.m_sewn + 2u * i + 1u]; var d = vec3f(0.0);
    for (var j = 0u; j < 4u; j++) { d += q[j] * cand(t[k + j]); if (j < 3u) { d += r[j] * cand(t[k + 4u + j]); } }
    let h = r.w * d; for (var j = 0u; j < 4u; j++) { put(c0 + j, q[j] * h); if (j < 3u) { put(c0 + 4u + j, r[j] * h); } }
}
fn tet(i: u32) {
    let k = u.t_tet + 4u * i; let c0 = 3u * u.tris + 4u * u.hinges + 3u * u.rods + 7u * u.sewn + 4u * i; let q = u.m_tet + 3u * i;
    let xa = cand(t[k]); let d = mat3x3f(m[q].xyz, m[q + 1u].xyz, m[q + 2u].xyz); let vol = m[q].w; let mu = m[q + 1u].w; let lam = m[q + 2u].w;
    let f = mat3x3f(cand(t[k + 1u]) - xa, cand(t[k + 2u]) - xa, cand(t[k + 3u]) - xa) * d;
    let n0 = cross(f[1], f[2]); let n1 = cross(f[2], f[0]); let n2 = cross(f[0], f[1]); let pr = lam * (dot(f[0], n0) - 1.0 - mu / lam);
    let h = vol * mat3x3f(mu * f[0] + pr * n0, mu * f[1] + pr * n1, mu * f[2] + pr * n2) * transpose(d);
    put(c0, -h[0] - h[1] - h[2]); put(c0 + 1u, h[0]); put(c0 + 2u, h[1]); put(c0 + 3u, h[2]);
}
@compute @workgroup_size(64) fn elements(@builtin(global_invocation_id) id: vec3u) {
    var i = id.x;
    if (i < u.tris) { triangle(i); return; } i -= u.tris;
    if (i < u.hinges) { hinge(i); return; } i -= u.hinges;
    if (i < u.rods) { rod(i); return; } i -= u.rods;
    if (i < u.sewn) { sew(i); return; } i -= u.sewn;
    if (i < u.tets) { tet(i); }
}

// ------------------------------------------------------------------ touching
fn pressed(gap: f32) -> f32 { let d = max(u.radius - gap, 0.0); return u.stiff * (d / u.radius) * d; }
fn rubbing(rel: vec3f, n: vec3f, load: f32) -> vec3f {
    let tg = rel - dot(rel, n) * n; let d = length(tg); let eps = u.slip * u.dt;
    if (d <= 0.0) { return vec3f(0.0); }
    var der = load; if (d < eps) { let r = d / eps; der = load * r * (2.0 - r); }
    let g = (der / d) * tg; return g - dot(g, n) * n;
}
fn sum_scale() -> f32 { return 134217728.0 / (u.stiff * u.radius); }      // whole numbers, so that the order they come in does not matter
fn add_force(i: u32, f: vec3f) {
    let k = a_sum(i); let q = vec3i(round(f * sum_scale()));
    atomicAdd(&a[k], bitcast<u32>(q.x)); atomicAdd(&a[k + 1u], bitcast<u32>(q.y)); atomicAdd(&a[k + 2u], bitcast<u32>(q.z));
}
struct Close { at: vec3f, b: vec3f }
fn close_tri(a0: vec3f, b0: vec3f, c0: vec3f, q: vec3f) -> Close {
    let ab = b0 - a0; let ac = c0 - a0; let n = cross(ab, ac); let l = dot(n, n);
    if (l > 0.0) {
        let v = dot(cross(q - a0, ac), n) / l; let k = dot(cross(ab, q - a0), n) / l; let h = 1.0 - v - k;
        if (min(h, min(v, k)) >= 0.0) { return Close(a0 + v * ab + k * ac, vec3f(h, v, k)); }
    }
    var c = array<vec3f, 3>(a0, b0, c0); var o = Close(a0, vec3f(1.0, 0.0, 0.0)); var best = dot(q - a0, q - a0);
    for (var i = 0u; i < 3u; i++) {
        let j = (i + 1u) % 3u; let e = c[j] - c[i]; let e2 = dot(e, e);
        if (e2 > 0.0) { let k = clamp(dot(q - c[i], e) / e2, 0.0, 1.0); let y = c[i] + k * e; let d = dot(q - y, q - y);
            if (d < best) { best = d; var b = vec3f(0.0); b[i] = 1.0 - k; b[j] = k; o = Close(y, b); } }
    }
    return o;
}
fn close_edges(a0: vec3f, a1: vec3f, b0: vec3f, b1: vec3f) -> vec2f {
    let d1 = a1 - a0; let d2 = b1 - b0; let r = a0 - b0; let aa = dot(d1, d1); let e = dot(d2, d2); let f = dot(d2, r);
    if (aa <= 1e-18 && e <= 1e-18) { return vec2f(0.0); }
    if (aa <= 1e-18) { return vec2f(0.0, clamp(f / e, 0.0, 1.0)); }
    let c = dot(d1, r); if (e <= 1e-18) { return vec2f(clamp(-c / aa, 0.0, 1.0), 0.0); }
    let b = dot(d1, d2); let den = aa * e - b * b; var h = 0.0; if (den > 1e-7 * aa * e) { h = clamp((b * f - c * e) / den, 0.0, 1.0); }
    var k = (b * h + f) / e;
    if (k < 0.0) { k = 0.0; h = clamp(-c / aa, 0.0, 1.0); } else if (k > 1.0) { k = 1.0; h = clamp((b - c) / aa, 0.0, 1.0); }
    return vec2f(h, k);
}
fn meet(ids: vec4u, wt: vec4f, sep: vec3f) {
    let d = length(sep); if (d >= u.radius || d <= 1e-9) { return; }
    let n = sep / d; let load = pressed(d); var rel = vec3f(0.0); let mu = sqrt(m[u.m_vert + ids.x].y * m[u.m_vert + ids.w].y);
    for (var c = 0u; c < 4u; c++) { rel += wt[c] * (cand(ids[c]) - s[at(X0, ids[c])].xyz); }
    let f = rubbing(rel, n, mu * load) - load * n;
    for (var c = 0u; c < 4u; c++) { add_force(ids[c], wt[c] * f); }
}
fn p_vt(i: u32) -> u32 { return 2u * i; }
fn p_ee(i: u32) -> u32 { return 2u * (u.cap_vt + i); }
fn face(i: u32) -> vec3u { let k = u.t_face + 3u * i; return vec3u(t[k], t[k + 1u], t[k + 2u]); }
fn edge(i: u32) -> vec2u { let k = u.t_edge + 2u * i; return vec2u(t[k], t[k + 1u]); }
@compute @workgroup_size(64) fn press_vt(@builtin(global_invocation_id) id: vec3u) {
    if (id.x >= min(atomicLoad(&a[NVT]), u.cap_vt)) { return; }
    let k = p_vt(id.x); let v = p[k]; let f = face(p[k + 1u]); let q = cand(v); let xa = cand(f.x); let b = cand(f.y); let c = cand(f.z);
    let gap = max(max(min(xa, min(b, c)) - q, q - max(xa, max(b, c))), vec3f(0.0)); if (dot(gap, gap) >= u.radius * u.radius) { return; }
    let o = close_tri(xa, b, c, q); meet(vec4u(v, f), vec4f(1.0, -o.b), q - o.at);
}
@compute @workgroup_size(64) fn press_ee(@builtin(global_invocation_id) id: vec3u) {
    if (id.x >= min(atomicLoad(&a[NEE]), u.cap_ee)) { return; }
    let k = p_ee(id.x); let e = edge(p[k]); let f = edge(p[k + 1u]); let a0 = cand(e.x); let a1 = cand(e.y); let b0 = cand(f.x); let b1 = cand(f.y);
    let gap = max(max(min(a0, a1) - max(b0, b1), min(b0, b1) - max(a0, a1)), vec3f(0.0)); if (dot(gap, gap) >= u.radius * u.radius) { return; }
    let h = close_edges(a0, a1, b0, b1); meet(vec4u(e, f), vec4f(1.0 - h.x, h.x, h.y - 1.0, -h.y), mix(a0, a1, h.x) - mix(b0, b1, h.y));
}

// ------------------------------------------------------------------ all forces on a point, and how large they are
var<workgroup> sq: array<f32, 64>;
@compute @workgroup_size(64) fn gather(@builtin(workgroup_id) wg: vec3u, @builtin(local_invocation_index) l: u32) {
    let sl = u.t_slice + 2u * wg.x; let first = t[sl]; let count = t[sl + 1u]; sq[l] = 0.0;
    if (l < count) {
        let i = first + l; let z = s[i].xyz; let mat = m[u.m_vert + i]; var g = mat.x * (z - s[at(Y, i)].xyz) / (u.dt * u.dt); g.y += u.gravity * mat.x;
        let bn = s[at(BN, i)];
        if (bn.w > 0.0) { let load = pressed(dot(z - s[at(BP, i)].xyz, bn.xyz)); if (load > 0.0) { g += rubbing(z - s[at(X0, i)].xyz - s[at(BD, i)].xyz, bn.xyz, bn.w * load) - load * bn.xyz; } }
        for (var k = t[u.t_at + i]; k < t[u.t_at + i + 1u]; k++) { g += s[s_force(t[u.t_corner + k])].xyz; }
        let k = a_sum(i); let f = vec3i(bitcast<i32>(atomicLoad(&a[k])), bitcast<i32>(atomicLoad(&a[k + 1u])), bitcast<i32>(atomicLoad(&a[k + 2u])));
        g += vec3f(f) / sum_scale();
        atomicStore(&a[k], 0u); atomicStore(&a[k + 1u], 0u); atomicStore(&a[k + 2u], 0u);
        if (t[u.t_pin + i] != NONE) { g = vec3f(0.0); }
        s[at(G, i)] = vec4f(g, 0.0); sq[l] = dot(g, g);
    }
    workgroupBarrier();
    if (l < 8u) { var o = 0.0; for (var k = l; k < 64u; k += 8u) { o += sq[k]; } sq[l] = o; }
    workgroupBarrier();
    if (l == 0u) { s[s_sum(wg.x)] = vec4f(sq[0] + sq[1] + sq[2] + sq[3] + sq[4] + sq[5] + sq[6] + sq[7], 0.0, 0.0, 0.0); }
}
@compute @workgroup_size(64) fn level(@builtin(workgroup_id) wg: vec3u, @builtin(local_invocation_index) l: u32) {
    let c = u.t_comp + 4u * wg.x; let first = t[c]; let count = t[c + 1u]; var o = 0.0; for (var k = l; k < count; k += 64u) { o += s[s_sum(first + k)].x; } sq[l] = o;
    workgroupBarrier();
    if (l < 8u) { var q = 0.0; for (var k = l; k < 64u; k += 8u) { q += sq[k]; } sq[l] = q; }
    workgroupBarrier();
    if (l == 0u) { let q = sq[0] + sq[1] + sq[2] + sq[3] + sq[4] + sq[5] + sq[6] + sq[7]; s[s_rms(wg.x)] = vec4f(max(sqrt(q * m[u.m_comp + wg.x].x), 1e-30), 0.0, 0.0, 0.0); }
}

// ------------------------------------------------------------------ the network, ROWS points at a time
// H is a number of 16 bits where the card has them, else of 32; ROWS is what fits into the card's shared memory. Both are set above this text.
alias H4 = vec4<H>;
alias H44 = mat4x4<H>;
const T = 128u;                                   // threads, and how many rows one of them works on at once
const B = 8u;
var<workgroup> xa: array<H4, 24u * ROWS>;
var<workgroup> xb: array<H4, 24u * ROWS>;
var<workgroup> hid: array<H4, 96u * ROWS>;
var<workgroup> st: array<vec2f, ROWS>;
// where each layer starts in w, in vec4: a 4 x 4 block for every four numbers in and four out, then what is added
const W1 = 0u;                                    // 9 (12) -> 96
const B1 = 288u; const W2 = 312u;                 // 96 -> 96
const B2 = 2616u; const N1 = 2640u; const N1B = 2664u; const WP = 2688u;
const BPJ = 4992u; const N2 = 5016u; const N2B = 5040u; const W3 = 5064u;   // 96 -> 384
const B3 = 14280u; const W4 = 14376u;             // 384 -> 96
const B4 = 23592u; const NO = 23616u; const NOB = 23640u; const D1 = 23664u;
const BD1 = 25968u; const D2 = 25992u;            // 96 -> 3 (4)
const BD2 = 26088u; const C1 = 26089u; const BC1 = 28393u; const C2 = 28417u; const BC2 = 28513u;
fn silu(x: H4) -> H4 { return x / (H(1.0) + exp(-x)); }
fn gelu(y: H4) -> H4 {
    let x = vec4f(y); let q = abs(x) * 0.70710678; let r = 1.0 / (1.0 + 0.3275911 * q);
    let e = 1.0 - ((((1.061405429 * r - 1.453152027) * r + 1.421413741) * r - 0.284496736) * r + 0.254829592) * r * exp(-q * q); return H4(0.5 * x * (1.0 + sign(x) * e));
}
struct Eight { r: array<H4, 8> }
fn from_features(w0: u32, o: u32, grp: u32) -> Eight {
    var c: Eight; var q = w0 + 12u * o; var i = 3u * B * grp;
    for (var k = 0u; k < 3u; k++) {
        let b = H44(w[q], w[q + 1u], w[q + 2u], w[q + 3u]); q += 4u;
        c.r[0] += b * xb[i + 0u]; c.r[1] += b * xb[i + 3u]; c.r[2] += b * xb[i + 6u]; c.r[3] += b * xb[i + 9u]; c.r[4] += b * xb[i + 12u]; c.r[5] += b * xb[i + 15u]; c.r[6] += b * xb[i + 18u]; c.r[7] += b * xb[i + 21u]; i++;
    } return c;
}
fn from_a(w0: u32, o: u32, grp: u32) -> Eight {
    var c: Eight; var q = w0 + 96u * o; var i = 24u * B * grp;
    for (var k = 0u; k < 24u; k++) {
        let b = H44(w[q], w[q + 1u], w[q + 2u], w[q + 3u]); q += 4u;
        c.r[0] += b * xa[i + 0u]; c.r[1] += b * xa[i + 24u]; c.r[2] += b * xa[i + 48u]; c.r[3] += b * xa[i + 72u]; c.r[4] += b * xa[i + 96u]; c.r[5] += b * xa[i + 120u]; c.r[6] += b * xa[i + 144u]; c.r[7] += b * xa[i + 168u]; i++;
    } return c;
}
fn from_mean(w0: u32, o: u32, grp: u32) -> Eight {
    var c: Eight; var q = w0 + 96u * o; var i = 24u * B * grp;
    for (var k = 0u; k < 24u; k++) {
        let b = H44(w[q], w[q + 1u], w[q + 2u], w[q + 3u]); q += 4u;
        c.r[0] += b * hid[i + 0u]; c.r[1] += b * hid[i + 24u]; c.r[2] += b * hid[i + 48u]; c.r[3] += b * hid[i + 72u]; c.r[4] += b * hid[i + 96u]; c.r[5] += b * hid[i + 120u]; c.r[6] += b * hid[i + 144u]; c.r[7] += b * hid[i + 168u]; i++;
    } return c;
}
fn from_hid(w0: u32, o: u32, grp: u32) -> Eight {
    var c: Eight; var q = w0 + 384u * o; var i = 96u * B * grp;
    for (var k = 0u; k < 96u; k++) {
        let b = H44(w[q], w[q + 1u], w[q + 2u], w[q + 3u]); q += 4u;
        c.r[0] += b * hid[i + 0u]; c.r[1] += b * hid[i + 96u]; c.r[2] += b * hid[i + 192u]; c.r[3] += b * hid[i + 288u]; c.r[4] += b * hid[i + 384u]; c.r[5] += b * hid[i + 480u]; c.r[6] += b * hid[i + 576u]; c.r[7] += b * hid[i + 672u]; i++;
    } return c;
}
fn spread(me: vec4f, sq: vec4f) -> vec2f { let mean = dot(me, vec4f(1.0)) / 96.0; return vec2f(mean, 1.0 / sqrt(max(dot(sq, vec4f(1.0)) / 96.0 - mean * mean, 0.0) + 1e-5)); }
fn spread_a(r: u32) { var me = vec4f(0.0); var sq = vec4f(0.0); for (var k = 0u; k < 24u; k++) { let x = vec4f(xa[24u * r + k]); me += x; sq += x * x; } st[r] = spread(me, sq); }
fn spread_b(r: u32) { var me = vec4f(0.0); var sq = vec4f(0.0); for (var k = 0u; k < 24u; k++) { let x = vec4f(xb[24u * r + k]); me += x; sq += x * x; } st[r] = spread(me, sq); }
fn evened(x: H4, r: u32, scale: H4, add: H4) -> H4 { return H4((vec4f(x) - st[r].x) * st[r].y) * scale + add; }
fn soft(x: vec3f) -> vec3f { return 10.0 * tanh(clamp(x * 0.1, vec3f(-15.0), vec3f(15.0))); }
fn hold(i: u32) -> u32 { return 24u * i; }
fn view(i: u32) -> u32 { return 24u * (u.n + i); }

@compute @workgroup_size(T) fn encode(@builtin(workgroup_id) wg: vec3u, @builtin(local_invocation_index) l: u32) {
    let ch = u.t_chunk + 3u * wg.x; let first = t[ch]; let count = t[ch + 1u]; let c = t[ch + 2u];
    if (l < ROWS) {
        var g = vec3f(0.0); var lg = vec3f(0.0); var lu = vec3f(0.0);
        if (l < count) { let i = first + l; if (t[u.t_pin + i] == NONE) { let rms = s[s_rms(c)].x; g = soft(s[at(G, i)].xyz / rms); lg = soft(s[at(LG, i)].xyz / rms); lu = soft(s[at(LU, i)].xyz / max(exp(min(s[s_scale(c)].xyz, vec3f(u.max_log))), vec3f(1e-30))); } }
        xb[3u * l] = H4(vec4f(g, lg.x)); xb[3u * l + 1u] = H4(vec4f(lg.yz, lu.xy)); xb[3u * l + 2u] = H4(vec4f(lu.z, 0.0, 0.0, 0.0));
    }
    workgroupBarrier();
    for (var k = l; k < 3u * ROWS; k += T) { let o = k % 24u; let gr = B * (k / 24u); let c8 = from_features(W1, o, k / 24u); let b = w[B1 + o]; for (var r = 0u; r < B; r++) { xa[24u * (gr + r) + o] = silu(c8.r[r] + b); } }
    workgroupBarrier();
    for (var k = l; k < 3u * ROWS; k += T) { let o = k % 24u; let gr = B * (k / 24u); let c8 = from_a(W2, o, k / 24u); let b = w[B2 + o]; for (var r = 0u; r < B; r++) { xb[24u * (gr + r) + o] = c8.r[r] + b; } }
    workgroupBarrier();
    if (l < ROWS) { spread_b(l); }
    workgroupBarrier();
    for (var k = l; k < 24u * count; k += T) { let r = k / 24u; let o = k % 24u; let x = xb[k]; h[hold(first + r) + o] = x; h[view(first + r) + o] = evened(x, r, w[N1 + o], w[N1B + o]); }
}
@compute @workgroup_size(T) fn think(@builtin(workgroup_id) wg: vec3u, @builtin(local_invocation_index) l: u32) {
    let ch = u.t_chunk + 3u * wg.x; let first = t[ch]; let count = t[ch + 1u];
    for (var k = l; k < 24u * ROWS; k += T) {   // the mean over the points a point is joined to, itself included
        let r = k / 24u; let o = k % 24u; var q = vec4f(0.0);
        if (r < count) { let i = first + r; let e0 = t[u.t_near + i]; let e1 = t[u.t_near + i + 1u]; q = vec4f(h[view(i) + o]); for (var e = e0; e < e1; e++) { q += vec4f(h[view(t[u.t_link + e]) + o]); } q /= f32(e1 - e0 + 1u); }
        hid[k] = H4(q);
    }
    workgroupBarrier();
    for (var k = l; k < 3u * ROWS; k += T) { let o = k % 24u; let gr = B * (k / 24u); let c8 = from_mean(WP, o, k / 24u); let b = w[BPJ + o]; for (var r = 0u; r < B; r++) { let j = gr + r; var x = H4(0.0); if (j < count) { x = h[hold(first + j) + o] + c8.r[r] + b; h[hold(first + j) + o] = x; } xa[24u * j + o] = x; } }
    workgroupBarrier();
    if (l < ROWS) { spread_a(l); }
    workgroupBarrier();
    for (var k = l; k < 24u * ROWS; k += T) { let r = k / 24u; let o = k % 24u; xa[k] = evened(xa[k], r, w[N2 + o], w[N2B + o]); }
    workgroupBarrier();
    for (var k = l; k < 12u * ROWS; k += T) { let o = k % 96u; let gr = B * (k / 96u); let c8 = from_a(W3, o, k / 96u); let b = w[B3 + o]; for (var r = 0u; r < B; r++) { hid[96u * (gr + r) + o] = gelu(c8.r[r] + b); } }
    workgroupBarrier();
    for (var k = l; k < 3u * ROWS; k += T) { let o = k % 24u; let gr = B * (k / 24u); let c8 = from_hid(W4, o, k / 24u); let b = w[B4 + o]; for (var r = 0u; r < B; r++) { let j = gr + r; var x = H4(0.0); if (j < count) { x = h[hold(first + j) + o] + c8.r[r] + b; } xa[24u * j + o] = x; } }
    workgroupBarrier();
    if (l < ROWS) { spread_a(l); }
    workgroupBarrier();
    for (var k = l; k < 24u * ROWS; k += T) { let r = k / 24u; let o = k % 24u; xa[k] = evened(xa[k], r, w[NO + o], w[NOB + o]); }
    workgroupBarrier();
    if (l < 24u) { var q = vec4f(0.0); for (var r = 0u; r < count; r++) { q += vec4f(xa[24u * r + l]); } s[s_pool(wg.x) + l] = q; }
    for (var k = l; k < 3u * ROWS; k += T) { let o = k % 24u; let gr = B * (k / 24u); let c8 = from_a(D1, o, k / 24u); let b = w[BD1 + o]; for (var r = 0u; r < B; r++) { hid[24u * (gr + r) + o] = silu(c8.r[r] + b); } }
    workgroupBarrier();
    if (l < count) { var q = w[BD2]; for (var k = 0u; k < 24u; k++) { let j = D2 + 4u * k; q += H44(w[j], w[j + 1u], w[j + 2u], w[j + 3u]) * hid[24u * l + k]; } s[at(DIR, first + l)] = vec4f(tanh(clamp(vec3f(q.xyz), vec3f(-15.0), vec3f(15.0))), 0.0); }
}
var<workgroup> pa: array<vec4f, 192>;
fn full(j: u32) -> mat4x4f { return mat4x4f(vec4f(w[j]), vec4f(w[j + 1u]), vec4f(w[j + 2u]), vec4f(w[j + 3u])); }
@compute @workgroup_size(192) fn pace(@builtin(workgroup_id) wg: vec3u, @builtin(local_invocation_index) l: u32) {
    let c = u.t_comp + 4u * wg.x; let first = t[c + 2u]; let count = t[c + 3u]; let o = l % 24u; var q = vec4f(0.0);
    for (var k = l / 24u; k < count; k += 8u) { q += s[s_pool(first + k) + o]; } pa[l] = q;
    workgroupBarrier();
    if (l < 24u) { var r = vec4f(0.0); for (var k = 0u; k < 8u; k++) { r += pa[24u * k + l]; } pa[l] = r * m[u.m_comp + wg.x].y; }
    workgroupBarrier();
    if (l < 24u) { var r = vec4f(w[BC1 + l]); for (var k = 0u; k < 24u; k++) { r += full(C1 + 96u * l + 4u * k) * pa[k]; } pa[24u + l] = r / (1.0 + exp(-r)); }
    workgroupBarrier();
    if (l == 0u) {
        var r = vec4f(w[BC2]); for (var k = 0u; k < 24u; k++) { r += full(C2 + 4u * k) * pa[24u + k]; }
        let q2 = min(s[s_scale(wg.x)].xyz, vec3f(u.max_log)) + 2.0 * tanh(clamp(r.xyz * 0.5, vec3f(-15.0), vec3f(15.0))) - 1.0; s[s_scale(wg.x)] = vec4f(max(q2, vec3f(-20.0)), 0.0);
    }
}
const ONE = 0x3f800000u;
@compute @workgroup_size(64) fn propose(@builtin(global_invocation_id) id: vec3u) {
    let i = id.x; if (i >= u.n) { return; }
    var q = s[i].xyz + exp(s[s_scale(u32(m[u.m_vert + i].z))].xyz) * s[at(DIR, i)].xyz; if (t[u.t_pin + i] != NONE) { q = s[at(PIN, i)].xyz; }
    s[at(PROP, i)] = vec4f(q, 0.0); s[at(LG, i)] = s[at(G, i)]; atomicStore(&a[a_part(i)], ONE);
}

// ------------------------------------------------------------------ no crossing: a plane between every two that may meet
struct Plane { n: vec3f, at: vec3f, gap: f32 }
fn eps_of(x: vec3f) -> f32 { return max(1e-6, 4.7683716e-7 * max(1.0, max(abs(x.x), max(abs(x.y), abs(x.z))))); }
var<private> up: array<vec3f, 2>; var<private> un: array<vec3f, 3>; var<private> kp: u32; var<private> kn: u32;
fn certify(raw: vec3f) -> Plane {     // the points `up` on the side n points to, `un` on the other
    let l = length(raw); if (l <= 1e-9) { return Plane(vec3f(0.0), un[0], 0.0); }
    let n = raw / l; var lo = dot(n, up[0] - un[0]); if (kp > 1u) { lo = min(lo, dot(n, up[1] - un[0])); } var hi = 0.0; var su = un[0];
    for (var i = 1u; i < kn; i++) { let d = dot(n, un[i] - un[0]); if (d > hi) { hi = d; su = un[i]; } } return Plane(n, su, lo - hi);
}
fn either(raw: vec3f) -> Plane { let c = certify(raw); if (c.gap > 0.0) { return c; } return certify(-raw); }
fn better(b: Plane, raw: vec3f) -> Plane { let c = either(raw); if (c.gap > max(b.gap, 0.0)) { return c; } return b; }
fn upright(x: vec3f, y: vec3f) -> vec3f { let c = cross(x, y); let l = dot(c, c); if (l <= 1e-8 * dot(x, x) * dot(y, y)) { return vec3f(0.0); } return c / sqrt(l); }
fn on_edge(q: vec3f, x: vec3f, y: vec3f) -> vec3f { let d = y - x; let l = dot(d, d); if (l <= 1e-18) { return x; } return x + clamp(dot(q - x, d) / l, 0.0, 1.0) * d; }
fn place_plane(b: Plane, near_p: f32, near_n: f32, eps: f32) -> vec3f {
    var r = 0.5; if (b.gap >= 2.0 * eps) { let all = near_p + near_n; if (all > 0.0) { r = near_n / all; } let lo = max(0.05, eps / b.gap); r = clamp(r, lo, 1.0 - lo); } return b.at + r * b.gap * b.n;
}
fn clip(i: u32, x: vec3f, d: vec3f, n: vec3f, q: vec3f, eps: f32) {
    let s0 = dot(n, x - q) - eps; let s1 = s0 + dot(n, d); var k = 1.0;
    if (s0 < 0.0) { if (s1 < s0) { k = 0.0; } } else if (s1 < 0.0) { k = clamp(s0 / (s0 - s1) * u.gamma, 0.0, 1.0); }
    if (k < 1.0) { atomicMin(&a[a_part(i)], bitcast<u32>(k)); }
}
fn go(i: u32) -> vec3f { return s[at(PROP, i)].xyz - s[i].xyz; }
@compute @workgroup_size(64) fn clip_vt(@builtin(global_invocation_id) id: vec3u) {
    if (id.x >= min(atomicLoad(&a[NVT]), u.cap_vt)) { return; }
    let k = p_vt(id.x); let v = p[k]; let f = face(p[k + 1u]); let q = cand(v); let x = cand(f.x); let y = cand(f.y); let z = cand(f.z); let dv = go(v); let d0 = go(f.x); let d1 = go(f.y); let d2 = go(f.z);
    let far = length(dv) + max(length(d0), max(length(d1), length(d2))); let gap = max(max(min(x, min(y, z)) - q, q - max(x, max(y, z))), vec3f(0.0)); if (dot(gap, gap) > far * far * 1.2 + 1e-9) { return; }
    let eps = max(eps_of(q), eps_of(x)); up[0] = q; un[0] = x; un[1] = y; un[2] = z; kp = 1u; kn = 3u; var b = either(q - close_tri(x, y, z, q).at);
    if (b.gap < 2.0 * eps) { let n = upright(y - x, z - x); b = better(b, n); b = better(b, cross(n, y - x)); b = better(b, cross(n, z - x)); b = better(b, cross(n, z - y)); }
    if (b.gap <= 0.0) { return; }
    let n = b.n; let c = place_plane(b, max(-dot(n, dv), 0.0), max(0.0, max(dot(n, d0), max(dot(n, d1), dot(n, d2)))), eps);
    clip(v, q, dv, n, c, eps); clip(f.x, x, d0, -n, c, eps); clip(f.y, y, d1, -n, c, eps); clip(f.z, z, d2, -n, c, eps);
}
@compute @workgroup_size(64) fn clip_ee(@builtin(global_invocation_id) id: vec3u) {
    if (id.x >= min(atomicLoad(&a[NEE]), u.cap_ee)) { return; }
    let k = p_ee(id.x); let e = edge(p[k]); let f = edge(p[k + 1u]); let a0 = cand(e.x); let a1 = cand(e.y); let b0 = cand(f.x); let b1 = cand(f.y); let da0 = go(e.x); let da1 = go(e.y); let db0 = go(f.x); let db1 = go(f.y);
    let far = max(length(da0), length(da1)) + max(length(db0), length(db1)); let gap = max(max(min(a0, a1) - max(b0, b1), min(b0, b1) - max(a0, a1)), vec3f(0.0)); if (dot(gap, gap) > far * far * 1.2 + 1e-9) { return; }
    let eps = max(eps_of(a0), eps_of(b0)); up[0] = a0; up[1] = a1; un[0] = b0; un[1] = b1; kp = 2u; kn = 2u; let h = close_edges(a0, a1, b0, b1); let ax = mix(a0, a1, h.x) - mix(b0, b1, h.y); var b = either(ax);
    if (b.gap < 2.0 * eps) {
        let da = a1 - a0; let db = b1 - b0; b = better(b, upright(db, da)); b = better(b, a0 - on_edge(a0, b0, b1)); b = better(b, a1 - on_edge(a1, b0, b1)); b = better(b, on_edge(b0, a0, a1) - b0); b = better(b, on_edge(b1, a0, a1) - b1);
        if (dot(da, da) > 1e-18) { b = better(b, ax - dot(ax, da) / dot(da, da) * da); } if (dot(db, db) > 1e-18) { b = better(b, ax - dot(ax, db) / dot(db, db) * db); }
    }
    if (b.gap <= 0.0) { return; }
    let n = b.n; let c = place_plane(b, max(0.0, max(-dot(n, da0), -dot(n, da1))), max(0.0, max(dot(n, db0), dot(n, db1))), eps);
    clip(e.x, a0, da0, n, c, eps); clip(e.y, a1, da1, n, c, eps); clip(f.x, b0, db0, -n, c, eps); clip(f.y, b1, db1, -n, c, eps);
}
fn strays(x: vec3f, i: u32) -> bool { let d = x - on_edge(x, s[at(REF, i)].xyz, s[at(AIM, i)].xyz); let r = 0.5 * u.gamma * u.reach; return dot(d, d) > r * r; }
fn moved(i: u32) -> vec3f {           // as far as it may go: not through a plane, and not away from the way that was searched
    let x = s[i].xyz; let d = go(i) * bitcast<f32>(atomicLoad(&a[a_part(i)]));
    if (u.surface == 0u || t[u.t_pin + i] != NONE || !strays(x + d, i)) { return x + d; }
    var lo = 0.0; var hi = 1.0; for (var k = 0u; k < 10u; k++) { let c = 0.5 * (lo + hi); if (strays(x + c * d, i)) { hi = c; } else { lo = c; } } atomicAdd(&a[LOST], 1u); return x + lo * d;
}
@compute @workgroup_size(64) fn settle(@builtin(global_invocation_id) id: vec3u) { let i = id.x; if (i >= u.n) { return; } let z = moved(i); s[at(LU, i)] = vec4f(z - s[i].xyz, 0.0); s[i] = vec4f(z, 0.0); }
@compute @workgroup_size(64) fn settle_first(@builtin(global_invocation_id) id: vec3u) { let i = id.x; if (i >= u.n) { return; } s[i] = vec4f(moved(i), 0.0); }

// ------------------------------------------------------------------ a step: where it would go, and what lies near
fn turn(q: vec4f, v: vec3f) -> vec3f { return v + 2.0 * cross(q.xyz, cross(q.xyz, v) + q.w * v); }
fn back(q: vec4f, v: vec3f) -> vec3f { return turn(vec4f(-q.xyz, q.w), v); }
fn pose(step: u32, part: u32) -> u32 { return u.m_pose + 2u * (step * u.parts + part); }
@compute @workgroup_size(64) fn predict(@builtin(global_invocation_id) id: vec3u) {
    let i = id.x; if (i >= u.n) { return; } let step = atomicLoad(&a[STEP]);
    let x = s[i].xyz; let v = s[at(V, i)].xyz; let air = s[at(V, i)].w; s[at(X0, i)] = vec4f(x, 0.0); var y = x + u.dt * u.damp * v; var z = y; z.y -= clamp((s[at(PV, i)].y - v.y) * u.dt, 0.0, u.gravity * u.dt * u.dt);
    let pin = t[u.t_pin + i]; if (pin != NONE) { let k = pose(step + 1u, pin); y = turn(m[k], m[u.m_pin + i].xyz) + m[k + 1u].xyz; z = y; s[at(PIN, i)] = vec4f(y, 0.0); }
    s[at(Y, i)] = vec4f(y, 0.0); s[at(PROP, i)] = vec4f(z, 0.0); s[at(AIM, i)] = vec4f(z, 0.0); atomicStore(&a[a_part(i)], ONE);
    if (u.surface > 0u) { atomicMax(&a[RUSH], bitcast<u32>(length(z - x - drift()))); }
    // the nearest place on a part, at the end of the step
    var best = u.far * u.far; var hit = NONE; var bp = vec3f(0.0); var bn = vec3f(0.0); var mu = 0.0; let mat = m[u.m_vert + i];
    if (mat.w > 0.0 && pin == NONE) { for (var q = 0u; q < u.parts; q++) {
        let info = m[u.m_part + q]; let root = u32(info.x); let last = u32(info.y); if (root == last) { continue; }
        let k = pose(step + 1u, q); let l = back(m[k], z - m[k + 1u].xyz); var j = root;
        while (j < last) {
            let lo = m[u.m_node + 2u * j]; let hi = m[u.m_node + 2u * j + 1u]; let d = max(max(lo.xyz - l, l - hi.xyz), vec3f(0.0)); let skip = bitcast<u32>(lo.w); let leaf = bitcast<u32>(hi.w);
            if (dot(d, d) >= best) { j = skip; continue; }
            if (leaf != NONE) { for (var f = leaf >> 3u; f < (leaf >> 3u) + (leaf & 7u); f++) {
                let r = u.m_skin + 9u * f; let c = close_tri(m[r].xyz, m[r + 1u].xyz, m[r + 2u].xyz, l); let e = l - c.at; let dd = dot(e, e);
                if (dd < best) {
                    best = dd; hit = q; bp = c.at; mu = info.z; let zero = c.b <= vec3f(1e-6); var n = vec3f(m[r].w, m[r + 1u].w, m[r + 2u].w);     // on a face, an edge or a corner
                    if (zero.x && zero.y) { n = m[r + 5u].xyz; } else if (zero.y && zero.z) { n = m[r + 3u].xyz; } else if (zero.x && zero.z) { n = m[r + 4u].xyz; } else if (zero.z) { n = m[r + 6u].xyz; } else if (zero.x) { n = m[r + 7u].xyz; } else if (zero.y) { n = m[r + 8u].xyz; }
                    let len = sqrt(dd); bn = n; if (len > 1e-7) { bn = select(-e, e, dot(e, n) >= 0.0) / len; }
                } } }
            j += 1u;
        } } }
    if (hit == NONE) { s[at(BN, i)] = vec4f(0.0); return; }
    let k1 = pose(step + 1u, hit); let k0 = pose(step, hit); let q1 = turn(m[k1], bp) + m[k1 + 1u].xyz; s[at(BP, i)] = vec4f(q1, 0.0); s[at(BD, i)] = vec4f(q1 - turn(m[k0], bp) - m[k0 + 1u].xyz, 0.0); s[at(BN, i)] = vec4f(turn(m[k1], bn), sqrt(mu * mat.y));
}
@compute @workgroup_size(64) fn finish(@builtin(global_invocation_id) id: vec3u) {
    let i = id.x; if (i == 0u) { atomicAdd(&a[STEP], 1u); } if (i >= u.n) { return; } let v = s[at(V, i)]; s[at(PV, i)] = vec4f(v.xyz, 0.0); let d = s[i].xyz - s[at(X0, i)].xyz; s[at(V, i)] = vec4f(d / u.dt, 0.0);
    if (u.surface > 0u) { let q = vec3i(round(d * FINE)); atomicAdd(&a[DRIFT], bitcast<u32>(q.x)); atomicAdd(&a[DRIFT + 1u], bitcast<u32>(q.y)); atomicAdd(&a[DRIFT + 2u], bitcast<u32>(q.z)); }
}
fn cell_of(x: vec3f) -> vec3i { return vec3i(floor(x / u.cell)); }
fn hash(c: vec3i) -> u32 { return (u32(c.x) * 73856093u ^ u32(c.y) * 19349663u ^ u32(c.z) * 83492791u) & (u.table - 1u); }
@compute @workgroup_size(256) fn clear(@builtin(global_invocation_id) id: vec3u) { if (id.x < 2u * u.table) { atomicStore(&a[a_vert(id.x)], NONE); } if (id.x == 0u) { atomicStore(&a[NVT], 0u); atomicStore(&a[NEE], 0u); } }
@compute @workgroup_size(64) fn shift(@builtin(global_invocation_id) id: vec3u) { let i = id.x; if (i >= u.n) { return; } let x = s[i].xyz + drift(); s[i] = vec4f(x, 0.0); s[at(REF, i)] = vec4f(x, 0.0); }
@compute @workgroup_size(64) fn insert(@builtin(global_invocation_id) id: vec3u) {
    if (id.x < u.surface) { let v = t[u.t_surface + id.x]; let h = a_vert(hash(cell_of(cand(v)))); atomicStore(&a[a_vnext(v)], atomicExchange(&a[h], v)); }
    if (id.x < u.edges) { let e = edge(id.x); let h = a_edge(hash(cell_of(0.5 * (cand(e.x) + cand(e.y))))); atomicStore(&a[a_enext(id.x)], atomicExchange(&a[h], id.x)); }
}
fn same(x: vec3i, y: vec3f) -> bool { return all(x == cell_of(y)); }        // two cells may share a place in the table
fn rush() -> f32 { return bitcast<f32>(atomicLoad(&a[RUSH])); }
fn upto(lo: vec3i, hi: vec3i) -> vec3i { if (any(hi > lo + 7)) { atomicAdd(&a[LOST], 65536u); } return min(hi, lo + 7); }
// Two pieces may come together in this step if they are nearer than the reach and what both of them go.
@compute @workgroup_size(64) fn search_vt(@builtin(global_invocation_id) id: vec3u) {
    if (id.x >= u.faces) { return; } let f = face(id.x); let x = cand(f.x); let y = cand(f.y); let z = cand(f.z); let own = u.reach + max(length(go(f.x)), max(length(go(f.y)), length(go(f.z)))); let far = own + rush();
    let lo = cell_of(min(x, min(y, z)) - far); let hi = upto(lo, cell_of(max(x, max(y, z)) + far));
    for (var i = lo.x; i <= hi.x; i++) { for (var j = lo.y; j <= hi.y; j++) { for (var k = lo.z; k <= hi.z; k++) { let c = vec3i(i, j, k); var v = atomicLoad(&a[a_vert(hash(c))]);
        while (v != NONE) { let q = cand(v);
            if (v != f.x && v != f.y && v != f.z && same(c, q)) { let d = q - close_tri(x, y, z, q).at; let r = own + length(go(v)); if (dot(d, d) < r * r) { let n = atomicAdd(&a[NVT], 1u); if (n < u.cap_vt) { p[p_vt(n)] = v; p[p_vt(n) + 1u] = id.x; } } }
            v = atomicLoad(&a[a_vnext(v)]); } } } }
}
@compute @workgroup_size(64) fn search_ee(@builtin(global_invocation_id) id: vec3u) {
    if (id.x >= u.edges) { return; } let e = edge(id.x); let x = cand(e.x); let y = cand(e.y); let own = u.reach + max(length(go(e.x)), length(go(e.y))); let far = own + rush() + u.half_edge; let lo = cell_of(min(x, y) - far); let hi = upto(lo, cell_of(max(x, y) + far));
    for (var i = lo.x; i <= hi.x; i++) { for (var j = lo.y; j <= hi.y; j++) { for (var k = lo.z; k <= hi.z; k++) { let c = vec3i(i, j, k); var o = atomicLoad(&a[a_edge(hash(c))]);
        while (o != NONE) { if (o > id.x) { let f = edge(o); let b0 = cand(f.x); let b1 = cand(f.y);
            if (all(vec2(f.x, f.x) != e) && all(vec2(f.y, f.y) != e) && same(c, 0.5 * (b0 + b1))) { let h = close_edges(x, y, b0, b1); let d = mix(x, y, h.x) - mix(b0, b1, h.y); let r = own + max(length(go(f.x)), length(go(f.y))); if (dot(d, d) < r * r) { let n = atomicAdd(&a[NEE], 1u); if (n < u.cap_ee) { p[p_ee(n)] = id.x; p[p_ee(n) + 1u] = o; } } } }
            o = atomicLoad(&a[a_enext(o)]); } } } }
}
@compute @workgroup_size(1) fn plan() {
    let nv = atomicLoad(&a[NVT]); let ne = atomicLoad(&a[NEE]); if (nv > u.cap_vt || ne > u.cap_ee) { atomicAdd(&a[LOST], 65536u); }
    todo[0] = (min(nv, u.cap_vt) + 63u) / 64u; todo[1] = 1u; todo[2] = 1u; todo[3] = (min(ne, u.cap_ee) + 63u) / 64u; todo[4] = 1u; todo[5] = 1u;
    atomicStore(&a[RUSH], 0u); atomicStore(&a[DRIFT], 0u); atomicStore(&a[DRIFT + 1u], 0u); atomicStore(&a[DRIFT + 2u], 0u);
}
