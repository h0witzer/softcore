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
    dt: f32, damp: f32, heavy: f32, radius: f32,
    stiff: f32, reach: f32, gamma: f32, slip: f32,
    cell: f32, half_edge: f32, max_log: f32, far: f32,
    wind: vec4f, down: vec4f,                                             // gravity, m/s²; heavy is how much
    block: f32, corners: u32, loss: f32, free_: u32,
}
@group(0) @binding(0) var<uniform> u: Sizes;
@group(0) @binding(1) var<storage, read_write> s: array<vec4f>;          // everything that moves
@group(0) @binding(2) var<storage, read> t: array<u32>;                  // what is joined to what
@group(0) @binding(3) var<storage, read> m: array<vec4f>;                // shapes, materials, parts
@group(0) @binding(4) var<storage, read> w: array<vec4<H>>;                // the network
@group(0) @binding(5) var<storage, read_write> p: array<vec4u>;          // what may touch: a point and a face, or two edges
@group(0) @binding(6) var<storage, read_write> a: array<atomic<u32>>;    // counters, sums and lists
@group(0) @binding(7) var<storage, read_write> h: array<vec4<H>>;        // what the network holds of every point

// sections of s, n long each
const Z = 0u; const Y = 1u; const X0 = 2u; const V = 3u; const RISE = 4u; const G = 5u; const LG = 6u; const LU = 7u;
const PROP = 8u; const PIN = 9u; const BP = 10u; const BD = 11u; const BN = 12u; const REF = 13u; const DIR = 14u; const AIM = 15u; const TOPS = 16u;
fn at(k: u32, i: u32) -> u32 { return k * u.n + i; }
fn s_scale(c: u32) -> u32 { return TOPS * u.n + c; }                      // log of the step, per piece
fn s_rms(c: u32) -> u32 { return TOPS * u.n + u.comps + c; }
fn s_sum(c: u32) -> u32 { return TOPS * u.n + 2u * u.comps + c; }         // of each slice
fn s_pool(c: u32) -> u32 { return TOPS * u.n + 2u * u.comps + u.slices + 24u * c; }
fn s_force(i: u32) -> u32 { return TOPS * u.n + 2u * u.comps + u.slices + 24u * u.chunks + i; }
fn s_near(i: u32) -> u32 { return s_force(u.corners) + i; }                // points, then edges by both their ends, each kind sorted by where it is
// sections of a
const STEP = 0u; const NVT = 1u; const NEE = 2u; const LOST = 3u; const RUSH = 4u; const HEAD = 8u;
fn a_sum(i: u32) -> u32 { return HEAD + 3u * i; }
fn a_part(i: u32) -> u32 { return HEAD + 3u * u.n + i; }
fn a_cell(i: u32) -> u32 { return HEAD + 4u * u.n + i; }                  // how many are in each cell: the points' cells, then the edges'
fn a_run(i: u32) -> u32 { return HEAD + 4u * u.n + 2u * u.table + i; }    // how many are before every 256 cells
const NONE = 0xffffffffu;
// What goes the same way as all around it cannot meet it. So before anything is searched, every point is carried along with
// how the points near it went in the step before: a smooth field on a coarse grid, which turns or bends space but never folds
// it. Only what a point does besides that can bring two layers together.
const FINE = 1048576.0; const SPOTS = 4096u;
fn a_spot(i: u32) -> u32 { return HEAD + 4u * u.n + 2u * u.table + 256u + 4u * i; }
fn spot(c: vec3i) -> u32 { return a_spot(((u32(c.x) * 73856093u) ^ (u32(c.y) * 19349663u) ^ (u32(c.z) * 83492791u)) & (SPOTS - 1u)); }
fn share(f: vec3f, k: vec3u) -> f32 { let w = mix(1.0 - f, f, vec3f(k)); return w.x * w.y * w.z; }
fn corner_of(k: u32) -> vec3u { return vec3u(k & 1u, (k >> 1u) & 1u, k >> 2u); }
fn carried(x: vec3f) -> vec3f {
    let g = x / u.block; let c = vec3i(floor(g)); let f = g - floor(g); var o = vec3f(0.0);
    for (var k = 0u; k < 8u; k++) { let q = corner_of(k); let s = spot(c + vec3i(q)); let n = f32(atomicLoad(&a[s + 3u])); if (n > 0.0) { o += share(f, q) / n * vec3f(vec3i(bitcast<i32>(atomicLoad(&a[s])), bitcast<i32>(atomicLoad(&a[s + 1u])), bitcast<i32>(atomicLoad(&a[s + 2u])))); } }
    return o * (4096.0 / FINE);
}
fn carry(x: vec3f, d: vec3f) {
    let g = x / u.block; let c = vec3i(floor(g)); let f = g - floor(g);
    for (var k = 0u; k < 8u; k++) { let q = corner_of(k); let s = spot(c + vec3i(q)); let w = share(f, q); let v = vec3i(round(w * FINE * d)); atomicAdd(&a[s], bitcast<u32>(v.x)); atomicAdd(&a[s + 1u], bitcast<u32>(v.y)); atomicAdd(&a[s + 2u], bitcast<u32>(v.z)); atomicAdd(&a[s + 3u], u32(w * 4096.0 + 0.5)); }
}

// ------------------------------------------------------------------ forces of the material
fn put(c: u32, f: vec3f) { s[s_force(c)] = vec4f(f, 0.0); }
fn cand(i: u32) -> vec3f { return s[i].xyz; }
fn before(i: u32) -> vec3f { return s[at(X0, i)].xyz; }
// Beside its force an element writes down what an implicit step loses in it by itself: the work its force does at the end of the
// step, less what the energy in it has grown.
fn lost(c: u32, e: f32) { s[s_force(c)].w = e; }
// A thread is as stiff as the passes of a step can carry, which is softer than a real one; so it stiffens as it gives, past TAUT.
const TAUT = 0.08;
fn thread(k: f32, e: f32) -> f32 { if (e < 0.0) { return 0.04 * k * e; } let q = e / TAUT; return k * e * (1.0 + q * q); }
fn stored(k: f32, e: f32) -> f32 { if (e < 0.0) { return 0.02 * k * e * e; } let q = e / TAUT; return 0.5 * k * e * e * (1.0 + 0.5 * q * q); }

fn sheet(c: vec4f, f0: vec3f, f1: vec3f) -> f32 { let j = length(cross(f0, f1)); return 0.5 * c.y * (dot(f0, f0) + dot(f1, f1) - 2.0 * j) + 0.5 * c.z * (j - 1.0) * (j - 1.0); }
fn triangle(i: u32) {
    let k = u.t_tri + 3u * i; let xa = cand(t[k]); let d1 = cand(t[k + 1u]) - xa; let d2 = cand(t[k + 2u]) - xa;
    let q = u.m_tri + 4u * i; let dm = m[q]; let c = m[q + 1u]; let th = m[q + 2u]; let ka = m[q + 3u].xy;   // c: area, mu, bulk, slope
    let f0 = d1 * dm.x + d2 * dm.y; let f1 = d1 * dm.z + d2 * dm.w;
    let cr = cross(f0, f1); let det = dot(cr, cr); let j = sqrt(max(det, 1e-20));
    var der = (c.z * (j - 1.0) - c.y) / (2.0 * j);
    if (det < 1e-20) { der = c.w; }
    let p0 = c.x * (c.y * f0 + 2.0 * der * cross(f1, cr)); let p1 = c.x * (c.y * f1 + 2.0 * der * cross(cr, f0));
    var g1 = p0 * dm.x + p1 * dm.z; var g2 = p0 * dm.y + p1 * dm.w; let xb = before(t[k]); let b1 = before(t[k + 1u]) - xb; let b2 = before(t[k + 2u]) - xb;
    let o0 = b1 * dm.x + b2 * dm.y; let o1 = b1 * dm.z + b2 * dm.w; var gone = dot(p0, f0 - o0) + dot(p1, f1 - o1) - c.x * (sheet(c, f0, f1) - sheet(c, o0, o1));
    // the threads along the warp and the weft
    for (var n = 0u; n < 2u; n++) {
        let v = select(th.xy, th.zw, n == 1u); let l3 = v.x * d1 + v.y * d2; let l = length(l3);
        if (l > 1e-9) { let e = l - 1.0; let h = (thread(ka[n], e) / l) * l3; g1 += v.x * h; g2 += v.y * h; let o = v.x * b1 + v.y * b2; let was = length(o) - 1.0; gone += dot(h, l3 - o) - stored(ka[n], e) + stored(ka[n], was); }
    }
    // the air in front of it: it pushes back with the square of the speed across the cloth
    var air = vec3f(0.0);
    if (u.wind.w > 0.0) { let nn = cross(d1, d2); let v = (xa + (d1 + d2) / 3.0 - (s[at(X0, t[k])].xyz + s[at(X0, t[k + 1u])].xyz + s[at(X0, t[k + 2u])].xyz) / 3.0) / u.dt - u.wind.xyz; let q = dot(v, nn) / max(length(nn), 1e-12); air = (u.wind.w * abs(q) * q / 6.0) * nn; }
    put(3u * i, air - g1 - g2); lost(3u * i, gone); put(3u * i + 1u, air + g1); put(3u * i + 2u, air + g2);
}
fn turned(n: vec3f, l: f32, g: vec3f) -> vec3f { return (g - n * dot(n, g)) / l; }
fn angle(x0: vec3f, x1: vec3f, x2: vec3f, x3: vec3f) -> f32 { let a = cross(x2 - x0, x3 - x0); let b = cross(x3 - x1, x2 - x1); return atan2(dot(x3 - x2, cross(a, b)) / max(length(x3 - x2), 1e-9), dot(a, b)); }
fn hinge(i: u32) {
    let k = u.t_hinge + 4u * i; let c0 = 3u * u.tris + 4u * i;
    let x0 = cand(t[k]); let x1 = cand(t[k + 1u]); let x2 = cand(t[k + 2u]); let x3 = cand(t[k + 3u]); let wt = m[u.m_hinge + i / 4u][i % 4u];
    let a1 = x2 - x0; let b1 = x3 - x0; let c1 = x3 - x1; let d1 = x2 - x1; let fi = cross(a1, b1); let se = cross(c1, d1); let e = x3 - x2;
    let al = length(fi); let bl = length(se); let el = length(e);
    if (al < 1e-9 || bl < 1e-9 || el < 1e-6) { for (var j = 0u; j < 4u; j++) { put(c0 + j, vec3f(0.0)); } return; }
    let n1 = fi / al; let n2 = se / bl; let tg = e / el; let cr = cross(n1, n2); let co = dot(n1, n2); let si = dot(tg, cr);
    let now = atan2(si, co); let turned_ = now - angle(before(t[k]), before(t[k + 1u]), before(t[k + 2u]), before(t[k + 3u])); let pull = now + u.loss / u.dt * turned_;      // what is lost inside the fabric as it bends
    let sc = wt * pull / (co * co + si * si); let dc = -si * sc; let ds = co * sc;
    let g1 = turned(n1, al, dc * n2 + ds * cross(n2, tg)); let g2 = turned(n2, bl, dc * n1 + ds * cross(tg, n1)); let ge = turned(tg, el, ds * cr);
    let ga = cross(b1, g1); let gb = cross(g1, a1); let gc = cross(d1, g2); let gd = cross(g2, c1);
    put(c0, -ga - gb); lost(c0, 0.5 * wt * turned_ * turned_); put(c0 + 1u, -gc - gd); put(c0 + 2u, ga + gd - ge); put(c0 + 3u, gb + gc + ge);
}
fn rod(i: u32) {
    let k = u.t_rod + 3u * i; let c0 = 3u * u.tris + 4u * u.hinges + 3u * i; let q = m[u.m_rod + i]; let xa = cand(t[k]); let xb = cand(t[k + 1u]);       // q: length, bend, pull, length of the next
    let d = xb - xa; let n = length(d); let was = before(t[k + 1u]) - before(t[k]); let more = n - length(was); var gone = 0.5 * q.z * more * more; let h = (q.z * (n - q.x) / max(n, 1e-9)) * d; var ga = -h; var gb = h; var gc = vec3f(0.0);
    if (t[k + 2u] != NONE) { let c = (cand(t[k + 2u]) - xb) / q.w - d / q.x; let e = c - (before(t[k + 2u]) - before(t[k + 1u])) / q.w + was / q.x; gone += q.y / (q.x + q.w) * dot(e, e); let b = (2.0 * q.y / (q.x + q.w)) * c; ga += b / q.x; gb -= b * (1.0 / q.x + 1.0 / q.w); gc = b / q.w; }
    put(c0, ga); lost(c0, gone); put(c0 + 1u, gb); put(c0 + 2u, gc);
}
fn sew(i: u32) {                      // three points of the cloth and four of a batten, whose shares of the seam add up to nothing
    let k = u.t_sewn + 7u * i; let c0 = 3u * u.tris + 4u * u.hinges + 3u * u.rods + 7u * i; let q = m[u.m_sewn + 2u * i]; let r = m[u.m_sewn + 2u * i + 1u]; var d = vec3f(0.0); var e = vec3f(0.0);
    for (var j = 0u; j < 4u; j++) { d += q[j] * cand(t[k + j]); e += q[j] * before(t[k + j]); if (j < 3u) { d += r[j] * cand(t[k + 4u + j]); e += r[j] * before(t[k + 4u + j]); } }
    let h = r.w * d; for (var j = 0u; j < 4u; j++) { put(c0 + j, q[j] * h); if (j < 3u) { put(c0 + 4u + j, r[j] * h); } }
    lost(c0, 0.5 * r.w * dot(d - e, d - e));
}
fn tet(i: u32) {
    let k = u.t_tet + 4u * i; let c0 = 3u * u.tris + 4u * u.hinges + 3u * u.rods + 7u * u.sewn + 4u * i; let q = u.m_tet + 3u * i;
    let xa = cand(t[k]); let d = mat3x3f(m[q].xyz, m[q + 1u].xyz, m[q + 2u].xyz); let vol = m[q].w; let mu = m[q + 1u].w; let lam = m[q + 2u].w;
    let f = mat3x3f(cand(t[k + 1u]) - xa, cand(t[k + 2u]) - xa, cand(t[k + 3u]) - xa) * d;
    let n0 = cross(f[1], f[2]); let n1 = cross(f[2], f[0]); let n2 = cross(f[0], f[1]); let pr = lam * (dot(f[0], n0) - 1.0 - mu / lam);
    let h = vol * mat3x3f(mu * f[0] + pr * n0, mu * f[1] + pr * n1, mu * f[2] + pr * n2) * transpose(d);
    put(c0, -h[0] - h[1] - h[2]); put(c0 + 1u, h[0]); put(c0 + 2u, h[1]); put(c0 + 3u, h[2]);
}
fn element(at_: u32) {
    var i = at_;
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
fn p_vt(i: u32) -> u32 { return i; }
fn p_ee(i: u32) -> u32 { return u.cap_vt + i; }
fn face(i: u32) -> vec3u { let k = u.t_face + 3u * i; return vec3u(t[k], t[k + 1u], t[k + 2u]); }
fn edge(i: u32) -> vec2u { let k = u.t_edge + 2u * i; return vec2u(t[k], t[k + 1u]); }
fn press_vt(i: u32) {
    if (i >= min(atomicLoad(&a[NVT]), u.cap_vt)) { return; }
    let k = p[p_vt(i)]; let v = k.x; let f = k.yzw; let q = cand(v); let xa = cand(f.x); let b = cand(f.y); let c = cand(f.z);
    let gap = max(max(min(xa, min(b, c)) - q, q - max(xa, max(b, c))), vec3f(0.0)); if (dot(gap, gap) >= u.radius * u.radius) { return; }
    let o = close_tri(xa, b, c, q); meet(vec4u(v, f), vec4f(1.0, -o.b), q - o.at);
}
fn press_ee(i: u32) {
    if (i >= min(atomicLoad(&a[NEE]), u.cap_ee)) { return; }
    let k = p[p_ee(i)]; let e = k.xy; let f = k.zw; let a0 = cand(e.x); let a1 = cand(e.y); let b0 = cand(f.x); let b1 = cand(f.y);
    let gap = max(max(min(a0, a1) - max(b0, b1), min(b0, b1) - max(a0, a1)), vec3f(0.0)); if (dot(gap, gap) >= u.radius * u.radius) { return; }
    let h = close_edges(a0, a1, b0, b1); meet(vec4u(e, f), vec4f(1.0 - h.x, h.x, h.y - 1.0, -h.y), mix(a0, a1, h.x) - mix(b0, b1, h.y));
}

// The elements, then the points on faces and the edges on edges: none waits for another, so they go in one job. How many pairs
// there are is only known here, so as many groups as were sent share them out: each takes every so many-th 64 of them.
fn groups(k: u32) -> u32 { return (k + 63u) / 64u; }
fn faces_near() -> u32 { return min(atomicLoad(&a[NVT]), u.cap_vt); }
fn edges_near() -> u32 { return min(atomicLoad(&a[NEE]), u.cap_ee); }
fn elements() -> u32 { return u.tris + u.hinges + u.rods + u.sewn + u.tets; }
@compute @workgroup_size(64) fn forces(@builtin(workgroup_id) wg: vec3u, @builtin(num_workgroups) all: vec3u, @builtin(local_invocation_index) l: u32) {
    let e = groups(elements()); if (wg.x < e) { element(64u * wg.x + l); return; }
    let f = groups(faces_near()); let end = f + groups(edges_near()); for (var g = wg.x - e; g < end; g += all.x - e) { if (g < f) { press_vt(64u * g + l); } else { press_ee(64u * (g - f) + l); } }
}

// ------------------------------------------------------------------ all forces on a point, and how large they are
var<workgroup> sq: array<f32, 64>;
var<workgroup> climb: array<vec2f, 64>;
// A hand is the last part. It pulls a point towards its place in the hand like a spring, but never harder than at SLACK: cloth that
// can go no further stays where it is, however far the hand goes on.
const SLACK = 0.005;
fn pinched(i: u32, x: vec3f, mass: f32) -> vec3f {
    let grip = m[u.m_pin + i].w; if (grip == 0.0) { return vec3f(0.0); }
    let k = pose(atomicLoad(&a[STEP]) + 1u, u.parts - 1u); let d = x - turn(m[k], m[u.m_pin + i].xyz) - m[k + 1u].xyz; return (grip * mass / (u.dt * u.dt) * min(1.0, SLACK / max(length(d), 1e-9))) * d;
}
@compute @workgroup_size(64) fn gather(@builtin(workgroup_id) wg: vec3u, @builtin(local_invocation_index) l: u32) {
    let sl = u.t_slice + 2u * wg.x; let first = t[sl]; let count = t[sl + 1u]; sq[l] = 0.0; climb[l] = vec2f(0.0);
    if (l < count) {
        let i = first + l; let z = s[i].xyz; let mat = m[u.m_vert + i]; var g = mat.x * (z - s[at(Y, i)].xyz) / (u.dt * u.dt); g -= u.down.xyz * mat.x;
        let bn = s[at(BN, i)];
        if (bn.w > 0.0) { let load = pressed(dot(z - s[at(BP, i)].xyz, bn.xyz)); if (load > 0.0) { g += rubbing(z - s[at(X0, i)].xyz - s[at(BD, i)].xyz, bn.xyz, bn.w * load) - load * bn.xyz; } }
        var gone = 0.0; for (var k = t[u.t_at + i]; k < t[u.t_at + i + 1u]; k++) { let f = s[s_force(t[u.t_corner + k])]; g += f.xyz; gone += f.w; }
        g += pinched(i, z, mat.x);
        let k = a_sum(i); let f = vec3i(bitcast<i32>(atomicLoad(&a[k])), bitcast<i32>(atomicLoad(&a[k + 1u])), bitcast<i32>(atomicLoad(&a[k + 2u])));
        g += vec3f(f) / sum_scale();
        atomicStore(&a[k], 0u); atomicStore(&a[k + 1u], 0u); atomicStore(&a[k + 2u], 0u);
        if (t[u.t_pin + i] != NONE) { g = vec3f(0.0); }
        s[at(G, i)] = vec4f(g, gone); sq[l] = dot(g, g); let went = s[at(LU, i)]; if (went.w > 0.0) { climb[l] = vec2f(dot(s[at(LG, i)].xyz, went.xyz), dot(g, went.xyz)); }
    }
    workgroupBarrier();
    if (l < 8u) { var o = 0.0; var c = vec2f(0.0); for (var k = l; k < 64u; k += 8u) { o += sq[k]; c += climb[k]; } sq[l] = o; climb[l] = c; }
    workgroupBarrier();
    if (l == 0u) { var c = vec2f(0.0); for (var k = 0u; k < 8u; k++) { c += climb[k]; } s[s_sum(wg.x)] = vec4f(sq[0] + sq[1] + sq[2] + sq[3] + sq[4] + sq[5] + sq[6] + sq[7], c, 0.0); }
}
// A pass that left a piece with more energy than it found is taken back to where along its way the energy was least: both ends of
// that way are on the right side of every plane, so all between them is.
fn undone(c: vec2f) -> f32 { if (c.x + c.y <= 0.0) { return 0.0; } return clamp(c.y / max(c.y - c.x, 1e-30), 0.0, 1.0); }
fn take_back(i: u32, part: f32) { if (part > 0.0 && t[u.t_pin + i] == NONE) { let d = s[at(LU, i)].xyz; s[i] = vec4f(s[i].xyz - part * d, 0.0); s[at(LU, i)] = vec4f((1.0 - part) * d, 1.0); s[at(G, i)] = mix(s[at(G, i)], s[at(LG, i)], part); } }
@compute @workgroup_size(64) fn level(@builtin(workgroup_id) wg: vec3u, @builtin(local_invocation_index) l: u32) {
    let c = u.t_comp + 4u * wg.x; let first = t[c]; let count = t[c + 1u]; var o = 0.0; var b = vec2f(0.0); for (var k = l; k < count; k += 64u) { let q = s[s_sum(first + k)]; o += q.x; b += q.yz; } sq[l] = o; climb[l] = b;
    workgroupBarrier();
    if (l < 8u) { var q = 0.0; var b = vec2f(0.0); for (var k = l; k < 64u; k += 8u) { q += sq[k]; b += climb[k]; } sq[l] = q; climb[l] = b; }
    workgroupBarrier();
    if (l == 0u) { let q = sq[0] + sq[1] + sq[2] + sq[3] + sq[4] + sq[5] + sq[6] + sq[7]; var b = vec2f(0.0); for (var k = 0u; k < 8u; k++) { b += climb[k]; } let back = undone(b); s[s_rms(wg.x)] = vec4f(max(sqrt(q * m[u.m_comp + wg.x].x), 1e-30), 0.0, back, 0.0); let g = s[s_scale(wg.x)]; s[s_scale(wg.x)] = vec4f(g.xyz + log(max(1.0 - back, 0.1)), g.w); }
}

// ------------------------------------------------------------------ the network, ROWS points at a time
// H is a number of 16 bits where the card has them, else of 32; ROWS is what fits into the card's shared memory. Both are set above this text.
alias H4 = vec4<H>;
alias H44 = mat4x4<H>;
// T threads, each of which works on B rows at once. Lines marked with each are written out B times (see lib.rs).
var<workgroup> xa: array<H4, 24u * ROWS>;
var<workgroup> xb: array<H4, 24u * ROWS>;
var<workgroup> hid: array<H4, 96u * ROWS>;
var<workgroup> st: array<vec2f, ROWS>;
// where each layer starts in w, in vec4: for every number that comes in, its share in all that go out, so that threads side by side
// read side by side; then what is added
const W1 = 0u;                                    // 9 (12) -> 96
const B1 = 288u; const W2 = 312u;                 // 96 -> 96
const B2 = 2616u; const N1 = 2640u; const N1B = 2664u; const WP = 2688u;
const BPJ = 4992u; const N2 = 5016u; const N2B = 5040u; const W3 = 5064u;   // 96 -> 384
const B3 = 14280u; const W4 = 14376u;             // 384 -> 96
const B4 = 23592u; const NO = 23616u; const NOB = 23640u; const D1 = 23664u;
const BD1 = 25968u; const D2 = 25992u;            // 96 -> 3 (4)
const BD2 = 26088u; const C1 = 26092u; const BC1 = 28396u; const C2 = 28420u; const BC2 = 28516u;   // a block starts at a multiple of 4
fn row(q: u32) -> H4 { return w[q]; }
fn block(q: u32, n: u32) -> H44 { return H44(w[q], w[q + n], w[q + 2u * n], w[q + 3u * n]); }
fn silu(x: H4) -> H4 { return x / (H(1.0) + exp(-x)); }
fn gelu(y: H4) -> H4 {
    let x = vec4f(y); let q = abs(x) * 0.70710678; let r = 1.0 / (1.0 + 0.3275911 * q);
    let e = 1.0 - ((((1.061405429 * r - 1.453152027) * r + 1.421413741) * r - 0.284496736) * r + 0.254829592) * r * exp(-q * q); return H4(0.5 * x * (1.0 + sign(x) * e));
}
fn spread(me: vec4f, sq: vec4f) -> vec2f { let mean = dot(me, vec4f(1.0)) / 96.0; return vec2f(mean, 1.0 / sqrt(max(dot(sq, vec4f(1.0)) / 96.0 - mean * mean, 0.0) + 1e-5)); }
fn spread_a(r: u32) { var me = vec4f(0.0); var sq = vec4f(0.0); for (var k = 0u; k < 24u; k++) { let x = vec4f(xa[24u * r + k]); me += x; sq += x * x; } st[r] = spread(me, sq); }
fn spread_b(r: u32) { var me = vec4f(0.0); var sq = vec4f(0.0); for (var k = 0u; k < 24u; k++) { let x = vec4f(xb[24u * r + k]); me += x; sq += x * x; } st[r] = spread(me, sq); }
fn evened(x: H4, r: u32, scale: H4, add: H4) -> H4 { return H4((vec4f(x) - st[r].x) * st[r].y) * scale + add; }
fn soft(x: vec3f) -> vec3f { return 10.0 * tanh(clamp(x * 0.1, vec3f(-15.0), vec3f(15.0))); }
fn hold(i: u32) -> u32 { return 24u * i; }
fn view(i: u32) -> u32 { return 24u * (u.n + i); }
fn onto(j: u32, count: u32, first: u32, o: u32, x: H4, keep: bool) -> H4 { if (j >= count) { return H4(0.0); } let y = h[hold(first + j) + o] + x; if (keep) { h[hold(first + j) + o] = y; } return y; }

@compute @workgroup_size(T) fn encode(@builtin(workgroup_id) wg: vec3u, @builtin(local_invocation_index) l: u32) {
    let ch = u.t_chunk + 3u * wg.x; let first = t[ch]; let count = t[ch + 1u]; let c = t[ch + 2u];
    if (l < ROWS) {
        var g = vec3f(0.0); var lg = vec3f(0.0); var lu = vec3f(0.0);
        if (l < count) { let i = first + l; take_back(i, s[s_rms(c)].z); if (t[u.t_pin + i] == NONE) { let rms = s[s_rms(c)].x; g = soft(s[at(G, i)].xyz / rms); lg = soft(s[at(LG, i)].xyz / rms); lu = soft(s[at(LU, i)].xyz / max(exp(min(s[s_scale(c)].xyz, vec3f(u.max_log))), vec3f(1e-30))); } }
        xb[3u * l] = H4(vec4f(g, lg.x)); xb[3u * l + 1u] = H4(vec4f(lg.yz, lu.xy)); xb[3u * l + 2u] = H4(vec4f(lu.z, 0.0, 0.0, 0.0));
    }
    workgroupBarrier();
    for (var k = l; k < 24u * ROWS / B; k += T) {
        let o = k % 24u; let gr = B * (k / 24u); var q = W1 + o; var i = 3u * gr; let end = i + 3u; each<var c# = vec4f(0.0); >each
        while (i < end) { let b0 = block(q + 0u, 24u); let b1 = block(q + 96u, 24u); let b2 = block(q + 192u, 24u); each<c# += vec4f(b0 * xb[i + #u * 3u + 0u] + b1 * xb[i + #u * 3u + 1u] + b2 * xb[i + #u * 3u + 2u]); >each q += 288u; i += 3u; }
        let b = row(B1 + o); each<xa[24u * (gr + #u) + o] = silu(H4(c#) + b); >each
    }
    workgroupBarrier();
    for (var k = l; k < 24u * ROWS / B; k += T) {
        let o = k % 24u; let gr = B * (k / 24u); var q = W2 + o; var i = 24u * gr; let end = i + 24u; each<var c# = vec4f(0.0); >each
        while (i < end) { let b0 = block(q + 0u, 24u); let b1 = block(q + 96u, 24u); let b2 = block(q + 192u, 24u); let b3 = block(q + 288u, 24u); each<c# += vec4f(b0 * xa[i + #u * 24u + 0u] + b1 * xa[i + #u * 24u + 1u] + b2 * xa[i + #u * 24u + 2u] + b3 * xa[i + #u * 24u + 3u]); >each q += 384u; i += 4u; }
        let b = row(B2 + o); each<xb[24u * (gr + #u) + o] = H4(c#) + b; >each
    }
    workgroupBarrier();
    if (l < ROWS) { spread_b(l); }
    workgroupBarrier();
    for (var k = l; k < 24u * count; k += T) { let r = k / 24u; let o = k % 24u; let x = xb[k]; h[hold(first + r) + o] = x; h[view(first + r) + o] = evened(x, r, row(N1 + o), row(N1B + o)); }
}
@compute @workgroup_size(T) fn think(@builtin(workgroup_id) wg: vec3u, @builtin(local_invocation_index) l: u32) {
    let ch = u.t_chunk + 3u * wg.x; let first = t[ch]; let count = t[ch + 1u];
    for (var k = l; k < 24u * ROWS; k += T) {   // the mean over the points a point is joined to, itself included
        let r = k / 24u; let o = k % 24u; var q = vec4f(0.0);
        if (r < count) { let i = first + r; let e0 = t[u.t_near + i]; let e1 = t[u.t_near + i + 1u]; q = vec4f(h[view(i) + o]); for (var e = e0; e < e1; e++) { q += vec4f(h[view(t[u.t_link + e]) + o]); } q /= f32(e1 - e0 + 1u); }
        hid[k] = H4(q);
    }
    workgroupBarrier();
    for (var k = l; k < 24u * ROWS / B; k += T) {
        let o = k % 24u; let gr = B * (k / 24u); var q = WP + o; var i = 24u * gr; let end = i + 24u; each<var c# = vec4f(0.0); >each
        while (i < end) { let b0 = block(q + 0u, 24u); let b1 = block(q + 96u, 24u); let b2 = block(q + 192u, 24u); let b3 = block(q + 288u, 24u); each<c# += vec4f(b0 * hid[i + #u * 24u + 0u] + b1 * hid[i + #u * 24u + 1u] + b2 * hid[i + #u * 24u + 2u] + b3 * hid[i + #u * 24u + 3u]); >each q += 384u; i += 4u; }
        let b = row(BPJ + o); each<xa[24u * (gr + #u) + o] = onto(gr + #u, count, first, o, H4(c#) + b, true); >each
    }
    workgroupBarrier();
    if (l < ROWS) { spread_a(l); }
    workgroupBarrier();
    for (var k = l; k < 24u * ROWS; k += T) { let r = k / 24u; let o = k % 24u; xa[k] = evened(xa[k], r, row(N2 + o), row(N2B + o)); }
    workgroupBarrier();
    for (var k = l; k < 96u * ROWS / B; k += T) {
        let o = k % 96u; let gr = B * (k / 96u); var q = W3 + o; var i = 24u * gr; let end = i + 24u; each<var c# = vec4f(0.0); >each
        while (i < end) { let b0 = block(q + 0u, 96u); let b1 = block(q + 384u, 96u); let b2 = block(q + 768u, 96u); let b3 = block(q + 1152u, 96u); each<c# += vec4f(b0 * xa[i + #u * 24u + 0u] + b1 * xa[i + #u * 24u + 1u] + b2 * xa[i + #u * 24u + 2u] + b3 * xa[i + #u * 24u + 3u]); >each q += 1536u; i += 4u; }
        let b = row(B3 + o); each<hid[96u * (gr + #u) + o] = gelu(H4(c#) + b); >each
    }
    workgroupBarrier();
    for (var k = l; k < 24u * ROWS / B; k += T) {
        let o = k % 24u; let gr = B * (k / 24u); var q = W4 + o; var i = 96u * gr; let end = i + 96u; each<var c# = vec4f(0.0); >each
        while (i < end) { let b0 = block(q + 0u, 24u); let b1 = block(q + 96u, 24u); let b2 = block(q + 192u, 24u); let b3 = block(q + 288u, 24u); each<c# += vec4f(b0 * hid[i + #u * 96u + 0u] + b1 * hid[i + #u * 96u + 1u] + b2 * hid[i + #u * 96u + 2u] + b3 * hid[i + #u * 96u + 3u]); >each q += 384u; i += 4u; }
        let b = row(B4 + o); each<xa[24u * (gr + #u) + o] = onto(gr + #u, count, first, o, H4(c#) + b, false); >each
    }
    workgroupBarrier();
    if (l < ROWS) { spread_a(l); }
    workgroupBarrier();
    for (var k = l; k < 24u * ROWS; k += T) { let r = k / 24u; let o = k % 24u; xa[k] = evened(xa[k], r, row(NO + o), row(NOB + o)); }
    workgroupBarrier();
    if (l < 24u) { var q = vec4f(0.0); for (var r = 0u; r < count; r++) { q += vec4f(xa[24u * r + l]); } s[s_pool(wg.x) + l] = q; }
    for (var k = l; k < 24u * ROWS / B; k += T) {
        let o = k % 24u; let gr = B * (k / 24u); var q = D1 + o; var i = 24u * gr; let end = i + 24u; each<var c# = vec4f(0.0); >each
        while (i < end) { let b0 = block(q + 0u, 24u); let b1 = block(q + 96u, 24u); let b2 = block(q + 192u, 24u); let b3 = block(q + 288u, 24u); each<c# += vec4f(b0 * xa[i + #u * 24u + 0u] + b1 * xa[i + #u * 24u + 1u] + b2 * xa[i + #u * 24u + 2u] + b3 * xa[i + #u * 24u + 3u]); >each q += 384u; i += 4u; }
        let b = row(BD1 + o); each<hid[24u * (gr + #u) + o] = silu(H4(c#) + b); >each
    }
    workgroupBarrier();
    if (l < count) { var q = row(BD2); for (var k = 0u; k < 24u; k++) { let j = D2 + 4u * k; q += block(j, 1u) * hid[24u * l + k]; } s[at(DIR, first + l)] = vec4f(tanh(clamp(vec3f(q.xyz), vec3f(-15.0), vec3f(15.0))), 0.0); }
}
var<workgroup> pa: array<vec4f, 192>;
fn full(j: u32, n: u32) -> mat4x4f { let b = block(j, n); return mat4x4f(vec4f(b[0]), vec4f(b[1]), vec4f(b[2]), vec4f(b[3])); }
// However often a piece was taken back, its step never gets smaller than this part of the way that the force left on it would push it
// in one step of time: so short a way is always downhill, and without it a stiff batten could be left behind for a second and then jump.
const LEAST = 0.01;
@compute @workgroup_size(192) fn pace(@builtin(workgroup_id) wg: vec3u, @builtin(local_invocation_index) l: u32) {
    let c = u.t_comp + 4u * wg.x; let first = t[c + 2u]; let count = t[c + 3u]; let o = l % 24u; var q = vec4f(0.0);
    for (var k = l / 24u; k < count; k += 8u) { q += s[s_pool(first + k) + o]; } pa[l] = q;
    workgroupBarrier();
    if (l < 24u) { var r = vec4f(0.0); for (var k = 0u; k < 8u; k++) { r += pa[24u * k + l]; } pa[l] = r * m[u.m_comp + wg.x].y; }
    workgroupBarrier();
    if (l < 24u) { var r = vec4f(row(BC1 + l)); for (var k = 0u; k < 24u; k++) { r += full(C1 + l + 96u * k, 24u) * pa[k]; } pa[24u + l] = r / (1.0 + exp(-r)); }
    workgroupBarrier();
    if (l == 0u) {
        var r = vec4f(row(BC2)); for (var k = 0u; k < 24u; k++) { r += full(C2 + 4u * k, 1u) * pa[24u + k]; }
        let q2 = min(s[s_scale(wg.x)].xyz, vec3f(u.max_log)) + 2.0 * tanh(clamp(r.xyz * 0.5, vec3f(-15.0), vec3f(15.0))) - 1.0; let q3 = m[u.m_comp + wg.x]; s[s_scale(wg.x)] = vec4f(max(q2, vec3f(log(max(LEAST * s[s_rms(wg.x)].x * u.dt * u.dt / max(q3.y * q3.z, 1e-12), 2e-9)))), s[s_scale(wg.x)].w);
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
fn clip_vt(i: u32) {
    if (i >= min(atomicLoad(&a[NVT]), u.cap_vt)) { return; }
    let k = p[p_vt(i)]; let v = k.x; let f = k.yzw; let q = cand(v); let x = cand(f.x); let y = cand(f.y); let z = cand(f.z); let dv = go(v); let d0 = go(f.x); let d1 = go(f.y); let d2 = go(f.z);
    let far = length(dv) + max(length(d0), max(length(d1), length(d2))); let gap = max(max(min(x, min(y, z)) - q, q - max(x, max(y, z))), vec3f(0.0)); if (dot(gap, gap) > far * far * 1.2 + 1e-9) { return; }
    let eps = max(eps_of(q), eps_of(x)); up[0] = q; un[0] = x; un[1] = y; un[2] = z; kp = 1u; kn = 3u; var b = either(q - close_tri(x, y, z, q).at);
    if (b.gap < 2.0 * eps) { let n = upright(y - x, z - x); b = better(b, n); b = better(b, cross(n, y - x)); b = better(b, cross(n, z - x)); b = better(b, cross(n, z - y)); }
    if (b.gap <= 0.0) { return; }
    let n = b.n; let c = place_plane(b, max(-dot(n, dv), 0.0), max(0.0, max(dot(n, d0), max(dot(n, d1), dot(n, d2)))), eps);
    clip(v, q, dv, n, c, eps); clip(f.x, x, d0, -n, c, eps); clip(f.y, y, d1, -n, c, eps); clip(f.z, z, d2, -n, c, eps);
}
fn clip_ee(i: u32) {
    if (i >= min(atomicLoad(&a[NEE]), u.cap_ee)) { return; }
    let k = p[p_ee(i)]; let e = k.xy; let f = k.zw; let a0 = cand(e.x); let a1 = cand(e.y); let b0 = cand(f.x); let b1 = cand(f.y); let da0 = go(e.x); let da1 = go(e.y); let db0 = go(f.x); let db1 = go(f.y);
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
@compute @workgroup_size(64) fn clips(@builtin(workgroup_id) wg: vec3u, @builtin(num_workgroups) all: vec3u, @builtin(local_invocation_index) l: u32) {
    let f = groups(faces_near()); let end = f + groups(edges_near()); for (var g = wg.x; g < end; g += all.x) { if (g < f) { clip_vt(64u * g + l); } else { clip_ee(64u * (g - f) + l); } }
}
fn strays(x: vec3f, i: u32) -> bool { let d = x - on_edge(x, s[at(REF, i)].xyz, s[at(AIM, i)].xyz); let r = 0.5 * u.gamma * u.reach; return dot(d, d) > r * r; }
fn moved(i: u32) -> vec3f {           // as far as it may go: not through a plane, and not away from the way that was searched
    let x = s[i].xyz;
    // a batten's point has no layers to mind, and is too heavy for a cloth's soft push: it stops at a part's surface
    if (m[u.m_vert + i].w > 1.5 && t[u.t_pin + i] == NONE) { let bn = s[at(BN, i)]; let y = x + go(i); if (bn.w == 0.0) { return y; } return y - min(dot(y - s[at(BP, i)].xyz, bn.xyz), 0.0) * bn.xyz; }
    let d = go(i) * bitcast<f32>(atomicLoad(&a[a_part(i)]));
    if (u.surface == 0u || t[u.t_pin + i] != NONE || !strays(x + d, i)) { return x + d; }
    var lo = 0.0; var hi = 1.0; for (var k = 0u; k < 10u; k++) { let c = 0.5 * (lo + hi); if (strays(x + c * d, i)) { hi = c; } else { lo = c; } } atomicAdd(&a[LOST], 1u); return x + lo * d;
}
@compute @workgroup_size(64) fn settle(@builtin(global_invocation_id) id: vec3u) { let i = id.x; if (i >= u.n) { return; } let z = moved(i); s[at(LU, i)] = vec4f(z - s[i].xyz, 1.0); s[i] = vec4f(z, 0.0); }
@compute @workgroup_size(64) fn settle_first(@builtin(global_invocation_id) id: vec3u) {
    let i = id.x; if (i == 0u && u.surface > 0u) { if (atomicLoad(&a[NVT]) > u.cap_vt || atomicLoad(&a[NEE]) > u.cap_ee) { atomicAdd(&a[LOST], 65536u); } atomicMax(&a[RUSH + 1u], atomicLoad(&a[RUSH])); atomicStore(&a[RUSH], 0u); }
    if (i >= u.n) { return; } s[i] = vec4f(moved(i), 0.0); s[at(LU, i)].w = 0.0; }

// ------------------------------------------------------------------ a step: where it would go, and what lies near
fn turn(q: vec4f, v: vec3f) -> vec3f { return v + 2.0 * cross(q.xyz, cross(q.xyz, v) + q.w * v); }
fn back(q: vec4f, v: vec3f) -> vec3f { return turn(vec4f(-q.xyz, q.w), v); }
fn pose(step: u32, part: u32) -> u32 { return u.m_pose + 2u * (step * u.parts + part); }
fn to_skin(f: u32, l: vec3f) -> vec3f { let r = u.m_skin + 9u * f; return l - close_tri(m[r].xyz, m[r + 1u].xyz, m[r + 2u].xyz, l).at; }
// The first guess of a step goes on as before and speeds up as every point lately did, taken over some 1 / TRUST steps. What a few
// passes leave undone would else hold a cloth back again in every step: it would swing as if through syrup.
const TRUST = 0.06;
@compute @workgroup_size(64) fn predict(@builtin(global_invocation_id) id: vec3u) {
    let i = id.x; if (i >= u.n) { return; } let step = atomicLoad(&a[STEP]);
    let x = s[i].xyz; let v = s[at(V, i)].xyz; let air = s[at(V, i)].w; s[at(X0, i)] = vec4f(x, 0.0); var y = x + u.dt * u.damp * v; var z = y + u.dt * u.dt * s[at(RISE, i)].xyz;
    let pin = t[u.t_pin + i]; if (pin != NONE) { let k = pose(step + 1u, pin); y = turn(m[k], m[u.m_pin + i].xyz) + m[k + 1u].xyz; z = y; s[at(PIN, i)] = vec4f(y, 0.0); }
    s[at(Y, i)] = vec4f(y, 0.0); s[at(PROP, i)] = vec4f(z, 0.0); s[at(AIM, i)] = vec4f(z, 0.0); atomicStore(&a[a_part(i)], ONE);
    if (u.surface > 0u) { atomicMax(&a[RUSH], bitcast<u32>(length(z - x - carried(x)))); }
    // the nearest place on a part, at the end of the step
    var far = u.far; if (u.surface > 0u) { far = min(far, u.radius + u.reach + 2.0 * length(z - x)); }     // no further than it can get in this step
    var best = far * far; var hit = NONE; var tri = 0u; var l = vec3f(0.0); let mat = m[u.m_vert + i];
    if (mat.w > 0.0 && pin == NONE) {
        // where it was last is most likely still near
        let was = s[at(BP, i)].w; if (was > 0.0) { let k = pose(step + 1u, u32(was) - 1u); tri = u32(s[at(BD, i)].w); let e = to_skin(tri, back(m[k], z - m[k + 1u].xyz)); let dd = dot(e, e); if (dd < best) { best = dd; hit = u32(was) - 1u; } }
        for (var q = 0u; q < u.parts; q++) {
            let info = m[u.m_part + q]; var j = u32(info.x); let last = u32(info.y); if (j == last) { continue; } let k = pose(step + 1u, q); l = back(m[k], z - m[k + 1u].xyz);
            while (j < last) {
                let lo = m[u.m_node + 2u * j]; let hi = m[u.m_node + 2u * j + 1u]; let d = max(max(lo.xyz - l, l - hi.xyz), vec3f(0.0)); let leaf = bitcast<u32>(hi.w);
                if (dot(d, d) >= best) { j = bitcast<u32>(lo.w); continue; }
                if (leaf != NONE) { for (var f = leaf >> 3u; f < (leaf >> 3u) + (leaf & 7u); f++) { let e = to_skin(f, l); let dd = dot(e, e); if (dd < best) { best = dd; hit = q; tri = f; } } }
                j += 1u;
            }
        }
    }
    if (hit == NONE) { s[at(BN, i)] = vec4f(0.0); s[at(BP, i)] = vec4f(0.0); return; }
    let k1 = pose(step + 1u, hit); let k0 = pose(step, hit); l = back(m[k1], z - m[k1 + 1u].xyz); let r = u.m_skin + 9u * tri; let c = close_tri(m[r].xyz, m[r + 1u].xyz, m[r + 2u].xyz, l);
    // the way out over the face, or over the edge or the corner it is nearest to
    let zero = c.b <= vec3f(1e-6); var n = vec3f(m[r].w, m[r + 1u].w, m[r + 2u].w);
    if (zero.x && zero.y) { n = m[r + 5u].xyz; } else if (zero.y && zero.z) { n = m[r + 3u].xyz; } else if (zero.x && zero.z) { n = m[r + 4u].xyz; } else if (zero.z) { n = m[r + 6u].xyz; } else if (zero.x) { n = m[r + 7u].xyz; } else if (zero.y) { n = m[r + 8u].xyz; }
    let e = l - c.at; let len = length(e); if (len > 1e-7) { n = select(-e, e, dot(e, n) >= 0.0) / len; }
    let q1 = turn(m[k1], c.at) + m[k1 + 1u].xyz; s[at(BP, i)] = vec4f(q1, f32(hit + 1u)); s[at(BD, i)] = vec4f(q1 - turn(m[k0], c.at) - m[k0 + 1u].xyz, f32(tri)); s[at(BN, i)] = vec4f(turn(m[k1], n), sqrt(m[u.m_part + hit].z * mat.y));
}
// What a step leaves unsolved, g, does work that is not there in the world: g . d. An implicit step loses some energy by itself: half
// the mass times the change of speed squared, and what the elements wrote down. Where the work is more than that, a piece slows
// down until its energy is what it was. So however little a step solved, no motion comes from nowhere. One step may take what others
// lost, up to a fifth of the motion there is and that of the whole piece at SPARE, m/s: each only errs a little, this way or that.
const SPARE = 0.3;
var<workgroup> tw: array<vec2f, 64>;
@compute @workgroup_size(64) fn weigh(@builtin(workgroup_id) wg: vec3u, @builtin(local_invocation_index) l: u32) {
    let sl = u.t_slice + 2u * wg.x; let i = t[sl] + l; tw[l] = vec2f(0.0);
    if (l < t[sl + 1u]) { take_back(i, s[s_rms(u32(m[u.m_vert + i].z))].z); let g = s[at(G, i)]; tw[l].x = -g.w; if (t[u.t_pin + i] == NONE) { let d = s[i].xyz - before(i); let v = d / u.dt; let e = v - s[at(V, i)].xyz; let half = 0.5 * m[u.m_vert + i].x; tw[l] += vec2f(dot(g.xyz, d) - half * dot(e, e), half * dot(v, v)); } }
    workgroupBarrier();
    if (l < 8u) { var o = vec2f(0.0); for (var k = l; k < 64u; k += 8u) { o += tw[k]; } tw[l] = o; }
    workgroupBarrier();
    if (l == 0u) { s[s_sum(wg.x)] = vec4f(tw[0] + tw[1] + tw[2] + tw[3] + tw[4] + tw[5] + tw[6] + tw[7], 0.0, 0.0); }
}
@compute @workgroup_size(64) fn mend(@builtin(workgroup_id) wg: vec3u, @builtin(local_invocation_index) l: u32) {
    let c = u.t_comp + 4u * wg.x; let first = t[c]; let count = t[c + 1u]; var o = vec2f(0.0); for (var k = l; k < count; k += 64u) { o += s[s_sum(first + k)].xy; } tw[l] = o;
    workgroupBarrier();
    if (l < 8u) { var q = vec2f(0.0); for (var k = l; k < 64u; k += 8u) { q += tw[k]; } tw[l] = q; }
    workgroupBarrier();
    if (l == 0u) { let q = tw[0] + tw[1] + tw[2] + tw[3] + tw[4] + tw[5] + tw[6] + tw[7]; let owed = max(s[s_scale(wg.x)].w + q.x, -0.2 * q.y - 0.5 * SPARE * SPARE * m[u.m_comp + wg.x].z); s[s_scale(wg.x)].w = select(owed, max(owed - q.y, 0.0), owed > 0.0); s[s_rms(wg.x)].y = sqrt(clamp(1.0 - max(owed, 0.0) / max(q.y, 1e-20), 0.0, 1.0)); }
}
@compute @workgroup_size(64) fn finish(@builtin(global_invocation_id) id: vec3u) {
    let i = id.x; if (i == 0u) { atomicAdd(&a[STEP], 1u); } if (i >= u.n) { return; } let d = s[i].xyz - s[at(X0, i)].xyz; var keep = 1.0; if (i < u.free_) { keep = s[s_rms(u32(m[u.m_vert + i].z))].y; } let v = d / u.dt * keep; s[at(RISE, i)] = vec4f(mix(s[at(RISE, i)].xyz, (v - s[at(V, i)].xyz) / u.dt, TRUST), 0.0); s[at(V, i)] = vec4f(v, 0.0);
    if (u.surface > 0u) { carry(s[i].xyz, d); }
}
fn cell_of(x: vec3f) -> vec3i { return vec3i(floor(x / u.cell)); }
fn column(y: i32, z: i32) -> u32 { return (u32(y) * 19349663u) ^ (u32(z) * 83492791u); }         // cells in a row along x lie side by side
fn cell(c: vec3i) -> u32 { return (column(c.y, c.z) + u32(c.x)) & (u.table - 1u); }
@compute @workgroup_size(256) fn clear(@builtin(global_invocation_id) id: vec3u) { if (id.x < 2u * u.table) { atomicStore(&a[a_cell(id.x)], 0u); } if (id.x < 4u * SPOTS) { atomicStore(&a[a_spot(0u) + id.x], 0u); } if (id.x == 0u) { atomicStore(&a[NVT], 0u); atomicStore(&a[NEE], 0u); } }
@compute @workgroup_size(64) fn shift(@builtin(global_invocation_id) id: vec3u) { let i = id.x; if (i >= u.n) { return; } let y = s[i].xyz; let x = y + carried(y); s[i] = vec4f(x, 0.0); s[at(REF, i)] = vec4f(x, 0.0); }
fn middle(e: u32) -> vec3f { let k = edge(e); return 0.5 * (cand(k.x) + cand(k.y)); }
@compute @workgroup_size(64) fn tally(@builtin(global_invocation_id) id: vec3u) {
    if (id.x < u.surface) { atomicAdd(&a[a_cell(cell(cell_of(cand(t[u.t_surface + id.x]))))], 1u); }
    if (id.x < u.edges) { atomicAdd(&a[a_cell(u.table + cell(cell_of(middle(id.x))))], 1u); }
}
var<workgroup> run: array<u32, 256>;
fn add_up(l: u32) { for (var d = 1u; d < 256u; d *= 2u) { let v = select(0u, run[l - d], l >= d); workgroupBarrier(); run[l] += v; workgroupBarrier(); } }
@compute @workgroup_size(256) fn runs(@builtin(workgroup_id) wg: vec3u, @builtin(local_invocation_index) l: u32) {
    let i = a_cell(256u * wg.x + l); let n = atomicLoad(&a[i]); run[l] = n; workgroupBarrier(); add_up(l); atomicStore(&a[i], run[l] - n); if (l == 255u) { atomicStore(&a[a_run(wg.x)], run[l]); }
}
@compute @workgroup_size(256) fn runs_of_runs(@builtin(local_invocation_index) l: u32) { let k = 2u * u.table / 256u; var n = 0u; if (l < k) { n = atomicLoad(&a[a_run(l)]); } run[l] = n; workgroupBarrier(); add_up(l); if (l < k) { atomicStore(&a[a_run(l)], run[l] - n); } }
fn take(c: u32) -> u32 { return atomicAdd(&a[a_cell(c)], 1u) + atomicLoad(&a[a_run(c >> 8u)]); }
@compute @workgroup_size(64) fn insert(@builtin(global_invocation_id) id: vec3u) {
    if (id.x < u.surface) { let v = t[u.t_surface + id.x]; let x = cand(v); s[s_near(take(cell(cell_of(x))))] = vec4f(x, bitcast<f32>(v)); }
    if (id.x < u.edges) { let e = edge(id.x); let k = s_near(u.surface + 2u * (take(u.table + cell(cell_of(middle(id.x)))) - u.surface)); s[k] = vec4f(cand(e.x), bitcast<f32>(e.x)); s[k + 1u] = vec4f(cand(e.y), bitcast<f32>(e.y)); }
}
fn upper(c: u32) -> u32 { return atomicLoad(&a[a_cell(c)]) + atomicLoad(&a[a_run(c >> 8u)]); }              // where a cell's own end
fn lower(c: u32) -> u32 { if ((c & 255u) == 0u) { return atomicLoad(&a[a_run(c >> 8u)]); } return upper(c - 1u); }
fn rush() -> f32 { return bitcast<f32>(atomicLoad(&a[RUSH])); }
fn upto(lo: vec3i, hi: vec3i) -> vec3i { if (any(hi > lo + 7)) { atomicAdd(&a[LOST], 65536u); } return min(hi, lo + 7); }
// Two pieces may come together in this step if they are nearer than the reach and what both of them go.
struct Look { x: vec3f, y: vec3f, z: vec3f, own: f32, least: vec3f, most: vec3f, rush: f32, ids: vec3u, row: vec2i }
fn try_vt(q: Look, it: vec4f) {
    let v = bitcast<u32>(it.w); if (v == q.ids.x || v == q.ids.y || v == q.ids.z) { return; } let d = it.xyz - close_tri(q.x, q.y, q.z, it.xyz).at; let r = q.own + length(go(v));
    if (dot(d, d) < r * r) { let n = atomicAdd(&a[NVT], 1u); if (n < u.cap_vt) { p[p_vt(n)] = vec4u(v, q.ids); } }
}
fn try_ee(q: Look, i: u32) {              // each two once: only edges whose middle lies further along x
    let b0 = s[s_near(i)]; let b1 = s[s_near(i + 1u)]; let m = 0.5 * (b0.xyz + b1.xyz); if (any(m < q.least) || any(m > q.most)) { return; }
    let f = vec2u(bitcast<u32>(b0.w), bitcast<u32>(b1.w)); if ((m.x == q.least.x && f.x < q.ids.x) || f.x == q.ids.x || f.x == q.ids.y || f.y == q.ids.x || f.y == q.ids.y) { return; }         // not what hangs together
    let gap = max(max(min(b0.xyz, b1.xyz) - max(q.x, q.y), min(q.x, q.y) - max(b0.xyz, b1.xyz)), vec3f(0.0)); let far = q.own + q.rush; if (dot(gap, gap) >= far * far) { return; }
    let h = close_edges(q.x, q.y, b0.xyz, b1.xyz); let d = mix(q.x, q.y, h.x) - mix(b0.xyz, b1.xyz, h.y); let dd = dot(d, d); if (dd >= far * far) { return; }
    let c = cell_of(m); if (c.y != q.row.x || c.z != q.row.y) { return; } let r = q.own + max(length(go(f.x)), length(go(f.y)));
    if (dd < r * r) { let n = atomicAdd(&a[NEE], 1u); if (n < u.cap_ee) { p[p_ee(n)] = vec4u(q.ids.xy, f); } }
}
fn look(what: Look, edges: bool) {
    var q = what;
    let lo = cell_of(q.least); let hi = upto(lo, cell_of(q.most)); let wide = u32(hi.x - lo.x) + 1u; let base = select(0u, u.table, edges);
    for (var k = lo.z; k <= hi.z; k++) { for (var j = lo.y; j <= hi.y; j++) {
        q.row = vec2i(j, k); let c0 = cell(vec3i(lo.x, j, k)); let c1 = c0 + wide;                                                // a row of cells, or two pieces of one where the table ends
        for (var piece = 0u; piece < 2u; piece++) {
            var from_ = c0; var to = min(c1, u.table); if (piece == 1u) { if (c1 <= u.table) { break; } from_ = 0u; to = c1 - u.table; }
            let end = upper(base + to - 1u);
            for (var i = lower(base + from_); i < end; i++) {
                if (edges) { try_ee(q, u.surface + 2u * (i - u.surface)); continue; }
                let it = s[s_near(i)]; if (any(it.xyz < q.least) || any(it.xyz > q.most)) { continue; } let c = cell_of(it.xyz); if (c.y != j || c.z != k) { continue; }
                try_vt(q, it);
            }
        } } }
}
@compute @workgroup_size(64) fn search_vt(@builtin(global_invocation_id) id: vec3u) {
    if (id.x >= u.faces) { return; } let f = face(id.x); let x = cand(f.x); let y = cand(f.y); let z = cand(f.z); let own = u.reach + max(length(go(f.x)), max(length(go(f.y)), length(go(f.z)))); let far = own + rush();
    look(Look(x, y, z, own, min(x, min(y, z)) - far, max(x, max(y, z)) + far, rush(), f, vec2i(0)), false);
}
@compute @workgroup_size(64) fn search_ee(@builtin(global_invocation_id) id: vec3u) {
    if (id.x >= u.edges) { return; } let e = edge(id.x); let x = cand(e.x); let y = cand(e.y); let own = u.reach + max(length(go(e.x)), length(go(e.y))); let far = own + rush() + u.half_edge;
    var least = min(x, y) - far; least.x = middle(id.x).x;
    look(Look(x, y, y, own, least, max(x, y) + far, rush(), vec3u(e, NONE), vec2i(0)), true);
}
