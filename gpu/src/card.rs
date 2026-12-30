//! What the card gets, as plain bytes, and what it does with them, as a plain list: whoever has a card, wgpu or a browser's
//! own WebGPU, only plays it.
use crate::*;
use bytemuck::{Pod, Zeroable};
use std::borrow::Cow;

fn from_half(h: u16) -> f32 {
    let (sign, e, f) = (if h >> 15 == 1 { -1.0 } else { 1.0 }, (h >> 10 & 31) as i32, (h & 1023) as f32);
    sign * if e == 0 { f * 2f32.powi(-24) } else { (1.0 + f / 1024.0) * 2f32.powi(e - 15) }
}
/// The nearest number of 16 bits; the network's numbers are all of a middling size.
fn to_half(x: f32) -> u16 {
    let (b, a) = (x.to_bits(), x.abs()); let sign = (b >> 16 & 0x8000) as u16; if a >= 65520.0 { return sign | 0x7c00; }
    if a < 6.103_515_6e-5 { return sign | (a * 16_777_216.0).round_ties_even() as u16; }
    let m = (b & 0x7fff_ffff) - (112 << 23); sign | ((m + 0x0fff + (m >> 13 & 1)) >> 13) as u16
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, Pod, Zeroable)]
struct Sizes {
    n: u32, chunks: u32, slices: u32, comps: u32, tris: u32, hinges: u32, rods: u32, sewn: u32, tets: u32, edges: u32, faces: u32, surface: u32,
    t_tri: u32, t_hinge: u32, t_rod: u32, t_sewn: u32, t_tet: u32, t_at: u32, t_corner: u32, t_near: u32, t_link: u32, t_chunk: u32, t_slice: u32, t_comp: u32,
    t_edge: u32, t_face: u32, t_pin: u32, t_surface: u32, m_tri: u32, m_hinge: u32, m_rod: u32, m_sewn: u32, m_tet: u32, m_vert: u32, m_pin: u32, m_pose: u32,
    m_part: u32, m_node: u32, m_skin: u32, m_comp: u32, parts: u32, table: u32, cap_vt: u32, cap_ee: u32,
    dt: f32, damp: f32, heavy: f32, radius: f32, stiff: f32, reach: f32, gamma: f32, slip: f32, cell: f32, half_edge: f32, max_log: f32, far: f32, wind: [f32; 4], down: [f32; 4], block: f32, corners: u32, loss: f32, soft: u32,
}

/// The shader's entry points.
pub const STEPS: [&str; 22] = ["forces", "gather", "level", "encode", "think", "pace", "propose", "clips", "settle", "settle_first", "predict", "finish", "clear", "insert", "search_vt", "search_ee", "shift", "tally", "runs", "runs_of_runs", "weigh", "mend"];
/// The buffers, in the order the shader has them; the first is a uniform.
pub const BUFFERS: [&str; 8] = ["sizes", "state", "joins", "materials", "network", "pairs", "counts", "held in mind"];
/// The buffers that the shader only reads.
pub const FIXED: [usize; 3] = [2, 3, 4];

/// One of [`STEPS`], for so many groups.
#[derive(Clone, Copy, Debug)]
pub struct Job { pub what: usize, pub groups: u32 }
/// Into which buffer, from which byte on, what.
pub struct Write { pub buffer: usize, pub at: u64, pub bytes: Vec<u8> }

pub struct Card {
    pub shader: String,
    /// How large each buffer is, and what it starts with; nothing for zeros.
    pub start: Vec<(usize, Vec<u8>)>,
    /// The air and gravity may change between runs.
    pub set: Settings,
    z: Sizes, elements: u32,
    /// Where each point of the scene lies on the card; after them come the sharp places of the parts.
    place: Vec<u32>, soft: usize,
    /// Which part holds each point, and where on it; whether that changed since it was last written.
    pin: Vec<u32>, on: Vec<[f32; 4]>, new_pins: bool, fresh: bool,
    /// How many pairs there were last, points on faces and edges on edges.
    pairs: [u32; 2],
}

/// Writes out what stands between `each<` and `>each` for every one of `n`, `#` being its number. Loops over rows that a card's
/// compiler would keep in slow memory become plain numbers that way.
fn each(text: &str, n: usize) -> String {
    let mut out = String::new(); let mut rest = text;
    while let Some(a) = rest.find("each<") { let b = a + rest[a..].find(">each").unwrap(); out.push_str(&rest[..a]); for k in 0..n { out.push_str(&rest[a + 5..b].replace('#', &k.to_string())); } rest = &rest[b + 5..]; } out + rest
}
fn four(v: &[f32]) -> [f32; 4] { std::array::from_fn(|i| v.get(i).copied().unwrap_or(0.0)) }
/// Rows of a list of lists, one after the other: where each starts, then all of them.
fn rows(lists: &[Vec<u32>]) -> (Vec<u32>, Vec<u32>) { let mut at = vec![0]; let mut all = vec![]; for l in lists { all.extend(l); at.push(all.len() as u32); } (at, all) }

impl Card {
    /// `half`: whether the card has numbers of 16 bits; `shared`: how much memory a group shares, in bytes.
    pub fn new(scene: &Scene, net: &[u8], set: Settings, half: bool, shared: usize) -> Card {
        let soft = scene.x.len(); assert!(soft > 0);
        let net: Vec<f32> = if net.len() == 8 * 28514 { net.chunks(2).map(|b| from_half(u16::from_le_bytes([b[0], b[1]]))).collect() } else { assert_eq!(net.len(), 16 * 28514); bytemuck::pod_collect_to_vec(net) }; let net: &[u8] = bytemuck::cast_slice(&net);
        // where a part is sharper than the cloth can follow with its points, points of the part press on the cloth's faces
        let mut scene = Cow::Borrowed(scene);
        if set.layers && !scene.faces.is_empty() {
            let size = scene.faces.iter().map(|f| { let (a, b) = (scene.x[f[0] as usize], scene.x[f[1] as usize]); ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt() }).sum::<f32>() / scene.faces.len() as f32;
            let sharp: Vec<Vec<P>> = scene.parts.iter().map(|p| p.sharp(size, set.near)).collect(); let c = scene.to_mut();
            for (q, all) in sharp.into_iter().enumerate() { for p in all { c.held.push((c.x.len() as u32, q as u32, p)); c.x.push(p); c.mass.push(0.0); c.rub.push(c.parts[q].rub); } }
        }
        let scene = &*scene; let n = scene.x.len();
        // half precision where the card has it, and as many points at a time as its shared memory holds
        let size = if half { 8 } else { 16 }; let rows_ = (shared / (120 * size + 8)).min(16) / 8 * 8;
        // the file has 4 x 4 blocks, for every four numbers out all that come in; the card wants them the other way round
        let mut net: Vec<[f32; 4]> = bytemuck::pod_collect_to_vec(&[&net[..16 * 26089], &[0; 48][..], &net[16 * 26089..], &[0; 48][..]].concat()[..]);
        for (at, ins, outs) in [(0, 3, 24), (312, 24, 24), (2688, 24, 24), (5064, 24, 96), (14376, 96, 24), (23664, 24, 24), (26092, 24, 24)] {
            let was = net[at..at + 4 * ins * outs].to_vec(); for o in 0..outs { for k in 0..4 * ins { net[at + k * outs + o] = was[4 * ins * o + k]; } }
        }
        let net: Vec<u8> = if half { net.iter().flatten().flat_map(|x| to_half(*x).to_le_bytes()).collect() } else { bytemuck::cast_slice(&net).to_vec() };
        let (at_once, threads) = (4, 128);      // measured on an RTX 3090
        // pieces that hang together, each its own scale of motion; on the card a piece's points lie together
        let mut root: Vec<u32> = (0..n as u32).collect();
        fn top(r: &mut [u32], mut i: u32) -> u32 { while r[i as usize] != i { r[i as usize] = r[r[i as usize] as usize]; i = r[i as usize]; } i }
        for j in &scene.joined { let (a, b) = (top(&mut root, j[0]), top(&mut root, j[1])); if a != b { root[a.max(b) as usize] = a.min(b); } }
        let tops: Vec<u32> = (0..n as u32).map(|i| top(&mut root, i)).collect(); let mut order: Vec<u32> = (0..n as u32).collect(); order.sort_by_key(|&i| (i >= soft as u32, tops[i as usize], i));
        let mut place = vec![0u32; n]; for (k, &i) in order.iter().enumerate() { place[i as usize] = k as u32; }
        let to = |i: u32| if i == NONE { NONE } else { place[i as usize] };
        let mut z = Sizes { n: n as u32, tris: scene.tris.len() as u32, hinges: scene.hinges.len() as u32, rods: scene.links.len() as u32, sewn: scene.sewn.len() as u32, tets: scene.tets.len() as u32, parts: scene.parts.len() as u32, ..Default::default() };

        let mut pin = vec![NONE; n]; let mut on = vec![[0.0f32; 4]; n]; for (i, p, l) in &scene.held { pin[to(*i) as usize] = *p; on[to(*i) as usize] = four(l); }
        let (mut comp, mut chunk, mut slice, mut of) = (vec![], vec![], vec![], vec![0u32; n]); let mut share = vec![]; let mut from = 0;
        while from < soft {
            let mut end = from; while end < soft && tops[order[end] as usize] == tops[order[from] as usize] { of[end] = z.comps; end += 1; }
            comp.extend([slice.len() as u32 / 2, (end - from).div_ceil(64) as u32, chunk.len() as u32 / 3, (end - from).div_ceil(rows_) as u32]);
            for k in (from..end).step_by(64) { slice.extend([k as u32, (end - k).min(64) as u32]); }
            for k in (from..end).step_by(rows_) { chunk.extend([k as u32, (end - k).min(rows_) as u32, z.comps]); }
            let free = (from..end).filter(|&k| pin[k] == NONE).count().max(1); share.push([1.0 / (3 * free) as f32, 1.0 / (end - from) as f32, (from..end).map(|k| scene.mass[order[k] as usize]).sum(), 0.0]); z.comps += 1; from = end;
        }
        z.chunks = chunk.len() as u32 / 3; z.slices = slice.len() as u32 / 2;

        let mut t: Vec<u32> = vec![]; let mut m: Vec<[f32; 4]> = vec![]; let mut lists = vec![vec![]; n]; let mut corner = 0u32;
        let mut put = |t: &mut Vec<u32>, at: &[u32]| for &i in at { let i = to(i); t.push(i); if i != NONE { lists[i as usize].push(corner); } corner += 1; };
        z.t_tri = 0; z.m_tri = 0;
        for e in &scene.tris { put(&mut t, &e.at); let bulk = e.shear + e.bulk; m.extend([e.rest, [e.area, e.shear, bulk, ((1e-10f64 - 1.0) * bulk as f64 - e.shear as f64) as f32 * 5e9], [e.warp[0], e.warp[1], e.weft[0], e.weft[1]], [e.pull[0] * e.area, e.pull[1] * e.area, 0.0, 0.0]]); }
        z.t_hinge = t.len() as u32; z.m_hinge = m.len() as u32; for e in &scene.hinges { put(&mut t, &e.at); } for q in scene.hinges.chunks(4) { m.push(four(&q.iter().map(|e| e.stiff).collect::<Vec<_>>())); }
        z.t_rod = t.len() as u32; z.m_rod = m.len() as u32; for e in &scene.links { put(&mut t, &e.at); m.push([e.long[0], e.bend, e.pull, e.long[1]]); }
        z.t_sewn = t.len() as u32; z.m_sewn = m.len() as u32; for e in &scene.sewn { put(&mut t, &e.at); let w = e.weight; m.push([w[0], w[1], w[2], w[3]]); m.push([w[4], w[5], w[6], e.stiff]); }
        z.t_tet = t.len() as u32; z.m_tet = m.len() as u32; for e in &scene.tets { put(&mut t, &e.at); let r = e.rest; m.extend([[r[0][0], r[0][1], r[0][2], e.volume], [r[1][0], r[1][1], r[1][2], e.mu], [r[2][0], r[2][1], r[2][2], e.lambda]]); }
        let (at, all) = rows(&lists); z.t_at = t.len() as u32; t.extend(at); z.t_corner = t.len() as u32; t.extend(all);
        let mut lists = vec![vec![]; n]; for j in &scene.joined { let (a, b) = (to(j[0]), to(j[1])); lists[a as usize].push(b); lists[b as usize].push(a); } for l in &mut lists { l.sort(); l.dedup(); }
        let (at, all) = rows(&lists); z.t_near = t.len() as u32; t.extend(at); z.t_link = t.len() as u32; t.extend(all);
        z.t_chunk = t.len() as u32; t.extend(chunk); z.t_slice = t.len() as u32; t.extend(slice); z.t_comp = t.len() as u32; t.extend(comp);
        // what must not cross: the skin's points, edges and faces
        let faces: Vec<[u32; 3]> = scene.faces.iter().map(|f| f.map(to)).collect(); let mut edges: Vec<[u32; 2]> = faces.iter().flat_map(|f| [[f[0], f[1]], [f[1], f[2]], [f[2], f[0]]]).map(|e| [e[0].min(e[1]), e[0].max(e[1])]).collect(); edges.sort(); edges.dedup();
        let mut skin: Vec<u32> = faces.iter().flatten().copied().collect(); skin.extend((soft..n).map(|i| place[i])); skin.sort(); skin.dedup(); let mut length = 0.0f32;
        for e in &edges { let (a, b) = (scene.x[order[e[0] as usize] as usize], scene.x[order[e[1] as usize] as usize]); length = length.max(((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()); }
        if set.layers { z.edges = edges.len() as u32; z.faces = faces.len() as u32; z.surface = skin.len() as u32; }
        z.t_edge = t.len() as u32; t.extend(edges.iter().flatten()); z.t_face = t.len() as u32; t.extend(faces.iter().flatten()); z.t_pin = t.len() as u32; t.extend(&pin); z.t_surface = t.len() as u32; t.extend(&skin);
        let mut touch = vec![0.0; n]; for &i in &skin { touch[i as usize] = 1.0; } for i in scene.links.iter().flat_map(|l| l.at).filter(|i| *i != NONE) { touch[to(i) as usize] = 2.0; } if skin.is_empty() { touch.fill(1.0); }
        z.m_vert = m.len() as u32; for (k, &i) in order.iter().enumerate() { m.push([scene.mass[i as usize], scene.rub[i as usize], of[k] as f32, touch[k]]); }
        z.m_pin = m.len() as u32; m.extend(&on); z.m_comp = m.len() as u32; m.extend(share);
        z.m_part = m.len() as u32; parts::lay(&scene.parts, &mut m, &mut z.m_node, &mut z.m_skin); z.m_pose = m.len() as u32; m.resize(m.len() + 2 * (set.most as usize + 1) * scene.parts.len().max(1), [0.0; 4]);

        z.table = (3 * n as u32).next_power_of_two().clamp(256, 32768); z.cap_vt = 24 * n as u32; z.cap_ee = 48 * n as u32;
        z.dt = 1.0 / set.rate; z.damp = set.keep.powf(z.dt); z.loss = set.loss; z.radius = set.near; z.stiff = set.stiff; z.reach = set.reach; z.gamma = 0.85; z.slip = 0.01; z.half_edge = 0.6 * length; z.cell = (length + set.reach).max(1e-5);
        z.max_log = if set.layers { (0.5 * z.gamma * set.reach).ln() } else { 5.0 }; z.far = 0.05; z.corners = corner; z.block = 6.0 * length.max(0.004); z.soft = soft as u32;

        let vec4s = 16 * n + 2 * z.comps as usize + z.slices as usize + 24 * z.chunks as usize + corner as usize + skin.len() + 2 * edges.len(); let mut s = vec![[0.0f32; 4]; vec4s];
        for (k, &i) in order.iter().enumerate() { s[k] = four(&scene.x[i as usize]); } for c in 0..z.comps as usize { s[16 * n + c] = [1e-4f32.ln(), 1e-4f32.ln(), 1e-4f32.ln(), 0.0]; }
        let code = format!("{}const ROWS = {rows_}u;\nconst B = {at_once}u;\nconst T = {threads}u;\n{}", if half { "enable f16;\nalias H = f16;\n" } else { "alias H = f32;\n" }, each(include_str!("nedo.wgsl"), at_once));
        let full = |b: Vec<u8>| (b.len(), b); let empty = |n: usize| (n, vec![]); let bytes = |v: &[[f32; 4]]| bytemuck::cast_slice(v).to_vec();
        let start = vec![full(bytemuck::bytes_of(&z).to_vec()), full(bytes(&s)), full(bytemuck::cast_slice(&t).to_vec()), full(bytes(&m)), full(net), empty(16 * (z.cap_vt + z.cap_ee) as usize), empty(4 * (8 + 4 * n + 2 * z.table as usize + 256 + 4 * 4096)), empty(48 * n * size)];
        Card { shader: code, start, set, elements: z.tris + z.hinges + z.rods + z.sewn + z.tets, z, place, soft, pin, on, new_pins: false, fresh: true, pairs: [0; 2] }
    }

    /// Pinches a point of the scene from the next run on, at a place in the hand, which is the last part; or lets it go. It is pulled
    /// there `grip` times as strongly as its own inertia holds it back in a step, and never harder than a few millimetres of that.
    pub fn pinch(&mut self, point: u32, to: Option<P>, grip: f32) {
        let i = self.place[point as usize] as usize; self.on[i] = to.map_or([0.0; 4], |l| [l[0], l[1], l[2], grip]); self.new_pins = true;
    }
    /// What to write before a run of so many steps. `pose` says where every part is: the way it is turned (x, y, z, w) and its
    /// place, first as it is now, then after each step.
    pub fn writes(&mut self, steps: u32, pose: impl Fn(u32, usize) -> ([f32; 4], P)) -> Vec<Write> {
        assert!(steps <= self.set.most); let (z, set) = (&mut self.z, &self.set);
        z.wind = [set.wind[0], set.wind[1], set.wind[2], set.air]; z.down = four(&set.down); z.heavy = set.down.iter().map(|g| g * g).sum::<f32>().sqrt();
        let mut p = vec![]; for k in 0..=steps { for q in 0..z.parts as usize { let (r, x) = pose(k, q); p.push(r); p.push(four(&x)); } }
        let mut out = vec![Write { buffer: 0, at: 0, bytes: bytemuck::bytes_of(z).to_vec() }, Write { buffer: 6, at: 0, bytes: vec![0; 24] }];
        if !p.is_empty() { out.push(Write { buffer: 3, at: 16 * z.m_pose as u64, bytes: bytemuck::cast_slice(&p).to_vec() }); }
        // the points of the parts themselves start where their parts are
        if std::mem::take(&mut self.fresh) && self.soft < self.pin.len() {
            let at: Vec<[f32; 4]> = (self.soft..self.pin.len()).map(|k| { let (r, x) = pose(0, self.pin[k] as usize); let l = self.on[k]; four(&parts::add(parts::turn(r, [l[0], l[1], l[2]]), x)) }).collect(); out.push(Write { buffer: 1, at: 16 * self.soft as u64, bytes: bytemuck::cast_slice(&at).to_vec() });
        }
        if std::mem::take(&mut self.new_pins) { out.push(Write { buffer: 2, at: 4 * z.t_pin as u64, bytes: bytemuck::cast_slice(&self.pin).to_vec() }); out.push(Write { buffer: 3, at: 16 * z.m_pin as u64, bytes: bytemuck::cast_slice(&self.on).to_vec() }); }
        out
    }
    /// What to do in a run of so many steps, one after the other.
    pub fn jobs(&self, steps: u32) -> Vec<Job> {
        let z = &self.z; let mut out = vec![]; let mut go = |name: &str, groups: u32| if groups > 0 { out.push(Job { what: STEPS.iter().position(|s| *s == name).unwrap(), groups }); };
        // enough groups for the pairs there were, and some more; too few only make it slower
        let near = self.pairs.iter().map(|p| p.div_ceil(64)).sum::<u32>() * 5 / 4 + 4;
        let layers = z.surface > 0; let by = |a: u32, b: u32| a.div_ceil(b);
        for _ in 0..steps {
            go("predict", by(z.n, 64));
            if layers {
                go("shift", by(z.n, 64)); go("clear", by((2 * z.table).max(4 * 4096), 256)); let all = by(z.surface.max(z.edges), 64); go("tally", all); go("runs", 2 * z.table / 256); go("runs_of_runs", 1); go("insert", all); go("search_vt", by(z.faces, 64)); go("search_ee", by(z.edges, 64));
                go("clips", near);
            }
            go("settle_first", by(z.n, 64));
            for _ in 0..self.set.passes {
                go("forces", by(self.elements, 64) + if layers { near } else { 0 });
                go("gather", z.slices); go("level", z.comps); go("encode", z.chunks); go("think", z.chunks); go("pace", z.comps); go("propose", by(z.n, 64));
                if layers { go("clips", near); }
                go("settle", by(z.n, 64));
            }
            go("forces", by(self.elements, 64) + if layers { near } else { 0 }); go("gather", z.slices); go("level", z.comps); go("weigh", z.slices); go("mend", z.comps);
            go("finish", by(z.n, 64));
        }
        out
    }
    /// How many bytes to read back after a run: this many of the state's first, then this many of the counts'.
    pub fn back(&self) -> [usize; 2] { [16 * self.z.n as usize, 32] }
    /// Where every point is, in the scene's own order, from those bytes, and what was counted on the way: pairs of a point and
    /// a face, pairs of edges, and how often a point was stopped because it went further than was searched.
    pub fn places(&mut self, back: &[[f32; 4]]) -> (Vec<P>, [u32; 3]) {
        let c: [u32; 4] = bytemuck::cast(back[self.z.n as usize]); self.pairs = [c[1].min(self.z.cap_vt), c[2].min(self.z.cap_ee)]; (self.place[..self.soft].iter().map(|&k| { let p = back[k as usize]; [p[0], p[1], p[2]] }).collect(), [c[1], c[2], c[3]])
    }
}
