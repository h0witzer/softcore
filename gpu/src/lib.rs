//! Softcore's solver on the graphics card: the Neural Deformable Optimizer (NeDO) of Zhou, Zhou, Cao,
//! Macklin and Chen, 2026. Cloth, battens and rubber are one kind of thing here: points with mass and
//! an energy. Each short step of time is a search for the lowest energy, and a very small network
//! (113,574 numbers) that sees only a point and its neighbours says where every point should go next.
//! Whatever it says, no two layers may pass: between every two pieces that could meet lies a plane that
//! neither may cross.
//!
//! The method, the network's shape and the energies follow the authors' own code,
//! <https://github.com/zhojyu/nedo> (Apache-2.0); see NOTICE. The shader is `nedo.wgsl`, and keeps to
//! what every WebGPU device must offer, so that it runs in a browser too.
//!
//! In here y is up, because that is what the network learned. [`up`] and [`down`] turn to and from z up.
mod build;
mod parts;
pub use build::{curve, pose, Laid};
pub use parts::Part;
use bytemuck::{Pod, Zeroable};
use std::borrow::Cow;

/// The network: NeDO's own, trained on for thin cloth, battens and rubber (gpu/net/README.md).
pub const NET: &[u8] = include_bytes!("../net/cloth.net");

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

pub type P = [f32; 3];
pub const NONE: u32 = u32::MAX;
/// From z up to y up, and back.
pub fn up(p: P) -> P { [p[0], p[2], -p[1]] }
pub fn down(p: P) -> P { [p[0], -p[2], p[1]] }

/// A triangle of cloth: its rest shape (the inverse of its two edges in its own plane, by columns), area (m²),
/// shear and area stiffness (N/m), its two sets of threads as directions over the two edges, and their pull (N/m).
#[derive(Clone, Copy, Debug)]
pub struct Tri { pub at: [u32; 3], pub rest: [f32; 4], pub area: f32, pub shear: f32, pub bulk: f32, pub warp: [f32; 2], pub weft: [f32; 2], pub pull: [f32; 2] }
/// Two triangles that share an edge: the two far corners, then the edge; energy half `stiff` times the angle squared.
#[derive(Clone, Copy, Debug)]
pub struct Hinge { pub at: [u32; 4], pub stiff: f32 }
/// One link of a batten and the point after it ([`NONE`] at the end): its length and the next one's, bending stiffness EI (N m²), stretch stiffness (N/m).
#[derive(Clone, Copy, Debug)]
pub struct Link { pub at: [u32; 3], pub long: [f32; 2], pub bend: f32, pub pull: f32 }
/// A stitch: a place between some points that is held at a place between some others. The weights of the first add up to 1, of
/// the others to -1.
#[derive(Clone, Copy, Debug)]
pub struct Sewn { pub at: [u32; 7], pub weight: [f32; 7], pub stiff: f32 }
/// A tetrahedron of rubber: the inverse of its three edges, by columns, volume, and the two moduli (Pa).
#[derive(Clone, Copy, Debug)]
pub struct Tet { pub at: [u32; 4], pub rest: [P; 3], pub volume: f32, pub mu: f32, pub lambda: f32 }

/// Everything soft, at rest or wherever it starts.
#[derive(Clone, Debug, Default)]
pub struct Scene {
    pub x: Vec<P>, pub mass: Vec<f32>, pub rub: Vec<f32>,
    pub tris: Vec<Tri>, pub hinges: Vec<Hinge>, pub links: Vec<Link>, pub sewn: Vec<Sewn>, pub tets: Vec<Tet>,
    /// Which points feel each other in the network: the edges of the mesh, and those of battens.
    pub joined: Vec<[u32; 2]>,
    /// The skin that must not pass through itself.
    pub faces: Vec<[u32; 3]>,
    /// Points held by a part: which point, which part, where on it.
    pub held: Vec<(u32, u32, P)>,
    pub parts: Vec<Part>,
}

#[derive(Clone, Copy, Debug)]
pub struct Settings {
    /// Steps a second, and passes of the network in each.
    pub rate: f32, pub passes: u32, pub gravity: f32,
    /// How much of its speed a thing keeps for a second.
    pub keep: f32,
    /// Contact: how near is touching (m), how stiff (N/m), how far to look (m).
    pub near: f32, pub stiff: f32, pub reach: f32,
    pub layers: bool,
    /// The air: how it moves (m/s), and half its weight times the drag of a flat sheet (kg/m³); 0 for none.
    pub wind: P, pub air: f32,
    /// The most steps in one call.
    pub most: u32,
}
impl Default for Settings { fn default() -> Self { Settings { rate: 1500.0, passes: 3, gravity: 9.81, keep: 1.0, near: 0.002, stiff: 1000.0, reach: 0.003, layers: true, wind: [0.0; 3], air: 0.75, most: 50 } } }

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, Pod, Zeroable)]
struct Sizes {
    n: u32, chunks: u32, slices: u32, comps: u32, tris: u32, hinges: u32, rods: u32, sewn: u32, tets: u32, edges: u32, faces: u32, surface: u32,
    t_tri: u32, t_hinge: u32, t_rod: u32, t_sewn: u32, t_tet: u32, t_at: u32, t_corner: u32, t_near: u32, t_link: u32, t_chunk: u32, t_slice: u32, t_comp: u32,
    t_edge: u32, t_face: u32, t_pin: u32, t_surface: u32, m_tri: u32, m_hinge: u32, m_rod: u32, m_sewn: u32, m_tet: u32, m_vert: u32, m_pin: u32, m_pose: u32,
    m_part: u32, m_node: u32, m_skin: u32, m_comp: u32, parts: u32, table: u32, cap_vt: u32, cap_ee: u32,
    dt: f32, damp: f32, gravity: f32, radius: f32, stiff: f32, reach: f32, gamma: f32, slip: f32, cell: f32, half_edge: f32, max_log: f32, far: f32, wind: [f32; 4], block: f32, corners: u32, _rest: [f32; 2],
}

const STEPS: [&str; 21] = ["forces", "gather", "level", "encode", "think", "pace", "propose", "clips", "settle", "settle_first", "predict", "finish", "clear", "insert", "search_vt", "search_ee", "plan", "shift", "tally", "runs", "runs_of_runs"];

pub struct Solver {
    device: wgpu::Device, queue: wgpu::Queue, sizes: Sizes, set: Settings,
    s: wgpu::Buffer, a: wgpu::Buffer, m: wgpu::Buffer, todo: wgpu::Buffer, back: wgpu::Buffer, group: wgpu::BindGroup, plan: wgpu::BindGroup, pipes: Vec<wgpu::ComputePipeline>,
    /// Where each point of the scene lies on the card; after them come the sharp places of the parts.
    place: Vec<u32>, soft: usize, elements: u32, clock: Option<Clock>,
}
/// How long the card takes for each kind of work, for tuning; only where the card can say so.
struct Clock { set: wgpu::QuerySet, raw: wgpu::Buffer, back: wgpu::Buffer, names: Vec<usize> }
const TICKS: u32 = 4096;

/// Writes out what stands between `each<` and `>each` for every one of `n`, `#` being its number. Loops over rows that a card's
/// compiler would keep in slow memory become plain numbers that way.
fn each(text: &str, n: usize) -> String {
    let mut out = String::new(); let mut rest = text;
    while let Some(a) = rest.find("each<") { let b = a + rest[a..].find(">each").unwrap(); out.push_str(&rest[..a]); for k in 0..n { out.push_str(&rest[a + 5..b].replace('#', &k.to_string())); } rest = &rest[b + 5..]; } out + rest
}
fn four(v: &[f32]) -> [f32; 4] { std::array::from_fn(|i| v.get(i).copied().unwrap_or(0.0)) }
/// Rows of a list of lists, one after the other: where each starts, then all of them.
fn rows(lists: &[Vec<u32>]) -> (Vec<u32>, Vec<u32>) { let mut at = vec![0]; let mut all = vec![]; for l in lists { all.extend(l); at.push(all.len() as u32); } (at, all) }

impl Solver {
    pub fn new(device: &wgpu::Device, queue: &wgpu::Queue, scene: &Scene, net: &[u8], set: Settings) -> Solver {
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
        let half = device.features().contains(wgpu::Features::SHADER_F16); let size = if half { 8 } else { 16 }; let rows_ = (device.limits().max_compute_workgroup_storage_size as usize / (120 * size + 8)).min(16) / 8 * 8;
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
            let free = (from..end).filter(|&k| pin[k] == NONE).count().max(1); share.push([1.0 / (3 * free) as f32, 1.0 / (end - from) as f32, 0.0, 0.0]); z.comps += 1; from = end;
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
        let mut touch = vec![0.0; n]; for &i in &skin { touch[i as usize] = 1.0; } if skin.is_empty() { touch.fill(1.0); }
        z.m_vert = m.len() as u32; for (k, &i) in order.iter().enumerate() { m.push([scene.mass[i as usize], scene.rub[i as usize], of[k] as f32, touch[k]]); }
        z.m_pin = m.len() as u32; m.extend(&on); z.m_comp = m.len() as u32; m.extend(share);
        z.m_part = m.len() as u32; parts::lay(&scene.parts, &mut m, &mut z.m_node, &mut z.m_skin); z.m_pose = m.len() as u32; m.resize(m.len() + 2 * (set.most as usize + 1) * scene.parts.len().max(1), [0.0; 4]);

        z.table = (3 * n as u32).next_power_of_two().clamp(256, 32768); z.cap_vt = 24 * n as u32; z.cap_ee = 48 * n as u32;
        z.dt = 1.0 / set.rate; z.damp = set.keep.powf(z.dt); z.gravity = set.gravity; z.radius = set.near; z.stiff = set.stiff; z.reach = set.reach; z.gamma = 0.85; z.slip = 0.01; z.half_edge = 0.6 * length; z.cell = (length + set.reach).max(1e-5);
        z.max_log = if set.layers { (0.5 * z.gamma * set.reach).ln() } else { 5.0 }; z.far = 0.05; z.corners = corner; z.block = 6.0 * length.max(0.004); z.wind = [set.wind[0], set.wind[1], set.wind[2], set.air];

        let vec4s = 16 * n + 2 * z.comps as usize + z.slices as usize + 24 * z.chunks as usize + corner as usize + skin.len() + 2 * edges.len(); let mut s = vec![[0.0f32; 4]; vec4s];
        for (k, &i) in order.iter().enumerate() { s[k] = four(&scene.x[i as usize]); } for c in 0..z.comps as usize { s[16 * n + c] = [1e-4f32.ln(), 1e-4f32.ln(), 1e-4f32.ln(), 0.0]; }
        use wgpu::BufferUsages as U;
        let make = |name: &str, bytes: &[u8], usage: U| { let b = device.create_buffer(&wgpu::BufferDescriptor { label: Some(name), size: bytes.len().max(16) as u64, usage: usage | U::COPY_DST, mapped_at_creation: false }); queue.write_buffer(&b, 0, bytes); b };
        let bu = make("sizes", bytemuck::bytes_of(&z), U::UNIFORM); let bs = make("state", bytemuck::cast_slice(&s), U::STORAGE | U::COPY_SRC); let bt = make("joins", bytemuck::cast_slice(&t), U::STORAGE); let bm = make("materials", bytemuck::cast_slice(&m), U::STORAGE); let bw = make("network", &net, U::STORAGE); let bh = make("held in mind", &vec![0u8; 48 * n * size], U::STORAGE);
        let bp = make("pairs", bytemuck::cast_slice(&vec![0u32; 4 * (z.cap_vt + z.cap_ee) as usize]), U::STORAGE); let ba = make("counts", bytemuck::cast_slice(&vec![0u32; 8 + 4 * n + 2 * z.table as usize + 256 + 4 * 4096]), U::STORAGE | U::COPY_SRC);
        let todo = make("todo", bytemuck::cast_slice(&[0u32, 1, 1, 0, 1, 1]), U::STORAGE | U::INDIRECT); let back = device.create_buffer(&wgpu::BufferDescriptor { label: Some("back"), size: 16 * n as u64 + 32, usage: U::MAP_READ | U::COPY_DST, mapped_at_creation: false });

        let entry = |i: u32, ty: wgpu::BufferBindingType| wgpu::BindGroupLayoutEntry { binding: i, visibility: wgpu::ShaderStages::COMPUTE, ty: wgpu::BindingType::Buffer { ty, has_dynamic_offset: false, min_binding_size: None }, count: None };
        let (r, rw) = (wgpu::BufferBindingType::Storage { read_only: true }, wgpu::BufferBindingType::Storage { read_only: false });
        let l0 = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor { label: None, entries: &[entry(0, wgpu::BufferBindingType::Uniform), entry(1, rw), entry(2, r), entry(3, r), entry(4, r), entry(5, rw), entry(6, rw), entry(7, rw)] });
        let l1 = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor { label: None, entries: &[entry(0, rw)] });
        let bind = |l: &wgpu::BindGroupLayout, b: &[&wgpu::Buffer]| device.create_bind_group(&wgpu::BindGroupDescriptor { label: None, layout: l, entries: &b.iter().enumerate().map(|(i, b)| wgpu::BindGroupEntry { binding: i as u32, resource: b.as_entire_binding() }).collect::<Vec<_>>() });
        let group = bind(&l0, &[&bu, &bs, &bt, &bm, &bw, &bp, &ba, &bh]); let plan = bind(&l1, &[&todo]);
        let one = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor { label: None, bind_group_layouts: &[Some(&l0)], immediate_size: 0 }); let two = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor { label: None, bind_group_layouts: &[Some(&l0), Some(&l1)], immediate_size: 0 });
        let what = wgpu::ShaderModuleDescriptor { label: Some("nedo"), source: wgpu::ShaderSource::Wgsl(Cow::Owned(format!("{}const ROWS = {rows_}u;\nconst B = {at_once}u;\nconst T = {threads}u;\n{}", if half { "enable f16;\nalias H = f16;\n" } else { "alias H = f32;\n" }, each(include_str!("nedo.wgsl"), at_once)))) };
        let code = device.create_shader_module(what);
        let pipes = STEPS.iter().map(|name| device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor { label: Some(name), layout: Some(if *name == "plan" { &two } else { &one }), module: &code, entry_point: Some(name), compilation_options: wgpu::PipelineCompilationOptions { constants: &[], zero_initialize_workgroup_memory: false }, cache: None })).collect();
        Solver { device: device.clone(), queue: queue.clone(), sizes: z, set, s: bs, a: ba, m: bm, todo, back, group, plan, pipes, place, soft, elements: z.tris + z.hinges + z.rods + z.sewn + z.tets, clock: None }
    }

    /// Where every part is at each of the coming steps: the way it is turned (x, y, z, w) and its place, first as it is now,
    /// then after each step. Runs that many steps.
    pub fn run(&mut self, steps: u32, pose: impl Fn(u32, usize) -> ([f32; 4], P)) {
        let z = &self.sizes; assert!(steps <= self.set.most);
        let mut p = vec![]; for k in 0..=steps { for q in 0..z.parts as usize { let (r, x) = pose(k, q); p.push(r); p.push(four(&x)); } }
        if !p.is_empty() { self.queue.write_buffer(&self.m, 16 * z.m_pose as u64, bytemuck::cast_slice(&p)); }
        self.queue.write_buffer(&self.a, 0, bytemuck::cast_slice(&[0u32; 6]));
        let mut e = self.device.create_command_encoder(&Default::default());
        {
            let mut c = e.begin_compute_pass(&Default::default()); c.set_bind_group(0, &self.group, &[]); let mut last = usize::MAX;
            let clock = &mut self.clock; if let Some(q) = clock { q.names.clear(); c.write_timestamp(&q.set, 0); }
            let mut go = |name: &str, count: u32, from: Option<u64>| {
                let k = STEPS.iter().position(|s| *s == name).unwrap(); if last != k { c.set_pipeline(&self.pipes[k]); last = k; }
                if name == "plan" { c.set_bind_group(1, &self.plan, &[]); }
                match from { Some(o) => c.dispatch_workgroups_indirect(&self.todo, o), None => if count > 0 { c.dispatch_workgroups(count, 1, 1) } }
                if let Some(q) = clock { if q.names.len() + 1 < TICKS as usize { q.names.push(k); c.write_timestamp(&q.set, q.names.len() as u32); } }
            };
            let layers = z.surface > 0; let by = |a: u32, b: u32| a.div_ceil(b);
            for _ in 0..steps {
                go("predict", by(z.n, 64), None);
                if layers {
                    go("shift", by(z.n, 64), None); go("clear", by((2 * z.table).max(4 * 4096), 256), None); let all = by(z.surface.max(z.edges), 64); go("tally", all, None); go("runs", 2 * z.table / 256, None); go("runs_of_runs", 1, None); go("insert", all, None); go("search_vt", by(z.faces, 64), None); go("search_ee", by(z.edges, 64), None); go("plan", 1, None);
                    go("clips", 0, Some(0));
                }
                go("settle_first", by(z.n, 64), None);
                for _ in 0..self.set.passes {
                    go("forces", by(self.elements, 64), if layers { Some(12) } else { None });
                    go("gather", z.slices, None); go("level", z.comps, None); go("encode", z.chunks, None); go("think", z.chunks, None); go("pace", z.comps, None); go("propose", by(z.n, 64), None);
                    if layers { go("clips", 0, Some(0)); }
                    go("settle", by(z.n, 64), None);
                }
                go("finish", by(z.n, 64), None);
            }
        }
        if let Some(q) = &self.clock { e.resolve_query_set(&q.set, 0..q.names.len() as u32 + 1, &q.raw, 0); e.copy_buffer_to_buffer(&q.raw, 0, &q.back, 0, q.raw.size()); }
        e.copy_buffer_to_buffer(&self.s, 0, &self.back, 0, 16 * z.n as u64); e.copy_buffer_to_buffer(&self.a, 0, &self.back, 16 * z.n as u64, 32); self.queue.submit([e.finish()]);
    }
    /// Where every point is after the last run, in the scene's own order, and what was counted on the way: pairs of a point and a
    /// face, pairs of edges, and how often a point was stopped because it went further than was searched.
    #[cfg(not(target_arch = "wasm32"))]
    pub fn read(&self) -> (Vec<P>, [u32; 3]) {
        self.back.map_async(wgpu::MapMode::Read, .., |r| r.unwrap()); self.device.poll(wgpu::PollType::wait_indefinitely()).unwrap(); let out = self.mapped(); self.back.unmap(); out
    }
    /// From the next run on, take the time of everything. Needs [`FINE_TIMES`].
    pub fn watch(&mut self) {
        let make = |usage| self.device.create_buffer(&wgpu::BufferDescriptor { label: Some("clock"), size: 8 * TICKS as u64, usage, mapped_at_creation: false });
        self.clock = Some(Clock { set: self.device.create_query_set(&wgpu::QuerySetDescriptor { label: None, ty: wgpu::QueryType::Timestamp, count: TICKS }), raw: make(wgpu::BufferUsages::QUERY_RESOLVE | wgpu::BufferUsages::COPY_SRC), back: make(wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST), names: vec![] });
    }
    /// What the last run spent on what, in milliseconds, the most first.
    #[cfg(not(target_arch = "wasm32"))]
    pub fn times(&self) -> Vec<(&'static str, f64)> {
        let q = self.clock.as_ref().unwrap(); q.back.map_async(wgpu::MapMode::Read, .., |r| r.unwrap()); self.device.poll(wgpu::PollType::wait_indefinitely()).unwrap(); let mut out: Vec<(&str, f64)> = STEPS.iter().map(|s| (*s, 0.0)).collect();
        { let v = q.back.get_mapped_range(..).unwrap(); let c: &[u64] = bytemuck::cast_slice(&v); for (i, k) in q.names.iter().enumerate() { out[*k].1 += c[i + 1].saturating_sub(c[i]) as f64 * self.queue.get_timestamp_period() as f64 * 1e-6; } }
        q.back.unmap(); out.retain(|t| t.1 > 0.0); out.sort_by(|a, b| b.1.total_cmp(&a.1)); out
    }
    fn mapped(&self) -> (Vec<P>, [u32; 3]) {
        let v = self.back.get_mapped_range(..).unwrap(); let f: &[[f32; 4]] = bytemuck::cast_slice(&v); let c: [u32; 4] = bytemuck::cast(f[self.sizes.n as usize]);
        (self.place[..self.soft].iter().map(|&k| { let p = f[k as usize]; [p[0], p[1], p[2]] }).collect(), [c[1], c[2], c[3]])
    }
}

/// What a card must be able to do for [`Solver::watch`].
pub const FINE_TIMES: wgpu::Features = wgpu::Features::TIMESTAMP_QUERY.union(wgpu::Features::TIMESTAMP_QUERY_INSIDE_ENCODERS).union(wgpu::Features::TIMESTAMP_QUERY_INSIDE_PASSES);
/// A card to run on.
#[cfg(not(target_arch = "wasm32"))]
pub fn open() -> (wgpu::Device, wgpu::Queue) {
    let i = wgpu::Instance::default(); let a = pollster::block_on(i.request_adapter(&wgpu::RequestAdapterOptions { power_preference: wgpu::PowerPreference::HighPerformance, ..Default::default() })).expect("a graphics card");
    pollster::block_on(a.request_device(&wgpu::DeviceDescriptor { label: Some("softcore"), required_features: a.features() & (FINE_TIMES | wgpu::Features::SHADER_F16), required_limits: wgpu::Limits { max_compute_workgroup_storage_size: a.limits().max_compute_workgroup_storage_size, ..Default::default() }, ..Default::default() })).expect("the card opens")
}
