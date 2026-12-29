//! Cloth as what it is made of: threads. A flat piece is laid out on a grid along its grain, cut
//! exactly to its outline. Every warp and weft thread runs from edge to edge and is solved in one
//! go, for its pull and for its bending, so fabric does not stretch like rubber however fine the
//! grid is. Between the threads it shears easily, which is what lets it drape. It touches parts
//! and itself, with friction. Its layers never pass through each other: a step starts with none
//! crossed, and every two pieces near enough to meet are kept on the side of each other they
//! started on (after Wu et al. 2020, Offset Geometric Contact, Chen et al. 2025, and Divide and
//! Truncate, Chen et al. 2026; no code of theirs is in here).
use crate::math::*;
use crate::shape::nearest;
use crate::{Mesh, Rigid};
use std::collections::HashMap;

/// A woven fabric, by what a fabric laboratory measures.
#[derive(Clone, Copy, Debug)]
pub struct Fabric {
    /// kg/m².
    pub weight: f32,
    /// Pull per width and stretch, along the warp and the weft, N/m.
    pub pull: [f32; 2],
    /// Shear stiffness, N/m.
    pub shear: f32,
    /// Bending stiffness per width, along the warp and the weft, and against twisting, N·m.
    pub bend: [f32; 2], pub twist: f32,
    /// Thickness, m, and friction on parts and on itself.
    pub thick: f32, pub friction: f32,
    /// How fast it loses motion inside itself, m²/s.
    pub loss: f32,
}
impl Fabric {
    pub const SILK: Fabric = Fabric { weight: 0.055, pull: [4000.0, 3000.0], shear: 14.0, bend: [2.0e-6, 1.2e-6], twist: 0.8e-6, thick: 0.0002, friction: 0.25, loss: 0.8e-3 };
    pub const COTTON: Fabric = Fabric { weight: 0.125, pull: [5000.0, 3500.0], shear: 40.0, bend: [8.0e-6, 5.0e-6], twist: 3.2e-6, thick: 0.0004, friction: 0.45, loss: 1.5e-3 };
    pub const WOOL: Fabric = Fabric { weight: 0.22, pull: [3000.0, 2200.0], shear: 32.0, bend: [1.3e-5, 0.9e-5], twist: 5.5e-6, thick: 0.0008, friction: 0.5, loss: 2.5e-3 };
    pub const CANVAS: Fabric = Fabric { weight: 0.36, pull: [12000.0, 9000.0], shear: 160.0, bend: [1.1e-4, 0.8e-4], twist: 4.7e-5, thick: 0.0008, friction: 0.5, loss: 2.5e-3 };
}
/// A wooden batten or spar sewn to the fabric, modeled straight: a part of its own. It bends by its
/// own section and material, at any angle to the grain.
#[derive(Clone, Copy, Debug)]
pub struct Batten {
    pub from: V3, pub to: V3,
    /// Its section, across the fabric and through it, m.
    pub wide: f32, pub thick: f32,
    /// Young's modulus, Pa, and density, kg/m³.
    pub young: f32, pub density: f32,
    /// The part that clamps its start, and over what length, m.
    pub clamp: Option<(usize, f32)>,
}
/// Ash, along its grain.
pub const ASH: (f32, f32) = (11.0e9, 680.0);

/// A thread or a batten: its points in `along`, first and count, its pull per width and stretch,
/// and the same when it is pushed together. `way`: 0 warp, 1 weft, 2 a batten.
#[derive(Clone, Copy)]
struct Thread { from: u32, n: u32, way: u8, pull: f32, slack: f32 }
/// Four threads that run the same way, and so share no point, solved at once: their points in
/// `knots`, first and count. The shorter ones go on at their last point, with nothing there.
struct Strand { from: u32, n: u32, way: u8 }
/// A point of each of four threads: which it is; its link to the next, at rest, and how much it
/// gives, N/m and all, pulled and pushed together; how it bends, and the bending's factors.
#[derive(Clone, Copy)]
struct Knot { i: [u32; 4], rest: F4, give: [F4; 2], bend: F4, inv: [F4; 2], bent: [F4; 3] }
/// Four cells that share no point: their corners, 1 or 0 for none there, and their rest shear.
struct Quad { i: [[u32; 4]; 4], on: F4, rest: F4 }
/// A batten's point and the point of the fabric it is sewn to.
struct Stitch { node: u32, tri: [u32; 3], share: [f32; 3] }
/// What a point knows of a part, in the part's coordinates: where the point was when it last looked,
/// how far it can go before it must look again, and the part's surface there (`out` is zero where
/// none is near).
#[derive(Clone, Copy)]
struct Seen { from: V3, left: f32, at: V3, out: V3 }
/// The same for all points against one part, and for the middle of each cell that lies over an edge
/// of it; and which points and cells have a surface near.
struct Side { part: u32, points: Vec<Seen>, middles: Vec<(V3, V3)>, on: Vec<u32>, over: Vec<u32> }
/// Two pieces of the fabric that may meet: a point and a triangle, or two edges, and how far apart
/// they were when they were listed, and should stay.
struct Pair { i: [u32; 4], edges: bool, far: f32, gap: f32 }
/// The same two in this step: each point's share in the gap between them, the gap's direction and
/// width as the step starts (`near` in a straight line), how wide it should be, and whether they lie on each other (or only
/// side by side, where they must not cross but nothing rubs).
struct Meet { i: [u32; 4], edges: bool, share: [f32; 4], n: V3, near: f32, far: f32, gap: f32, on: bool }
/// How a piece of the fabric faces: which cell of its own grid it is, its direction, and how far its
/// triangles turn from that (cosine and sine).
#[derive(Clone, Copy)]
struct Face { at: [i16; 2], out: V3, turn: [f32; 2] }
/// A piece of 2 x 2 cells: its triangles and points, first and last, where the triangles' boxes are,
/// four at a time, and whether touching has moved it otherwise than expected.
struct Small { tris: [u32; 2], points: [u32; 2], boxes: u32, face: Face, moved: bool }
/// A patch of 4 x 4 cells: its triangles and points (first and last), its smaller pieces, the box
/// round it as the step starts, how it goes in this step and how far its points stray from that,
/// how it faces, how far its points have strayed since that was worked out, a wider box it has not
/// left yet, the step its triangles' boxes are from, and whether touching has moved it otherwise
/// than expected.
struct Patch { tris: [u32; 2], points: [u32; 2], small: [u32; 2], low: V3, high: V3, went: V3, stray: f32, face: Face, bent: f32, wide: (V3, V3), boxed: u32, moved: bool }
/// Two patches near each other: what can meet between them, how far they can have closed since
/// that was listed, and how far the list reached (0: not listed).
struct Near { a: u32, b: u32, closed: f32, reach: f32, pairs: Vec<Pair> }

pub struct Cloth {
    pub fabric: Fabric,
    /// The grid's spacing along the warp and the weft, m.
    pub step: [f32; 2],
    pub x: Vec<V3>, was: Vec<V3>, pub v: Vec<V3>, w: Vec<f32>, area: Vec<f32>,
    grid: Vec<[i16; 2]>, pub tris: Vec<[u32; 3]>,
    /// Where each point lies on the flat piece, and how many of the points are fabric; the battens' follow.
    pub flat: Vec<[f32; 2]>, pub fabric_points: usize, stitches: Vec<Stitch>,
    threads: Vec<Thread>, along: Vec<u32>, rest: Vec<f32>, width: Vec<f32>, stiff: Vec<f32>,
    /// The bending of each thread, factored once for a step of `made_for` seconds.
    bent: Vec<[f32; 3]>, made_for: f32,
    /// Four points round each cell and its rest shear; `runs` splits them into those that share no point.
    cells: Vec<([u32; 4], f32)>, links: Vec<(u32, u32, f32)>,
    pins: Vec<(u32, u32, V3)>,
    sides: Vec<Side>, meets: Vec<Meet>, round: Vec<Vec<u32>>, edge: Vec<bool>, count: u32,
    /// The patches, their smaller ones' triangles and their points; each triangle's cell, and which of
    /// its corners and sides it answers for, so that none is tried twice.
    patches: Vec<Patch>, small: Vec<Small>, of: Vec<u32>, cell: Vec<[i16; 2]>, owns: Vec<u8>,
    /// Round the triangles, four at a time, and round the smaller pieces: the box where the step
    /// starts, low and high, and the least and the most their points move in it.
    boxes: Vec<[V4; 4]>, small_boxes: Vec<[V3; 4]>,
    /// Which patch, and which smaller piece, is where on the grid, and how many patches wide it is.
    patch_at: Vec<u32>, small_at: Vec<u32>, wide: usize,
    /// The patches near each other, how far the whole has gone since the first step, how far each point
    /// goes in this one, and how far it went when it was last looked at what is in its way.
    near: Vec<Near>, found: Vec<([u32; 4], bool)>, gone: V3, shift: Vec<V3>, sought: Vec<V3>,
    /// When each point was last pushed while the pieces were kept apart.
    stirred: Vec<u32>, stir: u32,
    /// Each point's push by the air, m/s².
    blown: Vec<V3>,
    strands: Vec<Strand>, knots: Vec<Knot>, quads: Vec<Quad>,
    /// What a pointer has hold of, each point's place in the pinch and share of the pull, where the
    /// hand is, and where it is going.
    pinch: Vec<(u32, V3, f32)>, hand: V3, to: V3,
    /// Each point's own 1 / mass; `w` is less where it is pulled too hard for the step to follow, by
    /// the sum of its pulls over their lengths, times the step squared.
    /// Points that a part holds off.
    laid: Vec<bool>, fresh: Vec<bool>, own: Vec<f32>, strung: Vec<f32>, now: Vec<f32>,
    work: Vec<Pull>, taut: Vec<F4>,
    /// What each link and each cell has pulled so far in this step.
    pulled: Vec<F4>, sheared: Vec<(F4, V4)>,
    /// The threads and the cells each point is in, by fours, and which of them have a point that is
    /// pulled too long still.
    parts_of: Vec<[Vec<u32>; 2]>, hot: [Vec<bool>; 2],
    /// Air's force in the last step, N.
    pub air: V3,
}

/// A thread pushed together buckles between the grid's points; this is how stiff it is then, N/m.
const BUCKLED: f32 = 25.0;
/// The same for a point pressed on a part, where the pull has to turn a corner.
const PRESSED: f32 = 8.0;
/// The most passes over all threads in one step.
const PASSES: u32 = 20;
/// The most searches for what fabric that was stopped or pushed aside meets, in one step.
const ROUNDS: u32 = 6;
/// How much further apart than they should be two pieces are looked at, by that distance: how far
/// touching may move them both before they are looked at again.
const SPARE: f32 = 0.4;
/// How far touching may move a point from where it was thought to go before what is near it is
/// searched again, by the layers' gap. What was not listed stays twice this far apart, so it cannot
/// meet even where both sides use all of it.
const LEEWAY: f32 = 0.5 * (0.5 + SPARE);
/// How much two patches must close on each other in one step, in cells, for a list to be no use.
const QUICK: f32 = 0.2;
/// Steps between two workings-out of the air's push.
const BREATH: u32 = 4;

impl Cloth {
    /// `flat`: the piece, flat, where it lies in the assembly. `grain`: which way its warp runs.
    /// `size`: the grid's spacing. `held`: which part holds a point of it.
    pub fn new(flat: &Mesh, grain: V3, size: f32, fabric: Fabric, battens: &[Batten], held: impl Fn(V3) -> Option<usize>, rigids: &[Rigid]) -> Cloth {
        let up = flat.tris.iter().map(|t| { let [a, b, c] = t.map(|i| flat.verts[i as usize]); (b - a).cross(c - a) }).fold(V3::ZERO, |a, b| a + b).unit();
        let eu = (grain - up * grain.dot(up)).unit();
        let ev = up.cross(eu);
        let origin = flat.verts.first().copied().unwrap_or(V3::ZERO);
        let on = |p: V3| [(p - origin).dot(eu), (p - origin).dot(ev)];
        // the outline: edges with a triangle on one side only
        let mut sides: HashMap<([i32; 2], [i32; 2]), ([f32; 2], [f32; 2], i32)> = HashMap::new();
        let key = |p: [f32; 2]| p.map(|a| (a * 1e6).round() as i32);
        for t in &flat.tris { for k in 0..3 {
            let (a, b) = (on(flat.verts[t[k] as usize]), on(flat.verts[t[(k + 1) % 3] as usize]));
            let (ka, kb) = (key(a), key(b));
            if ka == kb { continue; }
            sides.entry((ka.min(kb), ka.max(kb))).or_insert((a, b, 0)).2 += 1;
        } }
        let mut rim: Vec<([f32; 2], [f32; 2])> = sides.into_values().filter(|s| s.2 == 1).map(|s| (s.0, s.1)).collect();
        rim.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        let (mut lo, mut hi) = ([f32::MAX; 2], [f32::MIN; 2]);
        for (a, b) in &rim { for p in [a, b] { for k in 0..2 { lo[k] = lo[k].min(p[k]); hi[k] = hi[k].max(p[k]); } } }
        let n = [0, 1].map(|k| ((hi[k] - lo[k]) / size).round().max(1.0) as usize);
        let step = [0, 1].map(|k| (hi[k] - lo[k]) / n[k] as f32);
        let sub = |a: [f32; 2], b: [f32; 2]| [a[0] - b[0], a[1] - b[1]];
        let far = |a: [f32; 2], b: [f32; 2]| (a[0] - b[0]).hypot(a[1] - b[1]);
        let to_rim = |p: [f32; 2]| rim.iter().map(|(a, b)| {
            let (d, r) = (sub(*b, *a), sub(p, *a));
            let t = ((d[0] * r[0] + d[1] * r[1]) / (d[0] * d[0] + d[1] * d[1])).clamp(0.0, 1.0);
            let q = [a[0] + d[0] * t, a[1] + d[1] * t];
            (far(p, q), q)
        }).min_by(|a, b| a.0.total_cmp(&b.0)).unwrap_or((f32::MAX, p));
        let within = |p: [f32; 2]| rim.iter().filter(|(a, b)| (a[1] > p[1]) != (b[1] > p[1]) && p[0] < a[0] + (b[0] - a[0]) * (p[1] - a[1]) / (b[1] - a[1])).count() % 2 == 1;
        // points of the grid: inside, or moved onto the outline where they are nearly there
        let id = |i: usize, j: usize| i + (n[0] + 1) * j;
        let mut p2 = vec![[0.0f32; 2]; (n[0] + 1) * (n[1] + 1)];
        let mut kind = vec![0u8; p2.len()]; // 0 outside, 1 inside, 2 on the outline
        for j in 0..=n[1] { for i in 0..=n[0] {
            let p = [lo[0] + step[0] * i as f32, lo[1] + step[1] * j as f32];
            let (d, q) = to_rim(p);
            let near = d < 0.28 * step[0].min(step[1]);
            p2[id(i, j)] = if near { q } else { p };
            kind[id(i, j)] = if near { 2 } else { within(p) as u8 };
        } }
        // a corner of the outline takes the nearest point of the grid
        for (a, b) in &rim { for (c, d) in &rim {
            if key(*b) != key(*c) && key(*a) != key(*c) || (key(*a) == key(*c) && key(*b) == key(*d)) { continue; }
            let (at, e) = if key(*b) == key(*c) { (*b, *a) } else { (*a, *b) };
            let (u, v) = (sub(e, at), sub(*d, at));
            if (u[0] * v[0] + u[1] * v[1]) / (far(e, at) * far(*d, at)) < -0.94 { continue; }
            let i = [0, 1].map(|k| ((at[k] - lo[k]) / step[k]).round().clamp(0.0, n[k] as f32) as usize);
            p2[id(i[0], i[1])] = at;
            kind[id(i[0], i[1])] = 2;
        } }
        // where the outline crosses a thread between two points of the grid
        let cut = |a: [f32; 2], b: [f32; 2]| rim.iter().filter_map(|(c, d)| {
            let (r, s, q) = (sub(b, a), sub(*d, *c), sub(*c, a));
            let x = r[0] * s[1] - r[1] * s[0];
            if x.abs() < 1e-14 { return None; }
            let (t, u) = ((q[0] * s[1] - q[1] * s[0]) / x, (q[0] * r[1] - q[1] * r[0]) / x);
            ((-1e-4..=1.0001).contains(&t) && (-1e-4..=1.0001).contains(&u)).then_some(t)
        }).min_by(|p, q| (p - 0.5).abs().total_cmp(&(q - 0.5).abs())).map(|t| [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]);
        let mut me = Cloth { fabric, step, x: vec![], was: vec![], v: vec![], w: vec![], area: vec![], grid: vec![], flat: vec![], fabric_points: 0, stitches: vec![], tris: vec![], threads: vec![], along: vec![], rest: vec![], width: vec![], stiff: vec![], bent: vec![], made_for: 0.0, cells: vec![], links: vec![], pins: vec![], sides: vec![], meets: vec![], round: vec![], edge: vec![], count: 0, near: vec![], found: vec![], gone: V3::ZERO, shift: vec![], sought: vec![], stirred: vec![], stir: 16, boxes: vec![], small_boxes: vec![], patch_at: vec![], small_at: vec![], wide: 0, blown: vec![], patches: vec![], small: vec![], of: vec![], cell: vec![], owns: vec![], strands: vec![], knots: vec![], quads: vec![], pinch: vec![], hand: V3::ZERO, to: V3::ZERO, laid: vec![], fresh: vec![], own: vec![], strung: vec![], now: vec![], work: vec![], taut: vec![], pulled: vec![], sheared: vec![], parts_of: vec![], hot: [vec![], vec![]], air: V3::ZERO };
        let mut name: HashMap<(usize, u8), u32> = HashMap::new();
        let mut point = |me: &mut Cloth, k: (usize, u8), p: [f32; 2]| *name.entry(k).or_insert_with(|| {
            me.x.push(origin + eu * p[0] + ev * p[1]);
            me.grid.push([(k.0 % (n[0] + 1)) as i16, (k.0 / (n[0] + 1)) as i16]);
            me.flat.push(p);
            me.x.len() as u32 - 1
        });
        let middle_in = |a: [f32; 2], b: [f32; 2]| { let m = [(a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5]; within(m) || to_rim(m).0 < 0.1 * step[0].min(step[1]) };
        // threads, piece by piece where the outline parts them; `ways[0]` along u
        let mut joined: std::collections::HashSet<(u32, u32)> = Default::default();
        let mut cuts: HashMap<(usize, u8), u32> = HashMap::new();
        for way in 0..2usize { for line in 0..=n[1 - way] {
            let at = |k: usize| if way == 0 { id(k, line) } else { id(line, k) };
            let mut some: Vec<u32> = vec![];
            let mut flush = |me: &mut Cloth, some: &mut Vec<u32>| {
                if some.len() > 1 {
                    me.threads.push(Thread { from: me.along.len() as u32, n: some.len() as u32, way: way as u8, pull: fabric.pull[way], slack: BUCKLED });
                    for p in some.windows(2) { joined.insert((p[0].min(p[1]), p[0].max(p[1]))); }
                    me.along.extend(some.iter());
                }
                some.clear();
            };
            for k in 0..=n[way] {
                let here = at(k);
                if kind[here] > 0 { let i = point(&mut me, (here, 0), p2[here]); if some.last() != Some(&i) { some.push(i); } }
                if k == n[way] { break; }
                let next = at(k + 1);
                match (kind[here], kind[next]) {
                    (1, 0) | (0, 1) => if let Some(q) = cut(p2[here], p2[next]) {
                        let i = point(&mut me, (here, 1 + way as u8), q);
                        cuts.insert((here, way as u8), i);
                        if kind[here] == 1 { some.push(i); flush(&mut me, &mut some); } else { some.push(i); }
                    } else { flush(&mut me, &mut some); },
                    (0, _) => {}
                    (2, 2) => if !middle_in(p2[here], p2[next]) { flush(&mut me, &mut some); },
                    (_, 0) => flush(&mut me, &mut some),
                    _ => {}
                }
            }
            flush(&mut me, &mut some);
        } }
        // cells: whole ones shear, the ones the outline cuts are filled with triangles
        let mut whole: [Vec<([u32; 4], f32)>; 4] = Default::default();
        let mut extra: Vec<(u32, u32)> = vec![];
        let cross = |a: [f32; 2], b: [f32; 2], c: [f32; 2]| (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
        for j in 0..n[1] { for i in 0..n[0] {
            let c = [id(i, j), id(i + 1, j), id(i + 1, j + 1), id(i, j + 1)];
            let side = [(c[0], 0u8), (c[1], 1), (c[3], 0), (c[0], 1)];
            let mut ring: Vec<u32> = vec![];
            for k in 0..4 {
                if kind[c[k]] > 0 { ring.push(point(&mut me, (c[k], 0), p2[c[k]])); }
                if let Some(i) = cuts.get(&side[k]) { ring.push(*i); }
            }
            ring.dedup();
            if ring.len() < 3 { continue; }
            let mid = ring.iter().fold([0.0; 2], |s, i| [s[0] + me.flat[*i as usize][0] / ring.len() as f32, s[1] + me.flat[*i as usize][1] / ring.len() as f32]);
            if !within(mid) { continue; }
            if ring.len() == 4 && c.iter().all(|c| kind[*c] > 0) {
                let q = [ring[0], ring[1], ring[2], ring[3]];
                whole[i % 2 + 2 * (j % 2)].push((q, 0.0));
                let t = if (i + j) % 2 == 0 { [[0, 1, 2], [0, 2, 3]] } else { [[0, 1, 3], [1, 2, 3]] };
                me.tris.extend(t.map(|t| t.map(|k| q[k])));
                me.cell.extend([[i as i16, j as i16]; 2]);
            } else {
                // from the corner that sees the others best
                let m = ring.len();
                let thin = |s: usize| (1..m - 1).map(|k| cross(me.flat[ring[s] as usize], me.flat[ring[(s + k) % m] as usize], me.flat[ring[(s + k + 1) % m] as usize])).fold(f32::MAX, f32::min);
                let s = (0..m).max_by(|a, b| thin(*a).total_cmp(&thin(*b))).unwrap_or(0);
                for k in 1..m - 1 {
                    let t = [ring[s], ring[(s + k) % m], ring[(s + k + 1) % m]];
                    if cross(me.flat[t[0] as usize], me.flat[t[1] as usize], me.flat[t[2] as usize]) < 1e-9 { continue; }
                    me.tris.push(t);
                    me.cell.push([i as i16, j as i16]);
                    for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] { extra.push((a.min(b), a.max(b))); }
                }
            }
        } }
        extra.sort_unstable();
        extra.dedup();
        me.links = extra.into_iter().filter(|e| !joined.contains(e)).map(|(a, b)| (a, b, far(me.flat[a as usize], me.flat[b as usize]))).collect();
        for some in whole { me.cells.extend(some); }
        for (q, c) in &mut me.cells { *c = shear(q.map(|i| me.x[i as usize]), step); }
        // weight, and how much fabric each thread stands for
        let count = me.x.len();
        me.patch();
        me.area = vec![0.0; count];
        me.round = vec![vec![]; count];
        let mut uses: HashMap<(u32, u32), u32> = HashMap::new();
        for (k, t) in me.tris.iter().enumerate() {
            let a = cross(me.flat[t[0] as usize], me.flat[t[1] as usize], me.flat[t[2] as usize]) * 0.5;
            for i in t { me.area[*i as usize] += a / 3.0; me.round[*i as usize].push(k as u32); }
            for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] { *uses.entry((a.min(b), a.max(b))).or_default() += 1; }
        }
        me.edge = vec![false; count];
        for ((a, b), n) in &uses { if *n == 1 { me.edge[*a as usize] = true; me.edge[*b as usize] = true; } }
        me.w = me.area.iter().map(|a| 1.0 / (fabric.weight * a.max(0.02 * step[0] * step[1]))).collect();
        me.rest = vec![0.0; me.along.len()];
        me.width = vec![0.0; me.along.len()];
        me.stiff = vec![0.0; me.along.len()];
        for t in &me.threads {
            let (from, n, way) = (t.from as usize, t.n as usize, t.way as usize);
            for k in from..from + n - 1 {
                let (a, b) = (me.along[k] as usize, me.along[k + 1] as usize);
                me.rest[k] = far(me.flat[a], me.flat[b]);
                me.width[k] = if me.edge[a] && me.edge[b] && uses.get(&((a.min(b)) as u32, (a.max(b)) as u32)) == Some(&1) { 0.5 } else { 1.0 } * step[1 - way];
            }
            for k in from + 1..from + n - 1 { me.stiff[k] = fabric.bend[way] * me.width[k]; }
        }
        me.fabric_points = count;
        for b in battens { me.sew(b, on, size); }
        let count = me.x.len();
        me.was = me.x.clone();
        me.v = vec![V3::ZERO; count];
        me.blown = vec![V3::ZERO; count];
        for i in 0..count { if let Some(part) = held(me.x[i]) { let r = &rigids[part]; me.pins.push((i as u32, part as u32, r.q.conj().rot(me.x[i] - r.pos))); me.w[i] = 0.0; } }
        for (t, b) in me.threads.iter().filter(|t| t.way == 2).zip(battens) {
            let Some((part, long)) = b.clamp else { continue };
            let r = &rigids[part];
            for i in &me.along[t.from as usize..(t.from + t.n) as usize] {
                let i = *i as usize;
                if (me.x[i] - b.from).len() < long + 1e-5 { me.pins.push((i as u32, part as u32, r.q.conj().rot(me.x[i] - r.pos))); me.w[i] = 0.0; }
            }
        }
        // at a clamp only the free half of the bend gives
        for t in &me.threads { for k in t.from as usize + 1..(t.from + t.n) as usize - 1 {
            let fixed = |k: usize| me.w[me.along[k] as usize] == 0.0;
            if fixed(k) && fixed(k - 1) != fixed(k + 1) { me.stiff[k] *= 2.0; }
        } }
        me.own = me.w.clone();
        me.group();
        me.shift = vec![V3::ZERO; count];
        me.stirred = vec![0; count];
        me.fresh = vec![false; count];
        let unseen = Seen { from: v3(1e9, 0.0, 0.0), left: 0.0, at: V3::ZERO, out: V3::ZERO };
        me.sides = rigids.iter().enumerate().filter(|(_, r)| r.collides).map(|(k, _)| Side { part: k as u32, points: vec![unseen; count], middles: vec![(V3::ZERO, V3::ZERO); me.cells.len()], on: vec![], over: vec![] }).collect();
        me.laid = vec![false; count];
        me.strung = vec![0.0; count];
        me.now = vec![0.0; count];
        me
    }

    /// Adds a batten's points and stitches each one that lies on the fabric to it.
    fn sew(&mut self, b: &Batten, on: impl Fn(V3) -> [f32; 2], size: f32) {
        let long = (b.to - b.from).len();
        let n = (long / size).ceil().max(4.0) as usize;
        let (l, from) = (long / n as f32, self.along.len());
        for k in 0..=n {
            let p = b.from.lerp(b.to, k as f32 / n as f32);
            let (i, q) = (self.x.len() as u32, on(p));
            self.x.push(p); self.flat.push(q); self.grid.push([i16::MIN / 2; 2]); self.edge.push(false); self.round.push(vec![]);
            self.w.push(1.0 / (b.density * b.wide * b.thick * l * if k == 0 || k == n { 0.5 } else { 1.0 }));
            self.along.push(i); self.rest.push(l); self.width.push(1.0);
            self.stiff.push(if k == 0 || k == n { 0.0 } else { b.young * b.wide * b.thick.powi(3) / 12.0 });
            for t in &self.tris {
                let [a, c, d] = t.map(|i| self.flat[i as usize]);
                let cross = |a: [f32; 2], b: [f32; 2], c: [f32; 2]| (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
                let all = cross(a, c, d);
                let share = [cross(q, c, d) / all, cross(a, q, d) / all, cross(a, c, q) / all];
                if share.iter().all(|s| *s > -1e-3) { self.stitches.push(Stitch { node: i, tri: *t, share }); break; }
            }
        }
        let pull = b.young * b.wide * b.thick;
        self.threads.push(Thread { from: from as u32, n: n as u32 + 1, way: 2, pull, slack: pull });
    }
    /// The points along batten `k`.
    pub fn batten(&self, k: usize) -> &[u32] { self.threads.iter().filter(|t| t.way == 2).nth(k).map_or(&[], |t| &self.along[t.from as usize..(t.from + t.n) as usize]) }

    /// Sorts the triangles into patches, and gives every corner and side to one triangle.
    fn patch(&mut self) {
        let key = |c: [i16; 2]| (c[1] >> 2, c[0] >> 2, c[1] >> 1, c[0] >> 1);
        let mut order: Vec<usize> = (0..self.tris.len()).collect();
        order.sort_by_key(|k| (key(self.cell[*k]), *k));
        self.tris = order.iter().map(|k| self.tris[*k]).collect();
        self.cell = order.iter().map(|k| self.cell[*k]).collect();
        let face = |at: [i16; 2]| Face { at, out: V3::ZERO, turn: [0.0; 2] };
        let mut last = ([i16::MIN; 2], [i16::MIN; 2]);
        for (k, c) in self.cell.iter().enumerate() {
            let (k, at) = (k as u32, (c.map(|c| c >> 2), c.map(|c| c >> 1)));
            if last.0 != at.0 {
                let s = self.small.len() as u32;
                self.patches.push(Patch { tris: [k, k], points: [0; 2], small: [s, s], low: V3::ZERO, high: V3::ZERO, went: V3::ZERO, stray: 0.0, face: face(at.0), bent: 1e9, wide: around(std::iter::empty()), boxed: u32::MAX, moved: false });
            }
            if last.1 != at.1 || last.0 != at.0 { self.small.push(Small { tris: [k, k], points: [0; 2], boxes: 0, face: face(at.1), moved: false }); }
            last = at;
            self.small.last_mut().unwrap().tris[1] = k + 1;
            let p = self.patches.last_mut().unwrap();
            (p.tris[1], p.small[1]) = (k + 1, self.small.len() as u32);
        }
        let most = self.patches.iter().fold([0; 2], |m, p| [m[0].max(p.face.at[0] as usize + 1), m[1].max(p.face.at[1] as usize + 1)]);
        self.wide = most[0];
        (self.patch_at, self.small_at) = (vec![u32::MAX; most[0] * most[1]], vec![u32::MAX; 4 * most[0] * most[1]]);
        for (k, p) in self.patches.iter().enumerate() { self.patch_at[p.face.at[0] as usize + most[0] * p.face.at[1] as usize] = k as u32; }
        for (k, s) in self.small.iter().enumerate() { self.small_at[s.face.at[0] as usize + 2 * most[0] * s.face.at[1] as usize] = k as u32; }
        let mut n = 0;
        for s in &mut self.small { s.boxes = n; n += (s.tris[1] - s.tris[0]).div_ceil(4); }
        self.boxes = vec![[V4::ZERO; 4]; n as usize];
        self.small_boxes = vec![[V3::ZERO; 4]; self.small.len()];
        for p in &mut self.patches {
            let mut some: Vec<u32> = self.tris[p.tris[0] as usize..p.tris[1] as usize].iter().flatten().copied().collect();
            some.sort_unstable();
            some.dedup();
            p.points = [self.of.len() as u32, (self.of.len() + some.len()) as u32];
            self.of.extend(some);
        }
        for s in &mut self.small {
            let mut some: Vec<u32> = self.tris[s.tris[0] as usize..s.tris[1] as usize].iter().flatten().copied().collect();
            some.sort_unstable();
            some.dedup();
            s.points = [self.of.len() as u32, (self.of.len() + some.len()) as u32];
            self.of.extend(some);
        }
        let mut taken = std::collections::HashSet::new();
        self.owns = self.tris.iter().map(|t| (0..3).map(|k| {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            (taken.insert((a, a)) as u8) << k | (taken.insert((a.min(b), a.max(b))) as u8) << (3 + k)
        }).sum()).collect();
    }

    /// Bending is a straight sum of the points' places, so each thread's answer to it is worked
    /// out once for a step of `h`: `(M + h² K)` in five bands, factored.
    fn prepare(&mut self, h: f32) {
        self.made_for = h;
        self.bent = vec![[0.0; 3]; self.along.len()];
        for t in &self.threads {
            let (from, n) = (t.from as usize, t.n as usize);
            let mut a = vec![[0.0f64; 3]; n];
            for k in 0..n { let w = self.w[self.along[from + k] as usize]; a[k][0] = if w > 0.0 { 1.0 / f64::from(w) } else { 1e3 }; }
            for k in 1..n.max(2) - 1 {
                let (c, s) = self.bow(from + k);
                let s = f64::from(s) * f64::from(h * h);
                let c = c.map(f64::from);
                for p in 0..3 { for q in 0..=p { a[k + p - 1][p - q] += s * c[p] * c[q]; } }
            }
            // L D Lᵀ
            for k in 0..n {
                if k > 1 { a[k][2] /= a[k - 2][0]; }
                if k > 0 { let two = if k > 1 { a[k][2] * a[k - 1][1] * a[k - 2][0] } else { 0.0 }; a[k][1] = (a[k][1] - two) / a[k - 1][0]; }
                let d = a[k][0] - if k > 0 { a[k][1] * a[k][1] * a[k - 1][0] } else { 0.0 } - if k > 1 { a[k][2] * a[k][2] * a[k - 2][0] } else { 0.0 };
                a[k][0] = d;
            }
            for k in 0..n { self.bent[from + k] = [(f64::from(h * h) / a[k][0]) as f32, a[k][1] as f32, a[k][2] as f32]; }
        }
        for ((s, lane), t) in self.lanes() { for k in 0..self.threads[t].n as usize { let b = self.bent[self.threads[t].from as usize + k]; for c in 0..3 { self.knots[s + k].bent[c].0[lane] = b[c]; } } }
    }
    /// Which threads are solved together: each thread's strand (its first knot) and place in it.
    fn lanes(&self) -> Vec<((usize, usize), usize)> {
        let (mut all, mut from) = (vec![], 0);
        for way in 0..3 {
            let mut some: Vec<usize> = (0..self.threads.len()).filter(|t| self.threads[*t].way == way).collect();
            some.sort_by_key(|t| self.threads[*t].n);
            for four in some.chunks(4) { for (lane, t) in four.iter().enumerate() { all.push(((from, lane), *t)); } from += self.threads[four[four.len() - 1]].n as usize; }
        }
        all
    }
    /// Puts threads that run the same way together in fours, and cells that share no point.
    fn group(&mut self) {
        let none = Knot { i: [0; 4], rest: F4::ZERO, give: [F4::all(1.0); 2], bend: F4::ZERO, inv: [F4::ZERO; 2], bent: [F4::ZERO; 3] };
        for ((from, lane), t) in self.lanes() {
            let t = self.threads[t];
            if lane == 0 { self.strands.push(Strand { from: from as u32, n: 0, way: t.way }); }
            let s = self.strands.last_mut().unwrap();
            s.n = s.n.max(t.n);
            self.knots.resize(from + s.n as usize, none);
        }
        for ((from, lane), t) in self.lanes() {
            let t = self.threads[t];
            let n = self.strands.iter().find(|s| s.from as usize == from).unwrap().n as usize;
            for k in 0..n {
                let at = t.from as usize + k.min(t.n as usize - 1);
                self.knots[from + k].i[lane] = self.along[at];
                if k + 1 < t.n as usize {
                    let q = &mut self.knots[from + k];
                    q.rest.0[lane] = self.rest[at];
                    let give = self.rest[at] / self.width[at];
                    q.give[0].0[lane] = give / t.pull; q.give[1].0[lane] = give / t.slack;
                    if k > 0 {
                        let (a, b) = (self.rest[at - 1], self.rest[at]);
                        q.bend.0[lane] = self.stiff[at] * 2.0 / (a + b);
                        q.inv[0].0[lane] = 1.0 / a; q.inv[1].0[lane] = 1.0 / b;
                    }
                }
            }
            // a strand of fewer than four threads: the last ones are the first again, with no weight
            if lane == 0 { for l in 1..4 { for k in 0..n { self.knots[from + k].i[l] = self.along[t.from as usize]; } } }
        }
        let mut from = 0;
        while from < self.cells.len() {
            // cells come in runs that share no point
            let mut to = from + 1;
            while to < self.cells.len() && to - from < 4 && (from..to).all(|k| self.cells[k].0.iter().all(|i| !self.cells[to].0.contains(i))) { to += 1; }
            let mut q = Quad { i: [[0; 4]; 4], on: F4::ZERO, rest: F4::ZERO };
            for lane in 0..4 {
                let c = &self.cells[if from + lane < to { from + lane } else { from }];
                for k in 0..4 { q.i[k][lane] = c.0[k]; }
                q.rest.0[lane] = c.1;
                q.on.0[lane] = if from + lane < to { 1.0 } else { 0.0 };
            }
            self.quads.push(q);
            from = to;
        }
        self.parts_of = vec![[vec![], vec![]]; self.x.len()];
        for (k, s) in self.strands.iter().enumerate() { for i in self.knots[s.from as usize..][..s.n as usize].iter().flat_map(|k| k.i) { self.parts_of[i as usize][0].push(k as u32); } }
        for (k, q) in self.quads.iter().enumerate() { for i in q.i.iter().flatten() { self.parts_of[*i as usize][1].push(k as u32); } }
        for some in self.parts_of.iter_mut().flatten() { some.sort_unstable(); some.dedup(); }
        self.hot = [vec![false; self.strands.len()], vec![false; self.quads.len()]];
        self.taut = vec![F4::all(1.0); self.knots.len()];
        self.pulled = vec![F4::ZERO; self.knots.len()];
        self.sheared = vec![(F4::ZERO, V4::ZERO); self.quads.len()];
        self.work = vec![Pull::default(); self.strands.iter().map(|s| s.n as usize).max().unwrap_or(0)];
    }
    /// How point `k` of a thread bends it: its and its neighbours' shares in the bend, and the stiffness.
    fn bow(&self, k: usize) -> ([f32; 3], f32) {
        let (a, b) = (self.rest[k - 1], self.rest[k]);
        ([1.0 / a, -1.0 / a - 1.0 / b, 1.0 / b], self.stiff[k] * 2.0 / (a + b))
    }

    /// Takes hold of the fabric round `node`, a pinch of it, and pulls it towards `to`.
    pub fn grab(&mut self, node: usize, to: V3) {
        if self.pinch.is_empty() {
            let (p, g, r) = (self.x[node], self.grid[node], 2.5 * self.step[0].max(self.step[1]));
            self.hand = p;
            for i in 0..self.x.len() {
                let d = (self.x[i] - p).len();
                if (i == node || apart(self.grid[i], g) < 5) && d < r { self.pinch.push((i as u32, self.x[i] - p, 1.0 - (d / r) * (d / r))); }
            }
        }
        self.to = to;
    }
    pub fn let_go(&mut self) { self.pinch.clear(); }

    pub fn step(&mut self, h: f32, gravity: V3, wind: V3, keep: f32, rigids: &[Rigid]) {
        if self.made_for != h { self.prepare(h); }
        if self.count % BREATH == 0 { self.blow(h * BREATH as f32, wind); }
        self.count = self.count.wrapping_add(1);

        for i in 0..self.x.len() {
            self.was[i] = self.x[i];
            if self.own[i] == 0.0 { continue; }
            // a light point pulled hard rings sideways like a string, faster than the step can follow:
            // it gets the inertia to be followed, and no more weight
            self.strung[i] = self.now[i].max(self.strung[i] * 0.98);
            let share = 1.0 / (if self.laid[i] { PRESSED } else { 1.5 } * self.strung[i] * self.own[i]).clamp(1.0, 4.0);
            self.w[i] = self.own[i] * share;
            self.v[i] = (self.v[i] + (gravity + self.blown[i]) * (h * share)) * keep;
            self.x[i] += self.v[i] * h;
        }
        self.laid.fill(false);
        for &(i, part, at) in &self.pins { self.x[i as usize] = rigids[part as usize].at(at); }
        let per = 1.0 / (h * h);
        // a hand goes 3 m/s at most, however fast the pointer jumps
        let go = self.to - self.hand;
        self.hand += go * (3.0 * h / go.len().max(3.0 * h));
        // and pulls with six times the piece's weight at most: fabric this size would tear at more
        let most = 6.0 * 9.81 * self.fabric.weight * self.area.iter().sum::<f32>() / 250.0;
        for &(i, off, s) in &self.pinch {
            let (i, d) = (i as usize, self.hand + off - self.x[i as usize]);
            let k = 250.0 / self.pinch.len() as f32 * s * self.w[i];
            self.x[i] += d * ((most / d.len().max(most)) * k / (k + per));
        }
        self.bend();
        self.steady();
        self.hold_stitches();
        // a few light points can carry all of the wind on a piece, and pass it on from one thread to
        // the next: that takes more than one pass
        self.pulled.fill(F4::ZERO);
        self.sheared.fill((F4::ZERO, V4::ZERO));
        for pass in 0..PASSES {
            self.shear(per, pass > 0);
            // shear is passed on from cell to cell, so once is not enough to hold a drape up
            if pass == 0 { self.shear(per, false); }
            self.stretch(per, pass > 0);
            self.hold_stitches();
            if pass + 1 == PASSES || !self.too_long() { break; }
            self.press(rigids);
        }
        self.string();
        self.touch_parts(rigids, false);
        self.find_meets();
        self.touch_self(0);
        self.touch_parts(rigids, true);
        // layers that hold each other must not pull the threads long either
        for _ in 0..3 {
            if self.meets.is_empty() || !self.too_long() { break; }
            self.stretch(per, true);
            self.press(rigids);
            self.touch_self(0);
        }
        for round in 0..ROUNDS {
            self.keep_apart(round > 0);
            // what touching has stopped or pushed aside may now be in the way of others
            let from = self.meets.len();
            if !self.look_again() { break; }
            self.touch_self(from);
        }
        // what the touching itself moved counts too
        self.drift(false);
        for p in &mut self.patches { p.bent += p.stray; }
        for n in &mut self.near { n.closed += closing(&self.patches[n.a as usize], &self.patches[n.b as usize]); }
        let inv = 1.0 / h;
        for i in 0..self.x.len() { self.v[i] = (self.x[i] - self.was[i]) * inv; }
        self.lose(h);
    }

    /// Air: each triangle is pushed along its normal by the wind across it, and dragged a little along it.
    fn blow(&mut self, h: f32, wind: V3) {
        let mut sum = V3::ZERO;
        self.blown.fill(V3::ZERO);
        for t in &self.tris {
            let i = t.map(|i| i as usize);
            let n2 = (self.x[i[1]] - self.x[i[0]]).cross(self.x[i[2]] - self.x[i[0]]);
            let area2 = n2.len();
            if area2 < 1e-12 { continue; }
            let n = n2 * (1.0 / area2);
            let by = wind - (self.v[i[0]] + self.v[i[1]] + self.v[i[2]]) * (1.0 / 3.0);
            let across = by.dot(n);
            // 1.2 kg/m³ of air; a plate's normal force coefficient 1.3, 0.05 along it
            let f = n * (0.39 * area2 * across * across.abs()) + (by - n * across) * (0.015 * area2 * by.len());
            sum += f;
            // no point is blown faster than the wind
            for k in i {
                let dv = f * (self.own[k] / 3.0);
                self.blown[k] += dv * (1.0f32).min(by.len() / (h * dv.len()).max(1e-9));
            }
        }
        self.air = sum;
    }

    fn bend(&mut self) {
        for s in self.strands.iter().filter(|s| s.n > 2) {
            let n = s.n as usize;
            let (knots, r) = (&self.knots[s.from as usize..][..n], &mut self.work[..n]);
            let (mut p, mut q) = (V4::get(&self.x, &knots[0].i), V4::get(&self.x, &knots[1].i));
            for r in r.iter_mut() { r.dir = V4::ZERO; }
            for k in 1..n - 1 {
                let c = &knots[k];
                let next = V4::get(&self.x, &knots[k + 1].i);
                let f = ((next - q) * c.inv[1] - (q - p) * c.inv[0]) * c.bend;
                r[k - 1].dir = r[k - 1].dir - f * c.inv[0];
                r[k].dir = r[k].dir + f * (c.inv[0] + c.inv[1]);
                r[k + 1].dir = r[k + 1].dir - f * c.inv[1];
                (p, q) = (q, next);
            }
            let (mut one, mut two) = (V4::ZERO, V4::ZERO);
            for k in 0..n { let d = r[k].dir - one * knots[k].bent[1] - two * knots[k].bent[2]; r[k].dir = d; (two, one) = (one, d); }
            let (mut one, mut two) = (V4::ZERO, V4::ZERO);
            for k in (0..n).rev() { let d = r[k].dir * knots[k].bent[0] - one - two; r[k].dir = d; if k > 0 { one = d * knots[k].bent[1]; two = if k + 1 < n { r[k + 1].dir * knots[k + 1].bent[2] } else { V4::ZERO }; } }
            for k in 0..n { let on = F4(knots[k].i.map(|i| if self.w[i as usize] > 0.0 { 1.0 } else { 0.0 })); (r[k].dir * on).add_to(&mut self.x, &knots[k].i); }
        }
    }

    /// A thread pulled tight swings back faster than a step can follow. So its pull holds its points
    /// together sideways too: what they move in this step is worked out with that, for the whole
    /// thread at once. It only ever takes motion out, and none of what they move together.
    fn steady(&mut self) {
        for s in &self.strands {
            let (from, n) = (s.from as usize, s.n as usize);
            let (knots, r) = (&self.knots[from..from + n], &mut self.work[..n]);
            let mut last = F4::ZERO;
            for k in 0..n {
                let i = &knots[k].i;
                let went = V4::get(&self.x, i) - V4::get(&self.was, i);
                let m = F4(i.map(|i| { let w = self.own[i as usize]; if w > 0.0 { 1.0 / w } else { 1e3 } }));
                // the pull in the last step over the length
                let hold = if k + 1 < n { let f = F4::ZERO - self.pulled[from + k]; f.most(F4::ZERO) / (knots[k].rest + (F4::ZERO - knots[k].rest + F4::all(1e-6)).most(F4::ZERO)) } else { F4::ZERO };
                let (mut d, mut b) = (m + last + hold, went * m);
                if k > 0 { let f = last * r[k - 1].turn; d = d - f * last; b = b + r[k - 1].dir * last; }
                let inv = F4::all(1.0) / d;
                (r[k].turn, r[k].dir, r[k].over) = (inv, b * inv, hold);
                last = hold;
            }
            let mut next = V4::ZERO;
            for k in (0..n).rev() {
                next = r[k].dir + next * (r[k].over * r[k].turn);
                r[k].dir = next;
            }
            for k in 0..n {
                let i = &knots[k].i;
                let on = F4(i.map(|i| if self.w[i as usize] > 0.0 { 1.0 } else { 0.0 }));
                let went = V4::get(&self.x, i) - V4::get(&self.was, i);
                r[k].dir = (r[k].dir - went) * on;
            }
            for k in 0..n { r[k].dir.add_to(&mut self.x, &knots[k].i); }
        }
    }

    fn hold_stitches(&mut self) {
        for s in &self.stitches {
            let (i, t) = (s.node as usize, s.tri.map(|i| i as usize));
            let w = t.map(|i| self.w[i]);
            let all = self.w[i] + w[0] * s.share[0] * s.share[0] + w[1] * s.share[1] * s.share[1] + w[2] * s.share[2] * s.share[2];
            if all == 0.0 { continue; }
            // a little give, or a point with a small share would be thrown far to close a small gap
            let all = all + 0.03 * (w[0] + w[1] + w[2]);
            let d = (self.x[t[0]] * s.share[0] + self.x[t[1]] * s.share[1] + self.x[t[2]] * s.share[2] - self.x[i]) * (1.0 / all);
            self.x[i] += d * self.w[i];
            for k in 0..3 { self.x[t[k]] -= d * (w[k] * s.share[k]); }
        }
    }

    /// Shear and twist, cell by cell; with `hot`, only where a point is pulled too long.
    fn shear(&mut self, per: f32, hot: bool) {
        let area = self.step[0] * self.step[1];
        let (give, twist_give) = (F4::all(per / (self.fabric.shear * area)), F4::all(per * area / (2.0 * self.fabric.twist)));
        for ((q, done), is_hot) in self.quads.iter().zip(&mut self.sheared).zip(&self.hot[1]) {
            if hot && !is_hot { continue; }
            let p = q.i.each_ref().map(|i| V4::get(&self.x, i));
            let w = q.i.map(|i| F4(i.map(|i| self.w[i as usize])));
            let (iu, iv) = (F4::all(0.5 / self.step[0]), F4::all(0.5 / self.step[1]));
            let u = ((p[1] - p[0]) + (p[2] - p[3])) * iu;
            let v = ((p[3] - p[0]) + (p[2] - p[1])) * iv;
            // how far its threads are from square (the sine of the shear) and how each corner changes that
            let c = u.dot(v) - q.rest;
            let (a, b) = (v * iu, u * iv);
            let (g, k) = (a + b, a - b);
            let s = (w[0] + w[2]) * g.dot(g) + (w[1] + w[3]) * k.dot(k);
            // threads that touch their neighbours lock: past about 30° shear gets much stiffer
            let c4 = c * c * F4::all(4.0);
            let give = give / (F4::all(1.0) + c4 * c4);
            let l = (F4::ZERO - c - give * done.0) / (s + give) * q.on;
            done.0 = done.0 + l;
            // a cell with one corner lifted off the plane of the others is twisted
            let (g, k) = (g * l, k * l);
            let lift = p[0] - p[1] + p[2] - p[3] + (g * (w[2] - w[0]) - k * (w[1] - w[3]));
            let d = (lift - done.1 * twist_give) * (q.on / (w[0] + w[1] + w[2] + w[3] + twist_give));
            done.1 = done.1 + d;
            ((V4::ZERO - g - d) * w[0]).add_to(&mut self.x, &q.i[0]);
            ((k + d) * w[1]).add_to(&mut self.x, &q.i[1]);
            ((g - d) * w[2]).add_to(&mut self.x, &q.i[2]);
            ((d - k) * w[3]).add_to(&mut self.x, &q.i[3]);
        }
        for &(a, b, rest) in &self.links {
            let (a, b) = (a as usize, b as usize);
            let d = self.x[b] - self.x[a];
            let (len, w) = (d.len(), self.w[a] + self.w[b]);
            if len < 1e-9 || w == 0.0 { continue; }
            // a triangle's long side, as stiff as its fabric is in shear
            let p = d * ((len - rest) / (len * (w + rest * per / (2.0 * self.fabric.shear * rest))));
            self.x[a] += p * self.w[a];
            self.x[b] -= p * self.w[b];
        }
    }

    /// Every pull along a thread at once: each link shares a point with the next, so its links'
    /// pulls form three bands. With `hot`, only threads with a point that is pulled too long.
    fn stretch(&mut self, per: f32, hot: bool) {
        let per = F4::all(per);
        for (s, is_hot) in self.strands.iter().zip(&self.hot[0]) {
            if hot && !is_hot { continue; }
            let (from, n) = (s.from as usize, s.n as usize);
            let (knots, r) = (&self.knots[from..from + n], &mut self.work[..n]);
            let (taut, done) = (&mut self.taut[from..from + n], &mut self.pulled[from..from + n]);
            let mut p = V4::get(&self.x, &knots[0].i);
            r[0].w = F4(knots[0].i.map(|i| self.w[i as usize]));
            for k in 0..n - 1 {
                let q = V4::get(&self.x, &knots[k + 1].i);
                let d = q - p;
                let len = d.dot(d).sqrt().most(F4::all(1e-9));
                (r[k].dir, r[k].over, p) = (d * (F4::all(1.0) / len), len - knots[k].rest, q);
                r[k + 1].w = F4(knots[k + 1].i.map(|i| self.w[i as usize]));
                r[k].turn = if k > 0 { r[k - 1].dir.dot(r[k].dir) } else { F4::ZERO };
            }
            // which links are pulled is settled with the pull itself, starting from the last step's
            for _ in 0..4 {
                let (mut was, mut off) = ([F4::ZERO; 2], F4::ZERO);
                for k in 0..n - 1 {
                    let give = per * (knots[k].give[1] + (knots[k].give[0] - knots[k].give[1]) * taut[k]);
                    let wb = r[k + 1].w;
                    let m = F4::all(1.0) / (r[k].w + wb + give - off * was[0]);
                    let to = if k + 2 < n { F4::ZERO - wb * r[k + 1].turn } else { F4::ZERO };
                    was = [to * m, (F4::ZERO - r[k].over - give * done[k] - off * was[1]) * m];
                    off = to;
                    r[k].pull = was;
                }
                let (mut l, mut differ) = (F4::ZERO, F4::ZERO);
                for k in (0..n - 1).rev() {
                    l = r[k].pull[1] - r[k].pull[0] * l;
                    r[k].pull[1] = l;
                    let pulls = (done[k] + l).below();
                    differ = differ + (pulls - taut[k]) * (pulls - taut[k]);
                    taut[k] = pulls;
                }
                if differ == F4::ZERO || s.way == 2 { break; }
            }
            let mut last = V4::ZERO;
            for k in 0..n {
                let f = if k + 1 < n { done[k] = done[k] + r[k].pull[1]; r[k].dir * r[k].pull[1] } else { V4::ZERO };
                ((last - f) * r[k].w).add_to(&mut self.x, &knots[k].i);
                last = f;
            }
        }
    }
    /// Whether any thread is still pulled too long, and which of its points.
    fn too_long(&mut self) -> bool {
        for some in &mut self.hot { some.fill(false); }
        let (mut any, most) = (false, F4::all(0.05 * self.step[0].min(self.step[1])));
        for s in &self.strands {
            let knots = &self.knots[s.from as usize..][..s.n as usize];
            let mut p = V4::get(&self.x, &knots[0].i);
            for k in 0..knots.len() - 1 {
                let q = V4::get(&self.x, &knots[k + 1].i);
                let (d, long) = (q - p, knots[k].rest + most);
                p = q;
                let over = d.dot(d) - long * long;
                if over.top() <= 0.0 { continue; }
                for l in 0..4 { if over.0[l] > 0.0 {
                    any = true;
                    for i in [knots[k].i[l], knots[k + 1].i[l]] { for (hot, some) in self.hot.iter_mut().zip(&self.parts_of[i as usize]) { for k in some { hot[*k as usize] = true; } } }
                } }
            }
        }
        any
    }
    /// How hard each point is strung: its pulls over their lengths.
    fn string(&mut self) {
        self.now.fill(0.0);
        for s in &self.strands { for k in s.from as usize..(s.from + s.n) as usize - 1 {
            let (a, b) = (&self.knots[k], &self.knots[k + 1]);
            for l in 0..4 { let f = self.pulled[k].0[l]; if f < 0.0 && a.rest.0[l] > 0.0 { let f = -f / a.rest.0[l]; self.now[a.i[l] as usize] += f; self.now[b.i[l] as usize] += f; } }
        } }
    }

    /// Fabric rubs against itself as it moves: neighbours' speeds draw together.
    fn lose(&mut self, h: f32) {
        for way in 0..3 {
            let s = if way == 2 { 0.02 } else { (self.fabric.loss * h / (self.step[way] * self.step[way])).min(0.24) };
            for t in self.threads.iter().filter(|t| t.way as usize == way) {
                let along = &self.along[t.from as usize..(t.from + t.n) as usize];
                let mut p = self.v[along[0] as usize];
                let mut left = V3::ZERO;
                for k in 0..along.len() {
                    let i = along[k] as usize;
                    let right = if k + 1 < along.len() { let q = self.v[along[k + 1] as usize]; let d = q - p; p = q; d } else { V3::ZERO };
                    if self.w[i] > 0.0 { self.v[i] += (right - left) * s; }
                    left = right;
                }
            }
        }
    }

    /// How far the fabric's middle stays from a part, and from another layer, m: its thickness and
    /// enough that a cell bent over a sharp edge clears it.
    pub fn gaps(&self) -> (f32, f32) { let s = self.step[0].max(self.step[1]); (0.5 * self.fabric.thick + 0.2 * s, self.fabric.thick + 0.2 * s) }

    /// How each patch goes in this step; with `start`, also where it is and how it faces as the step starts.
    fn drift(&mut self, start: bool) {
        for i in 0..self.x.len() { self.shift[i] = self.x[i] - self.was[i]; }
        for p in &mut self.patches {
            let some = &self.of[p.points[0] as usize..p.points[1] as usize];
            let sum = some.iter().fold(V3::ZERO, |s, i| s + self.shift[*i as usize]);
            p.went = sum * (1.0 / some.len() as f32);
            p.stray = some.iter().map(|i| (self.shift[*i as usize] - p.went).len2()).fold(0.0, f32::max).sqrt() + 1e-7;
            if start { (p.low, p.high) = around(some.iter().map(|i| self.was[*i as usize])); }
        }
        if start { for k in 0..self.patches.len() { self.look(k); } }
    }

    /// How a patch and its smaller pieces face, where that can have changed: as the step starts, and
    /// where it moves far, as it ends too.
    fn look(&mut self, k: usize) {
        let (p, bent) = (&mut self.patches[k], 0.1 * self.step[0].max(self.step[1]));
        let fast = p.stray > bent;
        if p.bent < bent && !fast { return; }
        // what holds for a fast step is worked out again in the next
        p.bent = if fast { 1e9 } else { 0.0 };
        let mut outs = [V3::ZERO; 128];
        let from = p.tris[0] as usize;
        let n = (p.tris[1] as usize - from).min(64);
        for (k, t) in self.tris[from..from + n].iter().enumerate() {
            let out = |x: &[V3]| { let [a, b, c] = t.map(|i| x[i as usize]); (b - a).cross(c - a).unit() };
            outs[k] = out(&self.was);
            if fast { outs[64 + k] = out(&self.x); }
        }
        let look = |f: &mut Face, t: [u32; 2]| {
            let t = t.map(|t| (t as usize - from).min(n));
            let both = || outs[t[0]..t[1]].iter().chain(if fast { &outs[64 + t[0]..64 + t[1]] } else { &[] });
            f.out = both().fold(V3::ZERO, |s, o| s + *o).unit();
            let c = both().map(|o| o.dot(f.out)).fold(1.0, f32::min);
            f.turn = [c, (1.0 - c * c).max(0.0).sqrt()];
        };
        look(&mut p.face, p.tris);
        for s in &mut self.small[p.small[0] as usize..p.small[1] as usize] { look(&mut s.face, s.tris); }
    }

    /// Keeps the list of patches near each other: one is held against all the others again only when
    /// it leaves the wider box drawn round it.
    fn neighbours(&mut self) {
        let (cell, gap) = (self.step[0].max(self.step[1]), self.gaps().1);
        let all = self.patches.iter().fold(V3::ZERO, |s, p| s + p.went) * (1.0 / self.patches.len() as f32);
        let mut left = vec![];
        for (k, p) in self.patches.iter_mut().enumerate() {
            // seen from the whole, which may fall fast
            let (went, room) = (p.went - all, 0.5 * gap + p.stray);
            let e = v3(room + went.x.abs(), room + went.y.abs(), room + went.z.abs());
            let (low, high) = (p.low - self.gone - e, p.high - self.gone + e);
            let w = &p.wide;
            if low.x >= w.0.x && low.y >= w.0.y && low.z >= w.0.z && high.x <= w.1.x && high.y <= w.1.y && high.z <= w.1.z { continue; }
            let on = went * 6.0;
            let more = 0.4 * cell + 4.0 * p.stray;
            let more = v3(more, more, more);
            p.wide = (low - more + v3(on.x.min(0.0), on.y.min(0.0), on.z.min(0.0)), high + more + v3(on.x.max(0.0), on.y.max(0.0), on.z.max(0.0)));
            left.push(k as u32);
        }
        self.gone += all;
        if left.is_empty() { return; }
        let mut is_left = vec![false; self.patches.len()];
        for k in &left { is_left[*k as usize] = true; }
        let mut found = vec![];
        for &a in &left {
            let wide = self.patches[a as usize].wide;
            for (b, q) in self.patches.iter().enumerate() {
                let b = b as u32;
                if is_left[b as usize] && b < a || !boxes_meet(wide, q.wide, 0.0) { continue; }
                found.push((a.min(b), a.max(b)));
            }
        }
        found.sort_unstable();
        let mut old = std::mem::take(&mut self.near).into_iter().peekable();
        let mut found = found.into_iter().peekable();
        loop {
            // both run in order, so what was known of a pair is kept
            let to = found.peek().copied().unwrap_or((u32::MAX, u32::MAX));
            while let Some(n) = old.next_if(|n| (n.a, n.b) < to) { if !is_left[n.a as usize] && !is_left[n.b as usize] { self.near.push(n); } }
            let Some(k) = found.next() else { break };
            self.near.push(old.next_if(|n| (n.a, n.b) == k).unwrap_or(Near { a: k.0, b: k.1, closed: 0.0, reach: 0.0, pairs: vec![] }));
        }
    }

    /// Finds what can meet in this step and how it lies as the step starts. Two patches are searched
    /// again only when they can have closed on each other by as much as their last search reached.
    fn find_meets(&mut self) {
        self.drift(true);
        self.neighbours();
        self.sought.clone_from(&self.shift);
        let (cell, gap) = (self.step[0].max(self.step[1]), self.gaps().1);
        let mut near = std::mem::take(&mut self.near);
        self.meets.clear();
        for n in &mut near {
            let (p, q) = (&self.patches[n.a as usize], &self.patches[n.b as usize]);
            let now = closing(p, q);
            if !boxes_meet((p.low, p.high), (q.low, q.high), (1.0 + SPARE) * gap + now) || self.flat_between(&p.face, &q.face, false) { n.reach = 0.0; continue; }
            if n.closed + now > n.reach {
                self.enclose(n.a);
                self.enclose(n.b);
                n.pairs.clear();
                if now > QUICK * cell {
                    // too fast for a list to last: only what is in each other's way in this very step
                    n.reach = 0.0;
                    self.meet_now(n, false);
                    continue;
                }
                (n.closed, n.reach) = (0.0, now + (8.0 * now).clamp(0.08 * cell, 0.6 * cell));
                let (near, x) = ((1.0 + SPARE) * gap + n.reach, &self.was);
                let mut pairs = std::mem::take(&mut n.pairs);
                self.hunt(n, near, false, false, &mut |i, edges| {
                    let c = i.map(|i| x[i as usize]);
                    let far = if edges { closest(c).2 } else { (c[0] - nearest(c[0], &[c[1], c[2], c[3]]).0).len() };
                    if far < if edges { near - 0.5 * gap } else { near } { pairs.push(Pair { i, edges, far, gap: self.gap_of(i, edges) }); }
                });
                n.pairs = pairs;
            }
            for p in &mut n.pairs {
                let far = p.far - n.closed;
                if far > p.gap.max(2.0 * LEEWAY * gap) + now || self.clear_of(p.i, p.edges, far, p.gap) { continue; }
                p.far = self.meet(p.i, p.edges, p.gap, false) + n.closed;
            }
        }
        self.near = near;
    }

    /// Finds what is in each other's way between two patches in this very step; `again`, only for
    /// pieces that touching has moved.
    fn meet_now(&mut self, n: &Near, again: bool) {
        let mut found = std::mem::take(&mut self.found);
        self.hunt(n, (1.0 + SPARE) * self.gaps().1, true, again, &mut |i, edges| found.push((i, edges)));
        for (i, edges) in found.drain(..) { self.meet(i, edges, self.gap_of(i, edges), true); }
        self.found = found;
    }

    /// Searches again round every patch that touching has moved otherwise than when it was last
    /// searched. Gives whether there was any.
    fn look_again(&mut self) -> bool {
        let most = LEEWAY * self.gaps().1;
        let mut any = false;
        for p in &mut self.patches {
            let moved = |i: &u32| { let i = *i as usize; (self.x[i] - self.was[i] - self.sought[i]).len2() > most * most };
            p.moved = self.of[p.points[0] as usize..p.points[1] as usize].iter().any(moved);
            if !p.moved { for s in &mut self.small[p.small[0] as usize..p.small[1] as usize] { s.moved = false; } continue; }
            any = true;
            for s in &mut self.small[p.small[0] as usize..p.small[1] as usize] { s.moved = self.tris[s.tris[0] as usize..s.tris[1] as usize].iter().flatten().any(moved); }
        }
        if !any { return false; }
        self.drift(false);
        for k in 0..self.patches.len() {
            if !self.patches[k].moved { continue; }
            self.look(k);
            let p = &mut self.patches[k];
            p.boxed = u32::MAX;
            for s in &self.small[p.small[0] as usize..p.small[1] as usize] { if s.moved { for i in self.tris[s.tris[0] as usize..s.tris[1] as usize].iter().flatten() { self.sought[*i as usize] = self.shift[*i as usize]; } } }
        }
        let near = std::mem::take(&mut self.near);
        for n in &near {
            let (p, q) = (&self.patches[n.a as usize], &self.patches[n.b as usize]);
            if !p.moved && !q.moved || !boxes_meet((p.low, p.high), (q.low, q.high), (1.0 + SPARE) * self.gaps().1 + closing(p, q)) || self.flat_between(&p.face, &q.face, false) { continue; }
            self.enclose(n.a);
            self.enclose(n.b);
            self.meet_now(n, true);
        }
        self.near = near;
        true
    }

    /// How far apart two pieces should stay. Edges only have to be stopped from crossing: points and
    /// triangles keep the layers' gap. Two either side of a fold have no more than they had flat.
    fn gap_of(&self, i: [u32; 4], edges: bool) -> f32 {
        let gap = if edges { 0.5 } else { 1.0 } * self.gaps().1;
        if apart(self.grid[i[0] as usize], self.grid[i[2] as usize]) > 3 { return gap; }
        let c = i.map(|i| { let p = self.flat[i as usize]; v3(p[0], p[1], 0.0) });
        gap.min(0.5 * if edges { closest(c).2 } else { (c[0] - nearest(c[0], &[c[1], c[2], c[3]]).0).len() })
    }
    /// Whether two pieces are neighbours that cannot meet: across a corner, by the two between them too.
    #[inline] fn flat_between(&self, a: &Face, b: &Face, small: bool) -> bool {
        if apart(a.at, b.at) > 1 { return false; }
        if a.at[0] == b.at[0] || a.at[1] == b.at[1] { return flat(&[a, b]); }
        let (Some(c), Some(d)) = (self.face_at([a.at[0], b.at[1]], small), self.face_at([b.at[0], a.at[1]], small)) else { return false };
        flat(&[a, b, c, d])
    }
    #[inline] fn face_at(&self, at: [i16; 2], small: bool) -> Option<&Face> {
        let (wide, places) = if small { (2 * self.wide, &self.small_at) } else { (self.wide, &self.patch_at) };
        let k = *places.get(at[0] as usize + wide * at[1] as usize)? as usize;
        if small { self.small.get(k).map(|s| &s.face) } else { self.patches.get(k).map(|p| &p.face) }
    }

    /// Whether two pieces `far` apart stay further than `gap` in this step, by how they move
    /// themselves, with a little for what touching moves them.
    #[inline] fn clear_of(&self, i: [u32; 4], edges: bool, far: f32, gap: f32) -> bool {
        let open = far - ((1.0 + SPARE) * gap).max(2.0 * LEEWAY * self.gaps().1);
        if open <= 0.0 { return false; }
        let u = i.map(|i| self.shift[i as usize]);
        let most = if edges { (u[0] - u[2]).len2().max((u[0] - u[3]).len2()).max((u[1] - u[2]).len2()).max((u[1] - u[3]).len2()) } else { (u[0] - u[1]).len2().max((u[0] - u[2]).len2()).max((u[0] - u[3]).len2()) };
        open * open > most
    }

    /// The boxes round a patch's triangles as this step starts.
    fn enclose(&mut self, k: u32) {
        let p = &mut self.patches[k as usize];
        if p.boxed == self.count { return; }
        p.boxed = self.count;
        for k in p.small[0] as usize..p.small[1] as usize {
            let s = &self.small[k];
            let (mut all, mut moves) = (around(std::iter::empty()), around(std::iter::empty()));
            for (four, tris) in self.tris[s.tris[0] as usize..s.tris[1] as usize].chunks(4).enumerate() {
                // where there are fewer than four, a box that meets nothing
                let mut b = [[[1e9f32; 4]; 3], [[1e9f32; 4]; 3], [[0.0; 4]; 3], [[0.0; 4]; 3]];
                for (l, t) in tris.iter().enumerate() {
                    let (low, high) = around(t.iter().map(|i| self.was[*i as usize]));
                    let (least, most) = around(t.iter().map(|i| self.shift[*i as usize]));
                    for (b, v) in b.iter_mut().zip([low, high, least, most]) { (b[0][l], b[1][l], b[2][l]) = (v.x, v.y, v.z); }
                    (all, moves) = ((all.0.low(low), all.1.high(high)), (moves.0.low(least), moves.1.high(most)));
                }
                self.boxes[s.boxes as usize + four] = b.map(|[x, y, z]| V4 { x: F4(x), y: F4(y), z: F4(z) });
            }
            self.small_boxes[k] = [all.0, all.1, moves.0, moves.1];
        }
    }

    /// Whether two pieces, given by their points, lie further than `near` apart along `n`, on their
    /// whole way through the step where `go`.
    #[inline] fn parted(&self, a: &[u32], b: &[u32], n: V3, near: f32, go: bool) -> bool {
        let from = |some: &[u32]| some.iter().fold((f32::MAX, f32::MIN), |(l, h), i| {
            let i = *i as usize;
            let d = self.was[i].dot(n);
            let e = if go { d + self.shift[i].dot(n) } else { d };
            (l.min(d).min(e), h.max(d).max(e))
        });
        let (a, b) = (from(a), from(b));
        b.0 - a.1 > near || a.0 - b.1 > near
    }
    fn points_of(&self, p: [u32; 2]) -> &[u32] { &self.of[p[0] as usize..p[1] as usize] }

    /// Finds the points and triangles, and the edges, of two patches that come within `near` of each
    /// other: where they are as the step starts or, with `go`, on their whole way through it, seen
    /// from between the two. `again`: only pieces that touching has moved.
    fn hunt(&self, n: &Near, near: f32, go: bool, again: bool, found: &mut impl FnMut([u32; 4], bool)) {
        let (pa, pb) = (&self.patches[n.a as usize], &self.patches[n.b as usize]);
        // pieces that lie at a slant can be well apart where the boxes round them are not
        let apart_by = |a: [u32; 2], b: [u32; 2], fa: &Face, fb: &Face| { let (a, b) = (self.points_of(a), self.points_of(b)); self.parted(a, b, fa.out, near, go) || self.parted(a, b, fb.out, near, go) };
        if n.a != n.b && apart_by(pa.points, pb.points, &pa.face, &pb.face) { return; }
        let zero = F4::ZERO;
        for sa in pa.small[0]..pa.small[1] {
            let (ba, small) = (&self.small_boxes[sa as usize], &self.small[sa as usize]);
            for sb in pb.small[0]..pb.small[1] {
                let (bb, other) = (&self.small_boxes[sb as usize], &self.small[sb as usize]);
                if n.a == n.b && sb < sa || again && !small.moved && !other.moved { continue; }
                let on = if go { (ba[2] + ba[3] + bb[2] + bb[3]) * 0.25 } else { V3::ZERO };
                let swept = |b: &[V3; 4]| if go { (b[0] + (b[2] - on).low(V3::ZERO), b[1] + (b[3] - on).high(V3::ZERO)) } else { (b[0], b[1]) };
                let all = swept(bb);
                if !boxes_meet(swept(ba), all, near) || self.flat_between(&small.face, &other.face, true) || sa != sb && apart_by(small.points, other.points, &small.face, &other.face) { continue; }
                let way = |i: &[u32]| {
                    let b = around(i.iter().map(|i| self.was[*i as usize]));
                    if !go { return b; }
                    let to = around(i.iter().map(|i| self.was[*i as usize] + self.shift[*i as usize] - on));
                    (b.0.low(to.0), b.1.high(to.1))
                };
                let on4 = V4::all(on);
                for p in small.tris[0]..small.tris[1] {
                    let k = p - small.tris[0];
                    let bp = swept(&self.boxes[(small.boxes + k / 4) as usize].map(|b| b.lane((k % 4) as usize)));
                    if !boxes_meet(bp, all, near) { continue; }
                    let tp = self.tris[p as usize];
                    let (l4, h4) = (V4::all(bp.0), V4::all(bp.1));
                    for four in 0..(other.tris[1] - other.tris[0]).div_ceil(4) {
                        let b = &self.boxes[(other.boxes + four) as usize];
                        let (mut d, mut e) = (l4 - b[1], b[0] - h4);
                        if go {
                            let (u, v) = (b[2] - on4, b[3] - on4);
                            d = d - V4 { x: v.x.most(zero), y: v.y.most(zero), z: v.z.most(zero) };
                            e = e + V4 { x: u.x.least(zero), y: u.y.least(zero), z: u.z.least(zero) };
                        }
                        let far = d.x.most(d.y).most(d.z).most(e.x).most(e.y).most(e.z);
                        for l in 0..4 {
                            let q = other.tris[0] + 4 * four + l as u32;
                            if far.0[l] > near || sa == sb && q <= p { continue; }
                            let tq = self.tris[q as usize];
                            let bq = way(&tq);
                            let (op, oq) = (self.owns[p as usize], self.owns[q as usize]);
                            for (t, o, own, b) in [(tp, tq, op, bq), (tq, tp, oq, bp)] { for k in 0..3 {
                                if own >> k & 1 == 1 && !o.contains(&t[k]) && boxes_meet(way(&[t[k]]), b, near) { found([t[k], o[0], o[1], o[2]], false); }
                            } }
                            let near = near - 0.5 * self.gaps().1;
                            for k in 0..3 {
                                let e = [tp[k], tp[(k + 1) % 3]];
                                if op >> (3 + k) & 1 == 0 { continue; }
                                let be = way(&e);
                                if !boxes_meet(be, bq, near) { continue; }
                                for l in 0..3 {
                                    let f = [tq[l], tq[(l + 1) % 3]];
                                    if oq >> (3 + l) & 1 == 1 && !e.contains(&f[0]) && !e.contains(&f[1]) && boxes_meet(be, way(&f), near) { found([e[0], e[1], f[0], f[1]], true); }
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    /// How two pieces that can meet in this step lie as it starts. They are kept apart square to the
    /// fabric wherever they lie over each other, so that layers slide freely.
    /// Gives how far apart they are. With `try_first`, only if they can come near enough.
    fn meet(&mut self, i: [u32; 4], edges: bool, gap: f32, try_first: bool) -> f32 {
        let x = i.map(|i| self.was[i as usize]);
        let (share, d, face, on) = if edges {
            let (s, t, _) = closest(x);
            let (u, v) = (x[1] - x[0], x[3] - x[2]);
            let face = u.cross(v);
            let face = if face.len2() > 1e-3 * u.len2() * v.len2() { face.unit() } else { V3::ZERO };
            ([1.0 - s, s, t - 1.0, -t], x[0].lerp(x[1], s) - x[2].lerp(x[3], t), face, s > 0.0 && s < 1.0 && t > 0.0 && t < 1.0)
        } else {
            let q = nearest(x[0], &[x[1], x[2], x[3]]).0;
            let n = (x[2] - x[1]).cross(x[3] - x[1]);
            let inv = 1.0 / n.len2().max(1e-20);
            let (a, b) = ((x[2] - q).cross(x[3] - q).dot(n) * inv, (x[3] - q).cross(x[1] - q).dot(n) * inv);
            ([1.0, -a, -b, a + b - 1.0], x[0] - q, n * inv.sqrt(), true)
        };
        let near = d.len();
        if near < 1e-7 || try_first && self.clear_of(i, edges, near, gap) { return near; }
        let up = d.dot(face);
        let over = up.abs() > 0.5 * near;
        let (n, far) = if over { (face * up.signum(), up.abs()) } else { (d * (1.0 / near), near) };
        self.meets.push(Meet { i, edges, share, n, near, far, gap, on: on && over });
        near
    }

    /// Pushes layers that lie on each other apart, with friction, from the meeting `from` on.
    fn touch_self(&mut self, from: usize) {
        for m in self.meets[from..].iter().filter(|m| m.on) {
            let (i, gap) = (m.i.map(|i| i as usize), m.gap);
            let sum = |x: &[V3]| x[i[0]] * m.share[0] + x[i[1]] * m.share[1] + x[i[2]] * m.share[2] + x[i[3]] * m.share[3];
            let now = sum(&self.x);
            // layers found too close part gently
            let deep = gap.min(m.far + 0.1 * gap) - now.dot(m.n);
            if deep <= 0.0 { continue; }
            let w = i.map(|i| self.w[i]);
            let s = (0..4).map(|k| w[k] * m.share[k] * m.share[k]).sum::<f32>();
            if s <= 0.0 { continue; }
            let slid = now - sum(&self.was);
            let slid = slid - m.n * slid.dot(m.n);
            let back = slid * (1.0f32).min(self.fabric.friction * deep / slid.len().max(1e-12));
            let push = (m.n * deep - back) * (1.0 / s);
            for k in 0..4 { self.x[i[k]] += push * (w[k] * m.share[k]); }
        }
    }

    /// Whatever else moved them, two pieces end the step on the side of each other they began it.
    /// With `back`, points give up part of what they moved where nothing else helps.
    fn keep_apart(&mut self, back: bool) {
        let across = |x: &[V3], m: &Meet| (0..4).map(|k| x[m.i[k] as usize].dot(m.n) * m.share[k]).sum::<f32>();
        // the first time all are looked at, then only those with a point that has moved since
        self.stir += 16;
        for round in 0..8 {
            let (now, mut done) = (self.stir + round, true);
            for m in &self.meets {
                if round > 0 && m.i.iter().all(|i| self.stirred[*i as usize] + 1 < now) { continue; }
                // a fold pressed together stays open a little
                let (far, least) = (across(&self.x, m), (0.3 * m.far.min(m.gap)).max(m.far.min(0.2 * m.gap)));
                if far >= least * 0.999 { continue; }
                done = false;
                let i = m.i.map(|i| i as usize);
                let w = i.map(|i| self.w[i]);
                let s = (0..4).map(|k| w[k] * m.share[k] * m.share[k]).sum::<f32>();
                if s <= 0.0 { continue; }
                let push = m.n * ((least * 1.2 - far) / s);
                for k in 0..4 { self.x[i[k]] += push * (w[k] * m.share[k]); self.stirred[i[k]] = now; }
            }
            if done { break; }
        }
        // where that does not settle, the points give up what they moved against the whole, half at
        // a time: all of it moving as one crosses nothing
        let count = self.fabric_points;
        let all = (0..count).fold(V3::ZERO, |a, i| a + (self.x[i] - self.was[i])) * (1.0 / count as f32);
        self.stir += 16;
        for round in 0..12 {
            let (now, mut done) = (self.stir + round, true);
            for m in &self.meets {
                if round > 0 && m.i.iter().all(|i| self.stirred[*i as usize] + 1 < now) { continue; }
                let i = m.i.map(|i| i as usize);
                let u = i.map(|i| self.x[i] - self.was[i]);
                // two that move less than they are apart cannot cross
                let most = if m.edges { (u[0] - u[2]).len2().max((u[0] - u[3]).len2()).max((u[1] - u[2]).len2()).max((u[1] - u[3]).len2()) } else { (u[0] - u[1]).len2().max((u[0] - u[2]).len2()).max((u[0] - u[3]).len2()) };
                if most < 0.8 * m.near * m.near || !crosses(i.map(|i| self.was[i]), i.map(|i| self.x[i]), m.edges) { continue; }
                done = false;
                for i in i { if self.w[i] > 0.0 { let to = self.was[i] + all; self.x[i] = if round < 8 { to.lerp(self.x[i], 0.5) } else { to }; self.stirred[i] = now; } }
            }
            if done || !back && round > 1 { return; }
        }
    }

    /// Keeps the fabric off the parts. A point looks for the part's surface again only when it has
    /// gone as far along it as its last look reached. `again`: only the points that touching the
    /// fabric itself has moved since.
    fn touch_parts(&mut self, rigids: &[Rigid], again: bool) {
        let (gap, room) = (self.gaps().0, 0.8 * self.step[0].max(self.step[1]));
        for s in &mut self.sides {
            let r = &rigids[s.part as usize];
            let back = Turn::of(r.q.conj());
            let mut any = false;
            for (i, c) in s.points.iter_mut().enumerate() {
                let p = back.rot(self.x[i] - r.pos);
                if (p - c.from).len2() <= c.left * c.left || self.w[i] == 0.0 || again && self.x[i] - self.was[i] == self.shift[i] { continue; }
                let clear = p.len() - r.reach() - gap;
                if clear > room { *c = Seen { from: p, left: clear, at: V3::ZERO, out: V3::ZERO }; } else {
                    let (d, n) = r.distance(self.x[i]);
                    let n = back.rot(n);
                    *c = if d < gap + room { Seen { from: p, left: room, at: p - n * d, out: n } } else { Seen { from: p, left: d - gap, at: V3::ZERO, out: V3::ZERO } };
                }
                (self.fresh[i], any) = (true, true);
            }
            if !any { continue; }
            // over an edge of the part the middle of a cell must stay off it too
            for ((q, _), m) in self.cells.iter().zip(&mut s.middles) {
                if !q.iter().any(|i| self.fresh[*i as usize]) { continue; }
                *m = (V3::ZERO, V3::ZERO);
                let n = q.map(|i| s.points[i as usize].out);
                if n.iter().any(|a| a.len2() == 0.0) || (1..4).all(|k| n[0].dot(n[k]) > 0.97) { continue; }
                let p = q.iter().fold(V3::ZERO, |a, i| a + self.x[*i as usize]) * 0.25;
                let (d, n) = r.distance(p);
                if d < gap + room { *m = (back.rot(p - n * d - r.pos), back.rot(n)); }
            }
            self.fresh.fill(false);
            s.on.clear();
            s.on.extend(s.points.iter().enumerate().filter(|(_, c)| c.out != V3::ZERO).map(|(i, _)| i as u32));
            s.over.clear();
            s.over.extend(s.middles.iter().enumerate().filter(|(_, m)| m.1 != V3::ZERO).map(|(i, _)| i as u32));
        }
        self.press(rigids);
    }
    /// Pushes the fabric off the surfaces it has seen, with friction.
    fn press(&mut self, rigids: &[Rigid]) {
        let gap = self.gaps().0;
        for s in &self.sides {
            if s.on.is_empty() { continue; }
            let r = &rigids[s.part as usize];
            let there = Turn::of(r.q);
            let grip = self.fabric.friction.min(r.friction);
            for i in &s.on {
                let i = *i as usize;
                let c = &s.points[i];
                let n = there.rot(c.out);
                let deep = gap - (self.x[i] - r.pos - there.rot(c.at)).dot(n);
                if deep <= 0.0 || self.w[i] == 0.0 { continue; }
                self.laid[i] = true;
                self.x[i] += n * deep;
                let slid = (self.x[i] - self.was[i]) - r.moved(self.x[i]);
                let slid = slid - n * slid.dot(n);
                self.x[i] -= slid * (1.0f32).min(grip * deep / slid.len().max(1e-12));
            }
            for k in &s.over {
                let (at, out) = s.middles[*k as usize];
                let (q, n) = (self.cells[*k as usize].0.map(|i| i as usize), there.rot(out));
                let deep = gap - (q.iter().fold(V3::ZERO, |a, i| a + self.x[*i]) * 0.25 - r.pos - there.rot(at)).dot(n);
                if deep > 0.0 { for i in q { if self.w[i] > 0.0 { self.x[i] += n * deep; } } }
            }
        }
    }

    /// Which way the fabric faces where a batten's point is sewn to it.
    pub fn facing(&self, node: u32) -> Option<V3> {
        let s = self.stitches.iter().find(|s| s.node == node)?;
        let [a, b, c] = s.tri.map(|i| self.x[i as usize]);
        Some((b - a).cross(c - a).unit())
    }
    /// The most any thread is stretched, and the fastest point, m/s.
    pub fn strain(&self) -> f32 { self.threads.iter().flat_map(|t| (t.from..t.from + t.n - 1).map(|k| k as usize)).map(|k| (self.x[self.along[k + 1] as usize] - self.x[self.along[k] as usize]).len() / self.rest[k] - 1.0).fold(0.0, f32::max) }
    /// The links stretched the most: where both ends lie on the flat piece, how far, and which way they run.
    pub fn strained(&self, most: usize) -> Vec<([f32; 2], [f32; 2], f32, u8)> {
        let mut v: Vec<_> = self.threads.iter().flat_map(|t| (t.from as usize..(t.from + t.n) as usize - 1).map(move |k| (k, t.way))).map(|(k, way)| { let (a, b) = (self.along[k] as usize, self.along[k + 1] as usize); (self.flat[a], self.flat[b], (self.x[b] - self.x[a]).len() / self.rest[k] - 1.0, way) }).collect();
        v.sort_by(|a, b| b.2.total_cmp(&a.2));
        v.truncate(most);
        v
    }
    pub fn speed(&self) -> f32 { self.v.iter().map(|v| v.len2()).fold(0.0, f32::max).sqrt() }
    /// How many of its triangles pass through one another.
    pub fn crossings(&self) -> usize { self.crossed().len() }
    /// Where on the flat piece those triangles are.
    pub fn crossed(&self) -> Vec<[f32; 2]> {
        let s = self.step[0].max(self.step[1]) * 1.6;
        let mut at: HashMap<[i32; 3], Vec<u32>> = HashMap::new();
        let mid = |t: &[u32; 3]| (self.x[t[0] as usize] + self.x[t[1] as usize] + self.x[t[2] as usize]) * (1.0 / 3.0);
        let cell = |p: V3| [p.x, p.y, p.z].map(|a| (a / s).floor() as i32);
        for (k, t) in self.tris.iter().enumerate() { at.entry(cell(mid(t))).or_default().push(k as u32); }
        let through = |p: V3, q: V3, t: &[u32; 3]| pierces(p, q, t.map(|i| self.x[i as usize]));
        self.tris.iter().enumerate().filter(|(k, t)| {
            let c = cell(mid(t));
            (0..27).any(|o| at.get(&[c[0] + o % 3 - 1, c[1] + o / 3 % 3 - 1, c[2] + o / 9 - 1]).is_some_and(|some| some.iter().any(|&j| {
                let u = &self.tris[j as usize];
                j as usize != *k && !t.iter().any(|i| u.contains(i)) && [(0, 1), (1, 2), (2, 0)].iter().any(|(a, b)| through(self.x[t[*a] as usize], self.x[t[*b] as usize], u))
            })))
        }).map(|(_, t)| self.flat[t[0] as usize]).collect()
    }
}

#[inline] fn around(p: impl Iterator<Item = V3>) -> (V3, V3) {
    p.fold((v3(f32::MAX, f32::MAX, f32::MAX), v3(f32::MIN, f32::MIN, f32::MIN)), |(l, h), p| (v3(l.x.min(p.x), l.y.min(p.y), l.z.min(p.z)), v3(h.x.max(p.x), h.y.max(p.y), h.z.max(p.z))))
}
/// Whether two boxes come within `near` of each other.
#[inline] fn boxes_meet(a: (V3, V3), b: (V3, V3), near: f32) -> bool {
    (a.0.x - near <= b.1.x) & (b.0.x - near <= a.1.x) & (a.0.y - near <= b.1.y) & (b.0.y - near <= a.1.y) & (a.0.z - near <= b.1.z) & (b.0.z - near <= a.1.z)
}
/// How much two patches can close on each other in this step: moving together closes nothing.
#[inline] fn closing(a: &Patch, b: &Patch) -> f32 { (a.went - b.went).len() + a.stray + b.stray }
/// Pieces that make up one region whose triangles all face within about 75° of one direction: no part
/// of it can meet another.
#[inline] fn flat(some: &[&Face]) -> bool {
    let out = some.iter().fold(V3::ZERO, |s, f| s + f.out).unit();
    some.iter().all(|f| { let c = f.out.dot(out); f.turn[0] > 0.0 && c > 0.0 && c * f.turn[0] - (1.0 - c * c).max(0.0).sqrt() * f.turn[1] > 0.26 })
}

/// Whether an edge passes through a triangle. In double precision: fabric that lies flat is all in
/// one plane, and rounding would find crossings in it that are not there.
fn pierces(p: V3, q: V3, [a, b, c]: [V3; 3]) -> bool {
    let v = |a: V3, b: V3, c: V3, d: V3| {
        let [u, v, w] = [b, c, d].map(|b| [f64::from(b.x) - f64::from(a.x), f64::from(b.y) - f64::from(a.y), f64::from(b.z) - f64::from(a.z)]);
        (u[1] * v[2] - u[2] * v[1]) * w[0] + (u[2] * v[0] - u[0] * v[2]) * w[1] + (u[0] * v[1] - u[1] * v[0]) * w[2]
    };
    v(a, b, c, p) * v(a, b, c, q) < 0.0 && { let (x, y, z) = (v(p, q, a, b), v(p, q, b, c), v(p, q, c, a)); (x > 0.0) == (y > 0.0) && (y > 0.0) == (z > 0.0) }
}

/// Whether a point passes through a triangle, or an edge through an edge, on the straight way from
/// `a` to `b`: they are in one plane somewhere on it, and over each other there.
fn crosses(a: [V3; 4], b: [V3; 4], edges: bool) -> bool {
    let wide = |v: V3| [f64::from(v.x), f64::from(v.y), f64::from(v.z)];
    let (a, b) = (a.map(wide), b.map(wide));
    let sub = |a: [f64; 3], b: [f64; 3]| [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let cross = |a: [f64; 3], b: [f64; 3]| [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
    let at = |t: f64| [0, 1, 2, 3].map(|k| [0, 1, 2].map(|c| a[k][c] + (b[k][c] - a[k][c]) * t));
    let size = |t: f64| { let p = at(t); dot(cross(sub(p[1], p[0]), sub(p[2], p[0])), sub(p[3], p[0])) };
    let (mut lo, mut hi) = (0.0, 1.0);
    let from = size(0.0);
    if (from > 0.0) == (size(1.0) > 0.0) { return false; }
    for _ in 0..12 { let t = (lo + hi) * 0.5; if (size(t) > 0.0) == (from > 0.0) { lo = t; } else { hi = t; } }
    let p = at((lo + hi) * 0.5);
    if edges {
        let (u, v, r) = (sub(p[1], p[0]), sub(p[3], p[2]), sub(p[0], p[2]));
        let (a, e, f, c, b) = (dot(u, u), dot(v, v), dot(v, r), dot(u, r), dot(u, v));
        let all = a * e - b * b;
        if all <= 1e-9 * a * e { return false; }
        let (s, t) = ((b * f - c * e) / all, (a * f - b * c) / all);
        (-0.001..=1.001).contains(&s) && (-0.001..=1.001).contains(&t)
    } else {
        let n = cross(sub(p[2], p[1]), sub(p[3], p[1]));
        let all = dot(n, n);
        let (a, b) = (dot(cross(sub(p[2], p[0]), sub(p[3], p[0])), n) / all, dot(cross(sub(p[3], p[0]), sub(p[1], p[0])), n) / all);
        a >= -0.001 && b >= -0.001 && a + b <= 1.001
    }
}

/// Where two edges come nearest: how far along each, and how far apart.
#[inline] fn closest(p: [V3; 4]) -> (f32, f32, f32) {
    let (u, v, r) = (p[1] - p[0], p[3] - p[2], p[0] - p[2]);
    let (a, e, f, c, b) = (u.len2(), v.len2(), v.dot(r), u.dot(r), u.dot(v));
    let all = a * e - b * b;
    let s = if all > 1e-6 * a * e { ((b * f - c * e) / all).clamp(0.0, 1.0) } else { 0.5 };
    let t = (b * s + f) / e;
    let (s, t) = if t < 0.0 { ((-c / a).clamp(0.0, 1.0), 0.0) } else if t > 1.0 { (((b - c) / a).clamp(0.0, 1.0), 1.0) } else { (s, t) };
    (s, t, (r + u * s - v * t).len())
}

/// How many cells of the grid lie between two points of it, the longer way.
#[inline] fn apart(a: [i16; 2], b: [i16; 2]) -> i16 { (a[0] - b[0]).abs().max((a[1] - b[1]).abs()) }

/// A point of four threads while they are solved: the link to the next one, its direction, how much
/// it is too long, how it turns from the one before, and its pull.
#[derive(Clone, Copy, Default)]
struct Pull { dir: V4, over: F4, turn: F4, w: F4, pull: [F4; 2] }

/// The sine of a cell's shear.
fn shear(p: [V3; 4], step: [f32; 2]) -> f32 { (((p[1] - p[0]) + (p[2] - p[3])) * (0.5 / step[0])).dot(((p[3] - p[0]) + (p[2] - p[1])) * (0.5 / step[1])) }
