//! Cloth as it is modeled: a flat piece laid out on a grid along its grain, cut exactly to its outline, and the wooden battens
//! sewn to it. How it moves is worked out on the graphics card (the crate `softcore-gpu`), which gives its points back.
use crate::math::*;
use crate::Mesh;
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
    /// Bending stiffness per width, along the warp and the weft, N·m.
    pub bend: [f32; 2],
    /// Friction on parts and on itself.
    pub friction: f32,
}
impl Fabric {
    pub const SILK: Fabric = Fabric { weight: 0.055, pull: [4000.0, 3000.0], shear: 14.0, bend: [2.0e-6, 1.2e-6], friction: 0.25 };
    pub const COTTON: Fabric = Fabric { weight: 0.125, pull: [5000.0, 3500.0], shear: 40.0, bend: [8.0e-6, 5.0e-6], friction: 0.45 };
    pub const WOOL: Fabric = Fabric { weight: 0.22, pull: [3000.0, 2200.0], shear: 32.0, bend: [1.3e-5, 0.9e-5], friction: 0.5 };
    pub const CANVAS: Fabric = Fabric { weight: 0.36, pull: [12000.0, 9000.0], shear: 160.0, bend: [1.1e-4, 0.8e-4], friction: 0.5 };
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

pub struct Cloth {
    pub fabric: Fabric,
    /// The grid's spacing along the warp and the weft, m.
    pub step: [f32; 2],
    /// Where its points are, and how fast they go; those of the fabric first, then what draws the battens.
    pub x: Vec<V3>, pub v: Vec<V3>, pub tris: Vec<[u32; 3]>,
    /// Where each point lies on the flat piece, and how many of the points are fabric.
    pub flat: Vec<[f32; 2]>, pub fabric_points: usize,
    /// The points along each batten, and the triangle of fabric beside each of them.
    battens: Vec<Vec<u32>>, beside: Vec<Option<[u32; 3]>>,
}

impl Cloth {
    /// `flat`: the piece, flat, where it lies in the assembly. `grain`: which way its warp runs.
    /// `size`: the grid's spacing.
    pub fn new(flat: &Mesh, grain: V3, size: f32, fabric: Fabric, battens: &[Batten]) -> Cloth {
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
        let mut me = Cloth { fabric, step, x: vec![], v: vec![], tris: vec![], flat: vec![], fabric_points: 0, battens: vec![], beside: vec![] };
        let mut name: HashMap<(usize, u8), u32> = HashMap::new();
        let mut point = |me: &mut Cloth, k: (usize, u8), p: [f32; 2]| *name.entry(k).or_insert_with(|| {
            me.x.push(origin + eu * p[0] + ev * p[1]);
            me.flat.push(p);
            me.x.len() as u32 - 1
        });
        // the points of every thread, and where it is cut, one thread after the other
        let mut cuts: HashMap<(usize, u8), u32> = HashMap::new();
        for way in 0..2usize { for line in 0..=n[1 - way] {
            let at = |k: usize| if way == 0 { id(k, line) } else { id(line, k) };
            for k in 0..=n[way] {
                let here = at(k);
                if kind[here] > 0 { point(&mut me, (here, 0), p2[here]); }
                if k == n[way] { break; }
                let next = at(k + 1);
                if let (1, 0) | (0, 1) = (kind[here], kind[next]) { if let Some(q) = cut(p2[here], p2[next]) { cuts.insert((here, way as u8), point(&mut me, (here, 1 + way as u8), q)); } }
            }
        } }
        // cells: whole ones are two triangles, the ones the outline cuts are filled with some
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
                let t = if (i + j) % 2 == 0 { [[0, 1, 2], [0, 2, 3]] } else { [[0, 1, 3], [1, 2, 3]] };
                me.tris.extend(t.map(|t| t.map(|k| q[k])));
            } else {
                // from the corner that sees the others best
                let m = ring.len();
                let thin = |s: usize| (1..m - 1).map(|k| cross(me.flat[ring[s] as usize], me.flat[ring[(s + k) % m] as usize], me.flat[ring[(s + k + 1) % m] as usize])).fold(f32::MAX, f32::min);
                let s = (0..m).max_by(|a, b| thin(*a).total_cmp(&thin(*b))).unwrap_or(0);
                for k in 1..m - 1 {
                    let t = [ring[s], ring[(s + k) % m], ring[(s + k + 1) % m]];
                    if cross(me.flat[t[0] as usize], me.flat[t[1] as usize], me.flat[t[2] as usize]) < 1e-9 { continue; }
                    me.tris.push(t);
                }
            }
        } }
        me.fabric_points = me.x.len();
        for b in battens {
            let long = (b.to - b.from).len();
            let n = (long / size).ceil().max(4.0) as usize;
            let from = me.x.len() as u32;
            for k in 0..=n {
                let p = b.from.lerp(b.to, k as f32 / n as f32);
                let q = on(p);
                let over = me.tris.iter().find(|t| { let [a, c, d] = t.map(|i| me.flat[i as usize]); let all = cross(a, c, d); [cross(q, c, d), cross(a, q, d), cross(a, c, q)].iter().all(|s| s / all > -1e-3) }).copied();
                me.x.push(p);
                me.flat.push(q);
                me.beside.push(over);
            }
            me.battens.push((from..me.x.len() as u32).collect());
        }
        me.v = vec![V3::ZERO; me.x.len()];
        me
    }

    /// The points along batten `k`.
    pub fn batten(&self, k: usize) -> &[u32] { self.battens.get(k).map_or(&[], |b| b) }
    /// Which way the fabric faces beside a batten's point, where there is any.
    pub fn facing(&self, node: u32) -> Option<V3> {
        let [a, b, c] = (*self.beside.get((node as usize).checked_sub(self.fabric_points)?)?)?.map(|i| self.x[i as usize]);
        Some((b - a).cross(c - a).unit())
    }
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

/// Whether an edge passes through a triangle. In double precision: fabric that lies flat is all in
/// one plane, and rounding would find crossings in it that are not there.
fn pierces(p: V3, q: V3, [a, b, c]: [V3; 3]) -> bool {
    let v = |a: V3, b: V3, c: V3, d: V3| {
        let [u, v, w] = [b, c, d].map(|b| [f64::from(b.x) - f64::from(a.x), f64::from(b.y) - f64::from(a.y), f64::from(b.z) - f64::from(a.z)]);
        (u[1] * v[2] - u[2] * v[1]) * w[0] + (u[2] * v[0] - u[0] * v[2]) * w[1] + (u[0] * v[1] - u[1] * v[0]) * w[2]
    };
    v(a, b, c, p) * v(a, b, c, q) < 0.0 && { let (x, y, z) = (v(p, q, a, b), v(p, q, b, c), v(p, q, c, a)); (x > 0.0) == (y > 0.0) && (y > 0.0) == (z > 0.0) }
}
