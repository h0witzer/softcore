//! Cloth as it is modeled: a flat piece laid out on a grid along its grain, cut exactly to its outline, and the wooden battens
//! sewn to it. How it moves is worked out on the graphics card (the crate `softcore-gpu`), which gives its points back.
use crate::math::*;
use crate::{cut, Mesh};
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
    /// The part that clamps its start and the one that clamps its end, and over what length, m.
    pub clamp: [Option<(usize, f32)>; 2],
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
    /// How each triangle is cut fuller than it is laid out: a symmetric matrix over warp and weft, 1 0 1 for as it is.
    pub fuller: Vec<[f32; 3]>,
    /// What is sewn to it.
    pub sewn: Vec<Batten>,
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
        let (flat, tris) = cut::cut(&rim, &cut::Grid { lo, n, step });
        let mut me = Cloth { fabric, step, x: flat.iter().map(|p| origin + eu * p[0] + ev * p[1]).collect(), v: vec![], tris, flat, fabric_points: 0, fuller: vec![], sewn: battens.to_vec(), battens: vec![], beside: vec![] };
        let cross = |a: [f32; 2], b: [f32; 2], c: [f32; 2]| (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
        me.fuller = vec![[1.0, 0.0, 1.0]; me.tris.len()];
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
    pub fn crossings(&self) -> usize { crossed(&self.x, &self.tris).len() }
}

/// Which triangles pass through one another; they may be those of several cloths.
pub fn crossed(x: &[V3], tris: &[[u32; 3]]) -> Vec<usize> {
    let mid = |t: &[u32; 3]| (x[t[0] as usize] + x[t[1] as usize] + x[t[2] as usize]) * (1.0 / 3.0);
    let s = tris.iter().flat_map(|t| [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])]).map(|(a, b)| (x[a as usize] - x[b as usize]).len2()).fold(1e-12, f32::max).sqrt();
    let mut at: HashMap<[i32; 3], Vec<u32>> = HashMap::new();
    let cell = |p: V3| [p.x, p.y, p.z].map(|a| (a / s).floor() as i32);
    for (k, t) in tris.iter().enumerate() { at.entry(cell(mid(t))).or_default().push(k as u32); }
    let through = |p: V3, q: V3, t: &[u32; 3]| pierces(p, q, t.map(|i| x[i as usize]));
    (0..tris.len()).filter(|&k| {
        let t = &tris[k];
        let c = cell(mid(t));
        (0..27).any(|o| at.get(&[c[0] + o % 3 - 1, c[1] + o / 3 % 3 - 1, c[2] + o / 9 - 1]).is_some_and(|some| some.iter().any(|&j| {
            let u = &tris[j as usize];
            j as usize != k && !t.iter().any(|i| u.contains(i)) && [(0, 1), (1, 2), (2, 0)].iter().any(|(a, b)| through(x[t[*a] as usize], x[t[*b] as usize], u))
        })))
    }).collect()
}

/// Whether an edge passes through a triangle, by more than a thousandth of a millimetre to each side: fabric that lies flat is
/// all in one plane, and rounding would find crossings in it that are not there.
fn pierces(p: V3, q: V3, [a, b, c]: [V3; 3]) -> bool {
    let v = |a: V3, b: V3, c: V3, d: V3| {
        let [u, v, w] = [b, c, d].map(|b| [f64::from(b.x) - f64::from(a.x), f64::from(b.y) - f64::from(a.y), f64::from(b.z) - f64::from(a.z)]);
        (u[1] * v[2] - u[2] * v[1]) * w[0] + (u[2] * v[0] - u[0] * v[2]) * w[1] + (u[0] * v[1] - u[1] * v[0]) * w[2]
    };
    let face = f64::from((b - a).cross(c - a).len()).max(1e-12);
    let (over, under) = (v(a, b, c, p) / face, v(a, b, c, q) / face);
    over * under < 0.0 && over.abs().min(under.abs()) > 1e-6 && { let (x, y, z) = (v(p, q, a, b), v(p, q, b, c), v(p, q, c, a)); (x > 0.0) == (y > 0.0) && (y > 0.0) == (z > 0.0) }
}
