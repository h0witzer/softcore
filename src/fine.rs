//! The straight part in fine detail: small cubes filled from its mesh, solved a few times to
//! measure how stiff it is along its length and how its walls move when it is loaded.
//!
//! Only the filled space is read, so a part made of many features and an imported one are alike.
#![allow(clippy::needless_range_loop)] // the sums read as they are written on paper
use crate::mesh::Mesh;
use std::collections::{BinaryHeap, HashMap};

pub type P3 = [f64; 3];
pub type M6 = [[f64; 6]; 6];
type Six = [[f64; 6]; 3];
const L: usize = 6;

pub(crate) fn sub(a: P3, b: P3) -> P3 { [a[0] - b[0], a[1] - b[1], a[2] - b[2]] }
pub(crate) fn add(a: P3, b: P3) -> P3 { [a[0] + b[0], a[1] + b[1], a[2] + b[2]] }
pub(crate) fn mul(a: P3, s: f64) -> P3 { [a[0] * s, a[1] * s, a[2] * s] }
pub(crate) fn dot(a: P3, b: P3) -> f64 { a[0] * b[0] + a[1] * b[1] + a[2] * b[2] }
pub(crate) fn cross(a: P3, b: P3) -> P3 { [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]] }

/// Cholesky factor of a 6 x 6 in its lower half; pivots are kept above a sliver of the largest.
pub(crate) fn chol6(a: &M6) -> M6 {
    let mut l = [[0.0; 6]; 6];
    let top = (0..6).map(|i| a[i][i]).fold(1e-300, f64::max) * 1e-13;
    for j in 0..6 {
        let mut d = a[j][j];
        for k in 0..j { d -= l[j][k] * l[j][k]; }
        let d = d.max(top).sqrt();
        l[j][j] = d;
        for i in j + 1..6 {
            let mut s = a[i][j];
            for k in 0..j { s -= l[i][k] * l[j][k]; }
            l[i][j] = s / d;
        }
    }
    l
}
pub(crate) fn solve6(l: &M6, mut b: [f64; 6]) -> [f64; 6] {
    for i in 0..6 { for k in 0..i { b[i] -= l[i][k] * b[k]; } b[i] /= l[i][i]; }
    for i in (0..6).rev() { for k in i + 1..6 { b[i] -= l[k][i] * b[k]; } b[i] /= l[i][i]; }
    b
}

/// The stiffness of a cube of size 1 and Young's modulus 1. The change of volume is averaged
/// over the cube, so nearly incompressible rubber does not lock it.
fn cube(nu: f64) -> [[f64; 24]; 24] {
    let (lam, mu) = (nu / ((1.0 + nu) * (1.0 - 2.0 * nu)), 0.5 / (1.0 + nu));
    let c = |a: usize| [(a >> 2) & 1, (a >> 1) & 1, a & 1];
    let g = 0.5 / 3f64.sqrt();
    let slope = |p: P3| {
        let mut d = [[0.0; 3]; 8];
        for a in 0..8 { for i in 0..3 {
            let mut v = if c(a)[i] == 1 { 1.0 } else { -1.0 };
            for j in 0..3 { if j != i { v *= if c(a)[j] == 1 { p[j] } else { 1.0 - p[j] }; } }
            d[a][i] = v;
        } }
        d
    };
    let mid = slope([0.5; 3]);
    let mut k = [[0.0; 24]; 24];
    for q in 0..8 {
        let s = c(q).map(|b| if b == 1 { 0.5 + g } else { 0.5 - g });
        let d = slope(s);
        // strains: three stretches (their mean replaced by the cube's) and three shears
        let mut b = [[0.0; 24]; 6];
        for a in 0..8 { for i in 0..3 {
            let swap = (mid[a][i] - d[a][i]) / 3.0;
            for r in 0..3 { b[r][3 * a + i] = swap; }
            b[i][3 * a + i] += d[a][i];
            for (r, (m, n)) in [(0, 1), (1, 2), (0, 2)].into_iter().enumerate() {
                if i == m { b[3 + r][3 * a + i] = d[a][n]; }
                if i == n { b[3 + r][3 * a + i] = d[a][m]; }
            }
        } }
        for i in 0..24 { for j in 0..24 {
            let (ti, tj) = (b[0][i] + b[1][i] + b[2][i], b[0][j] + b[1][j] + b[2][j]);
            let mut s = lam * ti * tj;
            for r in 0..3 { s += 2.0 * mu * b[r][i] * b[r][j] + mu * b[3 + r][i] * b[3 + r][j]; }
            k[i][j] += s / 8.0;
        } }
    }
    k
}

fn corners<'a>(mesh: &'a Mesh) -> impl Iterator<Item = [P3; 3]> + 'a { mesh.tris.iter().map(|t| t.map(|i| { let v = mesh.verts[i as usize]; [v.x as f64, v.y as f64, v.z as f64] })) }
fn volume(mesh: &Mesh) -> f64 { corners(mesh).map(|[a, b, c]| dot(a, cross(sub(b, a), sub(c, a))) / 6.0).sum::<f64>().abs() }
/// Volume over surface.
pub(crate) fn thickness(mesh: &Mesh) -> f64 { let area: f64 = corners(mesh).map(|[a, b, c]| { let n = cross(sub(b, a), sub(c, a)); dot(n, n).sqrt() / 2.0 }).sum(); volume(mesh) / area.max(1e-12) }

/// A point that follows the part: its joint, its share of the far frame, where it was modeled, and
/// how it moves on top of the frames for each unit of the joint's force and moment.
pub type Vert = (u32, f64, P3, Six);
/// A point of the skin: three of its vertices and the share of each.
pub type Feel = ([u32; 3], [f64; 3]);
/// Points all over the skin, not only at its corners, `apart` from each other at most, or more
/// where there would be over `most` of them.
fn spread(skin: &[(P3, P3)], tris: &[[u32; 3]], mut apart: f64, most: usize) -> Vec<Feel> {
    loop {
        let mut some: Vec<Feel> = vec![];
        let mut near: HashMap<[i32; 3], Vec<(P3, P3)>> = HashMap::new();
        // left out: what lies within half of `apart` of another on the same side of the wall
        let mut free = |p: P3, n: P3| {
            let k = p.map(|a| (a / (0.5 * apart)).floor() as i32);
            let taken = (0..27).any(|d| near.get(&[k[0] + d / 9 - 1, k[1] + d / 3 % 3 - 1, k[2] + d % 3 - 1]).is_some_and(|some| some.iter().any(|(q, m)| { let r = sub(p, *q); dot(r, r) < 0.25 * apart * apart && dot(n, *m) >= 0.8 * dot(n, n) })));
            if !taken { near.entry(k).or_default().push((p, n)); }
            !taken
        };
        for (i, (p, n)) in skin.iter().enumerate() { if free(*p, *n) { some.push(([i as u32; 3], [1.0, 0.0, 0.0])); } }
        for t in tris {
            let [a, b, c] = t.map(|i| skin[i as usize]);
            let long = [sub(b.0, a.0), sub(c.0, b.0), sub(a.0, c.0)].map(|e| dot(e, e).sqrt()).into_iter().fold(0.0, f64::max);
            let n = (long / apart).ceil() as usize;
            for i in 0..=n { for j in 0..=n - i {
                let w = [i, j, n - i - j].map(|k| k as f64 / n.max(1) as f64);
                let mix = |f: fn(&(P3, P3)) -> P3| add(add(mul(f(&a), w[0]), mul(f(&b), w[1])), mul(f(&c), w[2]));
                let out = mix(|v| v.1);
                if free(mix(|v| v.0), mul(out, 1.0 / dot(out, out).sqrt().max(1e-9))) { some.push((*t, w)); }
            } }
            if some.len() > most { break; }
        }
        if some.len() <= most { return some; }
        apart *= 1.15;
    }
}

/// The part as filled cubes. Corners are shared only through a common face, so walls that come
/// close and do not join stay apart.
pub struct Fine {
    pub size: f64,
    pub nodes: Vec<P3>, pub cubes: Vec<[u32; 8]>, pub fill: Vec<f64>,
    pub k: [[f64; 24]; 24], pub young: f64, loss: f64,
    /// Twice the volume over the surface: a thin part's wall.
    pub wall: f64,
    /// The mesh it fills: its triangles and how many vertices.
    tris: Vec<[u32; 3]>, corners: usize,
    /// Which end holds each node (1 the first, 2 the second, 0 neither), and how far along the
    /// material it is: 0 at the first end, 1 at the other.
    pub end: Vec<u8>, pub along: Vec<f64>, pub path: f64,
    mass: Vec<f64>,
    /// The cubes at each place, first and count; each cube's place, the middle of its material
    /// (both counted in cubes), and which cubes are joined, along which direction.
    at: HashMap<[i32; 3], (u32, u32)>, low: P3, keys: Vec<[i32; 3]>, middle: Vec<P3>, links: Vec<(u32, u32, usize)>,
    /// Shares of the work: runs of cubes and the corners they reach.
    parts: Vec<(std::ops::Range<usize>, std::ops::Range<usize>)>,
}

/// What rubber loses when it is bent, s.
const RUBBER: f64 = 1e-3;
/// The stiffer a material the less it loses: steel a thirtieth of what rubber does, so that its springs
/// go on for long. A part far lighter for its stiffness than metal, as with a stiffness typed in and no
/// material chosen, is too quick for the steps to follow, and loses as rubber does.
fn loss(young: f64, density: f64) -> f64 {
    (RUBBER * (1e7 / young).powf(0.35) * ((young / density).sqrt() / 5500.0).max(1.0).powi(6)).clamp(2e-5, RUBBER)
}

#[derive(Clone)]
/// The way through the material as frames: what a live part is run with.
pub struct Measured {
    /// Each frame's middle, mass, and turning inertia about its middle. The first is the held end;
    /// the last is the other held end if there is one.
    pub mid: Vec<P3>, pub mass: Vec<f64>, pub inertia: Vec<[[f64; 3]; 3]>, pub far_held: bool,
    /// Between neighbors: where they are compared, and the 6 x 6 stiffness (move, turn).
    pub joint: Vec<P3>, pub stiff: Vec<M6>,
    /// The vertices asked for.
    pub verts: Vec<Vert>,
    /// Walls that face each other across a gap: a vertex of each and the way from the first to
    /// the second.
    pub facing: Vec<(u32, u32, P3)>,
    /// The mesh between the vertices, and points spread evenly over it, for touching other parts.
    pub tris: Vec<[u32; 3]>, pub feel: Vec<Feel>,
    /// The part's stiffness, Pa, and how thick it is on the whole, m.
    pub young: f64, pub wall: f64,
    /// Its own loss when it is bent, s.
    pub loss: f64,
    pub rounds: usize, pub cubes: usize, pub path: f64,
}

impl Measured {
    /// A straight round wire along x, from 0 to `length`, held at both ends; `mesh` is its skin. What the
    /// measurement finds for any part is known here on paper, so it is exact and there at once.
    pub fn wire(diameter: f64, length: f64, [young, poisson, density]: [f64; 3], slices: usize, mesh: &Mesh) -> Measured {
        let m = slices.clamp(2, PIECES);
        let area = std::f64::consts::PI * diameter * diameter / 4.0;
        let across = area * diameter * diameter / 16.0;
        let shear = young / (2.0 * (1.0 + poisson));
        let s = length / m as f64;
        let way: Vec<f64> = std::iter::once(0.0).chain((0..m).map(|i| (i as f64 + 0.5) * s)).chain([length]).collect();
        let last = way.len() - 1;
        // an end's frame has the half slice beside it
        let long = |i: usize| if i == 0 || i == last { 0.5 * s } else { s };
        let mass: Vec<f64> = (0..=last).map(|i| density * area * long(i)).collect();
        let inertia = (0..=last).map(|i| {
            let (spun, over) = (2.0 * density * long(i) * across, density * long(i) * across + mass[i] * long(i) * long(i) / 12.0);
            [[spun, 0.0, 0.0], [0.0, over, 0.0], [0.0, 0.0, over]]
        }).collect();
        let stiff = way.windows(2).map(|w| {
            let l = w[1] - w[0];
            // seen from its middle a piece's push and its turn have nothing to do with each other
            let (side, bend) = (1.0 / (l.powi(3) / (12.0 * young * across) + l / (0.89 * shear * area)), young * across / l);
            let d = [young * area / l, side, side, 2.0 * shear * across / l, bend, bend];
            std::array::from_fn(|a| std::array::from_fn(|b| if a == b { d[a] } else { 0.0 }))
        }).collect();
        let verts = mesh.verts.iter().map(|v| {
            let v = [v.x, v.y, v.z].map(f64::from);
            let j = way.partition_point(|w| *w <= v[0]).clamp(1, last) - 1;
            let l = way[j + 1] - way[j];
            let q = ((v[0] - way[j]) / l).clamp(0.0, 1.0);
            // between two frames it is an arc, not the blend of the two
            let arc = l * l * (q - q * q) / (2.0 * young * across);
            let mut d = [[0.0; L]; 3];
            (d[1][5], d[2][4]) = (arc, -arc);
            (j as u32, q, v, d)
        }).collect();
        let mut made = Measured {
            joint: way.windows(2).map(|w| [0.5 * (w[0] + w[1]), 0.0, 0.0]).collect(), mid: way.iter().map(|x| [*x, 0.0, 0.0]).collect(),
            mass, inertia, far_held: true, stiff, verts, facing: vec![], tris: mesh.tris.clone(), feel: vec![],
            young, wall: 2.0 * thickness(mesh), loss: loss(young, density), rounds: 0, cubes: 0, path: length,
        };
        made.spread();
        made
    }
    fn spread(&mut self) {
        let mut skin: Vec<(P3, P3)> = self.verts.iter().map(|v| (v.2, [0.0; 3])).collect();
        for t in &self.tris {
            let [a, b, c] = t.map(|i| self.verts[i as usize].2);
            let n = cross(sub(b, a), sub(c, a));
            for i in t { skin[*i as usize].1 = add(skin[*i as usize].1, n); }
        }
        for (_, n) in &mut skin { *n = mul(*n, 1.0 / dot(*n, *n).sqrt().max(1e-30)); }
        self.feel = spread(&skin, &self.tris, 1.2 * self.wall, 32000);
    }
    /// A point of the skin as one that follows the part: between its three vertices.
    pub(crate) fn felt(&self, (v, w): &Feel) -> Vert {
        let some = v.map(|v| &self.verts[v as usize]);
        let way = (0..3).map(|k| w[k] * (some[k].0 as f64 + some[k].1)).sum::<f64>();
        let j = (way.max(0.0) as u32).min(self.joint.len() as u32 - 1);
        // the vertices of its own joint say how it flexes, all three where none is
        let own = |k: usize| if some.iter().zip(w).any(|(s, w)| s.0 == j && *w > 0.0) && some[k].0 != j { 0.0 } else { w[k] };
        let all = own(0) + own(1) + own(2);
        let mut d = [[0.0; 6]; 3];
        for k in 0..3 { for a in 0..3 { for l in 0..6 { d[a][l] += own(k) / all * some[k].3[a][l]; } } }
        (j, (way - j as f64).clamp(0.0, 1.0), std::array::from_fn(|a| (0..3).map(|k| w[k] * some[k].2[a]).sum()), d)
    }
    /// The measurement as bytes, so that a part is measured once and read back after.
    pub fn save(&self) -> Vec<u8> {
        let mut o = vec![];
        for n in [self.mid.len(), self.verts.len(), usize::from(self.far_held), self.rounds, self.cubes, self.facing.len(), self.tris.len()] { o.extend((n as u32).to_le_bytes()); }
        let mut put = |v: f64| o.extend((v as f32).to_le_bytes());
        put(self.path);
        put(self.young);
        put(self.wall);
        for i in 0..self.mid.len() { self.mid[i].iter().chain([&self.mass[i]]).chain(self.inertia[i].iter().flatten()).for_each(|v| put(*v)); }
        for i in 0..self.joint.len() { self.joint[i].iter().chain(self.stiff[i].iter().flatten()).for_each(|v| put(*v)); }
        for (j, s, p, d) in &self.verts { put(*j as f64); put(*s); p.iter().chain(d.iter().flatten()).for_each(|v| put(*v)); }
        for (a, b, n) in &self.facing { put(*a as f64); put(*b as f64); n.iter().for_each(|v| put(*v)); }
        for v in self.tris.iter().flatten() { put(*v as f64); }
        o
    }
    /// What [`Measured::save`] wrote; nothing if the bytes are not that.
    pub fn read(bytes: &[u8]) -> Option<Measured> {
        let mut words = bytes.as_chunks::<4>().0.iter().copied();
        let mut head = [0usize; 7];
        for h in &mut head { *h = u32::from_le_bytes(words.next()?) as usize; }
        let mut all = words.map(|w| f32::from_le_bytes(w) as f64);
        let mut get = || all.next();
        fn some<const N: usize>(get: &mut impl FnMut() -> Option<f64>) -> Option<[f64; N]> { let mut a = [0.0; N]; for v in &mut a { *v = get()?; } Some(a) }
        let [n, verts, held, rounds, cubes, facing, tris] = head;
        let mut m = Measured { mid: vec![], mass: vec![], inertia: vec![], far_held: held == 1, joint: vec![], stiff: vec![], verts: vec![], facing: vec![], tris: vec![], feel: vec![], rounds, cubes, path: get()?, young: get()?, wall: get()?, loss: RUBBER };
        for _ in 0..n { m.mid.push(some(&mut get)?); m.mass.push(get()?); m.inertia.push([some(&mut get)?, some(&mut get)?, some(&mut get)?]); }
        for _ in 1..n { m.joint.push(some(&mut get)?); let mut k = [[0.0; 6]; 6]; for r in &mut k { *r = some(&mut get)?; } m.stiff.push(k); }
        for _ in 0..verts { m.verts.push((get()? as u32, get()?, some(&mut get)?, [some(&mut get)?, some(&mut get)?, some(&mut get)?])); }
        for _ in 0..facing { m.facing.push((get()? as u32, get()? as u32, some(&mut get)?)); }
        for _ in 0..tris { m.tris.push(some::<3>(&mut get)?.map(|v| v as u32)); }
        m.spread();
        Some(m)
    }
}

impl Fine {
    /// Fills the closed `mesh` with cubes of `size` m. `held` says which end holds a point.
    pub fn new(mesh: &Mesh, size: f64, young: f64, nu: f64, density: f64, held: impl Fn(P3) -> u8) -> Fine {
        let (lo, hi) = mesh.bounds();
        let f = |v: crate::V3| [v.x as f64, v.y as f64, v.z as f64];
        let (lo, hi) = (f(lo), f(hi));
        let low = lo.map(|a| a - 0.37 * size);
        let n = [0, 1, 2].map(|i| ((hi[i] - low[i]) / size).ceil() as i32 + 1);
        // four upright lines through each column of cubes: where each goes in and out
        let (w, step) = (2 * n[0] as usize, size / 2.0);
        let mut cuts: Vec<Vec<(f64, i32)>> = vec![vec![]; w * 2 * n[1] as usize];
        let line = |i: i32, a: usize| low[a] + (i as f64 + 0.5013 + 0.0017 * a as f64) * step;
        for t in &mesh.tris {
            let [a, b, c] = t.map(|i| f(mesh.verts[i as usize]));
            let span = |k: usize| {
                let (l, h) = (a[k].min(b[k]).min(c[k]), a[k].max(b[k]).max(c[k]));
                (((l - low[k]) / step - 1.0).floor().max(0.0) as i32, (((h - low[k]) / step + 1.0).ceil() as i32).min(2 * n[k] - 1))
            };
            let ((x0, x1), (y0, y1)) = (span(0), span(1));
            for i in x0..=x1 { for j in y0..=y1 {
                let (x, y) = (line(i, 0), line(j, 1));
                let side = |p: P3, q: P3| (q[0] - p[0]) * (y - p[1]) - (q[1] - p[1]) * (x - p[0]);
                let (u, v, s) = (side(b, c), side(c, a), side(a, b));
                if (u > 0.0 && v > 0.0 && s > 0.0) || (u < 0.0 && v < 0.0 && s < 0.0) {
                    let sum = u + v + s;
                    cuts[j as usize * w + i as usize].push(((a[2] * u + b[2] * v + c[2] * s) / sum, if sum > 0.0 { -1 } else { 1 }));
                }
            } }
        }
        // each line's runs of material cut up by the cubes: bits, by cube
        struct Bit { line: [i32; 2], lo: f64, hi: f64, own: u32 }
        let mut bits: Vec<Bit> = vec![];
        let mut inside: HashMap<[i32; 3], Vec<u32>> = HashMap::new();
        let mut above: Vec<(u32, u32)> = vec![];
        for (c, cut) in cuts.iter_mut().enumerate() {
            cut.sort_by(|a, b| a.0.total_cmp(&b.0));
            let line = [(c % w) as i32, (c / w) as i32];
            let (mut deep, mut from) = (0, 0.0);
            for &(z, way) in cut.iter() {
                let z = (z - low[2]) / size;
                if deep <= 0 && deep + way > 0 { from = z; }
                if deep > 0 && deep + way <= 0 {
                    let mut last = None;
                    for k in from.floor() as i32..=z.floor() as i32 {
                        let (lo, hi) = (from.max(k as f64), z.min(k as f64 + 1.0));
                        if hi <= lo { continue; }
                        let b = bits.len() as u32;
                        if let Some(a) = last { above.push((a, b)); }
                        last = Some(b);
                        bits.push(Bit { line, lo, hi, own: u32::MAX });
                        inside.entry([line[0] / 2, line[1] / 2, k]).or_default().push(b);
                    }
                }
                deep += way;
            }
        }
        // bits side by side that overlap in height are one piece of material; a cube has one copy
        // for each piece in it, so walls stay apart even where one cube holds two of them
        fn top(r: &mut [u32], mut a: u32) -> u32 { while r[a as usize] != a { r[a as usize] = r[r[a as usize] as usize]; a = r[a as usize]; } a }
        let meet = |a: &Bit, b: &Bit| (a.line[0] - b.line[0]).abs() + (a.line[1] - b.line[1]).abs() == 1 && a.hi.min(b.hi) - a.lo.max(b.lo) > 0.02;
        let mut order: Vec<[i32; 3]> = inside.keys().copied().collect();
        order.sort_unstable();
        let mut piece: Vec<u32> = (0..bits.len() as u32).collect();
        for k in &order { let b = &inside[k]; for (q, &x) in b.iter().enumerate() { for &y in &b[..q] { if meet(&bits[x as usize], &bits[y as usize]) { let (x, y) = (top(&mut piece, x), top(&mut piece, y)); piece[x as usize] = y; } } } }
        let (mut keys, mut fill, mut middle) = (vec![], vec![], vec![]);
        for k in &order {
            let mut own: Vec<(u32, f64, P3)> = vec![];
            for &b in &inside[k] {
                let (r, v) = (top(&mut piece, b), &bits[b as usize]);
                let long = v.hi - v.lo;
                let at = mul([(v.line[0] as f64 + 0.5) / 2.0, (v.line[1] as f64 + 0.5) / 2.0, (v.lo + v.hi) / 2.0], long);
                match own.iter_mut().find(|o| o.0 == r) { Some(o) => { o.1 += long; o.2 = add(o.2, at); } None => own.push((r, long, at)) }
            }
            for &(r, long, at) in &own {
                if long / 4.0 <= 0.12 { continue; }
                for &b in &inside[k] { if top(&mut piece, b) == r { bits[b as usize].own = keys.len() as u32; } }
                keys.push(*k); fill.push((long / 4.0).min(1.0)); middle.push(mul(at, 1.0 / long));
            }
        }
        // cubes are joined where material goes through the face between them
        let mut links: Vec<(u32, u32, usize)> = above.iter().map(|(a, b)| (bits[*a as usize].own, bits[*b as usize].own, 2)).collect();
        for k in &order { for d in 0..2 {
            let mut o = *k; o[d] += 1;
            if let Some(other) = inside.get(&o) { for &x in &inside[k] { for &y in other { if meet(&bits[x as usize], &bits[y as usize]) { links.push((bits[x as usize].own, bits[y as usize].own, d)); } } } }
        } }
        links.retain(|l| l.0 != u32::MAX && l.1 != u32::MAX);
        links.sort_unstable();
        links.dedup();
        // crumbs that hang on nothing go
        let mut body: Vec<u32> = (0..keys.len() as u32).collect();
        for l in &links { let (a, b) = (top(&mut body, l.0), top(&mut body, l.1)); body[a.max(b) as usize] = a.min(b); }
        let mut much: HashMap<u32, f64> = HashMap::new();
        let tops: Vec<u32> = (0..keys.len() as u32).map(|i| top(&mut body, i)).collect();
        for (t, f) in tops.iter().zip(&fill) { *much.entry(*t).or_default() += f; }
        let main = much.iter().max_by(|a, b| a.1.total_cmp(b.1).then(b.0.cmp(a.0))).map_or(0, |m| *m.0);
        let mut new = vec![u32::MAX; keys.len()];
        let mut left = 0;
        for i in 0..keys.len() { if tops[i] == main { new[i] = left; keys[left as usize] = keys[i]; fill[left as usize] = fill[i]; middle[left as usize] = middle[i]; left += 1; } }
        keys.truncate(left as usize); fill.truncate(left as usize); middle.truncate(left as usize);
        links.retain(|l| new[l.0 as usize] != u32::MAX);
        for l in &mut links { *l = (new[l.0 as usize], new[l.1 as usize], l.2); }
        let mut at: HashMap<[i32; 3], (u32, u32)> = HashMap::new();
        for (i, k) in keys.iter().enumerate() { at.entry(*k).or_insert((i as u32, 0)).1 += 1; }
        // join corners across shared faces
        let mut root: Vec<u32> = (0..keys.len() as u32 * 8).collect();
        for &(i, j, d) in &links {
            let bit = 4u32 >> d;
            for c in (0..8u32).filter(|c| c & bit != 0) {
                let (a, b) = (top(&mut root, i * 8 + c), top(&mut root, j * 8 + (c ^ bit)));
                root[a.max(b) as usize] = a.min(b);
            }
        }
        let (mut name, mut nodes) = (vec![u32::MAX; root.len()], vec![]);
        let mut cubes = Vec::with_capacity(keys.len());
        for (i, k) in keys.iter().enumerate() {
            cubes.push(std::array::from_fn(|c| {
                let r = top(&mut root, i as u32 * 8 + c as u32) as usize;
                if name[r] == u32::MAX {
                    name[r] = nodes.len() as u32;
                    nodes.push([0, 1, 2].map(|a| low[a] + (k[a] + (c as i32 >> (2 - a)) % 2) as f64 * size));
                }
                name[r]
            }));
        }
        let mut mass = vec![0.0; nodes.len()];
        for (c, f) in cubes.iter().zip(&fill) { for &i in c { mass[i as usize] += density * f * size.powi(3) / 8.0; } }
        let end = nodes.iter().map(|p| held(*p)).collect();
        let mut me = Fine { size, nodes, cubes, fill, k: cube(nu), young, loss: loss(young, density), wall: 2.0 * thickness(mesh), tris: mesh.tris.clone(), corners: mesh.verts.len(), end, along: vec![], path: 0.0, mass, at, low, keys, middle, links, parts: vec![] };
        me.share();
        me.follow();
        me
    }

    fn share(&mut self) {
        let crew = if cfg!(target_arch = "wasm32") { 1 } else { std::thread::available_parallelism().map_or(1, |n| n.get() / 2).clamp(1, 8) };
        let n = self.cubes.len();
        if crew < 2 || n < 4000 { return; }
        self.parts = (0..crew).map(|k| {
            let cubes = n * k / crew..n * (k + 1) / crew;
            let all = self.cubes[cubes.clone()].iter().flatten();
            let (lo, hi) = all.fold((u32::MAX, 0), |(a, b), i| (a.min(*i), b.max(*i)));
            (cubes, lo as usize..hi as usize + 1)
        }).collect();
    }

    /// A cube size that fills the part with about `count` cubes, no finer than a quarter wall.
    pub fn size_for(mesh: &Mesh, count: f64) -> f64 {
        let (vol, thick) = (volume(mesh), thickness(mesh));
        (vol / count).cbrt().max(thick / 2.0)
    }

    /// How far each node is along the material from one end to the other, walking through it.
    fn follow(&mut self) {
        let mut next: Vec<Vec<(u32, f32)>> = vec![vec![]; self.nodes.len()];
        for c in &self.cubes { for a in 0..8usize { for b in 0..8usize {
            if a != b { let far = ((a ^ b).count_ones() as f64).sqrt() * self.size; if !next[c[a] as usize].iter().any(|q| q.0 == c[b]) { next[c[a] as usize].push((c[b], far as f32)); } }
        } } }
        let walk = |from: u8| {
            let mut d = vec![f32::INFINITY; self.nodes.len()];
            let mut q = BinaryHeap::new();
            for (i, e) in self.end.iter().enumerate() { if *e == from { d[i] = 0.0; q.push((std::cmp::Reverse(0u32), i as u32)); } }
            while let Some((std::cmp::Reverse(k), i)) = q.pop() {
                if f32::from_bits(k) > d[i as usize] { continue; }
                for &(j, l) in &next[i as usize] {
                    let n = d[i as usize] + l;
                    if n < d[j as usize] { d[j as usize] = n; q.push((std::cmp::Reverse(n.to_bits()), j)); }
                }
            }
            d
        };
        let a = walk(1);
        let far = a.iter().copied().filter(|d| d.is_finite()).fold(0.0, f32::max);
        if self.end.contains(&2) {
            let b = walk(2);
            self.path = a.iter().zip(&self.end).filter(|(d, e)| **e == 2 && d.is_finite()).map(|(d, _)| *d).fold(f32::INFINITY, f32::min) as f64;
            self.along = a.iter().zip(&b).map(|(a, b)| if a + b > 0.0 && (a + b).is_finite() { (a / (a + b)) as f64 } else { 0.0 }).collect();
        } else {
            self.path = far as f64;
            self.along = a.iter().map(|a| if a.is_finite() { (a / far) as f64 } else { 0.0 }).collect();
        }
    }

    /// What the material answers when each node moves by `x`, for six loads at once.
    fn apply(&self, x: &[Six], y: &mut [Six]) {
        y.fill([[0.0; L]; 3]);
        let run = |cubes: std::ops::Range<usize>, base: usize, y: &mut [Six]| {
            let scale = self.young * self.size;
            for (c, f) in self.cubes[cubes.clone()].iter().zip(&self.fill[cubes]) {
                let mut out = [[0.0; L]; 24];
                let g: [&Six; 8] = c.map(|i| &x[i as usize]);
                for (r, o) in self.k.iter().zip(&mut out) {
                    for a in 0..8 { for i in 0..3 { let (k, v) = (r[3 * a + i], &g[a][i]); for l in 0..L { o[l] += k * v[l]; } } }
                }
                for a in 0..8 { let q = &mut y[c[a] as usize - base]; for i in 0..3 { for l in 0..L { q[i][l] += scale * f * out[3 * a + i][l]; } } }
            }
        };
        if self.parts.len() < 2 { return run(0..self.cubes.len(), 0, y); }
        // the cubes lie in layers, so each share touches a short run of corners
        let run = &run;
        let done: Vec<(usize, Vec<Six>)> = std::thread::scope(|s| {
            let jobs: Vec<_> = self.parts.iter().map(|(cubes, nodes)| s.spawn(move || { let mut y = vec![[[0.0; L]; 3]; nodes.len()]; run(cubes.clone(), nodes.start, &mut y); (nodes.start, y) })).collect();
            jobs.into_iter().filter_map(|j| j.join().ok()).collect()
        });
        for (at, part) in done { for (a, b) in y[at..].iter_mut().zip(&part) { for i in 0..3 { for l in 0..L { a[i][l] += b[i][l]; } } } }
    }

    /// Measures the part as `pieces` frames along its length, and how each of `skin` (a vertex and
    /// its outward normal) moves with them.
    pub fn measure(&self, pieces: usize, skin: &[(P3, P3)]) -> Measured {
        let far_held = self.end.contains(&2);
        let step = self.cubes.iter().map(|c| { let v = c.map(|i| self.along[i as usize]); v.iter().fold(0.0, |a: f64, b| a.max(*b)) - v.iter().fold(1.0, |a: f64, b| a.min(*b)) }).fold(0.0, f64::max);
        let m = pieces.min(PIECES).min((0.98 / step.max(1e-9)) as usize).max(1);
        let bins = m + 1 + usize::from(far_held);
        let bin: Vec<usize> = self.along.iter().zip(&self.end).map(|(s, e)| match e { 1 => 0, 2 => m + 1, _ => 1 + ((s * m as f64) as usize).min(m - 1) }).collect();
        // each frame's middle and inertia, and the share of the way it stands for
        let (mut mass, mut mid, mut way) = (vec![1e-30; bins], vec![[0.0; 3]; bins], vec![0.0; bins]);
        for (i, &b) in bin.iter().enumerate() { let w = self.mass[i]; mass[b] += w; mid[b] = add(mid[b], mul(self.nodes[i], w)); way[b] += w * self.along[i]; }
        for b in 0..bins { mid[b] = mul(mid[b], 1.0 / mass[b]); way[b] /= mass[b]; }
        way[0] = 0.0;
        if far_held { way[bins - 1] = 1.0; }
        let mut inertia = vec![[[0.0; 3]; 3]; bins];
        for (i, &b) in bin.iter().enumerate() {
            let (w, r) = (self.mass[i], sub(self.nodes[i], mid[b]));
            for a in 0..3 { for c in 0..3 { inertia[b][a][c] += w * (if a == c { dot(r, r) } else { 0.0 } - r[a] * r[c]); } }
        }
        // rigid moves of a frame as seen at a node, and back
        let gather = |r: &[Six], weigh: bool| {
            let mut g = vec![[[0.0; L]; 6]; bins];
            for (i, &b) in bin.iter().enumerate() {
                let (q, w) = (sub(self.nodes[i], mid[b]), if weigh { self.mass[i] } else { 1.0 });
                for l in 0..L {
                    let f = [r[i][0][l] * w, r[i][1][l] * w, r[i][2][l] * w];
                    let t = cross(q, f);
                    for a in 0..3 { g[b][a][l] += f[a]; g[b][a + 3][l] += t[a]; }
                }
            }
            g
        };
        let turned = |g: &[[f64; L]; 6], q: P3, l: usize| add([g[0][l], g[1][l], g[2][l]], cross([g[3][l], g[4][l], g[5][l]], q));
        let block = |a: P3, w: f64, i: &[[f64; 3]; 3]| { let _ = a; let mut k = [[0.0; 6]; 6]; for r in 0..3 { k[r][r] = w; for c in 0..3 { k[r + 3][c + 3] = i[r][c]; } } chol6(&k) };
        let fit: Vec<M6> = (0..bins).map(|b| block(mid[b], mass[b], &inertia[b])).collect();
        let mut stiff_at = vec![0.0; self.nodes.len()];
        for (c, f) in self.cubes.iter().zip(&self.fill) { for &i in c { stiff_at[i as usize] += self.young * self.size * f * self.k[0][0]; } }
        let cage = Cage::new(self);
        let hold = |r: &mut [Six]| {
            // the first end does not move; the second moves as one piece
            let g = if far_held { let mut g = gather(r, true); let s = &fit[bins - 1]; let b = &mut g[bins - 1]; for l in 0..L { let v = solve6(s, std::array::from_fn(|a| b[a][l])); for a in 0..6 { b[a][l] = v[a]; } } Some(g[bins - 1]) } else { None };
            for (i, &b) in bin.iter().enumerate() {
                if b == 0 { r[i] = [[0.0; L]; 3]; }
                else if let (true, Some(g)) = (b == m + 1, &g) { let q = sub(self.nodes[i], mid[b]); for l in 0..L { let v = turned(g, q, l); for a in 0..3 { r[i][a][l] = v[a]; } } }
            }
        };
        // a residual on the second end counts only as its total force and moment, spread by mass
        let hold_force = |r: &mut [Six]| {
            let g = far_held.then(|| { let g = gather(r, false)[bins - 1]; let mut o = g; for l in 0..L { let v = solve6(&fit[bins - 1], std::array::from_fn(|a| g[a][l])); for a in 0..6 { o[a][l] = v[a]; } } o });
            for (i, &b) in bin.iter().enumerate() {
                if b == 0 { r[i] = [[0.0; L]; 3]; }
                else if let (true, Some(g)) = (b == m + 1, &g) { let q = sub(self.nodes[i], mid[b]); for l in 0..L { let v = turned(g, q, l); for a in 0..3 { r[i][a][l] = v[a] * self.mass[i]; } } }
            }
        };
        let n = self.nodes.len();
        let last = bins - 1;
        // six loads on the far frame: three pushes and three turns about its middle
        let mut r = vec![[[0.0; L]; 3]; n];
        for (i, &b) in bin.iter().enumerate() {
            if b != last { continue; }
            let q = sub(self.nodes[i], mid[b]);
            for l in 0..L { let mut e = [0.0; 6]; e[l] = 1.0; let g = solve6(&fit[b], e); let v = add([g[0], g[1], g[2]], cross([g[3], g[4], g[5]], q)); for a in 0..3 { r[i][a][l] = v[a] * self.mass[i]; } }
        }
        let far_ease = 1.0 / stiff_at.iter().zip(&bin).filter(|(_, b)| **b == last).map(|(s, _)| *s).fold(0.0, f64::max).max(1e-300);
        let ready = |r: &[Six], z: &mut Vec<Six>| {
            for (i, v) in z.iter_mut().enumerate() { let d = if far_held && bin[i] == last { far_ease } else { 1.0 / stiff_at[i] }; for a in 0..3 { for l in 0..L { v[a][l] = r[i][a][l] * d; } } }
            cage.ease(r, z);
            hold(z);
        };
        let dots = |a: &[Six], b: &[Six]| { let mut s = [0.0; L]; for (p, q) in a.iter().zip(b) { for i in 0..3 { for l in 0..L { s[l] += p[i][l] * q[i][l]; } } } s };
        let mut u = vec![[[0.0; L]; 3]; n];
        let (mut z, mut ap) = (u.clone(), u.clone());
        ready(&r, &mut z);
        let mut p = z.clone();
        let mut rz = dots(&r, &z);
        let start = rz;
        let mut rounds = 0;
        while rounds < 1500 && (0..L).any(|l| rz[l] > start[l] * 1e-5) {
            self.apply(&p, &mut ap);
            hold_force(&mut ap);
            let pap = dots(&p, &ap);
            let k: [f64; L] = std::array::from_fn(|l| if pap[l] > 0.0 { rz[l] / pap[l] } else { 0.0 });
            for i in 0..n { for a in 0..3 { for l in 0..L { u[i][a][l] += k[l] * p[i][a][l]; r[i][a][l] -= k[l] * ap[i][a][l]; } } }
            ready(&r, &mut z);
            let now = dots(&r, &z);
            let k: [f64; L] = std::array::from_fn(|l| if rz[l] > 0.0 { now[l] / rz[l] } else { 0.0 });
            for i in 0..n { for a in 0..3 { for l in 0..L { p[i][a][l] = z[i][a][l] + k[l] * p[i][a][l]; } } }
            rz = now;
            rounds += 1;
        }
        // how each frame moved, and from that how much each joint gives
        let mut g = gather(&u, true);
        for (g, s) in g.iter_mut().zip(&fit) { for l in 0..L { let v = solve6(s, std::array::from_fn(|a| g[a][l])); for a in 0..6 { g[a][l] = v[a]; } } }
        g[0] = [[0.0; L]; 6];
        // Each joint's middle, and the end loads as a unit force and moment there: the force at
        // the end with the moment that cancels its lever.
        let at_joint = |i: usize| -> ([[f64; 6]; 6], P3, P3) {
            let at = mul(add(mid[i], mid[i + 1]), 0.5);
            let arm = sub(mid[last], at);
            (std::array::from_fn(|l| { let mut e = [0.0; 6]; e[l] = 1.0; if l < 3 { let b = cross(arm, [e[0], e[1], e[2]]); for q in 0..3 { e[q + 3] = -b[q]; } } e }), at, arm)
        };
        let places: Vec<_> = (0..bins - 1).map(at_joint).collect();
        // how much each joint gives, from the work its slice of the part takes: that is never
        // below nothing, however stiff the slice is beside the rest
        let mut held_in = vec![[[0.0; 6]; 6]; bins - 1];
        for (c, f) in self.cubes.iter().zip(&self.fill) {
            let s = c.iter().map(|i| self.along[*i as usize]).sum::<f64>() / 8.0;
            let i = way.partition_point(|w| *w <= s).clamp(1, bins - 1) - 1;
            let to = &places[i].0;
            // the cube's own moves for those loads, less its move and turn as a whole: far along a
            // slack part those are large, and rounding in them would hide the strain
            let mut g = [[0.0; L]; 24];
            for a in 0..8 { let v = &u[c[a] as usize]; for d in 0..3 { for l in 0..L { g[3 * a + d][l] = (0..L).map(|q| to[l][q] * v[d][q]).sum(); } } }
            let corner = |a: usize| [(a >> 2) & 1, (a >> 1) & 1, a & 1].map(|b| b as f64 - 0.5);
            for l in 0..L {
                let v = |a: usize| [g[3 * a][l], g[3 * a + 1][l], g[3 * a + 2][l]];
                let whole = mul((0..8).fold([0.0; 3], |s, a| add(s, v(a))), 0.125);
                let spin = mul((0..8).fold([0.0; 3], |s, a| add(s, cross(corner(a), sub(v(a), whole)))), 0.25);
                for a in 0..8 { let r = add(whole, cross(spin, corner(a))); for d in 0..3 { g[3 * a + d][l] -= r[d]; } }
            }
            let o = &mut held_in[i];
            for (r, row) in self.k.iter().enumerate() {
                let mut sum = [0.0; L];
                for (k, g) in row.iter().zip(&g) { for l in 0..L { sum[l] += k * g[l]; } }
                for a in 0..L { let v = g[r][a] * self.young * self.size * f; for b in 0..L { o[a][b] += v * sum[b]; } }
            }
        }
        let (mut joint, mut stiff, mut loads) = (vec![], vec![], vec![]);
        for i in 0..bins - 1 {
            let (_, at, arm) = places[i];
            let mut even = held_in[i];
            for a in 0..6 { for b in 0..a { let v = 0.5 * (even[a][b] + even[b][a]); even[a][b] = v; even[b][a] = v; } }
            let s = chol6(&even);
            let mut k = [[0.0; 6]; 6];
            for l in 0..6 { let mut e = [0.0; 6]; e[l] = 1.0; let v = solve6(&s, e); for a in 0..6 { k[a][l] = v[a]; } }
            joint.push(at); stiff.push(k); loads.push(arm);
        }
        // each vertex: its place between two frames and what the wall does on top of that
        let verts: Vec<Vert> = skin.iter().map(|(v, out)| {
            let inside = sub(*v, mul(*out, 0.5 * self.size));
            let Some(c) = self.nearest(inside) else { return (0, 0.0, *v, [[0.0; L]; 3]) };
            let base = self.nodes[self.cubes[c][0] as usize];
            let t = [0, 1, 2].map(|a| (v[a] - base[a]) / self.size);
            let share: [f64; 8] = std::array::from_fn(|k| (0..3).map(|a| if (k >> (2 - a)) & 1 == 1 { t[a] } else { 1.0 - t[a] }).product());
            let s: f64 = (0..8).map(|k| share[k] * self.along[self.cubes[c][k] as usize]).sum();
            let j = way.partition_point(|w| *w <= s).clamp(1, bins - 1) - 1;
            let q = ((s - way[j]) / (way[j + 1] - way[j]).max(1e-12)).clamp(0.0, 1.0);
            let held = (0..8).all(|k| self.end[self.cubes[c][k] as usize] != 0);
            let mut d = [[0.0; L]; 3];
            if !held {
                let mut raw = [[0.0; L]; 3];
                for l in 0..L {
                    let (n, f) = (turned(&g[j], sub(*v, mid[j]), l), turned(&g[j + 1], sub(*v, mid[j + 1]), l));
                    for a in 0..3 { raw[a][l] = (0..8).map(|k| share[k] * u[self.cubes[c][k] as usize][a][l]).sum::<f64>() - (1.0 - q) * n[a] - q * f[a]; }
                }
                for l in 0..L {
                    let mut e = [0.0; 3];
                    let back = if l < 3 { e[l] = 1.0; cross(loads[j], e) } else { [0.0; 3] };
                    for a in 0..3 { d[a][l] = raw[a][l] - (0..3).map(|q| back[q] * raw[a][q + 3]).sum::<f64>(); }
                }
            }
            (j as u32, q, *v, d)
        }).collect();
        let facing = self.facing(skin, &verts, self.path / m as f64);
        let tris = if skin.len() == self.corners { self.tris.clone() } else { vec![] };
        let mut made = Measured { mid, mass, inertia, far_held, joint, stiff, verts, facing, tris, feel: vec![], young: self.young, wall: self.wall, loss: self.loss, rounds, cubes: self.cubes.len(), path: self.path };
        made.spread();
        made
    }

    /// Vertices whose walls look at each other across a gap and lie apart along the part: a fold
    /// and the next. Thinned to a couple of hundred, spread evenly.
    fn facing(&self, skin: &[(P3, P3)], verts: &[Vert], piece: f64) -> Vec<(u32, u32, P3)> {
        let key = |p: P3, s: f64| p.map(|a| (a / s).floor() as i32);
        let cell = 2.0 * self.size;
        let mut near: HashMap<[i32; 3], Vec<u32>> = HashMap::new();
        for (i, (p, _)) in skin.iter().enumerate() { near.entry(key(*p, cell)).or_default().push(i as u32); }
        let mut found = vec![];
        for (i, (p, out)) in skin.iter().enumerate() {
            // out from the wall until there is material again
            let hit = (3..24).map(|k| add(*p, mul(*out, 0.5 * k as f64 * self.size))).find(|q| self.at.contains_key(&[0, 1, 2].map(|a| ((q[a] - self.low[a]) / self.size).floor() as i32)));
            let Some(hit) = hit else { continue };
            let k = key(hit, cell);
            let mut best = (cell * cell, None);
            for d in 0..27 {
                let Some(some) = near.get(&[k[0] + d / 9 - 1, k[1] + d / 3 % 3 - 1, k[2] + d % 3 - 1]) else { continue };
                for &j in some {
                    let (q, back) = skin[j as usize];
                    let r = sub(q, hit);
                    if dot(back, *out) < -0.7 && dot(r, r) < best.0 { best = (dot(r, r), Some(j)); }
                }
            }
            if let (_, Some(j)) = best {
                // far apart along the material, close across the gap
                let way = |v: usize| verts[v].0 as f64 + verts[v].1;
                let r = sub(skin[j as usize].0, *p);
                if (way(j as usize) - way(i)) * piece > 3.0 * dot(r, r).sqrt() { found.push((i as u32, j, sub(*out, skin[j as usize].1))); }
            }
        }
        let mut apart = cell;
        loop {
            let mut taken = std::collections::HashSet::new();
            let some: Vec<_> = found.iter().filter(|(i, _, _)| taken.insert((key(skin[*i as usize].0, apart), verts[*i as usize].0))).map(|(i, j, n)| (*i, *j, mul(*n, 1.0 / dot(*n, *n).sqrt()))).collect();
            if some.len() <= 400 { return some; }
            apart *= 1.2;
        }
    }

    /// The filled cube at `p`, or the nearest one beside it.
    fn nearest(&self, p: P3) -> Option<usize> {
        let q = [0, 1, 2].map(|a| (p[a] - self.low[a]) / self.size);
        let k = q.map(|a| a.floor() as i32);
        let mut best = (f64::INFINITY, None);
        for d in 0..125 {
            let o = [k[0] + d / 25 - 2, k[1] + d / 5 % 5 - 2, k[2] + d % 5 - 2];
            if let Some(&(from, count)) = self.at.get(&o) { for i in from as usize..(from + count) as usize {
                // of two pieces in one cube, the one whose material is nearer
                let r: f64 = (0..3).map(|a| (o[a] as f64 + 0.5 - q[a]).powi(2) + 0.01 * (self.middle[i][a] - q[a]).powi(2)).sum();
                if r < best.0 { best = (r, Some(i)); }
            } }
        }
        best.1
    }
}

/// The most slices a part is cut into, and the most frames it has with its two ends.
const PIECES: usize = 48;
pub(crate) const FRAMES: usize = PIECES + 2;
/// One of `T` for each frame of a part (or a few of anything), where the step is worked out: a step
/// asks for no memory. Asking costs more than the step in a program with much in its memory, where
/// all threads wait for the one that finds a place.
#[derive(Clone, Copy)]
pub(crate) struct Each<T, const N: usize = FRAMES> { of: [T; N], n: usize }
impl<T: Copy + Default, const N: usize> Each<T, N> {
    pub fn all(n: usize, v: T) -> Self { Each { of: [v; N], n } }
    pub fn push(&mut self, v: T) { self.of[self.n] = v; self.n += 1; }
}
impl<T: Copy + Default, const N: usize> FromIterator<T> for Each<T, N> {
    fn from_iter<I: IntoIterator<Item = T>>(some: I) -> Self { let mut e = Each::all(0, T::default()); some.into_iter().for_each(|v| e.push(v)); e }
}
impl<T, const N: usize> std::ops::Deref for Each<T, N> { type Target = [T]; fn deref(&self) -> &[T] { &self.of[..self.n] } }
impl<T, const N: usize> std::ops::DerefMut for Each<T, N> { fn deref_mut(&mut self) -> &mut [T] { &mut self.of[..self.n] } }

/// A chain of 6 x 6 blocks, each tied to the one before it, factored once. `l` is kept on its side, so
/// that its sums run along rows, and one over the diagonal of each `d` beside it.
#[derive(Default)]
pub(crate) struct Blocks { d: Vec<M6>, l: Vec<M6>, over: Vec<[f64; 6]> }
impl Blocks {
    /// `diag[i]` and `low[i]` (row i, column i - 1; `low[0]` is not read).
    pub fn new(diag: &[M6], low: &[M6]) -> Blocks { let mut b = Blocks::default(); b.factor(diag, low); b }
    /// The same in place of what it was, for which no memory is asked.
    pub fn factor(&mut self, diag: &[M6], low: &[M6]) {
        let b = self;
        (b.d.clear(), b.l.clear(), b.over.clear());
        for i in 0..diag.len() {
            let mut d = diag[i];
            let mut l = [[0.0; 6]; 6];
            if i > 0 {
                // l = low * chol(before)^-T, d -= l l^T
                let (c, over) = (&b.d[i - 1], &b.over[i - 1]);
                for k in 0..6 {
                    let mut row: [f64; 6] = std::array::from_fn(|r| low[i][r][k]);
                    for q in 0..k { for r in 0..6 { row[r] -= l[q][r] * c[k][q]; } }
                    l[k] = row.map(|v| v * over[k]);
                }
                for l in &l { for r in 0..6 { for k in 0..6 { d[r][k] -= l[r] * l[k]; } } }
            }
            let d = chol6(&d);
            b.over.push(std::array::from_fn(|r| 1.0 / d[r][r]));
            b.d.push(d);
            b.l.push(l);
        }
    }
    pub fn solve<const N: usize>(&self, x: &mut [[[f64; N]; 6]]) {
        for i in 0..self.d.len() {
            if i > 0 { let (a, b) = x.split_at_mut(i); let p = &a[i - 1]; for r in 0..6 { for q in 0..6 { let k = self.l[i][q][r]; for n in 0..N { b[0][r][n] -= k * p[q][n]; } } } }
            for r in 0..6 { for q in 0..r { let k = self.d[i][r][q]; for n in 0..N { x[i][r][n] -= k * x[i][q][n]; } } for n in 0..N { x[i][r][n] *= self.over[i][r]; } }
        }
        for i in (0..self.d.len()).rev() {
            if i + 1 < self.d.len() { let (a, b) = x.split_at_mut(i + 1); let p = &b[0]; for r in 0..6 { for q in 0..6 { let k = self.l[i + 1][r][q]; for n in 0..N { a[i][r][n] -= k * p[q][n]; } } } }
            for r in (0..6).rev() { for q in r + 1..6 { let k = self.d[i][q][r]; for n in 0..N { x[i][r][n] -= k * x[i][q][n]; } } for n in 0..N { x[i][r][n] *= self.over[i][r]; } }
        }
    }
}

/// The sum of the products of two rows, eight at a time.
fn along(a: &[f64], b: &[f64]) -> f64 {
    let (x, y) = (a.chunks_exact(8), b.chunks_exact(8));
    let rest: f64 = x.remainder().iter().zip(y.remainder()).map(|(x, y)| x * y).sum();
    let mut s = [0.0; 8];
    for (x, y) in x.zip(y) { for i in 0..8 { s[i] += x[i] * y[i]; } }
    rest + s.iter().sum::<f64>()
}

/// Blocks of cubes with a corner grid of their own, where walls that do not join inside a block
/// get a block each: the coarse half of the fine solve.
struct Cage {
    /// Each node's eight cage corners and its share of each.
    on: Vec<([u32; 8], [f32; 8])>,
    /// Lower rows of the factor, each from its first filled column.
    rows: Vec<(usize, Vec<f32>)>,
}
impl Cage {
    /// What working the factor out may cost, in products: about a second.
    const MOST: f64 = 6e9;
    /// The finest cage that costs no more than that: as fine as the cubes for a slender part (a
    /// coil, a hose), three or four cubes to a block for a wide one.
    fn new(f: &Fine) -> Cage { (1..4).find_map(|q| Cage::with(f, q, Cage::MOST)).or_else(|| Cage::with(f, 4, f64::INFINITY)).unwrap_or(Cage { on: vec![], rows: vec![] }) }
    fn with(f: &Fine, q: i32, most: f64) -> Option<Cage> {
        let n = f.keys.len();
        let c = |a: usize| [(a >> 2) & 1, (a >> 1) & 1, a & 1];
        let block = |k: &[i32; 3]| k.map(|a| a.div_euclid(q));
        fn top(r: &mut [u32], mut a: u32) -> u32 { while r[a as usize] != a { r[a as usize] = r[r[a as usize] as usize]; a = r[a as usize]; } a }
        // the pieces of material inside each block
        let mut piece: Vec<u32> = (0..n as u32).collect();
        let mut over = vec![];
        for &(i, j, d) in &f.links {
            if block(&f.keys[i as usize]) == block(&f.keys[j as usize]) { let (a, b) = (top(&mut piece, i), top(&mut piece, j)); piece[a.max(b) as usize] = a.min(b); } else { over.push((i, j, d)); }
        }
        let piece: Vec<u32> = (0..n as u32).map(|i| top(&mut piece, i)).collect();
        let mut root: Vec<u32> = (0..n as u32 * 8).collect();
        for (i, j, d) in over {
            let bit = 4u32 >> d;
            for k in (0..8u32).filter(|k| k & bit != 0) {
                let (a, b) = (top(&mut root, piece[i as usize] * 8 + k), top(&mut root, piece[j as usize] * 8 + (k ^ bit)));
                root[a.max(b) as usize] = a.min(b);
            }
        }
        // number the corners along the part, so that the factor stays narrow
        let corner: Vec<[u32; 8]> = piece.iter().map(|p| std::array::from_fn(|k| top(&mut root, p * 8 + k as u32))).collect();
        let mut place = vec![(0.0f64, 0.0f64); n * 8];
        for (r, c) in corner.iter().zip(&f.cubes) {
            let s: f64 = c.iter().map(|a| f.along[*a as usize]).sum();
            for r in r { let e = &mut place[*r as usize]; e.0 += s; e.1 += 8.0; }
        }
        let mut order: Vec<(f64, u32)> = (0u32..).zip(&place).filter(|(_, (_, w))| *w > 0.0).map(|(r, (s, w))| (s / w, r)).collect();
        order.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
        let mut name = vec![0u32; n * 8];
        for (i, o) in (0u32..).zip(&order) { name[o.1 as usize] = i; }
        let corner: Vec<[u32; 8]> = corner.into_iter().map(|r| r.map(|r| name[r as usize])).collect();
        let m = order.len() * 3;
        let mut first: Vec<usize> = (0..m).collect();
        for r in &corner {
            let lo = r.iter().fold(u32::MAX, |a, b| a.min(*b)) as usize * 3;
            for a in r { for d in 0..3 { let t = *a as usize * 3 + d; first[t] = first[t].min(lo); } }
        }
        if first.iter().enumerate().map(|(i, a)| ((i - a) as f64).powi(2)).sum::<f64>() > most { return None; }
        // each cube's corners inside its block, and the stiffness they carry to the block's
        let share = |k: &[i32; 3], a: usize| -> [f64; 8] {
            let p: [f64; 3] = std::array::from_fn(|d| (k[d].rem_euclid(q) + c(a)[d] as i32) as f64 / q as f64);
            std::array::from_fn(|b| (0..3).map(|d| if c(b)[d] == 1 { p[d] } else { 1.0 - p[d] }).product())
        };
        let mut made: HashMap<[i32; 3], Vec<[f64; 24]>> = HashMap::new();
        let mut on = vec![([0u32; 8], [0f32; 8]); f.nodes.len()];
        for i in 0..n { for a in 0..8 { on[f.cubes[i][a] as usize] = (corner[i], share(&f.keys[i], a).map(|v| v as f32)); } }
        let mut rows: Vec<(usize, Vec<f64>)> = first.iter().enumerate().map(|(i, &a)| (a, vec![0.0; i + 1 - a])).collect();
        let scale = f.young * f.size;
        for i in 0..n {
            let k = f.keys[i].map(|a| a.rem_euclid(q));
            let kc = made.entry(k).or_insert_with(|| {
                let w: [[f64; 8]; 8] = std::array::from_fn(|a| share(&k, a));
                let mut half = [[0.0; 24]; 24];
                for a in 0..24 { for b in 0..8 { for d in 0..3 { for e in 0..8 { half[a][3 * b + d] += f.k[a][3 * e + d] * w[e][b]; } } } }
                let mut full = vec![[0.0; 24]; 24];
                for a in 0..8 { for d in 0..3 { for b in 0..24 { for e in 0..8 { full[3 * a + d][b] += w[e][a] * half[3 * e + d][b]; } } } }
                full
            });
            let held = f.cubes[i].iter().any(|a| f.end[*a as usize] == 1);
            for a in 0..24 { let r = corner[i][a / 3] as usize * 3 + a % 3; for b in 0..24 {
                let t = corner[i][b / 3] as usize * 3 + b % 3;
                if t <= r { let lo = rows[r].0; rows[r].1[t - lo] += scale * f.fill[i] * kc[a][b]; }
            } if held { let last = rows[r].1.len() - 1; rows[r].1[last] += scale * 50.0; } }
        }
        for i in 0..m {
            let (before, now) = rows.split_at_mut(i);
            let (a, row) = &mut now[0];
            for j in *a..i {
                let (b, up) = &before[j];
                let lo = (*a).max(*b);
                let s = along(&row[lo - *a..j - *a], &up[lo - b..j - b]);
                row[j - *a] = (row[j - *a] - s) / up[j - b];
            }
            let end = i - *a;
            let s = along(&row[..end], &row[..end]);
            let d = row[end];
            row[end] = (d - s).max(d * 1e-12).max(1e-300).sqrt();
        }
        Some(Cage { on, rows: rows.into_iter().map(|(a, r)| (a, r.into_iter().map(|v| v as f32).collect())).collect() })
    }
    /// Adds the cage's answer to the forces `r` to the moves `z`.
    fn ease(&self, r: &[Six], z: &mut [Six]) {
        // three loads at a time, side by side where there are threads
        let big = r.iter().flatten().flatten().fold(1e-300, |a: f64, b| a.max(b.abs()));
        let work = |from: usize| self.sweep(r, from, 1.0 / big);
        let (a, b) = if cfg!(target_arch = "wasm32") || r.len() < 4000 { (work(0), work(3)) } else { std::thread::scope(|s| { let b = s.spawn(|| work(3)); (work(0), b.join().unwrap_or_default()) }) };
        for (from, g) in [(0, a), (3, b)] {
            if g.is_empty() { continue; }
            for ((c, w), o) in self.on.iter().zip(&mut *z) { for k in 0..8 { let w = w[k] as f64 * big; for d in 0..3 { let f = &g[c[k] as usize * 3 + d]; for l in 0..3 { o[d][from + l] += w * f[l] as f64; } } } }
        }
    }
    fn sweep(&self, r: &[Six], from: usize, scale: f64) -> Vec<[f32; 4]> {
        let mut g = vec![[0.0f32; 4]; self.rows.len()];
        for ((c, w), f) in self.on.iter().zip(r) { for k in 0..8 { for d in 0..3 { let o = &mut g[c[k] as usize * 3 + d]; for l in 0..3 { o[l] += w[k] * (f[d][from + l] * scale) as f32; } } } }
        for i in 0..g.len() {
            let (a, row) = &self.rows[i];
            let mut v = g[i];
            for (k, x) in row[..i - a].iter().zip(&g[*a..i]) { for l in 0..4 { v[l] -= k * x[l]; } }
            g[i] = v.map(|x| x / row[i - a]);
        }
        for i in (0..g.len()).rev() {
            let (a, row) = &self.rows[i];
            let v = g[i].map(|x| x / row[i - a]);
            g[i] = v;
            for (k, x) in row[..i - a].iter().zip(&mut g[*a..i]) { for l in 0..4 { x[l] -= k * v[l]; } }
        }
        g
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{v3, Quat, Rigid, World, V3};
    type M3 = [[f64; 3]; 3];
    fn on(m: &M3, v: P3) -> P3 { [dot(m[0], v), dot(m[1], v), dot(m[2], v)] }
    fn off(m: &M3, v: P3) -> P3 { std::array::from_fn(|i| m[0][i] * v[0] + m[1][i] * v[1] + m[2][i] * v[2]) }
    /// The turn in a stretch `f`.
    fn turn_of(f: M3) -> M3 {
        let mut r = f;
        for _ in 0..12 {
            let c = [cross(r[1], r[2]), cross(r[2], r[0]), cross(r[0], r[1])];
            let det = dot(r[0], c[0]);
            r = std::array::from_fn(|i| std::array::from_fn(|j| 0.5 * (r[i][j] + c[i][j] / det)));
        }
        r
    }
    /// Every cube of the part solved in the bent state, each turning as it likes: no frames, no
    /// chain. Starts at `x` and leaves the nodes of both ends there. Returns the force on the
    /// second end and what is left out of balance, as a share of the pull inside the part.
    fn settle(f: &Fine, x: &mut [P3], rounds: usize) -> (P3, f64) {
        let mut stiff_at = vec![0.0; x.len()];
        for (c, w) in f.cubes.iter().zip(&f.fill) { for &i in c { stiff_at[i as usize] += f.young * f.size * w * f.k[0][0]; } }
        let cage = Cage::new(f);
        let corner = |a: usize| [(a >> 2) & 1, (a >> 1) & 1, a & 1].map(|b| if b == 1 { 0.5 } else { -0.5 } * f.size);
        let crew = f.parts.len().max(1);
        // forces of `v` through turned cubes; `whole` when `v` is places, not small moves
        let push = |r: &[M3], v: &[P3], whole: bool| -> Vec<P3> {
            let n = f.cubes.len();
            let mut out = vec![[0.0; 3]; v.len()];
            std::thread::scope(|s| {
                let jobs: Vec<_> = (0..crew).map(|k| s.spawn(move || {
                    let mut out = vec![[0.0; 3]; v.len()];
                    for q in n * k / crew..n * (k + 1) / crew {
                        let c = &f.cubes[q];
                        let base = if whole { mul(c.iter().fold([0.0; 3], |a, i| add(a, v[*i as usize])), 0.125) } else { [0.0; 3] };
                        let mut u = [0.0; 24];
                        for a in 0..8 { let mut p = off(&r[q], sub(v[c[a] as usize], base)); if whole { p = sub(p, corner(a)); } u[3 * a..3 * a + 3].copy_from_slice(&p); }
                        for a in 0..8 {
                            let g: P3 = std::array::from_fn(|d| f.k[3 * a + d].iter().zip(&u).map(|(k, u)| k * u).sum::<f64>() * f.young * f.size * f.fill[q]);
                            let g = on(&r[q], g);
                            out[c[a] as usize] = add(out[c[a] as usize], g);
                        }
                    }
                    out
                })).collect();
                for j in jobs { for (a, b) in out.iter_mut().zip(j.join().unwrap()) { *a = add(*a, b); } }
            });
            out
        };
        let norm = |v: &[P3]| v.iter().map(|a| dot(*a, *a)).sum::<f64>().sqrt();
        let (mut pull, mut left) = ([0.0; 3], 1.0);
        for round in 0..rounds {
            let r: Vec<M3> = f.cubes.iter().map(|c| {
                let mut g = [[0.0; 3]; 3];
                for a in 0..8 { let q = corner(a); for i in 0..3 { for j in 0..3 { g[i][j] += x[c[a] as usize][i] * q[j]; } } }
                turn_of(g.map(|r| r.map(|v| v / (2.0 * f.size * f.size))))
            }).collect();
            let mut own = vec![[[0.0; 3]; 3]; x.len()];
            for (c, r) in f.cubes.iter().zip(&r) { for i in c { own[*i as usize] = *r; } }
            let force = push(&r, x, true);
            pull = [0.0; 3];
            let mut res = vec![[0.0; 3]; x.len()];
            for i in 0..x.len() { if f.end[i] == 0 { res[i] = mul(force[i], -1.0); } else if f.end[i] == 2 { pull = add(pull, force[i]); } }
            let (now, scale) = (norm(&res), norm(&force).max(1e-300));
            left = now / scale;
            eprintln!("  round {round}: force on the end {:.4} {:.4} {:.4} N, out of balance {left:.1e}", pull[0], pull[1], pull[2]);
            if left < 1e-4 || round + 1 == rounds { break; }
            let ready = |r: &[P3]| -> Vec<P3> {
                let turned: Vec<Six> = r.iter().zip(&own).map(|(v, m)| { let p = off(m, *v); std::array::from_fn(|a| [p[a], 0.0, 0.0, 0.0, 0.0, 0.0]) }).collect();
                let mut z: Vec<Six> = turned.iter().zip(&stiff_at).map(|(v, s)| v.map(|a| a.map(|b| b / s))).collect();
                cage.ease(&turned, &mut z);
                z.iter().zip(&own).zip(&f.end).map(|((z, m), e)| if *e == 0 { on(m, [z[0][0], z[1][0], z[2][0]]) } else { [0.0; 3] }).collect()
            };
            let dots = |a: &[P3], b: &[P3]| a.iter().zip(b).map(|(a, b)| dot(*a, *b)).sum::<f64>();
            let mut d = vec![[0.0; 3]; x.len()];
            let mut z = ready(&res);
            let mut p = z.clone();
            let mut rz = dots(&res, &z);
            let stop = rz * 1e-4;
            for _ in 0..500 {
                let mut ap = push(&r, &p, false);
                for (a, e) in ap.iter_mut().zip(&f.end) { if *e != 0 { *a = [0.0; 3]; } }
                let k = rz / dots(&p, &ap);
                for i in 0..x.len() { d[i] = add(d[i], mul(p[i], k)); res[i] = sub(res[i], mul(ap[i], k)); }
                z = ready(&res);
                let next = dots(&res, &z);
                for i in 0..x.len() { p[i] = add(z[i], mul(p[i], next / rz)); }
                rz = next;
                if rz < stop { break; }
            }
            for (x, d) in x.iter_mut().zip(&d) { *x = add(*x, *d); }
        }
        (pull, left)
    }
    /// The boot of `folds` folds bent by `angle` degrees about its middle, live and in full.
    /// Returns the end's force both ways and how far points are apart, middling and worst, m.
    fn bend(folds: usize, angle: f32, size: f64, rounds: usize) -> (P3, P3, f64, f64) {
        let mesh = Mesh::bellows(10.5e-3, 1.6e-3, 2.5e-3, folds, 1.4e-3, 5e-3, 72);
        let long = 10e-3 + 6.4e-3 * folds as f64;
        let fine = Fine::new(&mesh, size, 2.5e6, 0.45, 1100.0, |p| if p[2] < 4e-3 { 1 } else if p[2] > long - 4e-3 { 2 } else { 0 });
        // every corner of every cube followed as if it were on the skin
        let mut skin = vec![([0.0; 3], [0.0; 3]); fine.nodes.len()];
        for c in &fine.cubes { let mid = mul(c.iter().fold([0.0; 3], |a, i| add(a, fine.nodes[*i as usize])), 0.125); for i in c { let p = fine.nodes[*i as usize]; let d = sub(p, mid); skin[*i as usize] = (p, mul(d, 1.0 / dot(d, d).sqrt())); } }
        let mut made = fine.measure(folds * 9 / 2, &skin);
        // the full solve lets walls pass through each other, so the live one must here too
        made.facing.clear();
        let mut w = World::new();
        w.gravity = V3::ZERO;
        w.damping = 6.0;
        let far = v3(0.0, 0.0, long as f32 / 2.0);
        let (low, top) = (w.add_part(Rigid::driven(V3::ZERO, V3::ZERO, 0.0).ghost()), w.add_part(Rigid::driven(far, V3::ZERO, 0.0).ghost()));
        let skin = w.add_chain(made, (Quat::ID, V3::ZERO), [Some(low), Some(top)]);
        for i in 0..960 { let q = Quat::turn(V3::Y, angle.to_radians() * (i as f32 / 480.0).min(1.0)); w.step(1.0 / 480.0, |r| r[top].q = q); }
        let mut out = vec![];
        w.pose(&skin, &mut out);
        let live: Vec<P3> = out.iter().map(|v| [v.x as f64, v.y as f64, v.z as f64]).collect();
        let mut x = live.clone();
        let (full, left) = settle(&fine, &mut x, rounds);
        assert!(left < 0.02, "the full solve did not settle: {left:.1e}");
        let apart: Vec<f64> = x.iter().zip(&live).map(|(a, b)| { let d = sub(*a, *b); dot(d, d).sqrt() }).collect();
        let (_, pull, _) = w.chains[0].carried(w.chains[0].frames() - 2);
        let typical = (apart.iter().map(|d| d * d).sum::<f64>() / apart.len() as f64).sqrt();
        let worst = apart.iter().copied().fold(0.0, f64::max);
        println!("{folds} folds bent {angle}: {} cubes; live end force {:.3} {:.3} {:.3} N, in full {:.3} {:.3} {:.3} N; points apart {:.2} mm typically, {:.2} at worst", fine.cubes.len(), pull[0], pull[1], pull[2], full[0], full[1], full[2], typical * 1e3, worst * 1e3);
        (pull, full, typical, worst)
    }
    #[test]
    fn a_bent_boot_is_where_every_cube_solved_puts_it() {
        let (_, _, typical, worst) = bend(3, 25.0, 0.84e-3, 8);
        assert!(typical < 0.4e-3 && worst < 1.5e-3);
    }
    #[test]
    fn squashed_folds_stack_up() {
        let mesh = Mesh::bellows(10.5e-3, 1.6e-3, 2.5e-3, 3, 1.4e-3, 5e-3, 48);
        let long = 10e-3 + 6.4e-3 * 3.0;
        let mut normals = vec![];
        Mesh::normals(&mesh.verts, &mesh.tris, &mut normals);
        let p = |v: &V3| [v.x as f64, v.y as f64, v.z as f64];
        let skin: Vec<_> = mesh.verts.iter().zip(&normals).map(|(v, n)| (p(v), p(n))).collect();
        let made = Fine::new(&mesh, 1e-3, 2.5e6, 0.45, 1100.0, |p| if p[2] < 4e-3 { 1 } else if p[2] > long - 4e-3 { 2 } else { 0 }).measure(13, &skin);
        let facing = made.facing.clone();
        assert!(facing.len() > 20, "walls facing each other: {}", facing.len());
        let mut w = World::new();
        w.gravity = V3::ZERO;
        let far = V3::Z * (long as f32 / 2.0);
        let (low, top) = (w.add_part(Rigid::driven(V3::ZERO, V3::ZERO, 0.0).ghost()), w.add_part(Rigid::driven(far, V3::ZERO, 0.0).ghost()));
        let chain = w.add_chain(made, (Quat::ID, V3::ZERO), [Some(low), Some(top)]);
        // 7 mm down: more than the folds have between them on their own
        for i in 0..960 { let by = 7e-3 * (i as f32 / 480.0).min(1.0); w.step(1.0 / 480.0, |r| r[top].pos = far - V3::Z * by); }
        let mut out = vec![];
        w.pose(&chain, &mut out);
        let room = facing.iter().map(|(a, b, n)| dot(sub(p(&out[*b as usize]), p(&out[*a as usize])), *n)).fold(f64::INFINITY, f64::min);
        assert!(room > -0.25e-3, "folds pass {:.2} mm into each other", -room * 1e3);
    }
    #[test]
    #[ignore = "a minute: the whole boot at 45 degrees, just short of its folds touching"]
    fn the_whole_boot_bent_far() { let (_, _, typical, worst) = bend(8, 45.0, 0.84e-3, 8); assert!(typical < 0.3e-3 && worst < 1e-3); }
}
