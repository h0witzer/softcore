//! From parts as they are modeled to points and energies: cloth with its battens.
use crate::*;
use softcore::{Cloth, Quat, Rigid, V3};

fn p(v: V3) -> P { up([v.x, v.y, v.z]) }
/// A part's place and turn, from z up to y up.
pub fn pose(r: &Rigid) -> ([f32; 4], P) { let q: Quat = r.q; ([q.v.x, q.v.z, -q.v.y, q.w], p(r.pos)) }
fn len(a: P, b: P) -> f32 { ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt() }

/// Where the soft things of one cloth are in the scene: its points, then those of each batten, from its start.
#[derive(Clone, Debug)]
pub struct Laid { pub cloth: std::ops::Range<u32>, pub battens: Vec<std::ops::Range<u32>> }

/// How long a batten's links are about, m: long enough that the passes of a step carry its stiffness from end to end.
const LINK: f32 = 0.06;
/// How stiff a batten can be over one link, against what holds its own weight still in a step: past about 3 it kicks now and then.
const STIFFEST: f32 = 2.0;
/// How stiff an edge between two triangles is for a sheet's bending stiffness: measured on bent sheets of this grid.
const HINGE: f32 = 0.9;

impl Settings {
    /// The stiffest a cloth's threads can be, N/m, so that the passes of one step still carry a pull across it: `weight` in
    /// kg/m², `size` between its points. Real threads are stiffer, but both stretch too little to see.
    pub fn threads(&self, weight: f32, size: f32) -> f32 { weight * (0.83 * size * self.passes as f32 * self.rate).powi(2) }
}

impl Scene {
    /// A part that soft things touch, or that only holds them if it has no triangles; the number to hold things by.
    pub fn part(&mut self, r: &Rigid, mesh: &softcore::Mesh) -> u32 {
        self.parts.push(if r.collides { Part { verts: mesh.verts.iter().map(|v| p(*v)).collect(), tris: mesh.tris.clone(), rub: r.friction, wide: false } } else { Part { rub: r.friction, ..Part::default() } }); self.parts.len() as u32 - 1
    }
    /// A cloth as [`Cloth`] cuts it to its grid, with its battens as parts of their own, sewn on. `held` says for each of its points which
    /// part holds it, if any. Those points, and the battens clamped in a part, follow it from where they are now.
    pub fn cloth(&mut self, c: &Cloth, held: &[Option<usize>], rigids: &[Rigid], set: &Settings) -> Laid {
        let (first, n, f) = (self.x.len() as u32, c.fabric_points, c.fabric); let size = 0.5 * (c.step[0] + c.step[1]); let most = set.threads(f.weight, size); let pull = f.pull.map(|k| k.min(most * k / f.pull[0].max(f.pull[1])));
        self.x.extend(c.x[..n].iter().map(|v| p(*v))); self.mass.resize(first as usize + n, 0.0); self.rub.resize(first as usize + n, f.friction);
        let by = |i: usize| held.get(i).copied().flatten();
        let flat = |i: u32| c.flat[i as usize]; let mut sides = std::collections::BTreeMap::<[u32; 2], Vec<(u32, f32)>>::new();
        for (t, s) in c.tris.iter().zip(&c.fuller) {
            let (a, b, d) = (flat(t[0]), flat(t[1]), flat(t[2])); let cut = |e: [f32; 2]| [s[0] * e[0] + s[1] * e[1], s[1] * e[0] + s[2] * e[1]]; let (e, g) = (cut([b[0] - a[0], b[1] - a[1]]), cut([d[0] - a[0], d[1] - a[1]])); let twice = e[0] * g[1] - e[1] * g[0]; if twice.abs() < 1e-12 { continue; }
            // the two edges over warp and weft, turned round: each thread is so much of the one edge and so much of the other
            let inv = [g[1] / twice, -e[1] / twice, -g[0] / twice, e[0] / twice]; let area = 0.5 * twice.abs(); let at = t.map(|i| i + first);
            self.tris.push(Tri { at, rest: inv, area, shear: f.shear, bulk: 2.0 * f.shear, warp: [inv[0], inv[1]], weft: [inv[2], inv[3]], pull }); self.faces.push(at);
            for i in at { self.mass[i as usize] += area * f.weight / 3.0; }
            let fast = by(t[0] as usize).is_some() && t.iter().all(|i| by(*i as usize) == by(t[0] as usize));      // a part holds all of it, so it does not bend
            for k in 0..3 { let (i, j, o) = (t[k], t[(k + 1) % 3], t[(k + 2) % 3]); sides.entry([i.min(j), i.max(j)]).or_default().push((o, if fast { 0.0 } else { area })); }
        }
        for (e, o) in &sides {
            self.joined.push(e.map(|i| i + first));
            if let [(o1, a1), (o2, a2)] = o[..] {
                if a1 + a2 == 0.0 { continue; }
                let (a, b) = (flat(e[0]), flat(e[1])); let d = [b[0] - a[0], b[1] - a[1]]; let l2 = d[0] * d[0] + d[1] * d[1];
                // it bends across the edge
                let bend = (f.bend[0] * d[1] * d[1] + f.bend[1] * d[0] * d[0]) / l2; self.hinges.push(Hinge { at: [o1 + first, o2 + first, e[0] + first, e[1] + first], stiff: HINGE * bend * l2 / (a1 + a2) });
            }
        }
        let hold = |s: &mut Scene, i: u32, r: usize| { let l = up_local(&rigids[r], down(s.x[i as usize])); s.held.push((i, r as u32, l)); };
        for i in 0..n { if let Some(r) = by(i) { hold(self, first + i as u32, r); } }
        let mut laid = Laid { cloth: first..first + n as u32, battens: vec![] };
        for (own, b) in c.sewn.iter().enumerate() {
            // where it lies on the flat piece, and where it starts
            let points = c.batten(own); let (Some(&first_), Some(&last_)) = (points.first(), points.last()) else { continue }; let (u, v) = (flat(first_), flat(last_)); let on = |t: f32| [u[0] + (v[0] - u[0]) * t, u[1] + (v[1] - u[1]) * t];
            let (from, to) = (p(c.x[first_ as usize]), p(c.x[last_ as usize])); let long = len(from, to); let at = |s: f32| -> P { std::array::from_fn(|k| from[k] + (to[k] - from[k]) * s / long) };
            let [low, top] = b.clamp.map(|c| c.map_or(0.0, |c| c.1.max(0.01))); let free = (long - low - top).max(0.01); let line = b.wide * b.thick * b.density; let ei = b.young * b.wide * b.thick.powi(3) / 12.0;
            // stiff wood takes longer links; where there is no room for those it is made as stiff as a step carries, which nobody sees bend
            let stiffest = STIFFEST * line * set.rate * set.rate; let k = (free / LINK.max(long / 10.0).max((ei / stiffest).powf(0.25))).round().max(if free > 0.08 { 3.0 } else { 2.0 }) as usize; let ei = ei.min(stiffest * (free / k as f32).powi(4));
             let mut s: Vec<f32> = (0..=k).map(|i| low + free * i as f32 / k as f32).collect(); if b.clamp[0].is_some() { s.insert(0, 0.0); } if b.clamp[1].is_some() { s.push(low + free + top); }
            let own = self.x.len() as u32; let m = s.len();
            for (i, v) in s.iter().enumerate() { self.x.push(at(*v)); self.rub.push(0.4); let half = |j: usize| 0.5 * (s[j + 1] - s[j]); self.mass.push(line * (if i > 0 { half(i - 1) } else { 0.0 } + if i + 1 < m { half(i) } else { 0.0 })); }
            for i in 0..m - 1 { let l = s[i + 1] - s[i]; let next = if i + 2 < m { s[i + 2] - s[i + 1] } else { l }; let ei = if i == 0 && b.clamp[0].is_some() { ei * (l + next) / next } else if i + 3 == m && b.clamp[1].is_some() { ei * (l + next) / l } else { ei };      // a clamped link does not bend
                self.links.push(Link { at: [own + i as u32, own + i as u32 + 1, if i + 2 < m { own + i as u32 + 2 } else { NONE }], long: [l, next], bend: ei, pull: 2.0e3 }); self.joined.push([own + i as u32, own + i as u32 + 1]); }
            if let Some((r, _)) = b.clamp[0] { hold(self, own, r); hold(self, own + 1, r); } if let Some((r, _)) = b.clamp[1] { hold(self, own + m as u32 - 2, r); hold(self, own + m as u32 - 1, r); }
            // stitches along it, a little closer than the cloth's points
            let count = (long / (0.7 * size)).ceil() as usize;
            for q in 0..=count {
                let v = long * q as f32 / count as f32; if (low > 0.0 && v <= low) || (top > 0.0 && v >= long - top) { continue; } let place = on(v / long); let Some((t, w)) = c.tris.iter().find_map(|t| inside(place, t.map(flat)).map(|w| (*t, w))) else { continue };
                let i = s.windows(2).position(|e| v <= e[1] + 1e-6).unwrap_or(m - 2); let (i0, i3) = (i.saturating_sub(1), (i + 2).min(m - 1)); let g = curve(v, [s[i0], s[i], s[i + 1], s[i3]]); let o = |j: usize| own + j as u32;
                self.sewn.push(Sewn { at: [t[0] + first, t[1] + first, t[2] + first, o(i0), o(i), o(i + 1), o(i3)], weight: [w[0], w[1], w[2], -g[0], -g[1], -g[2], -g[3]], stiff: 0.7 * most });
            }
            laid.battens.push(own..own + m as u32);
        }
        laid
    }
}
fn up_local(r: &Rigid, at: P) -> P { p(r.q.conj().rot(softcore::v3(at[0], at[1], at[2]) - r.pos)) }
/// The shares of a triangle's corners in a place on it.
fn inside(q: [f32; 2], t: [[f32; 2]; 3]) -> Option<[f32; 3]> {
    let x = |a: [f32; 2], b: [f32; 2]| (a[0] - t[0][0]) * (b[1] - t[0][1]) - (a[1] - t[0][1]) * (b[0] - t[0][0]); let k = x(t[1], t[2]); let (v, w) = (x(q, t[2]) / k, x(t[1], q) / k); (v >= -1e-3 && w >= -1e-3 && v + w <= 1.001).then_some([1.0 - v - w, v, w])
}
/// The shares of four points along a line, at `s`, in a smooth curve through them at `v`, between the middle two; straight
/// past an end, where the first two or the last two are the same.
pub fn curve(v: f32, s: [f32; 4]) -> [f32; 4] {
    let l = s[2] - s[1]; let z = (v - s[1]) / l; let (h1, h2) = (z * (1.0 - z) * (1.0 - z), z * z * (z - 1.0)); let e = z * z * (3.0 - 2.0 * z); let mut w = [0.0, 1.0 - e, e, 0.0];
    // the slopes at the two points: over both neighbours, or over the one there is
    if s[1] > s[0] { let k = h1 * l / (s[2] - s[0]); w[2] += k; w[0] -= k; } else { w[2] += h1; w[1] -= h1; }
    if s[3] > s[2] { let k = h2 * l / (s[3] - s[1]); w[3] += k; w[1] -= k; } else { w[2] += h2; w[1] -= h2; }
    w
}
