//! The world and its solver: every constraint once a small step, positions first, velocities read
//! back from how far things moved.
use crate::math::*;
use crate::mesh::Mesh;

use crate::fine::Measured;
use crate::{Batten, Chain, Cloth, Fabric, Hose, Rubber, Solid};
use std::collections::HashMap;
use std::sync::Arc;

/// A part of the assembly. Soft bodies touch its own mesh where it has one ([`Rigid::shaped`]),
/// else a box of half size `half` rounded by `radius`; free parts rest on each other by their boxes.
/// Driven by its joint where `inv_mass` is 0, free otherwise.
#[derive(Clone, Debug)]
pub struct Rigid {
    pub pos: V3, pub q: Quat, pub vel: V3, pub spin: V3,
    pub inv_mass: f32, pub inv_inertia: V3,
    pub half: V3, pub radius: f32, pub friction: f32, pub collides: bool,
    pub shape: Option<Arc<Solid>>,
    was: (V3, Quat),
}
impl Rigid {
    pub fn driven(pos: V3, half: V3, radius: f32) -> Rigid {
        Rigid { pos, q: Quat::ID, vel: V3::ZERO, spin: V3::ZERO, inv_mass: 0.0, inv_inertia: V3::ZERO, half, radius, friction: 0.6, collides: true, shape: None, was: (pos, Quat::ID) }
    }
    pub fn free(pos: V3, half: V3, radius: f32, mass: f32) -> Rigid {
        let s = half + v3(radius, radius, radius) * 0.8;
        let i = |a: f32, b: f32| 3.0 / (mass * (a * a + b * b));
        Rigid { inv_mass: 1.0 / mass, inv_inertia: v3(i(s.y, s.z), i(s.x, s.z), i(s.x, s.y)), ..Rigid::driven(pos, half, radius) }
    }
    /// Lets soft bodies touch the part's own mesh, given in the part's coordinates.
    pub fn shaped(mut self, mesh: &Mesh) -> Rigid { self.shape = Some(Arc::new(Solid::new(mesh))); self }
    pub(crate) fn reach(&self) -> f32 { self.shape.as_ref().map_or(self.half.len() + self.radius, |s| s.reach) }
    pub fn ghost(mut self) -> Rigid { self.collides = false; self }
    pub fn at(&self, local: V3) -> V3 { self.q.rot(local) + self.pos }
    /// Distance from the surface to `p` (below 0 inside) and the way out.
    pub fn distance(&self, p: V3) -> (f32, V3) {
        let l = self.q.conj().rot(p - self.pos);
        if let Some(s) = &self.shape { let (d, n) = s.distance(l); return (d, self.q.rot(n)); }
        self.boxed(l)
    }
    /// The same from its rounded box, for a point in the part's coordinates.
    fn boxed(&self, l: V3) -> (f32, V3) {
        let s = v3(l.x.signum(), l.y.signum(), l.z.signum());
        let d = v3(l.x.abs() - self.half.x, l.y.abs() - self.half.y, l.z.abs() - self.half.z);
        let o = v3(d.x.max(0.0), d.y.max(0.0), d.z.max(0.0));
        let len = o.len();
        let (dist, n) = if len > 1e-9 { (len, o.scale(s) * (1.0 / len)) }
            else if d.x >= d.y && d.x >= d.z { (d.x, V3::X * s.x) }
            else if d.y >= d.z { (d.y, V3::Y * s.y) }
            else { (d.z, V3::Z * s.z) };
        (dist - self.radius, self.q.rot(n))
    }
    fn turn_ease(&self, v: V3) -> V3 { self.q.rot(self.q.conj().rot(v).scale(self.inv_inertia)) }
    fn ease(&self, r: V3, n: V3) -> f32 { let c = r.cross(n); self.inv_mass + c.dot(self.turn_ease(c)) }
    fn push(&mut self, r: V3, p: V3) {
        if self.inv_mass == 0.0 { return; }
        self.pos += p * self.inv_mass;
        let t = self.turn_ease(r.cross(p));
        self.q = self.q.plus(Quat { v: t, w: 0.0 }.times(self.q), 0.5).unit();
    }
    /// How far the point of the part now at `p` moved in this step.
    pub(crate) fn moved(&self, p: V3) -> V3 { p - (self.was.1.rot(self.q.conj().rot(p - self.pos)) + self.was.0) }
    /// How far it went in this step and how it turned.
    pub(crate) fn gone(&self) -> (V3, V3) { let d = self.q.times(self.was.1.conj()); (self.pos - self.was.0, d.v * (2.0 * d.w.signum())) }
}

/// A point of a soft body: up to four particles and their shares.
#[derive(Clone, Copy, Debug)]
pub struct Tether { pub i: [u32; 4], pub b: [f32; 4] }
impl Tether {
    fn one(i: u32) -> Tether { Tether { i: [i; 4], b: [1.0, 0.0, 0.0, 0.0] } }
    #[inline] pub fn at(&self, x: &[V3]) -> V3 { let mut p = V3::ZERO; for k in 0..4 { p += x[self.i[k] as usize] * self.b[k]; } p }
    #[inline] fn ease(&self, w: &[f32]) -> f32 { let mut s = 0.0; for k in 0..4 { s += w[self.i[k] as usize] * self.b[k] * self.b[k]; } s }
    #[inline] fn push(&self, x: &mut [V3], w: &[f32], p: V3) { for k in 0..4 { let i = self.i[k] as usize; x[i] += p * (w[i] * self.b[k]); } }
}

struct Tet { i: [u32; 4], inv: [[f32; 3]; 3], shear_give: f32, bulk_give: f32, rest_det: f32 }
/// How a hand pulls: a spring, N/m; never harder than when it is this far away, m; and how fast it can go, m/s. However far the
/// pointer jumps, nothing is torn after it.
pub(crate) const HAND: (f32, f32, f32) = (250.0, 0.03, 3.0);
/// The strongest pull a hose holds, N: a joint that asks for more stretches it.
const MOST_PULL: f32 = 40.0;
const LANES: usize = 4;
type Lane = [f32; LANES];
struct Pack { i: [[u32; LANES]; 4], w: [Lane; 4], inv: [[Lane; 3]; 3], shear_give: Lane, bulk_give: Lane, rest_det: Lane, pushed: [Lane; 2] }
struct Seg { a: u32, b: u32, len: f32, give: f32, pull: f32 }
struct Turn { b: u32, bend_give: f32, twist_give: f32 }
/// A point that can touch parts, where it grips the one it last touched, and how far this step
/// has pushed it off that part and held it along it.
struct Touch { at: Tether, radius: f32, skips: u32, grip: Option<(usize, V3)>, press: (usize, f32, f32) }

/// The mesh of a part and what moves it.
pub enum Skin {
    Held { verts: Vec<Tether> },
    Rod { rod: Rod, verts: Vec<(f32, V3)> },
    Part { rigid: usize, verts: Vec<V3> },
    Chain { chain: usize },
    Cloth { cloth: usize },
    /// A batten: each point's place along it, in points, and its offset across the fabric and through it.
    Batten { cloth: usize, points: Vec<u32>, verts: Vec<(f32, V3)> },
}
/// What a pointer has hold of.
#[derive(Clone, Copy, Debug)]
pub enum Grip { Points(Tether), Chain { chain: usize, vert: usize }, Cloth { cloth: usize, vert: usize } }
/// A rod's particles and segments, first and count.
#[derive(Clone, Copy, Debug)]
pub struct Rod { pub x0: usize, pub s0: usize, pub n: usize, pub len: f32 }

#[derive(Default)]
pub struct World {
    pub gravity: V3,
    /// Speed lost a second, as a rate.
    pub damping: f32,
    pub x: Vec<V3>, was: Vec<V3>, pub v: Vec<V3>, pub w: Vec<f32>,
    pub q: Vec<Quat>, q_was: Vec<Quat>, spin: Vec<V3>, qw: Vec<f32>,
    tets: Vec<Tet>, segs: Vec<Seg>, turns: Vec<Turn>, touches: Vec<Touch>,
    /// Each lattice cell's layer and color, its packed tetrahedra, and the particle empty lanes use.
    cells: Vec<(u32, u8)>, packs: Vec<Pack>, idle: Option<u32>,
    /// The (part, point) pairs worth looking at, and steps since they were listed.
    near: Vec<(u32, u32)>, looked: u32,
    band: Vec<[f64; 9]>, rhs: Vec<f64>, held_w: Vec<f32>, asked: Vec<(V3, V3)>,
    pub rigids: Vec<Rigid>, pub chains: Vec<Chain>, pub cloths: Vec<Cloth>,
    pins: Vec<(u32, usize, V3)>, clamps: Vec<(u32, usize, Quat)>,
    /// A point pulled towards a target (the pointer).
    pub grab: Option<(Grip, V3)>,
    /// How strong the hand is on a measured part and how far off it pulls hardest, where that is not as [`HAND`] has it.
    pub(crate) grasp: Option<(f64, f64)>,
    /// Where the hand is on its way to the pointer.
    hand: Option<V3>,
    /// How hard soft bodies press on each part in the last step, N.
    pub pressed: Vec<f32>,
}

impl World {
    pub fn new() -> World { World { gravity: v3(0.0, 0.0, -9.81), damping: 0.6, ..World::default() } }
    pub fn add_part(&mut self, r: Rigid) -> usize { self.rigids.push(r); self.pressed.push(0.0); self.rigids.len() - 1 }
    fn particle(&mut self, p: V3, mass: f32) -> u32 {
        self.x.push(p); self.was.push(p); self.v.push(V3::ZERO); self.w.push(if mass > 0.0 { 1.0 / mass } else { 0.0 });
        self.x.len() as u32 - 1
    }
    /// Holds particle `i` to a part, where it is now.
    pub fn pin(&mut self, i: usize, part: usize) {
        let r = &self.rigids[part];
        self.pins.push((i as u32, part, r.q.conj().rot(self.x[i] - r.pos)));
        self.w[i] = 0.0;
    }

    /// A hose modeled straight along Z from the origin, `mesh` its part: `place` puts it in the
    /// assembly. Each end is held square by a part, as a fitting holds it.
    pub fn add_rod(&mut self, mesh: &Mesh, len: f32, n: usize, m: Hose, place: (Quat, V3), ends: [Option<usize>; 2], skips: u32) -> (Rod, Skin) {
        let (l, x0, s0) = (len / n as f32, self.x.len(), self.q.len());
        let seg_mass = m.mass_per_m * l;
        for i in 0..=n {
            let p = place.0.rot(V3::Z * (l * i as f32)) + place.1;
            let k = self.particle(p, if i == 0 || i == n { seg_mass * 0.5 } else { seg_mass });
            self.touches.push(Touch { at: Tether::one(k), radius: m.radius, skips, grip: None, press: (0, 0.0, 0.0) });
        }
        let inertia = seg_mass * (l * l / 12.0 + m.radius * m.radius * 0.25);
        for i in 0..n {
            self.q.push(place.0); self.q_was.push(place.0); self.spin.push(V3::ZERO); self.qw.push(0.25 / inertia);
            self.segs.push(Seg { a: (x0 + i) as u32, b: (x0 + i + 1) as u32, len: l, give: m.radius * m.radius / (4.0 * m.bend * l), pull: 0.0 });
            if i > 0 { self.turns.push(Turn { b: (s0 + i) as u32, bend_give: l / (4.0 * m.bend), twist_give: l / (4.0 * m.twist) }); }
        }
        for (part, i, s) in [(ends[0], x0, s0), (ends[1], x0 + n, s0 + n - 1)] {
            let Some(part) = part else { continue };
            self.pin(i, part);
            self.clamps.push((s as u32, part, self.rigids[part].q.conj().times(place.0)));
            self.qw[s] = 0.0;
        }
        let rod = Rod { x0, s0, n, len };
        (rod, Skin::Rod { rod, verts: mesh.verts.iter().map(|p| ((p.z / l).clamp(0.0, n as f32), v3(p.x, p.y, p.z - p.z.clamp(0.0, len)))).collect() })
    }

    /// A part measured beforehand ([`crate::fine::Fine::measure`]) where `place` puts it, its ends fixed to parts.
    pub fn add_chain(&mut self, made: Measured, place: (Quat, V3), ends: [Option<usize>; 2]) -> Skin {
        self.chains.push(Chain::new(made, place, ends, &self.rigids));
        Skin::Chain { chain: self.chains.len() - 1 }
    }

    /// A thin sheet: `flat` is the flat piece in place, `grain` which way its warp runs, `size` the
    /// spacing of its grid. `held` says which part holds a point of it. The mesh to show comes back
    /// with it: the grid, cut to the piece's outline.
    pub fn add_cloth(&mut self, flat: &Mesh, grain: V3, size: f32, fabric: Fabric, battens: &[Batten]) -> (Skin, Mesh) {
        let c = Cloth::new(flat, grain, size, fabric, battens);
        let mesh = Mesh { verts: c.x[..c.fabric_points].to_vec(), tris: c.tris.clone() };
        self.cloths.push(c);
        (Skin::Cloth { cloth: self.cloths.len() - 1 }, mesh)
    }

    /// What draws batten `k` of a cloth: `mesh` is the straight part, from its start along Z, its
    /// width along X.
    pub fn batten(&self, cloth: usize, k: usize, mesh: &Mesh) -> Skin {
        let c = &self.cloths[cloth];
        let points = c.batten(k).to_vec();
        let l = (c.x[points[1] as usize] - c.x[points[0] as usize]).len();
        let most = (points.len() - 1) as f32;
        Skin::Batten { cloth, verts: mesh.verts.iter().map(|p| { let s = (p.z / l).clamp(0.0, most); (s, v3(p.x, p.y, p.z - s * l)) }).collect(), points }
    }

    /// A rubber part: `mesh` is closed and in place. It is put in a lattice of cells of size
    /// `cell`, kept only where the part is, and moves with it. `held` says which of the part is
    /// bonded to a rigid part.
    pub fn add_rubber(&mut self, mesh: &Mesh, cell: f32, m: Rubber, held: impl Fn(V3) -> Option<usize>, skips: u32) -> Skin {
        let (lo, hi) = mesh.bounds();
        let count = |a: f32| ((a / cell - 1e-3).ceil() as usize).max(1);
        let size = hi - lo;
        let n = [count(size.x), count(size.y), count(size.z)];
        let start = (lo + hi) * 0.5 - v3(n[0] as f32, n[1] as f32, n[2] as f32) * (cell * 0.5);
        let id = |c: [usize; 3]| c[0] + n[0] * (c[1] + n[1] * c[2]);
        // how much of each cell is rubber, from a 4 x 4 x 4 grid of points in it
        const S: usize = 4;
        let mut fill = vec![0.0f32; n[0] * n[1] * n[2]];
        for i in 0..n[0] * S { for j in 0..n[1] * S {
            let sub = cell / S as f32;
            let (x, y) = (start.x + sub * (i as f32 + 0.5013), start.y + sub * (j as f32 + 0.4987));
            let hits = mesh.crossings(x, y);
            for k in 0..n[2] * S {
                let z = start.z + sub * (k as f32 + 0.5);
                if hits.iter().take_while(|h| h.0 < z).map(|h| h.1).sum::<i32>() != 0 { fill[id([i / S, j / S, k / S])] += 1.0 / (S * S * S) as f32; }
            }
        } }
        let skin = mesh.clone().refined(cell);
        let cell_of = |p: V3| { let r = (p - start) * (1.0 / cell); [(r.x as usize).min(n[0] - 1), (r.y as usize).min(n[1] - 1), (r.z as usize).min(n[2] - 1)] };
        for p in &skin.verts { let f = &mut fill[id(cell_of(*p))]; *f = f.max(0.05); }
        let long = (0..3).max_by_key(|&a| n[a]).unwrap_or(0);
        let mut corner: HashMap<[usize; 3], u32> = HashMap::new();
        let mut tet_at = vec![usize::MAX; fill.len()];
        let (mu, la) = (m.young / (2.0 * (1.0 + m.poisson)), m.young * m.poisson / ((1.0 + m.poisson) * (1.0 - 2.0 * m.poisson)));
        // six tetrahedra a cell, all along its long diagonal, so neighbors meet face to face
        const WAYS: [[usize; 3]; 6] = [[0, 1, 2], [1, 2, 0], [2, 0, 1], [0, 2, 1], [2, 1, 0], [1, 0, 2]];
        let x0 = self.x.len();
        let mut mass: Vec<f32> = Vec::new();
        for k in 0..n[2] { for j in 0..n[1] { for i in 0..n[0] {
            let c = [i, j, k];
            let f = fill[id(c)];
            if f <= 0.0 { continue; }
            tet_at[id(c)] = self.tets.len();
            self.cells.push((c[long] as u32, (c[(long + 1) % 3] % 2 + 2 * (c[(long + 2) % 3] % 2)) as u8));
            for way in WAYS {
                let mut at = c;
                let mut t = [0u32; 4];
                for s in 0..4 {
                    if s > 0 { at[way[s - 1]] += 1; }
                    t[s] = *corner.entry(at).or_insert_with(|| { mass.push(0.0); self.particle(start + v3(at[0] as f32, at[1] as f32, at[2] as f32) * cell, 1.0) });
                    mass[t[s] as usize - x0] += m.density * f.max(0.25) * cell * cell * cell / 24.0;
                }
                let e = [1, 2, 3].map(|s| self.x[t[s] as usize] - self.x[t[0] as usize]);
                let det = e[0].dot(e[1].cross(e[2]));
                let (a, b, d) = (e[1].cross(e[2]) * (1.0 / det), e[2].cross(e[0]) * (1.0 / det), e[0].cross(e[1]) * (1.0 / det));
                let vol = det.abs() / 6.0 * f;
                self.tets.push(Tet { i: t, inv: [[a.x, a.y, a.z], [b.x, b.y, b.z], [d.x, d.y, d.z]], shear_give: 1.0 / (mu * vol), bulk_give: 1.0 / (la * vol), rest_det: 1.0 + mu / la });
            }
        } } }
        for (i, m) in mass.iter().enumerate() { self.w[x0 + i] = 1.0 / m; }
        for i in x0..self.x.len() { if let Some(part) = held(self.x[i]) { self.pin(i, part); } }
        self.pack();
        let verts: Vec<Tether> = skin.verts.iter().map(|p| {
            let c = cell_of(*p);
            let r = (*p - start) * (1.0 / cell) - v3(c[0] as f32, c[1] as f32, c[2] as f32);
            let r = [r.x, r.y, r.z];
            let way = WAYS.iter().position(|w| r[w[0]] >= r[w[1]] && r[w[1]] >= r[w[2]]).unwrap_or(0);
            let w = WAYS[way];
            Tether { i: self.tets[tet_at[id(c)] + way].i, b: [1.0 - r[w[0]], r[w[0]] - r[w[1]], r[w[1]] - r[w[2]], r[w[2]]] }
        }).collect();
        // about two contacts a cell each way: with fewer, a part's edges press in between them
        let mut seen = std::collections::HashSet::new();
        for (p, t) in skin.verts.iter().zip(&verts) {
            if seen.insert([p.x, p.y, p.z].map(|a| (a / (cell * 0.45)).round() as i32)) { self.touches.push(Touch { at: *t, radius: 0.0, skips, grip: None, press: (0, 0.0, 0.0) }); }
        }
        Skin::Held { verts }
    }

    /// One small step of `h` seconds; `drive` puts the driven parts where their joints have them.
    /// Where the hand is after a step of `h` seconds, and what it has hold of.
    fn pulled(&self, h: f32) -> Option<(Grip, V3)> {
        self.grab.map(|(g, to)| { let at = self.hand.unwrap_or_else(|| self.held_at(g)); let way = to - at; (g, at + way * (HAND.2 * h / way.len().max(1e-9)).min(1.0)) })
    }
    /// The hand on chain `i`, once it is at `pulled`.
    fn on_chain(&self, i: usize, pulled: Option<(Grip, V3)>) -> Option<crate::chain::Hand> {
        let (strength, far) = self.grasp.unwrap_or((f64::from(HAND.0), f64::from(HAND.1)));
        pulled.and_then(|(g, to)| match g { Grip::Chain { chain, vert } if chain == i => Some(crate::chain::Hand { vert, to, strength, far }), _ => None })
    }
    /// How chain `i` will answer what holds it in the next step, with the parts put by `there` where they
    /// would be after it.
    pub(crate) fn lean(&mut self, i: usize, h: f32, there: impl FnOnce(&mut [Rigid])) -> crate::chain::Lean {
        let was: Vec<(V3, Quat)> = self.rigids.iter().map(|r| (r.pos, r.q)).collect();
        there(&mut self.rigids);
        let grab = self.on_chain(i, self.pulled(h));
        let lean = self.chains[i].lean(h as f64, self.gravity, (-self.damping * h).exp() as f64, &self.rigids, grab);
        for (r, w) in self.rigids.iter_mut().zip(was) { (r.pos, r.q) = w; }
        lean
    }
    pub fn step(&mut self, h: f32, mut drive: impl FnMut(&mut [Rigid])) {
        let keep = (-self.damping * h).exp();
        for r in &mut self.rigids { r.was = (r.pos, r.q); }
        drive(&mut self.rigids);
        for r in self.rigids.iter_mut().filter(|r| r.inv_mass > 0.0) {
            r.vel = (r.vel + self.gravity * h) * keep;
            r.spin = r.spin * keep;
            r.pos += r.vel * h;
            r.q = r.q.plus(Quat { v: r.spin, w: 0.0 }.times(r.q), 0.5 * h).unit();
        }
        let pulled = self.pulled(h);
        self.hand = pulled.map(|p| p.1);
        for i in 0..self.chains.len() {
            let grab = self.on_chain(i, pulled);
            self.chains[i].step(h as f64, self.gravity, keep as f64, &self.rigids, grab);
        }
        for i in 0..self.x.len() {
            self.was[i] = self.x[i];
            if self.w[i] > 0.0 { self.v[i] = (self.v[i] + self.gravity * h) * keep; self.x[i] += self.v[i] * h; }
        }
        for i in 0..self.q.len() {
            self.q_was[i] = self.q[i];
            if self.qw[i] > 0.0 { self.q[i] = self.q[i].plus(Quat { v: self.spin[i] * keep, w: 0.0 }.times(self.q[i]), 0.5 * h).unit(); }
        }
        for &(i, part, at) in &self.pins { self.x[i as usize] = self.rigids[part].at(at); }
        for &(s, part, q) in &self.clamps { self.q[s as usize] = self.rigids[part].q.times(q); }

        let per = 1.0 / (h * h);
        if let Some((Grip::Points(t), to)) = pulled {
            let d = to - t.at(&self.x);
            // where a hose there is pulled tight, the fingers slip rather than tear it
            let near = |i: u32| i + 6 > t.i[0] && i < t.i[3] + 6;
            let tight = self.segs.iter().filter(|g| near(g.a)).map(|g| (self.x[g.b as usize] - self.x[g.a as usize]).len() / g.len - 1.0).fold(0.0, f32::max);
            let d = d * (HAND.1 / d.len().max(HAND.1) / (1.0 + (tight / 0.02).powi(2)));
            t.push(&mut self.x, &self.w, d * (1.0 / (t.ease(&self.w) + per / HAND.0).max(1e-9)));
        }
        self.solve_rods(per);
        if self.looked % 4 == 0 { self.look_around(h); }
        self.looked = self.looked.wrapping_add(1);
        // there and back, so that no order of solving favors a direction
        for r in &mut self.pressed { *r = 0.0; }
        for back in [false, true] {
            self.solve_tets(per, back);
            self.solve_touches(per, back);
        }

        let inv = 1.0 / h;
        for i in 0..self.x.len() { self.v[i] = (self.x[i] - self.was[i]) * inv; }
        for i in 0..self.q.len() {
            let d = self.q[i].times(self.q_was[i].conj());
            self.spin[i] = d.v * (2.0 * inv * d.w.signum());
        }
        for r in &mut self.rigids {
            r.vel = (r.pos - r.was.0) * inv;
            let d = r.q.times(r.was.1.conj());
            r.spin = d.v * (2.0 * inv * d.w.signum());
        }
    }

    /// Shape and volume of each tetrahedron, solved together (one deformation, a 2 x 2 system),
    /// four tetrahedra at a time.
    fn solve_tets(&mut self, per: f32, back: bool) {
        let x = &mut self.x[..];
        // the same sums in every lane, on plain arrays: the shape the compiler makes SIMD of
        let mut one = |t: &mut Pack| {
            if !back { t.pushed = [[0.0; LANES]; 2]; }
            let mut p = [[[0.0f32; LANES]; 3]; 4];
            for k in 0..4 { for l in 0..LANES { let v = x[t.i[k][l] as usize]; p[k][0][l] = v.x; p[k][1][l] = v.y; p[k][2][l] = v.z; } }
            let t = &mut *t;
            for l in 0..LANES {
                let at = |k: usize| v3(p[k][0][l], p[k][1][l], p[k][2][l]);
                let (p0, p1, p2, p3) = (at(0), at(1), at(2), at(3));
                let (e0, e1, e2) = (p1 - p0, p2 - p0, p3 - p0);
                let i = |a: usize, b: usize| t.inv[a][b][l];
                let f0 = e0 * i(0, 0) + e1 * i(1, 0) + e2 * i(2, 0);
                let f1 = e0 * i(0, 1) + e1 * i(1, 1) + e2 * i(2, 1);
                let f2 = e0 * i(0, 2) + e1 * i(1, 2) + e2 * i(2, 2);
                let r = (f0.len2() + f1.len2() + f2.len2() + 1e-9).sqrt();
                let ir = 1.0 / r;
                let (d0, d1, d2) = (f0 * ir, f1 * ir, f2 * ir);
                let (m0, m1, m2) = (f1.cross(f2), f2.cross(f0), f0.cross(f1));
                let (s1, s2, s3) = (d0 * i(0, 0) + d1 * i(0, 1) + d2 * i(0, 2), d0 * i(1, 0) + d1 * i(1, 1) + d2 * i(1, 2), d0 * i(2, 0) + d1 * i(2, 1) + d2 * i(2, 2));
                let (b1, b2, b3) = (m0 * i(0, 0) + m1 * i(0, 1) + m2 * i(0, 2), m0 * i(1, 0) + m1 * i(1, 1) + m2 * i(1, 2), m0 * i(2, 0) + m1 * i(2, 1) + m2 * i(2, 2));
                let (s0, b0) = (-(s1 + s2 + s3), -(b1 + b2 + b3));
                let (gs, gb) = (t.shear_give[l] * per, t.bulk_give[l] * per);
                let cs = r + gs * t.pushed[0][l];
                let cb = f0.dot(m0) - t.rest_det[l] + gb * t.pushed[1][l];
                let (w0, w1, w2, w3) = (t.w[0][l], t.w[1][l], t.w[2][l], t.w[3][l]);
                let ss = gs + w0 * s0.len2() + w1 * s1.len2() + w2 * s2.len2() + w3 * s3.len2();
                let sb = w0 * s0.dot(b0) + w1 * s1.dot(b1) + w2 * s2.dot(b2) + w3 * s3.dot(b3);
                let bb = gb + w0 * b0.len2() + w1 * b1.len2() + w2 * b2.len2() + w3 * b3.len2();
                let det = 1.0 / (ss * bb - sb * sb);
                let (ls, lb) = ((sb * cb - bb * cs) * det, (sb * cs - ss * cb) * det);
                t.pushed[0][l] += ls;
                t.pushed[1][l] += lb;
                let (n0, n1, n2, n3) = (p0 + (s0 * ls + b0 * lb) * w0, p1 + (s1 * ls + b1 * lb) * w1, p2 + (s2 * ls + b2 * lb) * w2, p3 + (s3 * ls + b3 * lb) * w3);
                p[0][0][l] = n0.x; p[0][1][l] = n0.y; p[0][2][l] = n0.z;
                p[1][0][l] = n1.x; p[1][1][l] = n1.y; p[1][2][l] = n1.z;
                p[2][0][l] = n2.x; p[2][1][l] = n2.y; p[2][2][l] = n2.z;
                p[3][0][l] = n3.x; p[3][1][l] = n3.y; p[3][2][l] = n3.z;
            }
            for k in 0..4 { for l in 0..LANES { x[t.i[k][l] as usize] = v3(p[k][0][l], p[k][1][l], p[k][2][l]); } }
        };
        if back { self.packs.iter_mut().rev().for_each(&mut one) } else { self.packs.iter_mut().for_each(&mut one) }
    }

    /// Packs the lattices' cells for [`World::solve_tets`], layer by layer along each part's
    /// longest side: a sweep carries a push from a finger's root to its tip in one go. In a
    /// layer, cells of one color share no particle, so four of them can move at once.
    fn pack(&mut self) {
        self.packs.clear();
        let idle = *self.idle.get_or_insert_with(|| { self.x.push(V3::ZERO); self.was.push(V3::ZERO); self.v.push(V3::ZERO); self.w.push(0.0); self.x.len() as u32 - 1 });
        let mut groups: std::collections::BTreeMap<(u32, u8), Vec<usize>> = Default::default();
        for (c, key) in self.cells.iter().enumerate() { groups.entry(*key).or_default().push(c); }
        for cells in groups.values() {
            for some in cells.chunks(LANES) { for way in 0..6 {
                let mut e = Pack { i: [[idle; LANES]; 4], w: [[0.0; LANES]; 4], inv: [[[0.0; LANES]; 3]; 3], shear_give: [1.0; LANES], bulk_give: [1.0; LANES], rest_det: [0.0; LANES], pushed: [[0.0; LANES]; 2] };
                for (l, &c) in some.iter().enumerate() {
                    let t = &self.tets[c * 6 + way];
                    for k in 0..4 { e.i[k][l] = t.i[k]; e.w[k][l] = self.w[t.i[k] as usize]; }
                    for a in 0..3 { for b in 0..3 { e.inv[a][b][l] = t.inv[a][b]; } }
                    e.shear_give[l] = t.shear_give; e.bulk_give[l] = t.bulk_give; e.rest_det[l] = t.rest_det;
                }
                self.packs.push(e);
            } }
        }
    }

    /// Every stretch, bend and twist of a rod at once: the rods' rows form a band, so a direct
    /// solve costs a few microseconds and a stiff hose is as stiff as its numbers say.
    fn solve_rods(&mut self, per: f32) {
        const BAND: usize = 9;
        // a pulled hose is stiff sideways, as a string is; counted as mass here, it cannot ring
        self.held_w.clear();
        self.held_w.extend_from_slice(&self.w);
        for g in &self.segs {
            for i in [g.a as usize, g.b as usize] { if self.held_w[i] > 0.0 { self.held_w[i] = 1.0 / (1.0 / self.held_w[i] + 2.0 * g.pull / g.len); } }
        }
        let w = std::mem::take(&mut self.held_w);
        let per = f64::from(per);
        let mut turns = self.turns.iter().peekable();
        let mut from = 0;
        while from < self.segs.len() {
            let mut n = 1;
            let first_turn = self.turns.len() - turns.len();
            while turns.peek().is_some_and(|t| t.b as usize == from + n) { turns.next(); n += 1; }
            let rows = 6 * n - 3;
            // rows 6k..6k+3: segment k's stretch and shear; 6k+3..6k+6: the turn from k to k+1
            self.band.clear(); self.band.resize(rows, [0.0; BAND]);
            self.rhs.clear(); self.rhs.resize(rows, 0.0);
            let turn_of = |q: &[Quat], k: usize| {
                let (qa, qb) = (q[from + k], q[from + k + 1]);
                let p = qa.conj().times(qb);
                let p = if p.w < 0.0 { Quat { v: -p.v, w: -p.w } } else { p };
                // half the angle, along its axis: unlike the sine, it still pulls a folded hose open
                let sine = p.v.len();
                let c = if sine > 1e-6 { p.v * (sine.atan2(p.w) / sine) } else { p.v };
                // how it answers a small turn of the later segment, by rows
                let j = [v3(1.0, c.z, -c.y), v3(-c.z, 1.0, c.x), v3(c.y, -c.x, 1.0)].map(|r| qa.rot(r) * 0.5);
                (c, j)
            };
            let put = |band: &mut Vec<[f64; BAND]>, r: usize, c: usize, v: f64| band[r][r - c] += v;
            for k in 0..n {
                let g = &self.segs[from + k];
                let (a, b, il) = (g.a as usize, g.b as usize, 1.0 / f64::from(g.len));
                let d3 = self.q[from + k].rot(V3::Z);
                let c = (self.x[b] - self.x[a]) * (1.0 / g.len) - d3;
                // past its strongest pull a hose gives way, as much as it is asked to
                let give = f64::from(g.give.max(c.len() / (MOST_PULL * g.len)));
                let turn = 4.0 * f64::from(self.qw[from + k]);
                let r = 6 * k;
                // d3 x (turn): rows of the stretch's answer to a turn of the segment
                let js = [v3(0.0, -d3.z, d3.y), v3(d3.z, 0.0, -d3.x), v3(-d3.y, d3.x, 0.0)];
                for i in 0..3 {
                    self.rhs[r + i] = -f64::from([c.x, c.y, c.z][i]);
                    put(&mut self.band, r + i, r + i, f64::from(w[a] + w[b]) * il * il + give * per);
                    for j in 0..=i { put(&mut self.band, r + i, r + j, turn * f64::from(js[i].dot(js[j]))); }
                    if k > 0 { put(&mut self.band, r + i, r + i - 6, -f64::from(w[a]) * il / f64::from(self.segs[from + k - 1].len)); }
                }
                if k > 0 {
                    let (_, jb) = turn_of(&self.q, k - 1);
                    for i in 0..3 { for j in 0..3 { put(&mut self.band, r + i, r - 3 + j, turn * f64::from(js[i].dot(jb[j]))); } }
                }
                if k + 1 < n {
                    let (c, jb) = turn_of(&self.q, k);
                    let t = &self.turns[first_turn + k];
                    let next = 4.0 * f64::from(self.qw[from + k + 1]);
                    for i in 0..3 {
                        self.rhs[r + 3 + i] = -f64::from([c.x, c.y, c.z][i]);
                        put(&mut self.band, r + 3 + i, r + 3 + i, f64::from(if i == 2 { t.twist_give } else { t.bend_give }) * per);
                        for j in 0..=i { put(&mut self.band, r + 3 + i, r + 3 + j, (turn + next) * f64::from(jb[i].dot(jb[j]))); }
                        for j in 0..3 { put(&mut self.band, r + 3 + i, r + j, -turn * f64::from(jb[i].dot(js[j]))); }
                        if k > 0 {
                            let (_, before) = turn_of(&self.q, k - 1);
                            for j in 0..3 { put(&mut self.band, r + 3 + i, r - 3 + j, -turn * f64::from(jb[i].dot(before[j]))); }
                        }
                    }
                }
            }
            // banded Cholesky, then the two sweeps
            for i in 0..rows {
                for c in i.saturating_sub(BAND - 1)..=i {
                    let mut s = self.band[i][i - c];
                    for m in i.saturating_sub(BAND - 1).max(c.saturating_sub(BAND - 1))..c { s -= self.band[i][i - m] * self.band[c][c - m]; }
                    self.band[i][i - c] = if c == i { (s + 1e-9).max(1e-9).sqrt() } else { s / self.band[c][0] };
                }
                let mut s = self.rhs[i];
                for m in i.saturating_sub(BAND - 1)..i { s -= self.band[i][i - m] * self.rhs[m]; }
                self.rhs[i] = s / self.band[i][0];
            }
            for i in (0..rows).rev() {
                let mut s = self.rhs[i];
                for m in i + 1..(i + BAND).min(rows) { s -= self.band[m][m - i] * self.rhs[m]; }
                self.rhs[i] = s / self.band[i][0];
            }
            let at = |r: usize| v3(self.rhs[r] as f32, self.rhs[r + 1] as f32, self.rhs[r + 2] as f32);
            let across = |j: [V3; 3], l: V3| j[0] * l.x + j[1] * l.y + j[2] * l.z;
            let was: Vec<_> = (1..n).map(|k| turn_of(&self.q, k - 1).1).collect();
            // the push and turn each segment is asked for, neither more than a step can follow
            self.asked.clear();
            for k in 0..n {
                let l = at(6 * k);
                let g = &self.segs[from + k];
                let mut t = l.cross(self.q[from + k].rot(V3::Z));
                if k > 0 { t += across(was[k - 1], at(6 * k - 3)); }
                if k + 1 < n { t -= across(was[k], at(6 * k + 3)); }
                let t = t * (4.0 * self.qw[from + k]);
                let far = l.len() * w[g.a as usize].max(w[g.b as usize]) / (0.25 * g.len * g.len);
                self.asked.push((l * (1.0 / far.max(1.0)), t * (0.4 / t.len().max(0.4))));
            }
            for k in 0..n {
                let (l, t) = self.asked[k];
                let g = &mut self.segs[from + k];
                g.pull = (l.len() / g.len).min(MOST_PULL / per as f32);
                let (a, b) = (g.a as usize, g.b as usize);
                self.x[a] -= l * (w[a] / g.len);
                self.x[b] += l * (w[b] / g.len);
                let q = self.q[from + k];
                self.q[from + k] = q.plus(Quat { v: t, w: 0.0 }.times(q), 0.5).unit();
            }
            from += n;
        }
        self.held_w = w;
    }

    /// Lists the points that can get to each part in the next four steps, so that a step looks at
    /// those alone.
    fn look_around(&mut self, h: f32) {
        self.near.clear();
        let fast = self.v.iter().map(|v| v.len2()).fold(0.0, f32::max).sqrt();
        for (i, t) in self.touches.iter_mut().enumerate() {
            let p = t.at.at(&self.x);
            for (k, r) in self.rigids.iter().enumerate() {
                if !r.collides || t.skips & (1 << k) != 0 { continue; }
                let room = 0.001 + 6.0 * h * (fast + r.vel.len() + r.spin.len() * r.reach());
                let reach = r.reach() + t.radius + room;
                if (p - r.pos).len2() < reach * reach && r.distance(p).0 < t.radius + room { self.near.push((k as u32, i as u32)); }
                else if t.grip.is_some_and(|g| g.0 == k) { t.grip = None; }
            }
        }
        self.near.sort_unstable();
    }

    fn solve_touches(&mut self, per: f32, back: bool) {
        {
            let count = self.near.len();
            for i in 0..count {
                let (k, i) = self.near[if back { count - 1 - i } else { i }];
                let k = k as usize;
                let (r, t) = (&mut self.rigids[k], &mut self.touches[i as usize]);
                let p = t.at.at(&self.x);
                let (d, n) = r.distance(p);
                let deep = t.radius - d;
                if !back && t.press.0 == k || t.press.0 != k && deep > 0.0 { t.press = (k, 0.0, 0.0); }
                if deep <= 0.0 && (t.press.0 != k || t.press.1 <= 0.0) {
                    // a contact that only opens for a step keeps its grip
                    if deep < -0.0005 && t.grip.is_some_and(|g| g.0 == k) { t.grip = None; }
                    continue;
                }
                let ease = t.at.ease(&self.w);
                let on = p - n * d;
                let arm = on - r.pos;
                if deep > 0.0 {
                    let w = ease + r.ease(arm, n);
                    if w <= 0.0 { continue; }
                    let push = n * (deep / w);
                    self.pressed[k] += deep / w * per;
                    t.press.1 += deep;
                    t.at.push(&mut self.x, &self.w, push);
                    r.push(arm, -push);
                }
                // friction: back to where the point grips, as far as the whole step's push can
                // hold it; past that it slides and grips afresh
                let now = t.at.at(&self.x) - n * t.radius;
                let grip = match t.grip { Some((part, at)) if part == k => r.at(at), _ => { t.grip = Some((k, r.q.conj().rot(now - r.pos))); continue; } };
                let slid = now - grip;
                let slid = slid - n * slid.dot(n);
                let s = slid.len();
                if s < 1e-9 { continue; }
                let u = slid * (1.0 / s);
                let w = ease + r.ease(arm, u);
                let hold = (r.friction * t.press.1 - t.press.2).max(0.0);
                let by = s.min(hold);
                t.press.2 += by;
                let to = u * -(by / w);
                t.at.push(&mut self.x, &self.w, to);
                r.push(arm, -to);
                if back && s > hold { let now = t.at.at(&self.x) - n * t.radius; t.grip = Some((k, r.q.conj().rot(now - r.pos))); }
            }
        }
        // free parts on the driven ones (a part set down on the table)
        for a in 0..self.rigids.len() {
            if self.rigids[a].inv_mass == 0.0 { continue; }
            for b in 0..self.rigids.len() {
                if a == b || self.rigids[b].inv_mass > 0.0 || !self.rigids[b].collides { continue; }
                for c in 0..16 {
                    let side = |bit: usize| if c & bit != 0 { 1.0 } else { -1.0 };
                    let corner = |r: &Rigid| r.at(r.half.scale(v3(side(1), side(2), side(4))));
                    // corners of the free part on the driven one, then the other way about
                    let (d, n, on) = if c < 8 {
                        let p = corner(&self.rigids[a]);
                        let (d, n) = self.rigids[b].boxed(self.rigids[b].q.conj().rot(p - self.rigids[b].pos));
                        (d - self.rigids[a].radius, n, p - n * self.rigids[a].radius)
                    } else {
                        let p = corner(&self.rigids[b]);
                        let (d, n) = self.rigids[a].boxed(self.rigids[a].q.conj().rot(p - self.rigids[a].pos));
                        (d - self.rigids[b].radius, -n, p - n * self.rigids[b].radius)
                    };
                    let deep = -d;
                    if deep <= 0.0 { continue; }
                    let arm = on - self.rigids[a].pos;
                    let push = n * (deep / self.rigids[a].ease(arm, n));
                    self.rigids[a].push(arm, push);
                    let slid = self.rigids[a].moved(on) - self.rigids[b].moved(on);
                    let slid = slid - n * slid.dot(n);
                    let s = slid.len();
                    if s < 1e-10 { continue; }
                    let u = slid * (1.0 / s);
                    let back = u * -(s.min(self.rigids[b].friction * deep) / self.rigids[a].ease(arm, u));
                    self.rigids[a].push(arm, back);
                }
            }
        }
    }

    /// Where the part's mesh is now.
    pub fn pose(&self, skin: &Skin, out: &mut Vec<V3>) {
        match skin {
            Skin::Held { verts } => out.extend(verts.iter().map(|t| t.at(&self.x))),
            Skin::Chain { chain } => self.chains[*chain].pose(out),
            Skin::Cloth { cloth } => { let c = &self.cloths[*cloth]; out.extend_from_slice(&c.x[..c.fabric_points]) }
            Skin::Batten { cloth, points, verts } => {
                let c = &self.cloths[*cloth];
                let at = |k: usize| c.x[points[k] as usize];
                let last = points.len() - 1;
                // it lies flat on the fabric: its width follows the fabric beside it
                let frames: Vec<(V3, V3, V3)> = (0..=last).map(|k| {
                    let along = (at((k + 1).min(last)) - at(k.saturating_sub(1))).unit();
                    let out = c.facing(points[k]).unwrap_or(V3::ZERO);
                    (along, out, V3::ZERO)
                }).collect();
                let known = frames.iter().map(|f| f.1).find(|n| n.len2() > 0.0).unwrap_or(V3::Z);
                let mut n = known;
                let frames: Vec<_> = frames.into_iter().map(|(along, out, _)| { if out.len2() > 0.0 { n = out; } let side = n.cross(along).unit(); (side, along.cross(side), along) }).collect();
                out.extend(verts.iter().map(|&(s, off)| {
                    let k = (s as usize).min(last - 1);
                    let t = s - k as f32;
                    let (f, g) = (frames[k], frames[k + 1]);
                    at(k).lerp(at(k + 1), t) + f.0.lerp(g.0, t) * off.x + f.1.lerp(g.1, t) * off.y + f.2.lerp(g.2, t) * off.z
                }));
            }
            Skin::Part { rigid, verts } => out.extend(verts.iter().map(|p| self.rigids[*rigid].at(*p))),
            Skin::Rod { rod, verts } => out.extend(verts.iter().map(|&(s, off)| {
                let k = (s as usize).min(rod.n - 1);
                let t = s - k as f32;
                let c = self.x[rod.x0 + k].lerp(self.x[rod.x0 + k + 1], t);
                let other = if t < 0.5 { k.saturating_sub(1) } else { (k + 1).min(rod.n - 1) };
                c + self.q[rod.s0 + k].blend(self.q[rod.s0 + other], (t - 0.5).abs()).rot(off)
            })),
        }
    }
    /// What to pull when vertex `v` of the skin is grabbed.
    pub fn handle(&self, skin: &Skin, v: usize) -> Option<Grip> {
        match skin {
            Skin::Held { verts } => verts.get(v).map(|t| Grip::Points(*t)),
            Skin::Rod { rod, verts } => verts.get(v).map(|&(s, _)| {
                // two fingers hold a stretch of it, not one point
                let first = rod.x0 + (s.round() as usize).saturating_sub(1).min(rod.n - 3);
                Grip::Points(Tether { i: std::array::from_fn(|k| (first + k) as u32), b: [0.25; 4] })
            }),
            Skin::Chain { chain } => Some(Grip::Chain { chain: *chain, vert: v }),
            Skin::Batten { cloth, points, verts } => verts.get(v).map(|(s, _)| Grip::Cloth { cloth: *cloth, vert: points[s.round() as usize] as usize }),
            Skin::Cloth { cloth } => Some(Grip::Cloth { cloth: *cloth, vert: v }),
            Skin::Part { .. } => None,
        }
    }
    /// Where the pointer's hold is now.
    pub fn held_at(&self, g: Grip) -> V3 { match g { Grip::Points(t) => t.at(&self.x), Grip::Chain { chain, vert } => self.chains[chain].vertex(vert), Grip::Cloth { cloth, vert } => self.cloths[cloth].x[vert] } }
    pub fn rod_length(&self, r: Rod) -> f32 { (0..r.n).map(|i| (self.x[r.x0 + i + 1] - self.x[r.x0 + i]).len()).sum() }
    /// The tightest bend radius along the rod, m.
    pub fn tightest_bend(&self, r: Rod) -> f32 {
        let l = r.len / r.n as f32;
        (1..r.n).map(|i| { let c = self.q[r.s0 + i - 1].conj().times(self.q[r.s0 + i]).v; l / (2.0 * v3(c.x, c.y, 0.0).len()).max(1e-6) }).fold(f32::INFINITY, f32::min)
    }
    pub fn sizes(&self) -> [usize; 5] { [self.x.len() + self.cloths.iter().map(|c| c.x.len()).sum::<usize>(), self.cloths.iter().map(|c| c.tris.len()).sum(), self.tets.len(), self.segs.len(), self.touches.len()] }
}
