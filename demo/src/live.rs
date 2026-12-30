//! A scene's soft parts on the graphics card: what the page has to hand to the browser's WebGPU, and what comes back.
use softcore::{Grip, World, V3};
use softcore_gpu::{curve, down, pose, up, Card, Laid, Part, Scene as Lay, Settings, NET, P};

/// Steps a second, and in one frame.
pub const RATE: f32 = 720.0;
pub const STEPS: u32 = 12;
/// How fast a hand can go, m/s.
const HAND: f32 = 3.0;
/// How strongly it pinches, as `Card::pinch` has it: some five times what the cloth weighs.
pub const GRIP: f32 = 4.5;

/// Where every part is: how it is turned, and its place.
pub type Poses = Vec<([f32; 4], P)>;
/// One batten: its points on the card, and how far along it each lies.
struct Stick { cloth: usize, k: usize, first: u32, along: Vec<f32> }
struct Hand { at: V3, to: V3, holds: Vec<u32> }

pub struct Live {
    pub lay: Lay, pub laid: Vec<Laid>, pub set: Settings,
    card: Option<Card>, sticks: Vec<Stick>, hand: Option<Hand>, was: Vec<P>,
    /// What the card gives back, and what the page is told: numbers and places in memory.
    pub back: Vec<[f32; 4]>, pub said: Vec<u32>, kept: Vec<Vec<u8>>,
    /// The air's force on the cloth, N, and the fastest point, m/s.
    pub air: V3, pub fastest: f32, pub counts: [u32; 3],
    /// A place and a way through it, and how strongly the air turns the cloth about that, N m.
    pub about: (V3, V3), pub twist: f32,
}
impl Live {
    pub fn new(size: f32, keep: f32, near: f32) -> Live {
        Live { lay: Lay::default(), laid: vec![], set: Settings { rate: RATE, most: STEPS, near, reach: 0.45 * size, keep, loss: 0.01, ..Settings::default() }, card: None, sticks: vec![], hand: None, was: vec![], back: vec![], said: vec![], kept: vec![], air: V3::ZERO, fastest: 0.0, counts: [0; 3], about: (V3::ZERO, V3::Z), twist: 0.0 }
    }
    /// Lays everything out for a card. Gives a list of numbers: for every buffer its size, where its start lies in memory and
    /// how long that is; the same two for the shader and for the names of its entry points; how much to read back of the
    /// state and of the counts.
    pub fn load(&mut self, half: bool, shared: usize) {
        self.lay.parts.push(Part::default());           // the hand: a part that only holds
        let card = Card::new(&self.lay, NET, self.set, half, shared); self.was = self.lay.x.clone(); self.kept.clear(); self.said.clear();
        for (size, bytes) in &card.start { self.said.push(*size as u32); self.keep(bytes.clone()); }
        self.keep(card.shader.clone().into_bytes()); self.keep(softcore_gpu::STEPS.join(" ").into_bytes());
        let back = card.back(); self.said.extend(back.map(|b| b as u32)); self.back = vec![[0.0; 4]; back.iter().sum::<usize>() / 16];
        self.card = Some(card);
    }
    fn keep(&mut self, b: Vec<u8>) { self.said.extend([b.as_ptr() as usize as u32, b.len() as u32]); self.kept.push(b); }
    pub fn stick(&mut self, cloth: usize, k: usize) {
        let at = self.laid[cloth].battens[k].clone(); let x = &self.lay.x[at.start as usize..at.end as usize]; let mut along = vec![0.0]; for q in x.windows(2) { along.push(along[along.len() - 1] + (down_v(q[1]) - down_v(q[0])).len()); }
        self.sticks.push(Stick { cloth, k, first: at.start, along });
    }
    /// What to write for the next frame: how many pieces, then for each the buffer, from which byte on, and where it lies in
    /// memory and how long it is; then how many jobs, and for each which it is and for how many groups.
    pub fn next(&mut self, poses: &[Poses]) {
        let Some(card) = &mut self.card else { return }; card.set = self.set; let w = card.writes(STEPS, |k, q| poses[k as usize][q]); let jobs = card.jobs(STEPS); self.kept.clear(); self.said.clear(); self.said.push(w.len() as u32);
        for w in w { self.said.extend([w.buffer as u32, w.at as u32]); self.keep(w.bytes); }
        self.said.push(jobs.len() as u32); for j in jobs { self.said.extend([j.what as u32, j.groups]); }
    }
    /// Adds the hand to the parts, step by step on its way to the pointer.
    pub fn reach_out(&mut self, poses: &mut [Poses]) {
        let h = 1.0 / RATE;
        for (k, p) in poses.iter_mut().enumerate() {
            let at = if let Some(hand) = &mut self.hand { if k > 0 { let way = hand.to - hand.at; let l = way.len(); if l > 1e-9 { hand.at += way * ((1.0 - (-30.0 * h).exp()).min(HAND * h / l)); } } hand.at } else { V3::ZERO }; p.push(([0.0, 0.0, 0.0, 1.0], up_v(at)));
        }
    }
    /// Where every point is, from what the card gave back.
    pub fn places(&mut self) -> Option<Vec<P>> { let card = self.card.as_mut()?; let (x, counts) = card.places(&self.back); self.counts = counts; Some(x) }
    /// Takes that into the scene's cloths.
    pub fn took(&mut self, x: Vec<P>, world: &mut World) {
        let still = self.was.len() != x.len(); if still { self.was = x.clone(); }
        for (l, c) in self.laid.iter().zip(&mut world.cloths) { for (i, k) in l.cloth.clone().enumerate() { let (now, was) = (down_v(x[k as usize]), down_v(self.was[k as usize])); c.x[i] = now; c.v[i] = (now - was) * 60.0; } }
        for s in &self.sticks {
            let c = &mut world.cloths[s.cloth]; let points = c.batten(s.k).to_vec(); let (m, long) = (s.along.len(), s.along[s.along.len() - 1]);
            for (j, &i) in points.iter().enumerate() {
                let v = long * j as f32 / (points.len() - 1) as f32; let q = s.along.windows(2).position(|e| v <= e[1] + 1e-6).unwrap_or(m - 2); let near = [q.saturating_sub(1), q, q + 1, (q + 2).min(m - 1)]; let w = curve(v, near.map(|k| s.along[k]));
                c.x[i as usize] = (0..4).fold(V3::ZERO, |sum, k| sum + down_v(x[s.first as usize + near[k]]) * w[k]);
            }
        }
        // the air pushes back with the square of the speed across the cloth, as the card has it
        let (mut force, mut fastest, mut turn) = (V3::ZERO, 0.0f32, V3::ZERO); let wind = down_v(self.set.wind);
        for c in &world.cloths { for t in &c.tris {
            let [a, b, d] = t.map(|i| c.x[i as usize]); let v = t.iter().fold(V3::ZERO, |s, i| s + c.v[*i as usize]) * (1.0 / 3.0) - wind; let n = (b - a).cross(d - a); let q = v.dot(n) / n.len().max(1e-12); let f = n * (-0.5 * self.set.air * q.abs() * q); force += f; turn += ((a + b + d) * (1.0 / 3.0) - self.about.0).cross(f);
        } fastest = c.v[..c.fabric_points].iter().map(|v| v.len2()).fold(fastest, f32::max); }
        self.air = self.air.lerp(force, 1.0 / 90.0); self.twist = turn.dot(self.about.1); self.fastest = fastest.sqrt(); self.was = x;
    }
    fn point(&self, g: &Grip, world: &World) -> Option<u32> {
        let Grip::Cloth { cloth, vert } = *g else { return None }; let l = &self.laid[cloth]; if vert < l.cloth.len() { return Some(l.cloth.start + vert as u32); }
        let at = world.cloths[cloth].x[vert]; l.battens.iter().cloned().flatten().min_by(|a, b| { let d = |i: u32| (down_v(self.was[i as usize]) - at).len2(); d(*a).total_cmp(&d(*b)) })
    }
    /// Pinches the cloth at a point, about as much as two fingers do.
    pub fn grab(&mut self, g: Option<Grip>, world: &World) -> bool {
        self.release(); let Some(i) = g.and_then(|g| self.point(&g, world)) else { return false }; let Some(card) = &mut self.card else { return false }; let at = down_v(self.was[i as usize]);
        let bound: std::collections::HashSet<u32> = self.lay.held.iter().map(|h| h.0).collect(); let cloth = self.laid.iter().find(|l| l.cloth.contains(&i)).map_or(i..i + 1, |l| l.cloth.clone());
        let holds: Vec<u32> = cloth.filter(|k| !bound.contains(k) && (*k == i || (down_v(self.was[*k as usize]) - at).len() < 0.011)).collect(); if holds.is_empty() { return false; }
        for k in &holds { card.pinch(*k, Some(up_v(down_v(self.was[*k as usize]) - at)), GRIP); } self.hand = Some(Hand { at, to: at, holds }); true
    }
    pub fn drag(&mut self, to: V3) { if let Some(h) = &mut self.hand { h.to = to; } }
    pub fn release(&mut self) { if let (Some(h), Some(card)) = (self.hand.take(), &mut self.card) { for k in h.holds { card.pinch(k, None, 0.0); } } }
    pub fn part(&mut self, r: &softcore::Rigid, mesh: &softcore::Mesh) { self.lay.part(r, mesh); }
}
fn up_v(v: V3) -> P { up([v.x, v.y, v.z]) }
fn down_v(p: P) -> V3 { let p = down(p); softcore::v3(p[0], p[1], p[2]) }
pub fn poses(r: &[softcore::Rigid]) -> Poses { r.iter().map(pose).collect() }
